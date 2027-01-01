# Copyright 2026 ahmedsleem109
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Break the camera cable with the app "simulator", and look at what the robot makes of it.

Everything goes over HTTP like in README.md. Runs inside of the robot container, started by
run_e2e.sh.
"""

from datetime import datetime, timezone
import json
import math
import subprocess
import sys
import time
import urllib.error
import urllib.request

import yaml

API = 'http://127.0.0.1:8080/api/v1'
SIMULATOR = '/apps/simulator/operations'
PREFLIGHT = '/apps/commands/operations/preflight/executions'
START = '/apps/commands/operations/start_mission/executions'
STATE = '/apps/mission_controller/data/%2Fmission_controller%2Fstate'
CAMERA = '/apps/inspection_camera/data/%2Finspection_camera%2Fstatus'
POSITION = '/apps/ekf_map/data/%2Fodometry%2Fglobal'
FAULT = '/apps/inspection/faults/NO_IMAGES'
RECORDINGS = '/apps/inspection/bulk-data/rosbags'
OTHER = '/apps/inspection/faults/CHECK_FAULT_TEST'
DOCK = (-2.0, -2.75)
PAST_ROUGH_PART = 19.7
CABLE = {'fault': 'camera-cable-loose'}


def call(method, path, body=None):
    """Return the status and the answer. The status is 0 when there is no answer."""
    request = urllib.request.Request(
        API + path, None if body is None else json.dumps(body).encode(),
        {'Content-Type': 'application/json'}, method=method)
    try:
        with urllib.request.urlopen(request, timeout=40) as response:
            return response.status, json.loads(response.read() or b'{}')
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read() or b'{}')
    except OSError as error:
        return 0, {'message': str(error)}


def operation(path, **parameters):
    status, answer = call('POST', f'{path}/executions', {'parameters': parameters})
    return answer['parameters'] if status == 200 else {'message': f'answer {status}: {answer}'}


def wait_for(done, timeout):
    end = time.monotonic() + timeout
    while not done():
        if time.monotonic() > end:
            return False
        # nosemgrep: medkit-test-sleep -- the pause between two HTTP requests of a poll
        time.sleep(0.2)
    return True


def data(path):
    return call('GET', path)[1].get('data', {})


def connected():
    return data(CAMERA).get('connected')


def position():
    place = data(POSITION).get('pose', {}).get('pose', {}).get('position')
    return (place['x'], place['y']) if place else (math.nan, math.nan)


def from_dock():
    return math.dist(position(), DOCK)


def fault():
    """Return NO_IMAGES, or None when it was never reported. Fail when nobody can say that."""
    status, answer = call('GET', FAULT)
    if status not in (200, 404):
        raise RuntimeError(f'answer {status} for the fault: {answer}')
    return answer if status == 200 else None


def fault_status():
    item = fault()
    return item['item']['status']['aggregatedStatus'] if item else None


def problems():
    """Return what the preflight says, as one text. Empty when the robot is ready."""
    status, answer = call('POST', PREFLIGHT, {})
    if status != 200:
        return f'answer {status}'
    return '; '.join(p['text'] for p in answer['parameters']['problems'])


def start_mission():
    return operation(START.removesuffix('/executions'), route='short')


def seconds_ago(text):
    """Return the age of a time like 2027-01-01T17:25:41.201Z."""
    return (datetime.now(timezone.utc) - datetime.fromisoformat(text)).total_seconds()


def cable_in_fault():
    """Return what the fault says about the cable at its start."""
    for snapshot in fault()['environment_data']['snapshots']:
        if snapshot.get('x-medkit', {}).get('topic') == '/inspection_camera/status':
            return snapshot['data']['connected']
    return None


def recordings():
    """Return the recordings of the fault, the newest one last."""
    items = call('GET', RECORDINGS)[1].get('items', [])
    mine = [i for i in items if 'NO_IMAGES' in i['x-medkit']['fault_codes']]
    return sorted(mine, key=lambda i: i['creation_date'])


def report_other_fault():
    subprocess.run(
        ['/entrypoint.sh', 'ros2', 'service', 'call', '/fault_manager/report_fault',
         'ros2_medkit_msgs/srv/ReportFault',
         '{fault_code: CHECK_FAULT_TEST, event_type: 0, severity: 2, '
         'description: only a test, source_id: /inspection}'],
        check=True, timeout=20, capture_output=True)


def images_so_far():
    """Return how many images belong to the way up to the end of the rough part."""
    with open('/assets/map/routes.yaml', encoding='utf-8') as file:
        return sum(x < PAST_ROUGH_PART - 0.2 for x in yaml.safe_load(file)['images']['x'])


def check_mission():
    yield 'ready', wait_for(lambda: not problems(), 120)
    yield 'cable loosened for the next mission', operation(
        f'{SIMULATOR}/start_fault', **CABLE).get('success')
    yield 'the robot does not notice it at the depot', connected() and not problems()
    yield 'mission started', start_mission().get('success')
    # The plug moves twice. After the second time it stays without contact.
    lost = wait_for(lambda: connected() is False and position()[0] > 15.5, 150)
    yield f'the cable lost its link at x = {position()[0]:.1f} m', lost and position()[0] < 19.5
    yield 'fault NO_IMAGES', wait_for(lambda: fault_status() == 'active', 10)
    yield 'the fault has the state of the cable, without a link', cable_in_fault() is False
    yield 'mission given up, "NO_IMAGES"', wait_for(
        lambda: data(STATE).get('abort_reason') == 'NO_IMAGES', 10)
    yield 'no link on the way home', wait_for(
        lambda: data(STATE).get('phase') == 'returning' and from_dock() < 10, 90) and (
            connected() is False and fault_status() == 'active')
    yield 'back in the dock', wait_for(
        lambda: data(STATE).get('phase') == 'aborted' and from_dock() < 0.5, 90)
    yield 'the cable has a link again', wait_for(connected, 10)
    yield 'the fault is over', wait_for(lambda: fault_status() == 'cleared', 10)
    age = seconds_ago(fault()['environment_data']['extended_data_records']['last_occurrence'])
    yield f'it is in the list, from {age:.0f} s ago', age > 30
    seconds = recordings()[-1]['x-medkit']['duration_sec']
    yield f'recording of {seconds:.0f} s', seconds > 18


def check_reset():
    answer = operation(f'{SIMULATOR}/reset_robot')
    yield f'reset at the depot, "{answer["message"]}"', answer.get('success')
    yield 'nothing is broken', operation(f'{SIMULATOR}/show_fault').get('fault') == ''
    yield 'mission started', start_mission().get('success')
    passed = wait_for(lambda: position()[0] > PAST_ROUGH_PART, 150)
    done, expected = data(STATE).get('images_done'), images_so_far()
    yield f'past the rough part with {done} of {expected} images', (
        passed and done == expected > 4 and fault_status() == 'cleared')
    report_other_fault()
    start = time.monotonic()
    answer = operation(f'{SIMULATOR}/reset_robot')
    yield (f'reset in the field in {time.monotonic() - start:.1f} s, "{answer["message"]}"',
           answer.get('success') and 'cleared: CHECK_FAULT_TEST' in answer['message'])
    yield 'the other fault is cleared', call(
        'GET', OTHER)[1]['item']['status']['aggregatedStatus'] == 'cleared'
    yield f'{from_dock() * 100:.0f} cm from the dock, and ready', (
        from_dock() < 0.1 and not problems() and data(STATE).get('phase') == 'canceled')


def check_now():
    answer = operation(f'{SIMULATOR}/start_fault', fault='flat-tyre')
    yield f'refused, "{answer["message"]}"', answer.get('success') is False
    answer = operation(f'{SIMULATOR}/start_fault', when='later', **CABLE)
    yield f'refused, "{answer["message"]}"', answer.get('success') is False
    yield 'cable loosened at the depot', operation(
        f'{SIMULATOR}/start_fault', when='now', **CABLE).get('success')
    yield 'fault NO_IMAGES', wait_for(lambda: fault_status() == 'active', 10)
    yield f'not ready, "{problems()}"', 'NO_IMAGES is open' in problems()
    shown = operation(f'{SIMULATOR}/show_fault')
    yield f'the simulator shows {shown["fault"]}', (
        shown['active'] and shown['fault'] == CABLE['fault'])
    yield 'ready when the plug has contact again', wait_for(lambda: not problems(), 30)
    before = len(recordings())
    operation(f'{SIMULATOR}/start_fault', when='now', **CABLE)
    yield 'the fault comes back', wait_for(lambda: fault_status() == 'active', 10)
    yield 'a reset ends the fault', operation(f'{SIMULATOR}/reset_robot').get('success') and (
        connected() and not problems())
    yield 'the second time has its own recording', wait_for(
        lambda: len(recordings()) == before + 1, 30)


def main():
    passed = True
    for check in (check_mission, check_reset, check_now):
        for text, good in check():
            print('ok  ' if good else 'FAIL', text, flush=True)
            passed = passed and bool(good)
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
