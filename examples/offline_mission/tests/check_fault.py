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

"""Break the camera cable with the app "simulator", and find out why the mission failed.

Everything goes over HTTP like in README.md and docs/stopped.md. Runs inside of the robot
container, started by run_e2e.sh.
"""

from datetime import datetime, timezone
import json
import math
import re
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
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
MISSION = '/apps/mission_controller/operations/start_mission/executions'
MISSION_FAULT = '/apps/mission_controller/faults/MISSION_ABORTED'
MISSION_RECORDINGS = '/apps/mission_controller/bulk-data/rosbags'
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


def fault(path=FAULT):
    """Return the fault, or None when it was never reported. Fail when nobody can say that."""
    status, answer = call('GET', path)
    if status not in (200, 404):
        raise RuntimeError(f'answer {status} for the fault: {answer}')
    return answer if status == 200 else None


def fault_status(path=FAULT):
    item = fault(path)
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


def recordings(path=RECORDINGS, code='NO_IMAGES'):
    """Return the recordings of a fault, the newest one last."""
    items = call('GET', path)[1].get('items', [])
    mine = [i for i in items if code in i['x-medkit']['fault_codes']]
    return sorted(mine, key=lambda i: i['creation_date'])


def read_recording(path):
    """Return the changes of the cable and of the mission in a recording, in their order."""
    with tempfile.NamedTemporaryFile(suffix='.mcap') as file:
        with urllib.request.urlopen(API + path, timeout=40) as response:
            file.write(response.read())
        file.flush()
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=file.name, storage_id='mcap'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        changes = []
        while reader.has_next():
            topic, content, _ = reader.read_next()
            if topic == '/inspection_camera/status':
                connected = deserialize_message(content, get_message(types[topic])).connected
                changes.append('link' if connected else 'no link')
            elif topic == '/mission_controller/state':
                state = deserialize_message(content, get_message(types[topic]))
                if state.abort_reason:
                    changes.append(f'aborted: {state.abort_reason}')
    # Each text only where it is new. The two topics do not mix up their own changes.
    return list(dict.fromkeys(changes))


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
    status, answer = call('POST', MISSION, {'parameters': {'route': 'short'}})
    mission = f'{MISSION}/{answer.get("id")}'
    yield 'mission started', status == 202
    # The plug moves twice. After the second time it stays without contact.
    lost = wait_for(lambda: connected() is False and position()[0] > 15.5, 150)
    yield f'the cable lost its link at x = {position()[0]:.1f} m', lost and position()[0] < 19.5
    yield 'fault NO_IMAGES', wait_for(lambda: fault_status() == 'active', 10)
    yield 'the fault has the state of the cable, without a link', cable_in_fault() is False
    yield 'mission given up, "NO_IMAGES"', wait_for(
        lambda: data(STATE).get('abort_reason') == 'NO_IMAGES', 10)
    yield 'fault MISSION_ABORTED in the field', wait_for(
        lambda: fault_status(MISSION_FAULT) == 'active', 5) and from_dock() > 10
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
    yield from check_why(mission)


def check_why(mission):
    """Do what docs/stopped.md says."""
    answer = call('GET', mission)[1]
    yield f'the mission is "{answer.get("status")}"', answer.get('status') == 'failed'
    text = problems()
    yield f'not ready, "{text}"', re.fullmatch(
        r'the fault MISSION_ABORTED is open: '
        r'mission \w{8} aborted in row 17: NO_IMAGES, \d+ of 12 images', text)
    answer = start_mission()
    yield 'the next mission is refused', (
        answer.get('success') is False and 'MISSION_ABORTED' in answer['message'])
    yield 'the fault is still open', fault_status(MISSION_FAULT) == 'active'
    both = call('GET', '/faults?status=all')[1].get('items', [])
    times = {i['fault_code']: i['last_occurred'] for i in both}
    between = times['MISSION_ABORTED'] - times['NO_IMAGES']
    yield f'{between:.2f} s between the two faults', abs(between) < 5
    recording = recordings(MISSION_RECORDINGS, 'MISSION_ABORTED')[-1]['id']
    yield 'one recording for both faults', recording == recordings()[-1]['id']
    changes = read_recording(f'{MISSION_RECORDINGS}/{recording}')
    yield f'recorded: {", ".join(changes)}', changes == [
        'link', 'no link', 'aborted: NO_IMAGES']
    wrong = '/apps/inspection/faults/MISSION_ABORTED'
    yield 'the fault is not in another app', call('GET', wrong)[0] == 404
    yield 'not cleared there', call('DELETE', wrong)[0] == 404 and 'MISSION_ABORTED' in problems()
    yield 'fault cleared', call('DELETE', MISSION_FAULT)[0] == 204
    yield 'ready, and the cable is still loose', not problems() and operation(
        f'{SIMULATOR}/show_fault').get('fault') == CABLE['fault']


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
