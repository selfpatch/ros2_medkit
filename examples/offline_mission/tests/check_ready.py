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

"""Ask the robot if it is ready, over HTTP like in docs/ready.md.

    check_ready.py recorder_off   the robot was started with RECORDING=false
    check_ready.py all            the other problems one by one, then a mission from the API

Runs inside of the robot container, started by run_e2e.sh.
"""

import json
import math
import os
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

API = 'http://127.0.0.1:8080/api/v1'
PREFLIGHT = '/apps/commands/operations/preflight/executions'
START = '/apps/commands/operations/start_mission/executions'
STOP = '/apps/commands/operations/stop_mission/executions'
MISSION = '/apps/mission_controller/operations/start_mission/executions'
STATE = '/apps/mission_controller/data/%2Fmission_controller%2Fstate'
DISK = '/apps/commands/configurations/min_free_disk_mb'
DOCK = (-2.0, -2.75)
FILLER = '/data/filler'
FAULT = 'CHECK_READY_TEST'
WARNING = 'CHECK_READY_WARNING'


def call(method, path, body=None):
    """Return the status and the answer. The status is 0 when there is no answer."""
    request = urllib.request.Request(
        API + path, None if body is None else json.dumps(body).encode(),
        {'Content-Type': 'application/json'}, method=method)
    try:
        with urllib.request.urlopen(request, timeout=15) as response:
            return response.status, json.loads(response.read() or b'{}')
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read() or b'{}')
    except OSError as error:
        return 0, {'message': str(error)}


def run(*command):
    return subprocess.run(
        command, check=True, timeout=20, capture_output=True, text=True).stdout


def preflight():
    """Return if the robot is ready, its problems as (app, text), and the whole answer."""
    status, answer = call('POST', PREFLIGHT, {})
    if status != 200:
        return None, [('', f'answer {status}')], answer
    answer = answer['parameters']
    return answer['ready'], [(p['app'], p['text']) for p in answer['problems']], answer


def wait_for(done, timeout):
    end = time.monotonic() + timeout
    while not done():
        if time.monotonic() > end:
            return False
        # nosemgrep: medkit-test-sleep -- the pause between two HTTP requests of a poll
        time.sleep(0.5)
    return True


def is_ready(timeout=30):
    """Wait until the robot is ready. Print what is wrong when it is not."""
    if wait_for(lambda: preflight()[0], timeout):
        return True
    print('     still not ready:', preflight()[1])
    return False


def only_problem(app, text, timeout=15):
    """Wait until this is the only problem."""
    def found():
        ready, problems, _ = preflight()
        return ready is False and len(problems) == 1 and (
            problems[0][0] == app and text in problems[0][1])

    if wait_for(found, timeout):
        return True
    print('     the problems are:', preflight()[1])
    return False


def simulation_speed(factor):
    run('gz', 'service', '-s', '/world/farm/set_physics', '--reqtype', 'gz.msgs.Physics',
        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
        '--req', f'max_step_size: 0.004, real_time_factor: {factor}')


def report_fault(code, severity):
    run('ros2', 'service', 'call', '/fault_manager/report_fault',
        'ros2_medkit_msgs/srv/ReportFault',
        f'{{fault_code: {code}, event_type: 0, severity: {severity}, '
        'description: only a test, source_id: /inspection}')


def check_recorder_off():
    yield 'not ready with the recorder off', only_problem(
        'fault_manager', 'the recorder is off', 120)
    status, answer = call('POST', START, {'parameters': {'route': 'short'}})
    answer = answer.get('parameters', answer)
    yield f'no start, "{answer.get("message")}"', (
        status == 200 and answer['success'] is False
        and answer['message'].startswith('not ready: the recorder is off'))


def check_disk():
    status = call('PUT', DISK, {'data': 100000000})[0]
    yield 'not ready with a higher limit for the disk', (
        status == 200 and only_problem('fault_manager', '100000000 MB are needed'))
    yield 'refused a limit below zero', call('PUT', DISK, {'data': -1})[0] == 400
    yield 'ready with the old limit', call('DELETE', DISK)[0] == 204 and is_ready()
    run('fallocate', '-l', '300M', FILLER)
    try:
        yield 'not ready with too little disk space', only_problem(
            'fault_manager', 'disk space are free')
    finally:
        os.remove(FILLER)
    yield 'ready with a free disk', is_ready()


def check_scans():
    simulation_speed(0.5)
    try:
        yield 'not ready with half of the LiDAR scans', only_problem(
            'inspection', 'LiDAR scans per second, 8.0 are needed')
    finally:
        simulation_speed(1.0)
    yield 'ready with all LiDAR scans', is_ready()


def recording_seconds(code):
    """Return the length of the recording of a fault, or 0 when there is none yet."""
    for item in call('GET', '/apps/inspection/bulk-data/rosbags')[1].get('items', []):
        text = json.dumps(item)
        if code in text:
            return item.get('x-medkit', {}).get('duration_sec', 0)
    return 0


def check_faults():
    # Before the warning: a fault right after another recording has less time before it.
    report_fault(FAULT, 2)
    yield 'not ready with an open fault', only_problem(
        'inspection', f'the fault {FAULT} is open')
    wait_for(lambda: recording_seconds(FAULT), 30)
    seconds = recording_seconds(FAULT)
    yield f'recording of {seconds:.1f} s around the fault', 18 < seconds < 25
    yield 'ready without the fault', (
        call('DELETE', f'/apps/inspection/faults/{FAULT}')[0] == 204 and is_ready())
    report_fault(WARNING, 1)
    yield 'ready with a warning', (
        call('GET', f'/apps/inspection/faults/{WARNING}')[0] == 200 and is_ready(5))
    call('DELETE', f'/apps/inspection/faults/{WARNING}')
    run('pkill', '-STOP', '-f', 'fault_manager_node')
    try:
        yield 'not ready when the fault manager hangs', only_problem(
            'fault_manager', 'the fault manager does not answer')
    finally:
        run('pkill', '-CONT', '-f', 'fault_manager_node')
    yield 'ready when it answers again', is_ready()


def check_start():
    # The route outside of "parameters": the gateway ignores it, the mission gets no route.
    status, answer = call('POST', MISSION, {'route': 'short'})
    yield f'refused a mission without a route, {status} "{answer.get("message")}"', status == 400

    def reason():
        logs = call('GET', '/apps/mission_controller/logs')[1].get('items', [])
        return any('mission refused: the route is one of' in item['message'] for item in logs)
    yield 'the reason is in the log', wait_for(reason, 10)

    status, answer = call('POST', MISSION, {'parameters': {'route': 'short'}})
    mission = f'{MISSION}/{answer.get("id")}'
    yield f'mission started, answer {status}', status == 202

    def from_dock():
        status, answer = call('GET', '/apps/ekf_map/data/%2Fodometry%2Fglobal')
        if status != 200:
            return 0.0
        position = answer['data']['pose']['pose']['position']
        return math.hypot(position['x'] - DOCK[0], position['y'] - DOCK[1])

    def state():
        return call('GET', STATE)[1].get('data', {})

    def phase():
        return state().get('phase')
    yield 'the robot inspects row 17', wait_for(
        lambda: phase() == 'inspecting' and from_dock() > 1.0, 30)
    yield 'not ready during a mission', only_problem('mission_controller', 'a mission is running')
    stopped = call('PUT', mission, {'capability': 'stop'})[0]
    yield f'mission canceled, answer {stopped}', stopped == 202 and wait_for(
        lambda: call('GET', mission)[1]['x-medkit']['ros2_status'] == 'canceled', 15)
    yield 'not ready away from the depot', only_problem(
        'mission_controller', 'not at the depot')

    def go_home():
        status, answer = call('POST', START, {'parameters': {'route': 'home'}})
        answer = answer.get('parameters', answer)
        if status == 200 and answer['success']:
            return True
        print(f'     no start, answer {status}: {answer.get("message")}')
        return False

    def stop():
        status, answer = call('POST', STOP, {})
        return answer['parameters'] if status == 200 else {'message': f'answer {status}'}
    last = state().get('run_id')
    yield 'on the way home', go_home()
    yield 'not ready on the way home', only_problem(
        'mission_controller', 'a mission is running', 2)
    stops = [stop().get('success') for _ in range(2)]
    yield 'the second stop is right too, the robot still stops', all(stops)

    def ended():
        # The mission before this one was canceled, too.
        now = state()
        return now.get('run_id') not in (None, last) and now.get('phase') == 'canceled'
    yield 'stopped on the way home', wait_for(ended, 15)
    yield 'nothing to stop, "no mission is running"', wait_for(
        lambda: stop() == {'success': False, 'message': 'no mission is running'}, 5)
    yield 'on the way home again', go_home()
    yield 'ready at the depot', is_ready(120) and phase() == 'done'


def check_all():
    yield 'ready', is_ready(120)
    answer = preflight()[2]
    yield (f'{answer["scans_per_second"]:.1f} LiDAR scans per second, '
           f'{answer["free_disk_mb"]} MB free',
           answer['scans_per_second'] >= 8.0 and 500 <= answer['free_disk_mb'] <= 734)
    for check in (check_disk, check_scans, check_faults, check_start):
        yield from check()


def main():
    passed = True
    for text, good in {'recorder_off': check_recorder_off, 'all': check_all}[sys.argv[1]]():
        print('ok  ' if good else 'FAIL', text, flush=True)
        passed = passed and good
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
