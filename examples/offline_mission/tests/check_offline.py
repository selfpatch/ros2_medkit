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

"""Lose the network in the field, and find a fault from there when the robot is back.

    check_offline.py [--stay SECONDS]   how long the robot stands in the field after its mission

Runs on the computer outside of the robot, started by run_e2e.sh. "Outside" is the published port
of the REST API. "On the robot" is a command in the container, like a cable to the robot.
"""

import argparse
import json
import math
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

DOCK = (-2.0, -2.75)
FAULT = 'CHECK_OFFLINE_TEST'
PREFLIGHT = '/apps/commands/operations/preflight/executions'
START = '/apps/commands/operations/start_mission/executions'
STOP = '/apps/commands/operations/stop_mission/executions'
POSITION = '/apps/ekf_map/data/%2Fodometry%2Fglobal'
STATE = '/apps/mission_controller/data/%2Fmission_controller%2Fstate'
RECORDINGS = '/apps/inspection/bulk-data/rosbags'
# The first and the last bytes of an MCAP file. The last ones are missing in a damaged file.
MCAP = b'\x89MCAP0\r\n'


def compose(*command):
    return subprocess.run(
        ['docker', 'compose', *command], check=True, timeout=40, capture_output=True,
        text=True).stdout


def on_robot(method, path, body=None):
    """Ask the gateway from inside of the robot. Return the answer, or nothing."""
    command = ['exec', '-T', 'robot', 'curl', '-s', '-m', '20', '-X', method,
               f'http://127.0.0.1:8080/api/v1{path}']
    if body is not None:
        command += ['-H', 'Content-Type: application/json', '-d', json.dumps(body)]
    try:
        return json.loads(compose(*command) or '{}')
    except (subprocess.SubprocessError, ValueError):
        return {}


class Outside:
    """A client outside of the robot. It asks all the time and remembers when it got no answer."""

    def __init__(self):
        address = compose('port', 'robot', '8080').strip()
        self.api = f'http://{address}/api/v1'
        self.answers = []
        threading.Thread(target=self.watch, daemon=True).start()

    def call(self, method, path, body=None, timeout=15):
        """Return the status and the content. The status is 0 when there is no answer."""
        request = urllib.request.Request(
            self.api + path, None if body is None else json.dumps(body).encode(),
            {'Content-Type': 'application/json'}, method=method)
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return response.status, response.read()
        except urllib.error.HTTPError as error:
            return error.code, error.read()
        except OSError:
            return 0, b''

    def json(self, method, path, body=None):
        status, content = self.call(method, path, body)
        return json.loads(content) if 200 <= status < 300 and content else {}

    def watch(self):
        while True:
            start = time.time()
            self.answers.append((start, self.call('GET', '/health', timeout=2)[0] == 200))
            # nosemgrep: medkit-test-sleep -- the pause between two HTTP requests of a poll
            time.sleep(max(0.0, 1.0 - (time.time() - start)))

    def answers_now(self):
        return bool(self.answers) and self.answers[-1][1]

    def is_silent(self):
        """Return if two requests in a row got no answer. One alone can be a slow answer."""
        return len(self.answers) >= 2 and not any(ok for _, ok in self.answers[-2:])


def wait_for(done, timeout):
    end = time.monotonic() + timeout
    while not done():
        if time.monotonic() > end:
            return False
        # nosemgrep: medkit-test-sleep -- the pause between two looks of a poll
        time.sleep(0.5)
    return True


def from_dock():
    data = on_robot('GET', POSITION).get('data')
    if not data:
        return 0.0
    position = data['pose']['pose']['position']
    return math.hypot(position['x'] - DOCK[0], position['y'] - DOCK[1])


def phase():
    return on_robot('GET', STATE).get('data', {}).get('phase')


def recording_of_fault(items):
    return next((i for i in items if FAULT in i['x-medkit']['fault_codes']), None)


def report_fault():
    """Report a fault on the robot. Return the time before and after that."""
    before = time.time()
    compose(
        'exec', '-T', 'robot', '/entrypoint.sh', 'ros2', 'service', 'call',
        '/fault_manager/report_fault', 'ros2_medkit_msgs/srv/ReportFault',
        f'{{fault_code: {FAULT}, event_type: 0, severity: 2, '
        'description: only a test, source_id: /inspection}')
    return before, time.time()


def check_field(stay):
    """Look at the robot while nobody outside reaches it, then send it home."""
    yield 'the recording is finished in the field', wait_for(
        lambda: recording_of_fault(on_robot('GET', RECORDINGS).get('items', [])), 40)
    stopped = on_robot('POST', STOP, {}).get('parameters', {}).get('success')
    yield 'mission stopped on the robot', stopped and wait_for(lambda: phase() == 'canceled', 15)
    if stay:
        # nosemgrep: medkit-test-sleep -- the robot has to be away for this long
        time.sleep(stay)
        yield f'stood in the field for {stay:.0f} s after the mission', from_dock() > 1.2
    started = on_robot('POST', START, {'parameters': {'route': 'home'}})
    yield 'on the way home', started.get('parameters', {}).get('success')


def check_fault(outside, reported, back):
    """Look for the fault from outside when the robot is back."""
    faults = outside.json('GET', '/apps/inspection/faults').get('items', [])
    fault = next((f for f in faults if f['fault_code'] == FAULT), {})
    occurred = fault.get('first_occurred', 0.0)
    yield (f'the fault is from {back - occurred:.0f} s before the network came back',
           reported[0] <= occurred <= reported[1])
    problems = outside.json('POST', PREFLIGHT, {}).get('parameters', {}).get('problems', [])
    yield 'the preflight names the fault', any(FAULT in p['text'] for p in problems)
    item = recording_of_fault(outside.json('GET', RECORDINGS).get('items', [])) or {}
    seconds = item.get('x-medkit', {}).get('duration_sec', 0.0)
    status, content = outside.call('GET', f'{RECORDINGS}/{item.get("id")}', timeout=60)
    yield (f'downloaded a recording of {seconds:.0f} s, {len(content) / 1e6:.1f} MB',
           status == 200 and seconds > 18 and len(content) == item.get('size')
           and content.startswith(MCAP) and content.endswith(MCAP))
    yield 'fault cleared from outside', outside.call(
        'DELETE', f'/apps/inspection/faults/{FAULT}')[0] == 204


def check(stay):
    outside = Outside()
    ready = wait_for(
        lambda: outside.json('POST', PREFLIGHT, {}).get('parameters', {}).get('ready'), 120)
    yield 'ready at the depot, asked from outside', ready
    answer = outside.json('POST', START, {'parameters': {'route': 'short'}})
    yield 'mission started from outside', answer.get('parameters', {}).get('success')
    gone = wait_for(outside.is_silent, 30)
    lost = time.time()
    yield 'no answer outside', gone
    if not gone:
        return
    yield f'the robot drives on, {from_dock():.1f} m from the dock', phase() in (
        'driving', 'inspecting')

    reported = report_fault()
    yield from check_field(stay)
    returned = wait_for(outside.answers_now, 240)
    back = time.time()
    yield f'answers again after {back - lost:.0f} s', returned
    asked = [ok for when, ok in outside.answers if lost < when < back - 4]
    yield f'{len(asked)} requests without an answer, {sum(asked)} with one', (
        len(asked) > 10 and not any(asked))
    yield from check_fault(outside, reported, back)
    yield 'parked', wait_for(lambda: phase() == 'done', 30)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stay', type=float, default=0.0)
    passed = True
    for text, good in check(parser.parse_args().stay):
        print('ok  ' if good else 'FAIL', text, flush=True)
        passed = passed and bool(good)
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
