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

"""The example, started the way a user starts it, for the end-to-end tests.

Run inside the example's image (it has ROS 2, LeRobot, lerobot-medkit and
ros2_medkit), from examples/lerobot-so101:

    pytest tests/e2e

The policy is a randomly initialized ACT checkpoint (random_policy.py), so
no download and no GPU is needed; the episodes are short (`max_steps`).
"""

import json
import os
import random
import signal
import subprocess
import time
import urllib.error
import urllib.request

import pytest

from random_policy import write as write_random_policy  # noqa: I100

GATEWAY = os.environ.get('GATEWAY_URL', 'http://localhost:8080') + '/api/v1'
COMPONENT = 'so101-lerobot'


def get(path, timeout=5.0):
    """GET a gateway path: (status, JSON body or None)."""
    try:
        with urllib.request.urlopen(GATEWAY + path, timeout=timeout) as response:
            return response.status, json.loads(response.read() or b'null')
    except urllib.error.HTTPError as error:
        return error.code, None
    except (urllib.error.URLError, ConnectionError, TimeoutError):
        return None, None


def wait_for(condition, timeout, what, interval=0.5):
    """Poll `condition` until it returns something true; fail with `what` after `timeout`."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = condition()
        if result:
            return result
        time.sleep(interval)
    pytest.fail(f'{what} within {timeout:.0f} s')


def request(method, path, timeout=5.0):
    """Send `method` to a gateway path: (status, JSON body or None)."""
    req = urllib.request.Request(GATEWAY + path, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            return response.status, json.loads(response.read() or b'null')
    except urllib.error.HTTPError as error:
        return error.code, json.loads(error.read() or b'null')


def clear_fault(path, code):
    """Clear `code` on an entity (SOVD DELETE), so the next report raises it anew."""
    status, _ = request('DELETE', f'{path}/faults/{code}')
    assert status in (200, 204, 404), (path, code, status)  # 404: not raised


def launch(args, log_path, env):
    """Start `ros2 launch` with `args`, its output in `log_path`, in a process group of its own."""
    with open(log_path, 'a') as log:
        return subprocess.Popen(
            ['ros2', 'launch', *args], stdout=log, stderr=subprocess.STDOUT, env=env,
            start_new_session=True,
        )


def stop(process):
    """Stop a `ros2 launch` as `docker compose stop` does, SIGKILL after 60 s."""
    if process.poll() is None:
        # To ros2 launch only: it passes SIGINT on to each node once. Sent to the
        # whole group, each node would get it twice.
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=60)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


class Example:

    def __init__(self, args, results_file, log_path, env):
        self.args = args
        self.results_file = results_file
        self.log_path = log_path
        self.env = env
        self.process = None

    def start(self):
        self.process = launch(self.args, self.log_path, self.env)
        wait_for(lambda: get('/components')[0] == 200, 120, 'the gateway to answer')

    def stop(self):
        if self.process is not None:
            stop(self.process)
        wait_for(lambda: get('/components')[0] is None, 30, 'the gateway to go')

    def ros2(self, *args, timeout=60, check=True):
        """Run a `ros2` command on the example's ROS graph; return its output.

        `ros2 param` waits only briefly for the node's parameter service, which can be
        slow to show in the graph on a busy machine: it is tried again for 30 s.
        """
        deadline = time.monotonic() + (30 if args[0] == 'param' else 0)
        while True:
            done = subprocess.run(
                ['ros2', *args], env=self.env, capture_output=True, text=True, timeout=timeout
            )
            if done.returncode == 0 or time.monotonic() > deadline:
                break
            time.sleep(1)
        if check:
            assert done.returncode == 0, f'ros2 {" ".join(args)}: {done.stdout}{done.stderr}'
        return done.stdout if done.returncode == 0 else None

    def run_attempts(self, count=1, timeout=300):
        """Run `count` attempts (a campaign) and wait until they are recorded."""
        before = len(self.attempts())
        self.start_attempts(count)
        wait_for(lambda: len(self.attempts()) >= before + count, timeout, f'{count} attempt(s)')
        return self.attempts()[before:]

    def start_attempts(self, count=1):
        """Start a campaign of `count` attempts; return without waiting for them."""
        wait_for(
            lambda: self.ros2(
                'param', 'set', '/episode_runner', 'num_episodes', str(count), check=False
            ),
            120,
            'the episode runner to start',
        )
        wait_for(
            lambda: 'success=True' in self.ros2(
                'service', 'call', '/episode_runner/start_campaign', 'std_srvs/srv/Trigger'
            ),
            120,
            'the episode runner to start a campaign',
        )

    def attempts(self):
        try:
            with open(self.results_file) as results:
                return [json.loads(line) for line in results if line.strip()]
        except FileNotFoundError:
            return []

    def log(self):
        with open(self.log_path) as log:
            return log.read()


@pytest.fixture(scope='session')
def example(tmp_path_factory):
    """Start the example, idle: each test runs the attempts it needs."""
    work = tmp_path_factory.mktemp('example')
    policy = work / 'policy'
    write_random_policy(str(policy))
    results_file = work / 'results' / 'attempts.jsonl'
    log_path = work / 'launch.log'
    env = dict(
        os.environ,
        POLICY_PATH=str(policy),
        POLICY_REVISION='',
        ROBOT_ID='so101',
        ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', str(random.randint(100, 200))),
        MEDKIT_AUTH_DISABLED='1',
    )
    args = [
        'lerobot_so101_example', 'example.launch.py', 'autostart:=false', 'max_steps:=30',
        f'results_file:={results_file}',
    ]
    example = Example(args, results_file, log_path, env)
    try:
        example.start()
        yield example
    finally:
        if example.process is not None:
            stop(example.process)
