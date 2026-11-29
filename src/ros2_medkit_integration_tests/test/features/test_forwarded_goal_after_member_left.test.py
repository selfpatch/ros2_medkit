#!/usr/bin/env python3
# Copyright 2026 bburda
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

"""A goal a grouping forwarded, after its member left both caches.

Two gateways. The aggregator runs hybrid discovery and declares Function
``vehicle_health``. The peer runs runtime_only discovery, so its node
``/vehicle_health/long_calibration`` is its App ``long_calibration`` and joins
the Function. A goal is started through the Function, then the node exits: the
peer drops its App, the aggregator drops it on its next refresh, and the
Function stays. The peer still tracks the goal. Last, the peer gateway stops.
"""

import os
import signal
import subprocess
import tempfile
import time
import unittest
from urllib.parse import quote

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.coverage import get_coverage_env
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)

FUNCTION = 'vehicle_health'
FUNCTION_PATH = f'functions/{FUNCTION}'
LOCAL_APP = 'primary_long_calibration'
OPERATION = 'long_calibration'
GOAL = {'parameters': {'order': 45}}

PRIMARY_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Primary ECU"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: vehicle
    name: "Vehicle"
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: vehicle
apps:
  - id: {LOCAL_APP}
    name: "Primary Long Calibration"
    is_located_on: vehicle-ecu
    ros_binding:
      node_name: long_calibration
      namespace: /powertrain/engine
functions:
  - id: {FUNCTION}
    name: "Vehicle Health Monitoring"
    category: monitoring
    hosted_by:
      - {LOCAL_APP}
"""


def _write_manifest(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_forwarded_goal_manifest_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    primary_gateway = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'refresh_interval_ms': 1000,
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write_manifest(PRIMARY_MANIFEST),
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{PEER_PORT}'],
            'aggregation.peer_names': ['secondary_gateway'],
        },
    )
    peer_gateway = create_gateway_node(
        name='secondary_gateway_node',
        port=PEER_PORT,
        extra_params={'refresh_interval_ms': 1000, 'discovery.mode': 'runtime_only'},
        extra_env={'ROS_DOMAIN_ID': str(PEER_DOMAIN_ID)},
    )
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN_ID)),
            primary_gateway,
            peer_gateway,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': primary_gateway, 'peer_gateway': peer_gateway},
    )


def _spawn(binary_name, domain_id, namespace):
    pkg = 'ros2_medkit_integration_tests'
    binary = os.path.join(get_package_prefix(pkg), 'lib', pkg, binary_name)
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env.update(get_coverage_env(pkg))
    return subprocess.Popen(
        [binary, '--ros-args', '-r', f'__ns:={namespace}', '-r', '__node:=long_calibration'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )


def _terminate(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


def _poll(predicate, what, timeout=90.0):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            last = predicate()
        except requests.RequestException as exc:
            last = exc
        if last is True:
            return
        time.sleep(0.5)
    raise AssertionError(f'{what} not reached within {timeout}s; last: {last}')


def _describe(response):
    location = response.headers.get('Location')
    return f'{response.status_code} Location={location} {response.text[:400]}'


def _executions_url(base_url, entity_path, operation_id):
    return f'{base_url}/{entity_path}/operations/{quote(operation_id, safe="")}/executions'


def _item_ids(response):
    return [item.get('id') for item in response.json().get('items', [])]


class ForwardedGoalAfterMemberLeftTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        answers = cls.answers = {}
        cls.server = _spawn('demo_long_calibration_action', PEER_DOMAIN_ID, f'/{FUNCTION}')
        cls.peer_app = None

        def peer_app_lists_the_operation():
            response = requests.get(f'{PEER_URL}/apps', timeout=10)
            if response.status_code != 200:
                return _describe(response)
            for item in response.json().get('items', []):
                ops = requests.get(f'{PEER_URL}/apps/{item["id"]}/operations', timeout=10)
                if ops.status_code == 200 and OPERATION in _item_ids(ops):
                    cls.peer_app = item['id']
                    return True
            return response.text[:300]
        _poll(peer_app_lists_the_operation, 'peer App lists the operation')

        def aggregator_cached():
            response = requests.get(
                f'{PRIMARY_URL}/{FUNCTION_PATH}/operations/{OPERATION}', timeout=10)
            return True if response.status_code == 200 else _describe(response)
        _poll(aggregator_cached, 'aggregator cache holds the operation under the Function')

        qualified = f'{cls.peer_app}:{OPERATION}'
        answers['post'] = requests.post(
            _executions_url(PRIMARY_URL, FUNCTION_PATH, OPERATION), json=GOAL, timeout=20)
        cls.goal = answers['post'].json().get('id', 'none')
        bare_url = cls.bare_url = (
            f'{_executions_url(PRIMARY_URL, FUNCTION_PATH, OPERATION)}/{cls.goal}')
        qualified_url = f'{_executions_url(PRIMARY_URL, FUNCTION_PATH, qualified)}/{cls.goal}'
        answers['up'] = requests.get(bare_url, timeout=20)

        _terminate(cls.server)

        def app_left_the_aggregator():
            app = requests.get(f'{PRIMARY_URL}/apps/{cls.peer_app}', timeout=10)
            function = requests.get(f'{PRIMARY_URL}/{FUNCTION_PATH}', timeout=10)
            if app.status_code == 404 and function.status_code == 200:
                return True
            return f'app {app.status_code} function {function.status_code}'
        _poll(app_left_the_aggregator, 'peer App leaves the aggregator, Function stays')

        answers['on_peer'] = requests.get(
            f'{_executions_url(PEER_URL, f"apps/{cls.peer_app}", OPERATION)}/{cls.goal}',
            timeout=20)
        answers['bare_execution'] = requests.get(bare_url, timeout=20)
        answers['bare_list'] = requests.get(
            _executions_url(PRIMARY_URL, FUNCTION_PATH, OPERATION), timeout=20)
        answers['qualified_execution'] = requests.get(qualified_url, timeout=20)
        answers['qualified_list'] = requests.get(
            _executions_url(PRIMARY_URL, FUNCTION_PATH, qualified), timeout=20)

    @classmethod
    def tearDownClass(cls):
        _terminate(cls.server)

    def test_goal_started_and_still_tracked_on_the_peer(self):
        self.assertEqual(self.answers['post'].status_code, 202, _describe(self.answers['post']))
        self.assertEqual(self.answers['up'].status_code, 200, _describe(self.answers['up']))
        self.assertEqual(self.answers['on_peer'].status_code, 200,
                         _describe(self.answers['on_peer']))

    def test_bare_id_execution_answers_after_member_left(self):
        execution = self.answers['bare_execution']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_bare_id_list_answers_after_member_left(self):
        listed = self.answers['bare_list']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.goal, _item_ids(listed))

    def test_peer_gone_answers_the_follow_up_as_unavailable(self, peer_gateway):
        # The other cases read answers recorded in setUpClass, so stopping the
        # peer here changes none of them.
        os.kill(peer_gateway.process_details['pid'], signal.SIGTERM)

        def peer_stopped():
            try:
                requests.get(f'{PEER_URL}/health', timeout=2)
            except requests.ConnectionError:
                return True
            return 'the peer still answers'
        _poll(peer_stopped, 'peer gateway stops')

        execution = requests.get(self.bare_url, timeout=20)
        self.assertEqual(execution.status_code, 502, _describe(execution))
        body = execution.json()
        self.assertEqual(body.get('error_code'), 'vendor-error', execution.text)
        self.assertEqual(body.get('vendor_code'), 'x-medkit-peer-unavailable', execution.text)
        self.assertIn('secondary_gateway', body.get('message', ''), execution.text)

    def test_qualified_execution_answers_after_member_left(self):
        execution = self.answers['qualified_execution']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_qualified_list_answers_after_member_left(self):
        listed = self.answers['qualified_list']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.goal, _item_ids(listed))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
