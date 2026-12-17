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

"""Execution follow-ups after the action server behind them is gone.

Two gateways in hybrid mode. Both declare Function ``vehicle_health``, so the
aggregator serves a merged Function with one local member and one peer member,
each running ``long_calibration``. Both action servers are subprocesses, so the
test can stop them while a goal runs. setUpClass starts one goal on each member
through the Function and one through another entity of each gateway (the
aggregator's Area, the peer's own Function), stops both servers, and waits
until both gateways stop listing the operations.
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
from ros2_medkit_test_utils.entity_cache import cache_generation
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)

FUNCTION = 'vehicle_health'
LOCAL_APP = 'primary_long_calibration'
PEER_APP = 'peer_long_calibration'
OPERATION = 'long_calibration'
LOCAL_NAMESPACE = '/powertrain/engine'
PEER_NAMESPACE = '/chassis/brakes'
LOCAL_QUALIFIED = f'{LOCAL_APP}:{OPERATION}'
PEER_QUALIFIED = f'{PEER_APP}:{OPERATION}'
GOAL_ORDER = 45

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
      namespace: {LOCAL_NAMESPACE}
functions:
  - id: {FUNCTION}
    name: "Vehicle Health Monitoring"
    category: monitoring
    hosted_by:
      - {LOCAL_APP}
"""

PEER_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Secondary ECU"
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
  - id: brake-ecu
    name: "Brake ECU"
    area: vehicle
    parent_component_id: vehicle-ecu
apps:
  - id: {PEER_APP}
    name: "Peer Long Calibration"
    is_located_on: brake-ecu
    ros_binding:
      node_name: long_calibration
      namespace: {PEER_NAMESPACE}
functions:
  - id: {FUNCTION}
    name: "Vehicle Health Monitoring"
    category: monitoring
    hosted_by:
      - {PEER_APP}
"""


def _write_manifest(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_follow_up_manifest_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    primary_gateway = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'refresh_interval_ms': 60000,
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
        extra_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write_manifest(PEER_MANIFEST),
            'discovery.manifest_strict_validation': False,
        },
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


def _spawn_action_server(domain_id, namespace):
    pkg = 'ros2_medkit_integration_tests'
    binary = os.path.join(get_package_prefix(pkg), 'lib', pkg, 'demo_long_calibration_action')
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


def _executions_url(base_url, entity_path, operation_id):
    return f'{base_url}/{entity_path}/operations/{quote(operation_id, safe="")}/executions'


def _execution_url(base_url, entity_path, operation_id, execution_id):
    return f'{_executions_url(base_url, entity_path, operation_id)}/{execution_id}'


def _poll(predicate, what, timeout=60.0):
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


def _operation_ids(base_url, entity_path):
    response = requests.get(f'{base_url}/{entity_path}/operations', timeout=10)
    if response.status_code != 200:
        return None
    return {
        item.get('id'): item.get('x-medkit', {}).get('ros2', {}).get('type')
        for item in response.json().get('items', [])
    }


class FollowUpAfterServerGoneTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.local_proc = _spawn_action_server(PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)
        cls.peer_proc = _spawn_action_server(PEER_DOMAIN_ID, PEER_NAMESPACE)
        function_path = f'functions/{FUNCTION}'

        def both_usable():
            ids = _operation_ids(PRIMARY_URL, function_path) or {}
            return True if ids.get(LOCAL_QUALIFIED) and ids.get(PEER_QUALIFIED) else ids
        _poll(both_usable, 'both qualified operations listed with a type on the Function', 90.0)

        cls.peer_post = requests.post(
            _executions_url(PRIMARY_URL, function_path, PEER_QUALIFIED),
            json={'parameters': {'order': GOAL_ORDER}}, timeout=20)
        assert cls.peer_post.status_code == 202, cls.peer_post.text
        cls.peer_id = cls.peer_post.json()['id']
        cls.local_post = requests.post(
            _executions_url(PRIMARY_URL, function_path, LOCAL_QUALIFIED),
            json={'parameters': {'order': GOAL_ORDER}}, timeout=20)
        assert cls.local_post.status_code == 202, cls.local_post.text
        cls.local_id = cls.local_post.json()['id']

        # One goal on another entity of each gateway, on the same action: no
        # list below may hold it.
        area_post = requests.post(
            _executions_url(PRIMARY_URL, 'areas/vehicle', LOCAL_QUALIFIED),
            json={'parameters': {'order': GOAL_ORDER}}, timeout=20)
        assert area_post.status_code == 202, area_post.text
        cls.local_foreign_id = area_post.json()['id']
        peer_function_post = requests.post(
            _executions_url(PEER_URL, function_path, OPERATION),
            json={'parameters': {'order': GOAL_ORDER}}, timeout=20)
        assert peer_function_post.status_code == 202, peer_function_post.text
        cls.peer_foreign_id = peer_function_post.json()['id']

        def executing(url):
            def check():
                response = requests.get(url, timeout=10)
                if response.status_code != 200:
                    return f'{response.status_code} {response.text}'
                return True if response.json().get('x-medkit', {}).get(
                    'ros2_status') == 'executing' else response.text
            return check
        _poll(executing(_execution_url(PRIMARY_URL, function_path, PEER_QUALIFIED, cls.peer_id)),
              'peer goal executing through the Function', 20.0)
        _poll(executing(_execution_url(PRIMARY_URL, function_path, LOCAL_QUALIFIED, cls.local_id)),
              'local goal executing through the Function', 20.0)

        # Baseline while both servers run: both listings hold their goal.
        for qualified, goal in ((PEER_QUALIFIED, cls.peer_id), (LOCAL_QUALIFIED, cls.local_id)):
            listed = requests.get(
                _executions_url(PRIMARY_URL, function_path, qualified), timeout=20)
            assert listed.status_code == 200, listed.text
            assert goal in [i.get('id') for i in listed.json().get('items', [])], listed.text

        # The peer goes first: stopping the local server is what makes the
        # aggregator refresh, and by then the peer must already be gone.
        _terminate(cls.peer_proc)

        def peer_dropped():
            ids = _operation_ids(PEER_URL, f'apps/{PEER_APP}')
            return True if ids is not None and OPERATION not in ids else ids
        _poll(peer_dropped, 'peer App stops listing the operation')
        _terminate(cls.local_proc)

        def aggregator_dropped():
            ids = _operation_ids(PRIMARY_URL, function_path)
            if ids is None:
                return None
            if any(i in ids for i in (LOCAL_QUALIFIED, PEER_QUALIFIED, OPERATION)):
                return ids
            return True
        _poll(aggregator_dropped, 'Function stops listing both operations')

    @classmethod
    def tearDownClass(cls):
        _terminate(cls.local_proc)
        _terminate(cls.peer_proc)

    # ---- a peer member's execution through the grouping

    def test_peer_app_route_on_peer_still_answers(self):
        response = requests.get(
            _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, self.peer_id), timeout=20)
        self.assertEqual(response.status_code, 200, response.text)

    def test_peer_app_route_on_aggregator_still_answers(self):
        response = requests.get(
            _execution_url(PRIMARY_URL, f'apps/{PEER_APP}', OPERATION, self.peer_id), timeout=20)
        self.assertEqual(
            response.status_code, 200,
            f'POST Location was {self.peer_post.headers.get("Location")}: {response.text}')

    def test_get_peer_execution_through_function_qualified_id(self):
        response = requests.get(
            _execution_url(PRIMARY_URL, f'functions/{FUNCTION}', PEER_QUALIFIED, self.peer_id),
            timeout=20)
        self.assertEqual(
            response.status_code, 200,
            f'POST Location was {self.peer_post.headers.get("Location")}: {response.text}')

    def test_stop_peer_execution_through_function_qualified_id(self):
        through = requests.put(
            _execution_url(PRIMARY_URL, f'functions/{FUNCTION}', PEER_QUALIFIED, self.peer_id),
            json={'capability': 'stop'}, timeout=30)
        on_peer = requests.put(
            _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, self.peer_id),
            json={'capability': 'stop'}, timeout=30)
        self.assertEqual(
            through.status_code, on_peer.status_code,
            f'aggregator {through.status_code} {through.text} / '
            f'peer {on_peer.status_code} {on_peer.text}')

    def test_cancel_peer_execution_through_function_qualified_id(self):
        through = requests.delete(
            _execution_url(PRIMARY_URL, f'functions/{FUNCTION}', PEER_QUALIFIED, self.peer_id),
            timeout=30)
        on_peer = requests.delete(
            _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, self.peer_id), timeout=30)
        self.assertEqual(
            through.status_code, on_peer.status_code,
            f'aggregator {through.status_code} {through.text} / '
            f'peer {on_peer.status_code} {on_peer.text}')

    # ---- the list answers as the item does

    def test_list_peer_executions_through_function_qualified_id(self):
        response = requests.get(
            _executions_url(PRIMARY_URL, f'functions/{FUNCTION}', PEER_QUALIFIED), timeout=20)
        self.assertEqual(response.status_code, 200, response.text)
        listed = [i.get('id') for i in response.json().get('items', [])]
        self.assertIn(self.peer_id, listed)
        self.assertNotIn(self.peer_foreign_id, listed)

    def test_get_local_execution_through_function_qualified_id(self):
        response = requests.get(
            _execution_url(PRIMARY_URL, f'functions/{FUNCTION}', LOCAL_QUALIFIED, self.local_id),
            timeout=20)
        self.assertEqual(response.status_code, 200, response.text)

    def test_list_local_executions_through_function_qualified_id(self):
        response = requests.get(
            _executions_url(PRIMARY_URL, f'functions/{FUNCTION}', LOCAL_QUALIFIED), timeout=20)
        self.assertEqual(response.status_code, 200, response.text)
        listed = [i.get('id') for i in response.json().get('items', [])]
        self.assertIn(self.local_id, listed)
        self.assertNotIn(self.local_foreign_id, listed)

    def test_get_execution_on_peer_app(self):
        response = requests.get(
            _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, self.peer_id), timeout=20)
        self.assertEqual(response.status_code, 200, response.text)

    def test_list_executions_on_peer_app(self):
        response = requests.get(
            _executions_url(PEER_URL, f'apps/{PEER_APP}', OPERATION), timeout=20)
        self.assertEqual(response.status_code, 200, response.text)
        listed = [i.get('id') for i in response.json().get('items', [])]
        self.assertIn(self.peer_id, listed)
        self.assertNotIn(self.peer_foreign_id, listed)


class PostBeforeCacheRefreshTest(unittest.TestCase):
    """The peer lists an operation that this gateway's cache does not hold yet.

    Only the peer's graph changes while the requests run, but a late local graph
    event or the backstop can still refresh the cache. The answers count only
    from a run during which the aggregator's cache generation did not move.
    """

    @classmethod
    def setUpClass(cls):
        function_path = f'functions/{FUNCTION}'
        peer_item = (
            f'{PRIMARY_URL}/{function_path}/operations/{quote(PEER_QUALIFIED, safe="")}')

        # The local server first: its operation is in the cache before the peer's
        # exists, so the peer's is the only one the cache lacks.
        cls.local_proc = _spawn_action_server(PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)
        cls.peer_proc = None

        def local_cached():
            response = requests.get(
                f'{PRIMARY_URL}/{function_path}/operations/{OPERATION}', timeout=10)
            return True if response.status_code == 200 else response.text
        _poll(local_cached, 'local operation held by the cache', 90.0)

        def listed_through_fan_out():
            ids = _operation_ids(PRIMARY_URL, function_path) or {}
            return True if ids.get(PEER_QUALIFIED) else ids

        def not_listed():
            ids = _operation_ids(PRIMARY_URL, function_path)
            return True if ids is not None and PEER_QUALIFIED not in ids else ids

        def peer_not_held():
            response = requests.get(peer_item, timeout=10)
            return True if response.status_code == 404 else response.text

        def phase():
            cls.peer_proc = _spawn_action_server(PEER_DOMAIN_ID, PEER_NAMESPACE)
            _poll(listed_through_fan_out, 'peer operation listed on the Function', 90.0)
            # The first live list legitimately records the peer's operation
            # and advances the document generation. Guard only the requests
            # whose behavior depends on an unchanged discovery snapshot.
            before = cache_generation(PRIMARY_URL)
            got = {'item': requests.get(peer_item, timeout=20)}
            got['post'] = requests.post(
                _executions_url(PRIMARY_URL, function_path, PEER_QUALIFIED),
                json={'parameters': {'order': GOAL_ORDER}}, timeout=20)
            goal = got['post'].json().get('id', 'none')
            got['on_peer'] = requests.get(
                _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, goal), timeout=20)
            got['unknown'] = requests.post(
                _executions_url(PRIMARY_URL, function_path, f'{PEER_APP}:no_such_operation'),
                json={'parameters': {}}, timeout=20)
            return before, got

        def back_to_the_phase():
            _terminate(cls.peer_proc)
            cls.peer_proc = None
            _poll(not_listed, 'peer operation no longer listed on the Function', 90.0)
            _terminate(cls.local_proc)
            cls.local_proc = _spawn_action_server(PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)
            _poll(local_cached, 'local operation held by the cache', 90.0)
            _poll(peer_not_held, 'aggregator cache drops the peer operation', 90.0)

        changes = []
        for _ in range(5):
            before, answers = phase()
            after = cache_generation(PRIMARY_URL)
            if before == after:
                cls.answers = answers
                break
            changes.append((before, after))
            back_to_the_phase()
        else:
            raise AssertionError(f'the cache changed during every run of the phase: {changes}')

    @classmethod
    def tearDownClass(cls):
        _terminate(cls.local_proc)
        _terminate(cls.peer_proc)

    def test_post_starts_the_goal_on_the_peer_before_the_cache_holds_the_operation(self):
        item = self.answers['item']
        self.assertEqual(
            item.status_code, 404, 'the cache already holds the operation: ' + item.text)
        post = self.answers['post']
        self.assertEqual(post.status_code, 202, post.text)
        on_peer = self.answers['on_peer']
        self.assertEqual(on_peer.status_code, 200, on_peer.text)

    def test_post_of_an_operation_the_peer_lacks_is_answered_by_the_peer(self):
        response = self.answers['unknown']
        self.assertEqual(response.status_code, 404, response.text)
        self.assertEqual(response.json().get('error_code'), 'operation-not-found', response.text)
        self.assertEqual(
            response.json().get('parameters', {}).get('entity_id'), PEER_APP, response.text)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
