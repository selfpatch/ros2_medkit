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

"""Operation ids through a grouping whose member a peer gateway owns.

Two gateways in hybrid mode. Both declare Function ``vehicle_health`` and Area
``vehicle``. The aggregator's member of the Function runs no action; the peer's
two members can each run ``long_calibration``, and their action servers are
subprocesses the test starts and stops. setUpClass walks one sequence and
records every answer:

1. Before the aggregator's cache holds the peer operation, its listing offers
   it through the fan-out. A bare id POST, with and without
   ``X-Medkit-No-Fan-Out``, a POST while two peer members list the id, and
   Area POSTs qualified by the peer Component and by each peer member.
2. After a refresh, while the cache holds it: the Area POST again, and ids
   with an empty item half.
3. A bare id POST, then the server goes and the cache drops the operation:
   the execution, its list and its cancel by the bare id, and the Area's list
   by the bare id its goals went to several members under.

A local graph change refreshes the aggregator (``refresh_interval_ms`` is the
60 s maximum), so a node bound to the local member without the action is
started and stopped to move from one phase to the next. A refresh can still
come during the first phase, so its answers count only from a run during which
the aggregator's cache generation did not move; another run starts over with
the servers stopped and the operation dropped.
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
from ros2_medkit_test_utils.entity_cache import run_while_cache_unchanged
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)

FUNCTION = 'vehicle_health'
AREA = 'vehicle'
LOCAL_APP = 'primary_long_calibration'
PEER_APP = 'peer_long_calibration'
SECOND_PEER_APP = 'peer_steering_calibration'
PEER_COMPONENT = 'brake-ecu'
OPERATION = 'long_calibration'
LOCAL_NAMESPACE = '/powertrain/engine'
PEER_NAMESPACE = '/chassis/brakes'
SECOND_PEER_NAMESPACE = '/chassis/steering'
GOAL = {'parameters': {'order': 45}}

PRIMARY_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Primary ECU"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: {AREA}
    name: "Vehicle"
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: {AREA}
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
  - id: {AREA}
    name: "Vehicle"
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: {AREA}
  - id: {PEER_COMPONENT}
    name: "Brake ECU"
    area: {AREA}
    parent_component_id: vehicle-ecu
  - id: steering-ecu
    name: "Steering ECU"
    area: {AREA}
    parent_component_id: vehicle-ecu
apps:
  - id: {PEER_APP}
    name: "Peer Long Calibration"
    is_located_on: {PEER_COMPONENT}
    ros_binding:
      node_name: long_calibration
      namespace: {PEER_NAMESPACE}
  - id: {SECOND_PEER_APP}
    name: "Peer Steering Calibration"
    is_located_on: steering-ecu
    ros_binding:
      node_name: long_calibration
      namespace: {SECOND_PEER_NAMESPACE}
functions:
  - id: {FUNCTION}
    name: "Vehicle Health Monitoring"
    category: monitoring
    hosted_by:
      - {PEER_APP}
      - {SECOND_PEER_APP}
"""


def _write_manifest(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_peer_member_ids_manifest_')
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


def _operation_url(base_url, entity_path, operation_id):
    return f'{base_url}/{entity_path}/operations/{quote(operation_id, safe="")}'


def _executions_url(base_url, entity_path, operation_id):
    return f'{_operation_url(base_url, entity_path, operation_id)}/executions'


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


def _listed_ids(base_url, entity_path):
    response = requests.get(f'{base_url}/{entity_path}/operations', timeout=10)
    if response.status_code != 200:
        return None
    return [item.get('id') for item in response.json().get('items', [])]


def _item_ids(response):
    return [item.get('id') for item in response.json().get('items', [])]


def _parameters(response):
    return response.json().get('parameters', {})


FUNCTION_PATH = f'functions/{FUNCTION}'
AREA_PATH = f'areas/{AREA}'
COMPONENT_QUALIFIED = f'{PEER_COMPONENT}:{OPERATION}'


def _detail(operation_id):
    """GET the aggregator's detail of one of the Function's operations."""
    return requests.get(_operation_url(PRIMARY_URL, FUNCTION_PATH, operation_id), timeout=10)


def _start(entity_path, operation_id):
    """POST a goal to the aggregator."""
    return requests.post(
        _executions_url(PRIMARY_URL, entity_path, operation_id), json=GOAL, timeout=20)


def _list(operation_id):
    """GET the aggregator's executions of one of the Function's operations."""
    return requests.get(_executions_url(PRIMARY_URL, FUNCTION_PATH, operation_id), timeout=20)


def _execution_url(base_url, entity_path, operation_id, execution_id):
    return f'{_executions_url(base_url, entity_path, operation_id)}/{execution_id}'


class PeerMemberOperationIdsTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.answers = {}
        cls.servers = []
        answers = cls.answers

        # Without the action: a change of this node refreshes the aggregator.
        cls.refresher = _spawn('demo_calibration_service', PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)

        def peer_members_held():
            for app in (PEER_APP, SECOND_PEER_APP):
                response = requests.get(f'{PRIMARY_URL}/apps/{app}', timeout=10)
                if response.status_code != 200:
                    return _describe(response)
            return True
        _poll(peer_members_held, 'aggregator holds both peer Apps')

        def refreshed():
            response = _detail('calibrate')
            return True if response.status_code == 200 else _describe(response)
        _poll(refreshed, 'aggregator cache holds the local member service')

        def peer_lists(app):
            def check():
                ids = _listed_ids(PEER_URL, f'apps/{app}')
                return True if ids is not None and OPERATION in ids else ids
            return check

        def peer_dropped(app):
            def check():
                ids = _listed_ids(PEER_URL, f'apps/{app}')
                return True if ids is not None and OPERATION not in ids else ids
            return check

        def function_lists(expected):
            def check():
                ids = _listed_ids(PRIMARY_URL, FUNCTION_PATH)
                return True if ids is not None and all(i in ids for i in expected) else ids
            return check

        def not_held(op):
            def check():
                response = _detail(op)
                return True if response.status_code == 404 else _describe(response)
            return check

        # ---- 1. the cache does not hold the peer operation yet
        def first_phase():
            got = {}
            cls.servers.append(
                _spawn('demo_long_calibration_action', PEER_DOMAIN_ID, PEER_NAMESPACE))
            _poll(peer_lists(PEER_APP), 'peer lists the operation of its first member')
            _poll(function_lists([OPERATION]), 'Function lists the bare id through the fan-out')

            got['detail_before'] = _detail(OPERATION)
            got['bare_post_uncached'] = _start(FUNCTION_PATH, OPERATION)
            goal = got['bare_post_uncached'].json().get('id', 'none')
            got['bare_post_uncached_on_peer'] = requests.get(
                _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, goal), timeout=20)
            got['bare_post_no_fan_out'] = requests.post(
                _executions_url(PRIMARY_URL, FUNCTION_PATH, OPERATION), json=GOAL,
                headers={'X-Medkit-No-Fan-Out': '1'}, timeout=20)
            got['component_post_uncached'] = _start(AREA_PATH, COMPONENT_QUALIFIED)

            cls.servers.append(
                _spawn('demo_long_calibration_action', PEER_DOMAIN_ID, SECOND_PEER_NAMESPACE))
            _poll(peer_lists(SECOND_PEER_APP), 'peer lists the operation of its second member')
            _poll(function_lists([f'{PEER_APP}:{OPERATION}', f'{SECOND_PEER_APP}:{OPERATION}']),
                  'Function lists both qualified ids through the fan-out')
            got['bare_post_two_members'] = _start(FUNCTION_PATH, OPERATION)
            # With the Component-qualified start above, the Area forwards goals
            # under the one bare id to three members.
            got['area_member_posts'] = [
                _start(AREA_PATH, f'{app}:{OPERATION}') for app in (PEER_APP, SECOND_PEER_APP)]
            got['detail_after'] = [
                _detail(f'{app}:{OPERATION}') for app in (PEER_APP, SECOND_PEER_APP)]
            return got

        def back_to_the_first_phase():
            while cls.servers:
                _terminate(cls.servers.pop())
            for app in (PEER_APP, SECOND_PEER_APP):
                _poll(peer_dropped(app), f'peer drops the operation of {app}')
            _terminate(cls.refresher)
            cls.refresher = _spawn('demo_calibration_service', PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)
            _poll(refreshed, 'aggregator cache holds the local member service')
            for op in (OPERATION, f'{PEER_APP}:{OPERATION}', f'{SECOND_PEER_APP}:{OPERATION}'):
                _poll(not_held(op), f'aggregator cache drops {op}')

        # The answers count only from a run during which the cache did not change.
        answers.update(run_while_cache_unchanged(
            PRIMARY_URL, first_phase, back_to_the_first_phase))
        uncached_goal = answers['bare_post_uncached'].json().get('id', 'none')

        _terminate(cls.servers.pop())
        _poll(peer_dropped(SECOND_PEER_APP), 'peer drops the operation of its second member')

        # ---- 2. the cache holds the operation of the first peer member only
        _terminate(cls.refresher)

        def cached():
            response = _detail(OPERATION)
            return True if response.status_code == 200 else _describe(response)
        _poll(cached, 'aggregator cache holds the peer operation under the bare id')

        answers['component_post_cached'] = _start(AREA_PATH, COMPONENT_QUALIFIED)
        empty_item = f'{PEER_APP}:'
        answers['empty_item_post'] = _start(FUNCTION_PATH, empty_item)
        answers['empty_item_list'] = _list(empty_item)
        answers['empty_item_execution'] = requests.get(
            _execution_url(PRIMARY_URL, FUNCTION_PATH, empty_item, uncached_goal), timeout=20)

        # ---- 3. a bare id POST, then the server goes
        answers['bare_post_cached'] = _start(FUNCTION_PATH, OPERATION)
        cls.goal = answers['bare_post_cached'].json().get('id', 'none')
        goal_url = _execution_url(PRIMARY_URL, FUNCTION_PATH, OPERATION, cls.goal)
        answers['bare_execution_up'] = requests.get(goal_url, timeout=20)
        answers['bare_list_up'] = _list(OPERATION)

        _terminate(cls.servers.pop())
        _poll(peer_dropped(PEER_APP), 'peer drops the operation of its first member')
        cls.refresher = _spawn('demo_calibration_service', PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)

        def dropped():
            response = _detail(OPERATION)
            return True if response.status_code == 404 else _describe(response)
        _poll(dropped, 'aggregator cache drops the peer operation')

        answers['bare_execution_gone'] = requests.get(goal_url, timeout=20)
        answers['bare_list_gone'] = _list(OPERATION)
        answers['area_bare_list_gone'] = requests.get(
            _executions_url(PRIMARY_URL, AREA_PATH, OPERATION), timeout=20)
        answers['bare_cancel_gone'] = requests.delete(goal_url, timeout=30)
        answers['member_cancel_gone'] = requests.delete(
            _execution_url(PEER_URL, f'apps/{PEER_APP}', OPERATION, cls.goal), timeout=30)

    @classmethod
    def tearDownClass(cls):
        _terminate(cls.refresher)
        for server in cls.servers:
            _terminate(server)

    # ---- 1. before the cache holds the operation

    def test_cache_lacks_the_operation_for_every_answer_of_the_first_phase(self):
        self.assertEqual(self.answers['detail_before'].status_code, 404,
                         _describe(self.answers['detail_before']))
        for response in self.answers['detail_after']:
            self.assertEqual(response.status_code, 404, _describe(response))

    def test_bare_id_post_reaches_the_one_member_the_listing_names(self):
        post = self.answers['bare_post_uncached']
        self.assertEqual(post.status_code, 202, _describe(post))
        on_peer = self.answers['bare_post_uncached_on_peer']
        self.assertEqual(on_peer.status_code, 200, _describe(on_peer))

    def test_bare_id_post_without_fan_out_is_the_local_404(self):
        post = self.answers['bare_post_no_fan_out']
        self.assertEqual(post.status_code, 404, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'operation-not-found', post.text)
        self.assertEqual(_parameters(post).get('entity_id'), FUNCTION, post.text)

    def test_bare_id_post_two_members_list_is_refused_as_ambiguous(self):
        post = self.answers['bare_post_two_members']
        self.assertEqual(post.status_code, 400, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'invalid-request', post.text)
        self.assertEqual(sorted(_parameters(post).get('member_ids', [])),
                         sorted([PEER_APP, SECOND_PEER_APP]), post.text)
        self.assertEqual(sorted(_parameters(post).get('operation_ids', [])),
                         sorted([f'{PEER_APP}:{OPERATION}', f'{SECOND_PEER_APP}:{OPERATION}']),
                         post.text)

    def test_component_qualified_post_is_answered_with_the_component_route(self):
        post = self.answers['component_post_uncached']
        self.assertEqual(post.status_code, 202, _describe(post))
        route = f'{API_BASE_PATH}/components/{PEER_COMPONENT}/operations/{OPERATION}/executions/'
        self.assertTrue(post.headers.get('Location', '').startswith(route), _describe(post))

    # ---- 2. while the cache holds the operation

    def test_component_qualified_post_is_not_forwarded_once_its_app_holds_the_operation(self):
        post = self.answers['component_post_cached']
        self.assertEqual(post.status_code, 404, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'operation-not-found', post.text)
        self.assertEqual(_parameters(post).get('entity_id'), AREA, post.text)

    def test_empty_item_half_post_is_the_grouping_404(self):
        post = self.answers['empty_item_post']
        self.assertEqual(post.status_code, 404, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'operation-not-found', post.text)
        self.assertEqual(_parameters(post).get('entity_id'), FUNCTION, post.text)

    def test_empty_item_half_list_is_the_grouping_404(self):
        listed = self.answers['empty_item_list']
        self.assertEqual(listed.status_code, 404, _describe(listed))
        self.assertEqual(listed.json().get('error_code'), 'operation-not-found', listed.text)
        self.assertEqual(_parameters(listed).get('entity_id'), FUNCTION, listed.text)

    def test_empty_item_half_execution_is_the_grouping_404(self):
        execution = self.answers['empty_item_execution']
        self.assertEqual(execution.status_code, 404, _describe(execution))
        self.assertEqual(_parameters(execution).get('entity_id'), FUNCTION, execution.text)

    # ---- 3. a bare id after the server is gone

    def test_bare_id_execution_answers_while_listed(self):
        self.assertEqual(self.answers['bare_post_cached'].status_code, 202,
                         _describe(self.answers['bare_post_cached']))
        self.assertEqual(self.answers['bare_execution_up'].status_code, 200,
                         _describe(self.answers['bare_execution_up']))
        listed = self.answers['bare_list_up']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.goal, _item_ids(listed))

    def test_bare_id_execution_answers_after_server_gone(self):
        execution = self.answers['bare_execution_gone']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_bare_id_list_answers_after_server_gone(self):
        listed = self.answers['bare_list_gone']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.goal, _item_ids(listed))

    def test_bare_id_list_of_goals_on_several_members_is_the_grouping_404(self):
        for post in [self.answers['component_post_uncached']] + self.answers['area_member_posts']:
            self.assertEqual(post.status_code, 202, _describe(post))
        listed = self.answers['area_bare_list_gone']
        self.assertEqual(listed.status_code, 404, _describe(listed))
        self.assertEqual(listed.json().get('error_code'), 'operation-not-found', listed.text)
        self.assertEqual(_parameters(listed).get('entity_id'), AREA, listed.text)

    def test_bare_id_cancel_is_answered_by_the_member_after_server_gone(self):
        through = self.answers['bare_cancel_gone']
        on_member = self.answers['member_cancel_gone']
        self.assertEqual(through.status_code, on_member.status_code,
                         f'aggregator {_describe(through)} / member {_describe(on_member)}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
