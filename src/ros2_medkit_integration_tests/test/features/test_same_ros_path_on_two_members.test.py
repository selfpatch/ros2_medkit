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

"""One ROS path under two members of a grouping, on two peers.

Three gateways in hybrid mode, each on its own ROS domain. All declare Function
``vehicle_health``. Each peer's member runs ``long_calibration`` at the same
ROS path, ``/chassis/brakes/long_calibration``, on its own graph. The bare id
names two operations, so it is refused as ambiguous, and each member is reached
by its qualified id: first before the aggregator's cache holds the operations
(the start reads the peers' lists), then after a refresh (the start reads the
cache). A local node bound to the aggregator's member, without the action, is
stopped to make that refresh (``refresh_interval_ms`` is the 60 s maximum). A
refresh can still come before that, so the first start counts only from a run
during which the aggregator's cache generation did not move. The generated docs
of the Function describe each member's copy under its qualified id.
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
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
LEFT_PORT = get_test_port(1)
RIGHT_PORT = get_test_port(2)
LEFT_DOMAIN_ID = get_test_domain_id(1)
RIGHT_DOMAIN_ID = get_test_domain_id(2)

FUNCTION = 'vehicle_health'
FUNCTION_PATH = f'functions/{FUNCTION}'
LOCAL_APP = 'primary_long_calibration'
LOCAL_NAMESPACE = '/powertrain/engine'
LEFT_APP = 'left_calibration'
RIGHT_APP = 'right_calibration'
OPERATION = 'long_calibration'
NAMESPACE = '/chassis/brakes'
QUALIFIED = [f'{LEFT_APP}:{OPERATION}', f'{RIGHT_APP}:{OPERATION}']
GOAL = {'parameters': {'order': 45}}


def _manifest(app_id, namespace):
    return f"""\
manifest_version: "1.0"
metadata:
  name: "ECU of {app_id}"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: vehicle
    name: "Vehicle"
components:
  - id: ecu-{app_id}
    name: "ECU of {app_id}"
    area: vehicle
apps:
  - id: {app_id}
    name: "{app_id}"
    is_located_on: ecu-{app_id}
    ros_binding:
      node_name: long_calibration
      namespace: {namespace}
functions:
  - id: {FUNCTION}
    name: "Vehicle Health Monitoring"
    category: monitoring
    hosted_by:
      - {app_id}
"""


def _write_manifest(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_same_ros_path_manifest_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def _peer(name, port, domain_id, app_id):
    return create_gateway_node(
        name=f'{name}_node',
        port=port,
        extra_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write_manifest(_manifest(app_id, NAMESPACE)),
            'discovery.manifest_strict_validation': False,
        },
        extra_env={'ROS_DOMAIN_ID': str(domain_id)},
    )


def generate_test_description():
    primary_gateway = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'refresh_interval_ms': 60000,
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write_manifest(_manifest(LOCAL_APP, LOCAL_NAMESPACE)),
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{LEFT_PORT}',
                                      f'http://localhost:{RIGHT_PORT}'],
            'aggregation.peer_names': ['left_gateway', 'right_gateway'],
        },
    )
    left = _peer('left_gateway', LEFT_PORT, LEFT_DOMAIN_ID, LEFT_APP)
    right = _peer('right_gateway', RIGHT_PORT, RIGHT_DOMAIN_ID, RIGHT_APP)
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN_ID)),
            primary_gateway,
            left,
            right,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': primary_gateway, 'left': left, 'right': right},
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


def _detail(operation_id):
    return requests.get(
        f'{PRIMARY_URL}/{FUNCTION_PATH}/operations/{quote(operation_id, safe="")}', timeout=10)


def _start(operation_id):
    return requests.post(
        f'{PRIMARY_URL}/{FUNCTION_PATH}/operations/{quote(operation_id, safe="")}/executions',
        json=GOAL, timeout=20)


def _listed_ids(base_url, entity_path):
    response = requests.get(f'{base_url}/{entity_path}/operations', timeout=10)
    if response.status_code != 200:
        return None
    return [item.get('id') for item in response.json().get('items', [])]


class SameRosPathOnTwoMembersTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        answers = cls.answers = {}
        # Without the action: a change of this node refreshes the aggregator.
        cls.refresher = _spawn('demo_calibration_service', PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)
        cls.servers = []

        def members_held():
            for app in (LEFT_APP, RIGHT_APP):
                response = requests.get(f'{PRIMARY_URL}/apps/{app}', timeout=10)
                if response.status_code != 200:
                    return _describe(response)
            return True
        _poll(members_held, 'aggregator holds both peer Apps')

        def refreshed():
            response = _detail('calibrate')
            return True if response.status_code == 200 else _describe(response)
        _poll(refreshed, 'aggregator cache holds the local member service')

        def listed_qualified():
            ids = _listed_ids(PRIMARY_URL, FUNCTION_PATH)
            return True if ids is not None and all(i in ids for i in QUALIFIED) else ids

        def none_listed():
            ids = _listed_ids(PRIMARY_URL, FUNCTION_PATH)
            return True if ids is not None and not any(i in ids for i in QUALIFIED) else ids

        def not_held(op):
            def check():
                response = _detail(op)
                return True if response.status_code == 404 else _describe(response)
            return check

        # ---- 1. the cache does not hold the operations yet
        def first_phase():
            cls.servers.append(_spawn('demo_long_calibration_action', LEFT_DOMAIN_ID, NAMESPACE))
            cls.servers.append(_spawn('demo_long_calibration_action', RIGHT_DOMAIN_ID, NAMESPACE))
            _poll(listed_qualified, 'Function lists both qualified ids through the fan-out')
            return {
                'bare_uncached': _start(OPERATION),
                'detail_uncached': [_detail(i) for i in QUALIFIED],
            }

        def back_to_the_first_phase():
            while cls.servers:
                _terminate(cls.servers.pop())
            _poll(none_listed, 'the peers drop the operations')
            _terminate(cls.refresher)
            cls.refresher = _spawn('demo_calibration_service', PRIMARY_DOMAIN_ID, LOCAL_NAMESPACE)
            _poll(refreshed, 'aggregator cache holds the local member service')
            for op in QUALIFIED:
                _poll(not_held(op), f'aggregator cache drops {op}')

        # The answers count only from a run during which the cache did not change.
        answers.update(run_while_cache_unchanged(
            PRIMARY_URL, first_phase, back_to_the_first_phase))

        # ---- 2. the cache holds both
        _terminate(cls.refresher)

        def cached():
            if any(_detail(i).status_code == 200 for i in QUALIFIED):
                return True
            return [_describe(_detail(i)) for i in QUALIFIED]
        _poll(cached, 'aggregator cache holds the operations')

        answers['bare_cached'] = _start(OPERATION)
        answers['qualified_cached'] = [_start(i) for i in QUALIFIED]
        answers['collection_docs'] = requests.get(
            f'{PRIMARY_URL}/{FUNCTION_PATH}/operations/docs', timeout=10)
        answers['item_docs'] = [
            requests.get(
                f'{PRIMARY_URL}/{FUNCTION_PATH}/operations/{quote(i, safe="")}/docs', timeout=10)
            for i in QUALIFIED]

    @classmethod
    def tearDownClass(cls):
        _terminate(cls.refresher)
        for server in cls.servers:
            _terminate(server)

    def _assert_refused_as_ambiguous(self, post):
        self.assertEqual(post.status_code, 400, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'invalid-request', post.text)
        parameters = post.json().get('parameters', {})
        self.assertEqual(sorted(parameters.get('member_ids', [])), [LEFT_APP, RIGHT_APP],
                         post.text)
        self.assertEqual(sorted(parameters.get('operation_ids', [])), sorted(QUALIFIED), post.text)

    def test_cache_lacked_the_operations_for_the_first_start(self):
        for response in self.answers['detail_uncached']:
            self.assertEqual(response.status_code, 404, _describe(response))

    def test_bare_id_is_refused_as_ambiguous_before_the_cache_holds_it(self):
        self._assert_refused_as_ambiguous(self.answers['bare_uncached'])

    def test_bare_id_is_refused_as_ambiguous_from_the_cache(self):
        self._assert_refused_as_ambiguous(self.answers['bare_cached'])

    def _assert_documents_operation(self, docs, operation_id):
        self.assertEqual(docs.status_code, 200, f'{operation_id}: {_describe(docs)}')
        paths = docs.json().get('paths', {})
        item = paths.get(f'/{FUNCTION_PATH}/operations/{operation_id}', {})
        self.assertEqual(item.get('x-sovd-name'), OPERATION, f'{operation_id}: {sorted(paths)}')

    def test_the_operations_docs_document_each_qualified_id(self):
        for operation_id in QUALIFIED:
            self._assert_documents_operation(self.answers['collection_docs'], operation_id)

    def test_the_docs_of_each_qualified_id_document_its_operation(self):
        for operation_id, docs in zip(QUALIFIED, self.answers['item_docs']):
            self._assert_documents_operation(docs, operation_id)

    def test_each_qualified_id_starts_its_member(self):
        for operation_id, post in zip(QUALIFIED, self.answers['qualified_cached']):
            member = operation_id.split(':', 1)[0]
            self.assertEqual(post.status_code, 202, f'{operation_id}: {_describe(post)}')
            self.assertTrue(
                post.headers.get('Location', '').startswith(f'{API_BASE_PATH}/apps/{member}/'),
                f'{operation_id}: {_describe(post)}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
