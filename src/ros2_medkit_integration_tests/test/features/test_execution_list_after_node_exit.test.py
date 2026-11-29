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

"""The executions list after the node that ran it exits, in runtime_only.

One gateway with the default discovery (runtime_only, Functions from
namespaces). Two nodes under ``/powertrain`` serve ``long_calibration``, so
Function ``powertrain`` lists them qualified. One goal is started through the
Function, one through the App. When the engine node exits its App leaves the
cache, and each list has to answer its goals as each execution route does. A
node ``/other/powertrain`` is App ``powertrain``: once the brake node exits
too, the Function leaves the cache while an App holds its id, and the
Function's list still answers its goal.
"""

import os
import signal
import subprocess
import time
import unittest
from urllib.parse import quote

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, API_BASE_PATH, get_test_port
from ros2_medkit_test_utils.coverage import get_coverage_env
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PORT = get_test_port(0)
URL = f'http://localhost:{PORT}{API_BASE_PATH}'
FUNCTION_PATH = 'functions/powertrain'
ENGINE = 'engine_cal'
BRAKE = 'brake_cal'
APP_PATH = f'apps/{ENGINE}'
OPERATION = 'long_calibration'
ENGINE_QUALIFIED = f'{ENGINE}:{OPERATION}'
GOAL = {'parameters': {'order': 45}}


def generate_test_description():
    # The backstop refresh catches the node exit even if a graph event is missed.
    gateway = create_gateway_node(port=PORT, extra_params={'refresh_interval_ms': 1000})
    return (
        LaunchDescription([gateway, launch_testing.actions.ReadyToTest()]),
        {'gateway_node': gateway},
    )


def _spawn(namespace, node):
    pkg = 'ros2_medkit_integration_tests'
    binary = os.path.join(get_package_prefix(pkg), 'lib', pkg, 'demo_long_calibration_action')
    env = os.environ.copy()
    env.update(get_coverage_env(pkg))
    return subprocess.Popen(
        [binary, '--ros-args', '-r', f'__ns:={namespace}', '-r', f'__node:={node}'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _terminate(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


def _executions_url(entity_path, operation_id):
    return f'{URL}/{entity_path}/operations/{quote(operation_id, safe="")}/executions'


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
    return f'{response.status_code} {response.text[:400]}'


def _item_ids(response):
    return [item.get('id') for item in response.json().get('items', [])]


class ExecutionListAfterNodeExitTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.engine = _spawn('/powertrain/engine', ENGINE)
        cls.brake = _spawn('/powertrain/brakes', BRAKE)
        cls.namesake = _spawn('/other', 'powertrain')

        def namesake_listed():
            response = requests.get(f'{URL}/apps/powertrain', timeout=10)
            return True if response.status_code == 200 else _describe(response)
        _poll(namesake_listed, 'App powertrain is listed')

        def qualified_listed():
            response = requests.get(f'{URL}/{FUNCTION_PATH}/operations', timeout=10)
            if response.status_code != 200:
                return _describe(response)
            ids = _item_ids(response)
            return True if ENGINE_QUALIFIED in ids else ids
        _poll(qualified_listed, 'Function lists the qualified id')

        cls.answers = {}
        answers = cls.answers
        answers['function_post'] = requests.post(
            _executions_url(FUNCTION_PATH, ENGINE_QUALIFIED), json=GOAL, timeout=20)
        answers['app_post'] = requests.post(
            _executions_url(APP_PATH, OPERATION), json=GOAL, timeout=20)
        cls.function_goal = answers['function_post'].json().get('id', 'none')
        cls.app_goal = answers['app_post'].json().get('id', 'none')
        answers['function_list_up'] = requests.get(
            _executions_url(FUNCTION_PATH, ENGINE_QUALIFIED), timeout=20)
        answers['app_list_up'] = requests.get(_executions_url(APP_PATH, OPERATION), timeout=20)

        _terminate(cls.engine)

        def app_gone():
            response = requests.get(f'{URL}/{APP_PATH}', timeout=10)
            return True if response.status_code == 404 else _describe(response)
        _poll(app_gone, 'engine App leaves the cache')

        answers['function_execution_gone'] = requests.get(
            f'{_executions_url(FUNCTION_PATH, ENGINE_QUALIFIED)}/{cls.function_goal}', timeout=20)
        answers['function_list_gone'] = requests.get(
            _executions_url(FUNCTION_PATH, ENGINE_QUALIFIED), timeout=20)
        answers['app_execution_gone'] = requests.get(
            f'{_executions_url(APP_PATH, OPERATION)}/{cls.app_goal}', timeout=20)
        answers['app_list_gone'] = requests.get(_executions_url(APP_PATH, OPERATION), timeout=20)

        _terminate(cls.brake)

        def function_gone():
            response = requests.get(f'{URL}/{FUNCTION_PATH}', timeout=10)
            return True if response.status_code != 200 else _describe(response)
        _poll(function_gone, 'Function powertrain leaves the cache')

        answers['function_execution_namesake'] = requests.get(
            f'{_executions_url(FUNCTION_PATH, ENGINE_QUALIFIED)}/{cls.function_goal}', timeout=20)
        answers['function_list_namesake'] = requests.get(
            _executions_url(FUNCTION_PATH, ENGINE_QUALIFIED), timeout=20)

    @classmethod
    def tearDownClass(cls):
        _terminate(cls.engine)
        _terminate(cls.brake)
        _terminate(cls.namesake)

    def test_both_goals_start_and_are_listed_while_the_node_runs(self):
        for key in ('function_post', 'app_post'):
            self.assertEqual(self.answers[key].status_code, 202,
                             f'{key}: {_describe(self.answers[key])}')
        self.assertIn(self.function_goal, _item_ids(self.answers['function_list_up']))
        self.assertIn(self.app_goal, _item_ids(self.answers['app_list_up']))

    def test_function_execution_answers_after_node_exit(self):
        execution = self.answers['function_execution_gone']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_function_list_answers_its_goal_after_node_exit(self):
        listed = self.answers['function_list_gone']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.function_goal, _item_ids(listed))

    def test_app_execution_answers_after_node_exit(self):
        execution = self.answers['app_execution_gone']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_app_list_answers_its_goal_after_node_exit(self):
        listed = self.answers['app_list_gone']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.app_goal, _item_ids(listed))
        self.assertNotIn(self.function_goal, _item_ids(listed))

    def test_function_execution_answers_while_an_app_holds_its_id(self):
        execution = self.answers['function_execution_namesake']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_function_list_answers_its_goal_while_an_app_holds_its_id(self):
        listed = self.answers['function_list_namesake']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertIn(self.function_goal, _item_ids(listed))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
