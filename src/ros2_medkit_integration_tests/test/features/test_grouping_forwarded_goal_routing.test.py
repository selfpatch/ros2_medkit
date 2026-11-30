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

"""Goals a grouping forwards, and the operations of one ROS path on two members.

A real aggregator in hybrid mode against five stand-in peers in this process,
plus two local nodes.

``svc_peer`` and ``act_peer`` contribute Function ``rig``: App ``svc_app`` has a
service and App ``act_app`` an action, both at ``/rig/calibrate``. ``act_app``
also has action ``/rig/sweep``, which nothing else carries.
``b_peer`` contributes App ``b3`` to Function ``rig3``; ``c_peer`` contributes
App ``c3`` with an operation of the same short name, listed only later.
``comp_peer`` lists Components ``robot_a`` and ``robot_b``, each the parent of
one subcomponent, and App ``cal_a`` on ``robot_a`` and ``cal_b`` on
``robot_b``. Its answer to the start through ``robot_b`` waits until the
aggregator dropped ``cal_b``.
The local Function ``probe`` hosts ``probe_service``, a node with service
``/shared_path/long_calibration``, and ``probe_action``, a node with action
``/shared_path/long_calibration``.
"""

import http.server
import json
import os
import signal
import subprocess
import tempfile
import threading
import time
import unittest
from urllib.parse import quote

from ament_index_python.packages import get_package_prefix
import launch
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

AGG_PORT = get_test_port(0)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
DOMAIN_ID = get_test_domain_id(0)
ACTION_TYPE = 'example_interfaces/action/Fibonacci'
SERVICE_TYPE = 'std_srvs/srv/Trigger'

MANIFEST = """\
manifest_version: "1.0"
metadata:
  name: "Aggregator"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: rig_area
    name: "Rig"
components:
  - id: rig-ecu
    name: "Rig ECU"
    area: rig_area
apps:
  - id: rig_local
    name: "Rig local"
    is_located_on: rig-ecu
    ros_binding:
      node_name: absent_node
      namespace: /nowhere
  - id: probe_service
    name: "Probe service"
    is_located_on: rig-ecu
    ros_binding:
      node_name: calibration_service
      namespace: /shared_path
  - id: probe_action
    name: "Probe action"
    is_located_on: rig-ecu
    ros_binding:
      node_name: long_calibration
      namespace: /shared_path
functions:
  - id: rig
    name: "Rig"
    category: test
    hosted_by:
      - rig_local
  - id: rig3
    name: "Rig 3"
    category: test
    hosted_by:
      - rig_local
  - id: probe
    name: "Probe"
    category: test
    hosted_by:
      - probe_service
      - probe_action
"""


def _operation(name, path, is_action, app_id):
    kind = 'action' if is_action else 'service'
    return {
        'id': name, 'name': name, 'asynchronous_execution': is_action,
        'proximity_proof_required': False,
        'x-medkit': {
            'entity_id': app_id,
            'ros2': {kind: path, 'kind': kind, 'type': ACTION_TYPE if is_action else SERVICE_TYPE},
        },
    }


class StandIn:
    """A peer gateway's answers, from a description that a test can change."""

    def __init__(self, apps, components=()):
        self.lock = threading.Lock()
        # id -> {'listed', 'component', 'function', 'ops': [(name, path, is_action)]}
        self.apps = apps
        # (id, parent id or None)
        self.components = list(components)
        self.goals = {}
        self.post_hooks = {}
        self.follow_ups = []
        self.next_goal = 0

    def set_listed(self, app_id, listed):
        with self.lock:
            self.apps[app_id]['listed'] = listed

    def _listed(self):
        with self.lock:
            return {i: dict(a) for i, a in self.apps.items() if a['listed']}

    def get(self, path):
        base = API_BASE_PATH
        path = path.split('?', 1)[0]
        apps = self._listed()
        if path == f'{base}/health':
            return 200, {'status': 'healthy', 'timestamp': 0}
        if path == f'{base}/apps':
            items = []
            for app_id, app in apps.items():
                item = {'id': app_id, 'name': app_id}
                if app.get('component'):
                    item['is-located-on'] = f'{base}/components/{app["component"]}'
                items.append(item)
            return 200, {'items': items}
        if path == f'{base}/components':
            return 200, {'items': [{'id': c, 'name': c} for c, parent in self.components
                                   if parent is None]}
        for comp, parent in self.components:
            if path == f'{base}/components/{comp}':
                detail = {'id': comp, 'name': comp, 'type': 'component'}
                if parent is not None:
                    detail['x-medkit'] = {'parentComponentId': parent}
                return 200, detail
            if path == f'{base}/components/{comp}/subcomponents':
                return 200, {'items': [{'id': c, 'name': c} for c, p in self.components
                                       if p == comp]}
        functions = {}
        for app_id, app in apps.items():
            if app.get('function'):
                functions.setdefault(app['function'], []).append(app_id)
        if path == f'{base}/functions':
            return 200, {'items': [{'id': f, 'name': f} for f in functions]}
        for function, hosts in functions.items():
            if path == f'{base}/functions/{function}':
                return 200, {'id': function, 'name': function, 'type': 'function',
                             'x-medkit': {'hosts': hosts}}
        with self.lock:
            every_app = {i: dict(a) for i, a in self.apps.items()}
        for app_id, app in every_app.items():
            prefix = f'{base}/apps/{app_id}'
            if path == prefix:
                # Answered whatever the list says, so a 404 at the aggregator is its own.
                return 200, {'id': app_id, 'name': app_id, 'type': 'app'}
            if path == f'{prefix}/operations':
                if app_id not in apps:
                    return 404, {'error_code': 'entity-not-found', 'message': app_id}
                return 200, {'items': [_operation(n, p, a, app_id) for n, p, a in app['ops']]}
            if path.startswith(f'{prefix}/operations/') and '/executions' in path:
                with self.lock:
                    self.follow_ups.append(('GET', path))
                if path.endswith('/executions'):
                    with self.lock:
                        ids = [g for g, owner in self.goals.items() if owner == app_id]
                    return 200, {'items': [{'id': g} for g in ids]}
                goal = path.rsplit('/', 1)[1]
                with self.lock:
                    known = self.goals.get(goal) == app_id
                if known:
                    return 200, {'status': 'running', 'capability': 'execute'}
                return 404, {'error_code': 'resource-not-found', 'message': 'Execution not found'}
        return 200, {'items': []}

    def post(self, path):
        base = API_BASE_PATH
        with self.lock:
            every_app = {i: dict(a) for i, a in self.apps.items()}
        for app_id, app in every_app.items():
            for name, _, is_action in app['ops']:
                if path != f'{base}/apps/{app_id}/operations/{name}/executions':
                    continue
                if not is_action:
                    return 200, {'parameters': {'success': True, 'message': app_id}}
                hook = self.post_hooks.get(app_id)
                if hook is not None:
                    hook()
                with self.lock:
                    self.next_goal += 1
                    goal = f'{app_id}-{self.next_goal}'
                    self.goals[goal] = app_id
                return 202, {'id': goal, 'status': 'running'}
        return 404, {'error_code': 'operation-not-found', 'message': path}

    def delete(self, path):
        with self.lock:
            self.follow_ups.append(('DELETE', path))
            goal = path.rsplit('/', 1)[1]
            known = goal in self.goals
        if known:
            return 204, None
        return 404, {'error_code': 'resource-not-found', 'message': 'Execution not found'}


def _handler_for(peer):
    class Handler(http.server.BaseHTTPRequestHandler):

        def do_GET(self):  # noqa: N802
            self._send(*peer.get(self.path))

        def do_POST(self):  # noqa: N802
            self.rfile.read(int(self.headers.get('Content-Length', '0')))
            self._send(*peer.post(self.path))

        def do_DELETE(self):  # noqa: N802
            self._send(*peer.delete(self.path))

        def _send(self, status, body):
            data = b'' if body is None else json.dumps(body).encode()
            self.send_response(status)
            if body is not None:
                self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

    return Handler


def _app(ops, function=None, component=None, listed=True):
    return {'listed': listed, 'function': function, 'component': component, 'ops': ops}


SVC_PEER = StandIn({'svc_app': _app([('calibrate', '/rig/calibrate', False)], function='rig')})
ACT_PEER = StandIn({'act_app': _app([('calibrate', '/rig/calibrate', True),
                                     ('sweep', '/rig/sweep', True)], function='rig')})
B_PEER = StandIn({'b3': _app([('calibrate', '/rig3/b/calibrate', True)], function='rig3')})
C_PEER = StandIn({'c3': _app([('calibrate', '/rig3/c/calibrate', True)], function='rig3',
                             listed=False)})
COMP_PEER = StandIn(
    {'cal_a': _app([('calibrate', '/robot_a/calibrate', True)], component='robot_a'),
     'cal_b': _app([('calibrate', '/robot_b/calibrate', True)], component='robot_b')},
    components=[('robot_a', None), ('arm_a', 'robot_a'), ('robot_b', None), ('arm_b', 'robot_b')])
PEERS = [('svc_peer', SVC_PEER), ('act_peer', ACT_PEER), ('b_peer', B_PEER),
         ('c_peer', C_PEER), ('comp_peer', COMP_PEER)]


def _write_manifest(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_grouping_forwarded_goal_routing_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    urls = []
    for offset, (_, peer) in enumerate(PEERS, start=1):
        server = http.server.ThreadingHTTPServer(('127.0.0.1', get_test_port(offset)),
                                                 _handler_for(peer))
        threading.Thread(target=server.serve_forever, daemon=True).start()
        urls.append(f'http://127.0.0.1:{get_test_port(offset)}')
    aggregator = create_gateway_node(
        port=AGG_PORT, name='goal_routing_aggregator',
        extra_params={
            'server.host': '127.0.0.1',
            'refresh_interval_ms': 1000,
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write_manifest(MANIFEST),
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.forward_timeout_ms': 30000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': urls,
            'aggregation.peer_names': [name for name, _ in PEERS],
        })
    return launch.LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(DOMAIN_ID)),
        aggregator, launch_testing.actions.ReadyToTest(),
    ]), {'aggregator': aggregator}


def _spawn(binary_name, namespace, *remaps):
    pkg = 'ros2_medkit_integration_tests'
    binary = os.path.join(get_package_prefix(pkg), 'lib', pkg, binary_name)
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(DOMAIN_ID)
    env.update(get_coverage_env(pkg))
    args = [binary, '--ros-args', '-r', f'__ns:={namespace}']
    for remap in remaps:
        args += ['-r', remap]
    return subprocess.Popen(args, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _terminate(proc):
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5)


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
        time.sleep(0.25)
    raise AssertionError(f'{what} not reached within {timeout}s; last: {last}')


def _describe(response):
    return f'{response.status_code} {response.text[:400]}'


def _op_url(entity_path, operation_id):
    return f'{AGG_URL}/{entity_path}/operations/{quote(operation_id, safe="")}'


def _status_is(url, status):
    def check():
        response = requests.get(url, timeout=10)
        return True if response.status_code == status else _describe(response)
    return check


def _wait_until_left(app_id, timeout=60.0):
    """Until the aggregator itself answers 404 for the App: its stand-in answers 200."""
    _poll(_status_is(f'{AGG_URL}/apps/{app_id}', 404), f'aggregator dropped {app_id}', timeout)


class GroupingForwardedGoalRoutingTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        a = cls.answers = {}
        cls.nodes = [
            _spawn('demo_calibration_service', '/shared_path', 'calibrate:=long_calibration'),
            _spawn('demo_long_calibration_action', '/shared_path'),
        ]

        for entity_path, operation_id in (
                ('functions/rig', 'svc_app:calibrate'), ('functions/rig', 'act_app:calibrate'),
                ('functions/rig', 'act_app:sweep'), ('functions/rig3', 'calibrate'),
                ('components/robot_a', 'cal_a:calibrate'), ('components/robot_b', 'calibrate'),
                ('functions/probe', 'probe_service:long_calibration'),
                ('functions/probe', 'probe_action:long_calibration')):
            _poll(_status_is(_op_url(entity_path, operation_id), 200),
                  f'aggregator cache holds {entity_path} {operation_id}', timeout=90.0)

        # ---- one ROS path, a service on one member and an action on another
        a['probe_service_detail'] = requests.get(
            _op_url('functions/probe', 'probe_service:long_calibration'), timeout=10)
        a['probe_action_detail'] = requests.get(
            _op_url('functions/probe', 'probe_action:long_calibration'), timeout=10)
        a['probe_action_post'] = requests.post(
            _op_url('functions/probe', 'probe_action:long_calibration') + '/executions',
            json={'parameters': {'order': 3}}, timeout=30)
        a['probe_service_post'] = requests.post(
            _op_url('functions/probe', 'probe_service:long_calibration') + '/executions',
            json={}, timeout=30)

        a['rig_svc_detail'] = requests.get(_op_url('functions/rig', 'svc_app:calibrate'),
                                           timeout=10)
        a['rig_act_detail'] = requests.get(_op_url('functions/rig', 'act_app:calibrate'),
                                           timeout=10)
        a['rig_act_post'] = requests.post(
            _op_url('functions/rig', 'act_app:calibrate') + '/executions',
            json={'parameters': {'order': 3}}, timeout=30)
        a['rig_sweep_post'] = requests.post(
            _op_url('functions/rig', 'act_app:sweep') + '/executions',
            json={'parameters': {'order': 3}}, timeout=30)

        # ---- a second member of rig3 starts advertising the bare id
        a['rig3_post'] = requests.post(_op_url('functions/rig3', 'calibrate') + '/executions',
                                       json={'parameters': {'order': 3}}, timeout=30)
        cls.rig3_goal = a['rig3_post'].json().get('id', 'none')
        rig3_execution = f'{_op_url("functions/rig3", "calibrate")}/executions/{cls.rig3_goal}'
        a['rig3_up'] = requests.get(rig3_execution, timeout=20)

        # ---- the Component robot_a, started through by a qualified id
        a['robot_a_post'] = requests.post(
            _op_url('components/robot_a', 'cal_a:calibrate') + '/executions',
            json={'parameters': {'order': 3}}, timeout=30)
        cls.robot_a_goal = a['robot_a_post'].json().get('id', 'none')
        a['robot_a_up'] = requests.get(
            f'{_op_url("components/robot_a", "cal_a:calibrate")}/executions/{cls.robot_a_goal}',
            timeout=20)

        # ---- the start through robot_b is answered once cal_b left the aggregator
        cls.left_before_answer = []

        def leave_before_answering():
            COMP_PEER.set_listed('cal_b', False)
            try:
                # Below aggregation.forward_timeout_ms, so the forward is still waiting.
                _wait_until_left('cal_b', timeout=20.0)
                cls.left_before_answer.append(True)
            except AssertionError as exc:
                cls.left_before_answer.append(str(exc))

        COMP_PEER.post_hooks['cal_b'] = leave_before_answering
        a['robot_b_post'] = requests.post(
            _op_url('components/robot_b', 'calibrate') + '/executions',
            json={'parameters': {'order': 3}}, timeout=60)
        cls.robot_b_goal = a['robot_b_post'].json().get('id', 'none')

        # ---- c3 joins rig3 under the same short name
        C_PEER.set_listed('c3', True)
        _poll(_status_is(_op_url('functions/rig3', 'c3:calibrate'), 200),
              'aggregator cache holds c3 under rig3')
        a['rig3_ambiguous_execution'] = requests.get(rig3_execution, timeout=20)
        a['rig3_ambiguous_list'] = requests.get(
            _op_url('functions/rig3', 'calibrate') + '/executions', timeout=20)

        # ---- members leave the aggregator
        ACT_PEER.set_listed('act_app', False)
        B_PEER.set_listed('b3', False)
        COMP_PEER.set_listed('cal_a', False)
        for app_id in ('act_app', 'b3', 'cal_a'):
            _wait_until_left(app_id)
        _poll(_status_is(f'{AGG_URL}/components/robot_a', 200), 'robot_a stays')
        _poll(_status_is(f'{AGG_URL}/functions/rig', 200), 'rig stays')

        act_goal = a['rig_act_post'].json().get('id', 'none')
        sweep_goal = a['rig_sweep_post'].json().get('id', 'none')
        a['rig_act_after_left'] = requests.get(
            f'{_op_url("functions/rig", "act_app:calibrate")}/executions/{act_goal}', timeout=20)
        a['rig_sweep_after_left'] = requests.get(
            f'{_op_url("functions/rig", "act_app:sweep")}/executions/{sweep_goal}', timeout=20)

        cls.c_follow_ups_before = len(C_PEER.follow_ups)
        a['rig3_moved_execution'] = requests.get(rig3_execution, timeout=20)
        cls.c_follow_ups_after = len(C_PEER.follow_ups)
        a['rig3_moved_list'] = requests.get(
            _op_url('functions/rig3', 'calibrate') + '/executions', timeout=20)
        with C_PEER.lock:
            cls.c_list_follow_ups = list(C_PEER.follow_ups[cls.c_follow_ups_after:])
        a['rig3_b3_list'] = requests.get(
            _op_url('functions/rig3', 'b3:calibrate') + '/executions', timeout=20)

        robot_a_bare = f'{_op_url("components/robot_a", "calibrate")}/executions'
        robot_a_qualified = f'{_op_url("components/robot_a", "cal_a:calibrate")}/executions'
        a['robot_a_bare_execution'] = requests.get(f'{robot_a_bare}/{cls.robot_a_goal}',
                                                   timeout=20)
        a['robot_a_qualified_execution'] = requests.get(
            f'{robot_a_qualified}/{cls.robot_a_goal}', timeout=20)
        a['robot_a_qualified_list'] = requests.get(robot_a_qualified, timeout=20)
        a['robot_a_qualified_cancel'] = requests.delete(
            f'{robot_a_qualified}/{cls.robot_a_goal}', timeout=20)

        a['robot_b_execution'] = requests.get(
            f'{_op_url("components/robot_b", "calibrate")}/executions/{cls.robot_b_goal}',
            timeout=20)

    @classmethod
    def tearDownClass(cls):
        for node in cls.nodes:
            _terminate(node)

    # ---- one ROS path, a service on one member and an action on another

    def test_local_service_and_action_at_one_path_are_described_by_their_kind(self):
        service = self.answers['probe_service_detail']
        action = self.answers['probe_action_detail']
        self.assertEqual(service.status_code, 200, _describe(service))
        self.assertEqual(action.status_code, 200, _describe(action))
        self.assertIs(service.json()['item'].get('asynchronous_execution'), False, service.text)
        self.assertIs(action.json()['item'].get('asynchronous_execution'), True, action.text)

    def test_local_action_member_at_a_shared_path_starts_its_action(self):
        post = self.answers['probe_action_post']
        self.assertEqual(post.status_code, 202, _describe(post))

    def test_local_service_member_at_a_shared_path_calls_its_service(self):
        post = self.answers['probe_service_post']
        self.assertEqual(post.status_code, 200, _describe(post))

    def test_peer_service_and_action_at_one_path_are_described_by_their_kind(self):
        service = self.answers['rig_svc_detail']
        action = self.answers['rig_act_detail']
        self.assertEqual(service.status_code, 200, _describe(service))
        self.assertEqual(action.status_code, 200, _describe(action))
        self.assertIs(service.json()['item'].get('asynchronous_execution'), False, service.text)
        self.assertIs(action.json()['item'].get('asynchronous_execution'), True, action.text)

    def test_peer_action_starts_are_forwarded(self):
        for key in ('rig_act_post', 'rig_sweep_post'):
            response = self.answers[key]
            self.assertEqual(response.status_code, 202, f'{key}: {_describe(response)}')

    def test_peer_goal_at_an_unshared_path_answers_after_member_left(self):
        follow_up = self.answers['rig_sweep_after_left']
        self.assertEqual(follow_up.status_code, 200, _describe(follow_up))

    def test_peer_goal_at_a_shared_path_answers_after_member_left(self):
        follow_up = self.answers['rig_act_after_left']
        self.assertEqual(follow_up.status_code, 200, _describe(follow_up))

    # ---- a second member starts carrying a bare id

    def test_bare_id_goal_answers_while_one_member_carries_the_id(self):
        post, up = self.answers['rig3_post'], self.answers['rig3_up']
        self.assertEqual(post.status_code, 202, _describe(post))
        self.assertEqual(up.status_code, 200, _describe(up))

    def test_bare_id_goal_answers_while_two_members_carry_the_id(self):
        execution = self.answers['rig3_ambiguous_execution']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_bare_id_list_is_ambiguous_while_two_members_carry_the_id(self):
        # The list is of one operation, and the bare id names two; each member's
        # goals are listed under its qualified id.
        listed = self.answers['rig3_ambiguous_list']
        self.assertEqual(listed.status_code, 400, _describe(listed))
        self.assertEqual(listed.json().get('error_code'), 'invalid-request', listed.text)
        self.assertEqual(sorted(listed.json().get('parameters', {}).get('operation_ids', [])),
                         ['b3:calibrate', 'c3:calibrate'], listed.text)

    def test_bare_id_goal_answers_after_the_id_moved_to_another_member(self):
        execution = self.answers['rig3_moved_execution']
        self.assertEqual(execution.status_code, 200,
                         f'{_describe(execution)}; follow-ups c_peer received: '
                         f'{self.c_follow_ups_after - self.c_follow_ups_before}')
        self.assertEqual(self.c_follow_ups_after, self.c_follow_ups_before)

    def test_bare_id_list_goes_to_the_member_that_carries_the_id_after_the_first_left(self):
        # The bare id names c3's operation now, so the list is c3's, with no
        # goal of b3; b3's goal stays listed under b3's qualified id.
        listed = self.answers['rig3_moved_list']
        self.assertEqual(listed.status_code, 200, _describe(listed))
        self.assertEqual(listed.json().get('items'), [], listed.text)
        self.assertEqual(self.c_list_follow_ups,
                         [('GET', f'{API_BASE_PATH}/apps/c3/operations/calibrate/executions')])
        qualified = self.answers['rig3_b3_list']
        self.assertEqual(qualified.status_code, 200, _describe(qualified))
        self.assertEqual([item.get('id') for item in qualified.json().get('items', [])],
                         [self.rig3_goal], qualified.text)

    # ---- a Component that lost its last App

    def test_component_goal_answers_while_its_app_is_cached(self):
        self.assertEqual(self.answers['robot_a_post'].status_code, 202,
                         _describe(self.answers['robot_a_post']))
        self.assertEqual(self.answers['robot_a_up'].status_code, 200,
                         _describe(self.answers['robot_a_up']))

    def test_component_bare_id_goal_answers_after_its_last_app_left(self):
        execution = self.answers['robot_a_bare_execution']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_component_qualified_goal_answers_after_its_last_app_left(self):
        execution = self.answers['robot_a_qualified_execution']
        self.assertEqual(execution.status_code, 200, _describe(execution))

    def test_component_qualified_list_answers_after_its_last_app_left(self):
        listed = self.answers['robot_a_qualified_list']
        self.assertEqual(listed.status_code, 200, _describe(listed))

    def test_component_qualified_cancel_answers_after_its_last_app_left(self):
        cancel = self.answers['robot_a_qualified_cancel']
        self.assertEqual(cancel.status_code, 204, _describe(cancel))

    # ---- the member left while its start was in flight

    def test_member_left_before_its_start_was_answered(self):
        self.assertEqual(self.left_before_answer, [True])
        self.assertEqual(self.answers['robot_b_post'].status_code, 202,
                         _describe(self.answers['robot_b_post']))

    def test_goal_answers_after_member_left_during_its_start(self):
        execution = self.answers['robot_b_execution']
        self.assertEqual(execution.status_code, 200, _describe(execution))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
