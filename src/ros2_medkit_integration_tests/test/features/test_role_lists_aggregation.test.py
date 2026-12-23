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

"""Role lists on an aggregating gateway in front of a peer without authentication.

The decision is taken by the gateway the client talks to, before anything is
forwarded. A request it refuses leaves the peer untouched, which is shown by reading
the peer directly, with a positive control that the same read does see an allowed
write. A narrowed role reaches only the items the entity lists, also through an
aggregating component whose member runs on the peer, and a resource named like the
peer prefix keeps its name on the way to the peer.
"""

import os
import subprocess
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_domain_id,
    get_test_port,
    get_time_scale,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT_P = get_test_port(0)
PORT_Q = get_test_port(1)
PORT_F = get_test_port(2)
PEER_DOMAIN = str(get_test_domain_id(1))
PEER_URL = f'http://127.0.0.1:{PORT_Q}{API_BASE_PATH}'

TOPIC_UNAVAILABLE = 'x-medkit-ros2-topic-unavailable'

P_MANIFEST = write_manifest("""\
manifest_version: "1.0"
metadata:
  name: "front"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: vehicle
    name: "Vehicle"
  - id: shared-area
    name: "Area declared on both gateways"
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: vehicle
  - id: pa-ecu
    name: "Local ECU of the shared area"
    area: shared-area
apps:
  - id: r_local
    name: "Local probe in the shared area"
    is_located_on: pa-ecu
    ros_binding: {node_name: role_probe, namespace: /rl}
  - id: p_probe
    name: "Local probe"
    is_located_on: vehicle-ecu
    ros_binding: {node_name: role_probe, namespace: /probe}
  - id: dup_app
    name: "Local app that shares its id with a peer app"
    is_located_on: vehicle-ecu
""")

Q_MANIFEST = write_manifest("""\
manifest_version: "1.0"
metadata:
  name: "peer"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: vehicle
    name: "Vehicle"
  - id: shared-area
    name: "Area declared on both gateways"
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: vehicle
  - id: qa-ecu
    name: "Peer ECU of the shared area"
    area: shared-area
  - id: other-ecu
    name: "Other ECU"
    area: vehicle
  - id: q-fail
    name: "Component whose only member never answers"
    area: vehicle
apps:
  - id: r1
    name: "Peer probe one"
    is_located_on: qa-ecu
    ros_binding: {node_name: role_probe, namespace: /qr1}
  - id: r2
    name: "Peer probe two"
    is_located_on: qa-ecu
    ros_binding: {node_name: role_probe, namespace: /qr2}
  - id: peer_gateway__real
    name: "Peer probe whose own id starts with the peer prefix"
    is_located_on: qa-ecu
    ros_binding: {node_name: role_probe, namespace: /qr3}
  - id: r_twin
    name: "Peer probe whose node name equals a local app's"
    is_located_on: qa-ecu
    ros_binding: {node_name: role_probe, namespace: /rl}
  - id: q_temp
    name: "Peer temperature"
    is_located_on: vehicle-ecu
    ros_binding: {node_name: temp_sensor, namespace: /powertrain/engine}
  - id: q_rpm
    name: "Peer RPM"
    is_located_on: other-ecu
    depends_on: [q_temp, q_probe, dup_app]
    ros_binding: {node_name: rpm_sensor, namespace: /powertrain/engine}
  - id: q_probe
    name: "Peer probe"
    is_located_on: other-ecu
    ros_binding: {node_name: role_probe, namespace: /probe}
  - id: q_cfg
    name: "Peer probe that counts parameter calls"
    is_located_on: vehicle-ecu
    ros_binding: {node_name: role_probe, namespace: /qcfg}
  - id: q_hang
    name: "Peer member that never answers"
    is_located_on: q-fail
    ros_binding: {node_name: unresponsive_param, namespace: /}
  - id: dup_app
    name: "Subsystem/dup_app"
    is_located_on: other-ecu
    ros_binding: {node_name: role_probe, namespace: /dup}
functions:
  - id: q_func
    name: "Peer function"
    hosted_by: [q_temp, q_probe, dup_app]
""")

# The operator reads and writes the data of one aggregating component and of one peer app.
# The configurator may not write anything.
LISTS = {
    ('viewer', 'GET'): ['/faults'],
    ('operator', 'GET'): ['/components/vehicle-ecu', '/apps/q_temp'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): ['/components/vehicle-ecu/data', '/apps/q_temp/data'],
    ('operator', 'DELETE'): [''],
    ('configurator', 'PUT'): [''],
}

# A second front on the same peer with the flag on. The viewer is granted one data item of the
# peer's temperature app, on its own address and through the aggregating component, the
# peer's RPM app and the peer's function.
LISTS_F = {
    ('operator', 'GET'): ['/components/vehicle-ecu/configurations/q_temp:min_temp'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
    ('viewer', 'GET'): [
        '/apps/q_temp/data/powertrain/engine/temperature',
        '/components/vehicle-ecu/data/powertrain/engine/temperature',
        '/apps/q_rpm',
        '/components/q-fail/configurations/q_other:foo',
        '/apps/peer_gateway__dup_app',
        '/areas/shared-area/configurations/r1:gain.p',
        '/areas/shared-area/configurations/peer_gateway__real:gain.p',
        '/components/vehicle-ecu/faults/FAULT_A',
        '/areas/shared-area/faults/FAULT_TWIN',
        '/apps/plugin_ids/data/alpha',
        '/functions/q_func',
        '/areas/vehicle/configurations/peer_gateway__dup_app:foo',
    ],
}

OWN = '/powertrain/engine/temperature'
# A string the peer's app publishes: the peer's own address of that app.
DUP_TEXT = f'{API_BASE_PATH}/apps/dup_app/value'
FOREIGN = '/powertrain/engine/rpm'
INT32 = {'type': 'std_msgs/msg/Int32', 'data': {'data': 3}}


def plugin_path():
    return os.path.join(get_package_prefix('ros2_medkit_integration_tests'), 'lib',
                        'ros2_medkit_integration_tests', 'liblist_test_plugin.so')


def probe(namespace, env=None, parameters=None):
    return launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='role_probe', namespace=namespace, output='screen',
        additional_env=env or {}, parameters=[parameters or {}])


@pytest.mark.launch_test
def generate_test_description():
    peer_env = {'ROS_DOMAIN_ID': PEER_DOMAIN}
    gateway_p = create_gateway_node(
        port=PORT_P, name='ag_p',
        extra_params=gateway_params(
            LISTS, prefix='ag_p',
            extra={
                'discovery.mode': 'hybrid',
                'discovery.manifest_path': P_MANIFEST,
                'aggregation.enabled': True,
                'aggregation.timeout_ms': 5000,
                'aggregation.announce': False,
                'aggregation.discover': False,
                'aggregation.peer_urls': [f'http://127.0.0.1:{PORT_Q}'],
                'aggregation.peer_names': ['peer_gateway'],
            }))
    gateway_f = create_gateway_node(
        port=PORT_F, name='ag_f',
        extra_params=gateway_params(
            LISTS_F, prefix='ag_f',
            extra={
                'discovery.mode': 'hybrid',
                'discovery.manifest_path': P_MANIFEST,
                'auth.hide_inaccessible': True,
                'aggregation.enabled': True,
                'aggregation.timeout_ms': 5000,
                'aggregation.announce': False,
                'aggregation.discover': False,
                'aggregation.peer_urls': [f'http://127.0.0.1:{PORT_Q}'],
                'aggregation.peer_names': ['peer_gateway'],
            }))
    gateway_q = create_gateway_node(
        name='ag_q', port=PORT_Q, extra_env=peer_env,
        extra_params={'discovery.mode': 'hybrid', 'discovery.manifest_path': Q_MANIFEST,
                      'plugins': ['list_test'], 'plugins.list_test.path': plugin_path()})
    local = create_demo_nodes(['role_probe'])
    remote = create_demo_nodes(['temp_sensor', 'rpm_sensor', 'role_probe', 'unresponsive_param'],
                               extra_env=peer_env)
    counting = launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='role_probe', namespace='/qcfg', output='screen',
        additional_env={'ROS_DOMAIN_ID': PEER_DOMAIN})
    return launch.LaunchDescription([
        gateway_p, gateway_f, gateway_q,
        *local, *remote, counting, create_fault_manager_node(),
        probe('/rl'), probe('/qr1', peer_env), probe('/qr2', peer_env),
        probe('/qr3', peer_env), probe('/rl', peer_env),
        probe('/dup', peer_env, {'text': DUP_TEXT}),
        create_fault_manager_node(extra_env=peer_env),
        launch_testing.actions.ReadyToTest(),
    ]), {'gw_p': gateway_p, 'gw_f': gateway_f, 'gw_q': gateway_q}


_state = {}


def front(name='p'):
    port = {'p': PORT_P, 'f': PORT_F}[name]
    if name not in _state:
        c = RoleClient(port, prefix=f'ag_{name}')

        def merged():
            try:
                wanted = {'p_probe', 'q_temp', 'q_rpm', 'q_probe', 'q_cfg'}
                return wanted <= listed(c, '/apps') and \
                    OWN in listed(c, '/apps/q_temp/data') and \
                    '/probe/battery' in listed(c, '/apps/p_probe/data') and \
                    OWN in listed(c, '/components/vehicle-ecu/data')
            except requests.RequestException:
                return False

        wait_until(merged, timeout=90.0, interval=1.0, message='merged tree not complete')
        _state[name] = c
    return _state[name]


def listed(c, path):
    response = c.request('admin', 'GET', path)
    return {i['id'] for i in response.json().get('items', [])} if response.ok else set()


def peer_get(path):
    return requests.get(f'{PEER_URL}{path}', timeout=15 * get_time_scale())


def peer_publishers(topic):
    """Return how many publishers the peer's own graph shows for ``topic``."""
    response = peer_get(f'/apps/q_temp/data{topic}')
    assert response.status_code == 200, response.text
    return response.json()['x-medkit']['publisher_count']


class TestRefusedRequestIsNotForwarded(unittest.TestCase):

    CONFIG = '/apps/q_temp/configurations/min_temp'

    def peer_value(self):
        response = peer_get(self.CONFIG)
        self.assertEqual(response.status_code, 200, response.text)
        return response.json()['data']

    def test_peer_state_is_unchanged_after_a_refusal_and_changes_after_an_allowed_write(self):
        c = front()
        before = self.peer_value()
        refused = c.request('configurator', 'PUT', self.CONFIG, json={'data': 11.0})
        self.assertTrue(is_rbac_denied(refused), refused.text)
        # The refusal comes back before anything is forwarded, so the peer is read at once.
        self.assertEqual(self.peer_value(), before)
        # The same read does see a write the lists allow.
        allowed = c.request('admin', 'PUT', self.CONFIG, json={'data': 12.0})
        self.assertEqual(allowed.status_code, 200, allowed.text)
        wait_until(lambda: self.peer_value() != before,
                   message='the allowed write on the peer')


class TestDataBoundToTheEntityOnAPeer(unittest.TestCase):

    def _unavailable(self, response):
        self.assertEqual(response.status_code, 404, response.text)
        self.assertEqual(response.json().get('vendor_code'), TOPIC_UNAVAILABLE, response.text)

    def test_reads_through_the_component_and_the_remote_app_stay_inside_their_lists(self):
        c = front()
        own = '/components/vehicle-ecu/data/q_temp:powertrain/engine/temperature'
        self.assertEqual(c.request('admin', 'GET', own).status_code, 200)
        reply = c.request('operator', 'GET', own)
        self.assertEqual(reply.status_code, 200, reply.text)
        self.assertEqual(reply.json()['x-medkit']['ros2']['topic'], OWN)
        qualified = '/components/vehicle-ecu/data/q_temp:powertrain/engine/rpm'
        self.assertEqual(c.request('admin', 'GET', qualified).status_code, 404)
        self.assertEqual(c.request('operator', 'GET', qualified).status_code, 404)
        for path in (
            '/components/vehicle-ecu/data/powertrain/engine/rpm',
            '/apps/q_temp/data/powertrain/engine/rpm',
            '/apps/q_temp/data/%2Fpowertrain%2Fengine%2Frpm',
        ):
            with self.subTest(path=path):
                admin = c.request('admin', 'GET', path)
                self.assertEqual(admin.status_code, 200, admin.text)
                self.assertEqual(admin.json()['x-medkit']['ros2']['topic'], FOREIGN)
                self._unavailable(c.request('operator', 'GET', path))

    def test_a_refused_write_leaves_the_peer_untouched_and_an_allowed_one_reaches_it(self):
        c = front()
        # Through the remote app the request is forwarded: the control that the peer shows it.
        remote = '/apps/q_temp/data/powertrain/engine/inject_b'
        self.assertEqual(peer_publishers('/powertrain/engine/inject_b'), 0)
        self._unavailable(c.request('operator', 'PUT', remote, json=INT32))
        self.assertEqual(peer_publishers('/powertrain/engine/inject_b'), 0)
        self.assertEqual(c.request('admin', 'PUT', remote, json=INT32).status_code, 200)
        wait_until(lambda: peer_publishers('/powertrain/engine/inject_b') >= 1,
                   message='the allowed write on the peer')
        # Through the component the same topic is not in the component's list.
        for spelling in ('q_temp:powertrain/engine/inject_a', 'powertrain/engine/inject_a'):
            path = f'/components/vehicle-ecu/data/{spelling}'
            with self.subTest(path=path):
                refused = c.request('operator', 'PUT', path, json=INT32)
                self.assertEqual(refused.status_code, 404, refused.text)
                self.assertEqual(peer_publishers('/powertrain/engine/inject_a'), 0)
        bare = '/components/vehicle-ecu/data/powertrain/engine/inject_a'
        admin = c.request('admin', 'PUT', bare, json=INT32)
        self.assertEqual(admin.status_code, 200, admin.text)
        # The same component path does reach the peer for a write the lists allow.
        wait_until(lambda: peer_publishers('/powertrain/engine/inject_a') >= 1,
                   message='the allowed write through the component on the peer')


class TestResourceNamedLikeThePeerPrefix(unittest.TestCase):

    def test_the_resource_keeps_its_name_on_the_way_to_the_peer(self):
        c = front()
        path = '/apps/q_probe/data/probe/peer_gateway__probe'
        direct = peer_get(path)
        self.assertEqual(direct.status_code, 200, direct.text)
        through = c.request('admin', 'GET', path)
        self.assertEqual(through.status_code, 200, through.text)
        body = through.json()
        self.assertEqual(body['x-medkit']['ros2']['topic'], '/probe/peer_gateway__probe')
        self.assertEqual(body['x-medkit']['status'], 'data')
        self.assertEqual(body['id'], direct.json()['id'])


class TestRemoteAnswersAreFiltered(unittest.TestCase):
    """What the peer answers for a remote entity reaches the caller filtered by this gateway."""

    def setUp(self):
        self.c = front('f')

    def ids(self, role, path):
        response = self.c.request(role, 'GET', path)
        self.assertEqual(response.status_code, 200, f'{role} {path}: {response.text[:200]}')
        return {i['id'].strip('/') for i in response.json()['items']}

    def test_the_detail_advertises_only_what_the_role_can_open(self):
        admin = self.c.request('admin', 'GET', '/apps/q_temp').json()
        viewer = self.c.request('viewer', 'GET', '/apps/q_temp')
        self.assertEqual(viewer.status_code, 200, viewer.text)
        names = {cap['name'] for cap in viewer.json()['capabilities']}
        self.assertEqual(names, {'data'})
        self.assertGreater(len(admin['capabilities']), len(names))
        for cap in viewer.json()['capabilities']:
            href = cap['href'][len(API_BASE_PATH):]
            self.assertFalse(is_rbac_denied(self.c.request('viewer', 'GET', href)), href)

    def test_a_relation_list_names_only_entities_the_role_sees(self):
        path = '/apps/q_rpm/depends-on'
        self.assertEqual(self.ids('admin', path), {'q_temp', 'q_probe', 'peer_gateway__dup_app'})
        self.assertEqual(self.ids('viewer', path), {'q_temp', 'peer_gateway__dup_app'})
        self.assertTrue(is_rbac_denied(self.c.request('viewer', 'GET', '/apps/q_probe')))

    def test_a_resource_list_of_a_remote_entity_holds_only_granted_resources(self):
        path = '/apps/q_temp/data'
        admin = self.ids('admin', path)
        viewer = self.ids('viewer', path)
        self.assertEqual(viewer, {OWN.strip('/')})
        self.assertGreater(len(admin - viewer), 0)
        for hidden in admin - viewer:
            response = self.c.request('viewer', 'GET', f'{path}/{hidden}')
            self.assertTrue(is_rbac_denied(response), hidden)
        own = self.c.request('viewer', 'GET', f'{path}/{OWN.strip("/")}')
        self.assertFalse(is_rbac_denied(own))

    def test_a_list_merged_from_the_peer_is_filtered_like_a_local_one(self):
        path = '/components/vehicle-ecu/data'
        admin = self.ids('admin', path)
        viewer = self.ids('viewer', path)
        self.assertEqual(viewer, {OWN.strip('/')})
        self.assertGreater(len(admin), 2)
        for hidden in admin - viewer:
            response = self.c.request('viewer', 'GET', f'{path}/{hidden}')
            self.assertTrue(is_rbac_denied(response), hidden)


class TestWholeEntityForwarding(unittest.TestCase):
    """A leaf component declared on both gateways is forwarded whole and filtered here."""

    def setUp(self):
        self.c = front('f')

    def test_forwarded_items_are_filtered_by_the_grant(self):
        path = '/components/vehicle-ecu/configurations'
        admin = self.c.request('admin', 'GET', path)
        self.assertEqual(admin.status_code, 200, admin.text[:300])
        self.assertTrue(any(i['id'].startswith('q_cfg:') for i in admin.json()['items']))
        operator = self.c.request('operator', 'GET', path)
        self.assertEqual(operator.status_code, 200, operator.text[:300])
        self.assertEqual({i['id'] for i in operator.json()['items']}, {'q_temp:min_temp'})
        self.assertNotIn('q_cfg', operator.text)

    def test_a_forwarded_failure_names_no_hidden_member_or_node(self):
        path = '/components/q-fail/configurations'
        admin = self.c.request('admin', 'GET', path)
        self.assertEqual(admin.status_code, 503, admin.text[:300])
        self.assertIn('unresponsive_param', admin.text)
        viewer = self.c.request('viewer', 'GET', path)
        self.assertEqual(viewer.status_code, 503, viewer.text[:300])
        for hidden in ('unresponsive_param', 'q_hang'):
            self.assertNotIn(hidden, viewer.text)
        # Status and code stay, the message is fixed and nothing else is left.
        self.assertEqual(viewer.json()['error_code'], admin.json()['error_code'])
        self.assertNotEqual(viewer.json()['message'], admin.json()['message'])
        self.assertNotIn('parameters', viewer.json())


def call_peer(namespace, service, *args):
    out = subprocess.run(['ros2', 'service', 'call', f'{namespace}/{service}', *args],
                         check=True, capture_output=True, text=True, timeout=60 * get_time_scale(),
                         env={**os.environ, 'ROS_DOMAIN_ID': PEER_DOMAIN}).stdout
    return out


def peer_calls(namespace):
    out = call_peer(namespace, 'probe_param_calls', 'std_srvs/srv/Trigger')
    return tuple(int(n) for n in out.split("message='")[1].split("'")[0].split())


class TestPeerMembersOfALocalEntity(unittest.TestCase):
    """An area declared on both gateways is served here; its peer members are asked one by one."""

    PATH = '/areas/shared-area/configurations'

    def setUp(self):
        self.c = front('f')
        wait_until(lambda: {'r1', 'r2', 'r_local', 'peer_gateway__real'} <= {
            a['id'] for a in self.c.request('admin', 'GET', '/apps').json()['items']},
            message='the shared area members')

    def test_only_the_named_peer_member_is_asked_and_its_items_are_qualified(self):
        admin = wait_for_ids(self.c, 'admin', self.PATH, lambda ids: any(
            i.startswith('r1') for i in ids) and any(i.startswith('r2') for i in ids))
        self.assertTrue(admin)
        before = peer_calls('/qr2')
        viewer = self.c.request('viewer', 'GET', self.PATH)
        self.assertEqual(viewer.status_code, 200, viewer.text[:400])
        self.assertEqual({i['id'] for i in viewer.json()['items']},
                         {'r1:gain.p', 'peer_gateway__real:gain.p'})
        for granted in ('r1:gain.p', 'peer_gateway__real:gain.p'):
            item = self.c.request('viewer', 'GET', f'{self.PATH}/{granted}')
            self.assertFalse(is_rbac_denied(item), item.text[:200])
        self.assertEqual(peer_calls('/qr2'), before)
        again = peer_calls('/qr2')
        self.assertEqual(self.c.request('admin', 'GET', self.PATH).status_code, 200)
        self.assertGreater(sum(peer_calls('/qr2')), sum(again))


def wait_for_ids(c, role, path, predicate, timeout=40.0):
    def expected():
        response = c.request(role, 'GET', path)
        if response.status_code != 200:
            return None
        ids = {i['id'] for i in response.json()['items']}
        return (ids,) if predicate(ids) else None

    return wait_until(expected, timeout=timeout, interval=1.0,
                      message=f'{role} {path} never held the expected items')[0]


class TestForwardedFaults(unittest.TestCase):
    """Faults of two sources on a peer: the counts follow the shown fault."""

    def test_sources_and_counts_equal_what_the_shown_items_imply(self):
        c = front('f')
        for code, source in (('FAULT_A', '/powertrain/engine/temp_sensor'),
                             ('FAULT_B', '/qcfg/role_probe')):
            subprocess.run(
                ['ros2', 'service', 'call', '/fault_manager/report_fault',
                 'ros2_medkit_msgs/srv/ReportFault',
                 f"{{fault_code: '{code}', event_type: 0, severity: 2, description: 'd', "
                 f"source_id: '{source}'}}"],
                check=True, capture_output=True, timeout=30 * get_time_scale(),
                env={**os.environ, 'ROS_DOMAIN_ID': PEER_DOMAIN})
        path = '/components/vehicle-ecu/faults'

        def both():
            response = c.request('admin', 'GET', path)
            codes = {i['fault_code'] for i in response.json().get('items', [])} \
                if response.status_code == 200 else set()
            return response if {'FAULT_A', 'FAULT_B'} <= codes else None

        response = wait_until(both, timeout=40.0, interval=1.0, message='faults not listed')
        self.assertEqual(response.json()['x-medkit']['app_count'], 2)
        viewer = c.request('viewer', 'GET', path)
        self.assertEqual(viewer.status_code, 200, viewer.text[:300])
        self.assertEqual({i['fault_code'] for i in viewer.json()['items']}, {'FAULT_A'})
        xm = viewer.json()['x-medkit']
        self.assertEqual(xm['app_count'], 1)
        self.assertEqual(xm['aggregation_sources'], ['/powertrain/engine/temp_sensor'])


class TestPeerFaultWithALocalName(unittest.TestCase):
    """A peer fault whose source has the name of a local app is not counted under the local one."""

    def test_the_component_count_is_left_out(self):
        c = front('f')
        subprocess.run(
            ['ros2', 'service', 'call', '/fault_manager/report_fault',
             'ros2_medkit_msgs/srv/ReportFault',
             "{fault_code: 'FAULT_TWIN', event_type: 0, severity: 2, description: 'd', "
             "source_id: '/rl/role_probe'}"],
            check=True, capture_output=True, timeout=30 * get_time_scale(),
            env={**os.environ, 'ROS_DOMAIN_ID': PEER_DOMAIN})
        path = '/areas/shared-area/faults'

        def shown():
            viewer = c.request('viewer', 'GET', path)
            return viewer if viewer.status_code == 200 and viewer.json()['items'] else None

        viewer = wait_until(shown, timeout=40.0, interval=1.0, message='fault not listed')
        self.assertEqual({i['fault_code'] for i in viewer.json()['items']}, {'FAULT_TWIN'})
        self.assertNotIn('component_count', viewer.json()['x-medkit'])
        self.assertNotIn('x-from-peer', viewer.text)


class TestForwardedPluginBodies(unittest.TestCase):
    """A plugin behind a peer: the list metadata names nothing hidden."""

    def setUp(self):
        self.c = front('f')

    def test_list_metadata_keeps_only_what_is_recomputed(self):
        admin = self.c.request('admin', 'GET', '/apps/plugin_ids/data')
        self.assertEqual(admin.status_code, 200, admin.text[:300])
        self.assertIn('note', admin.json()['x-medkit'])
        viewer = self.c.request('viewer', 'GET', '/apps/plugin_ids/data')
        self.assertEqual({i['id'] for i in viewer.json()['items']}, {'alpha'})
        self.assertLessEqual(set(viewer.json().get('x-medkit', {})),
                             {'count', 'total_count', 'peer_dropped_items'})
        self.assertNotIn('beta', viewer.text)


class TestForwardedRelationIds(unittest.TestCase):
    """A peer's ID is judged under the name this gateway gave it, and counts follow the items."""

    def setUp(self):
        self.c = front('f')

    def test_a_collision_aliased_entity_is_named_by_its_alias(self):
        path = '/apps/q_rpm/depends-on'
        self.assertIn('peer_gateway__dup_app',
                      {i['id'] for i in self.c.request('admin', 'GET', '/apps').json()['items']})
        viewer = self.c.request('viewer', 'GET', path)
        self.assertEqual(viewer.status_code, 200, viewer.text[:300])
        listed = {i['id'] for i in viewer.json()['items']}
        self.assertIn('peer_gateway__dup_app', listed)
        self.assertNotIn('dup_app', listed)
        aliased = next(i for i in viewer.json()['items'] if i['id'] == 'peer_gateway__dup_app')
        self.assertTrue(aliased['href'].endswith('/apps/peer_gateway__dup_app'), aliased)
        self.assertEqual(aliased['name'], 'peer_gateway__Subsystem/dup_app')
        for item in viewer.json()['items']:
            href = item['href'][len(API_BASE_PATH):]
            self.assertFalse(is_rbac_denied(self.c.request('viewer', 'GET', href)), item)

    def test_every_count_of_a_forwarded_list_follows_its_items(self):
        for path in ('/apps/q_rpm/depends-on', '/apps/q_temp/data'):
            body = self.c.request('viewer', 'GET', path).json()
            counted = 0
            for key in ('count', 'total_count'):
                if key in body.get('x-medkit', {}):
                    counted += 1
                    self.assertEqual(body['x-medkit'][key], len(body['items']), f'{path} {key}')
            admin = self.c.request('admin', 'GET', path).json()
            self.assertGreater(len(admin['items']), len(body['items']), path)
        relation = self.c.request('admin', 'GET', '/apps/q_rpm/depends-on').json()
        self.assertTrue({'count', 'total_count'} & set(relation.get('x-medkit', {})), relation)


class TestForwardedFunctionDetail(unittest.TestCase):
    """A peer function's detail names only the hosts the role sees, as a local detail does."""

    PATH = '/functions/q_func'

    def test_the_hosts_field_holds_the_hosts_the_role_sees(self):
        c = front('f')
        wait_until(lambda: 'q_func' in listed(c, '/functions'),
                   message='the peer function')
        admin = c.request('admin', 'GET', self.PATH)
        self.assertEqual(admin.status_code, 200, admin.text[:300])
        self.assertIn('q_probe', admin.json()['x-medkit']['hosts'])
        self.assertEqual(c.request('admin', 'GET', '/apps/q_probe').status_code, 200)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/apps/q_probe')))
        viewer = c.request('viewer', 'GET', self.PATH)
        self.assertEqual(viewer.status_code, 200, viewer.text[:300])
        hosts = set(viewer.json()['x-medkit']['hosts'])
        self.assertEqual(hosts, {'q_temp', 'peer_gateway__dup_app'}, viewer.text[:400])
        # The hosts relation list of the same function names the same entities.
        relation = c.request('viewer', 'GET', f'{self.PATH}/hosts')
        self.assertEqual(relation.status_code, 200, relation.text[:300])
        self.assertEqual({i['id'] for i in relation.json()['items']}, hosts)
        for host in hosts:
            self.assertFalse(is_rbac_denied(c.request('viewer', 'GET', f'/apps/{host}')), host)


def named_apps(value, key=None):
    """Return the app IDs an answer names in API addresses and in entity-ID fields."""
    prefix = f'{API_BASE_PATH}/apps/'
    if isinstance(value, dict):
        return [name for k, v in value.items() for name in named_apps(v, k)]
    if isinstance(value, list):
        return [name for v in value for name in named_apps(v, key)]
    if isinstance(value, str) and value.startswith(prefix):
        return [value[len(prefix):].split('/')[0].split('?')[0]]
    if isinstance(value, str) and key in ('entity_id', 'app_id'):
        return [value]
    return []


class TestForwardedAliasedEntity(unittest.TestCase):
    """A forwarded answer about a collision-aliased app names it by this gateway's ID."""

    ALIAS, RAW = 'peer_gateway__dup_app', 'dup_app'

    def setUp(self):
        self.c = front('f')
        wait_until(lambda: self.ALIAS in listed(self.c, '/apps'),
                   message='the aliased app')

    def answers(self, path, peer_path, status):
        """Return (peer's own answer, viewer's answer); both have ``status``."""
        direct = peer_get(peer_path)
        self.assertEqual(direct.status_code, status, direct.text[:300])
        # The peer names the app by its own ID: that is what reaches this gateway.
        self.assertIn(self.RAW, named_apps(direct.json()), direct.text[:300])
        self.assertEqual(self.c.request('admin', 'GET', path).status_code, status)
        viewer = self.c.request('viewer', 'GET', path)
        self.assertEqual(viewer.status_code, status, viewer.text[:300])
        names = named_apps(viewer.json())
        self.assertIn(self.ALIAS, names, viewer.text[:400])
        self.assertNotIn(self.RAW, names, viewer.text[:400])
        return direct.json(), viewer.json()

    def test_the_detail(self):
        peer, body = self.answers(f'/apps/{self.ALIAS}', f'/apps/{self.RAW}', 200)
        self.assertEqual(peer['id'], self.RAW)
        self.assertEqual(body['id'], self.ALIAS)
        self.assertEqual(body['name'], 'peer_gateway__' + peer['name'])
        for cap in body['capabilities']:
            href = cap['href'][len(API_BASE_PATH):]
            self.assertFalse(is_rbac_denied(self.c.request('viewer', 'GET', href)), href)

    def test_a_resource_list(self):
        _, body = self.answers(f'/apps/{self.ALIAS}/data', f'/apps/{self.RAW}/data', 200)
        self.assertEqual(body['x-medkit']['entity_id'], self.ALIAS)

    def test_an_error(self):
        peer, body = self.answers(f'/apps/{self.ALIAS}/operations/nothing',
                                  f'/apps/{self.RAW}/operations/nothing', 404)
        self.assertEqual(body['parameters']['entity_id'], self.ALIAS)
        self.assertEqual(body['message'], peer['message'])

    def test_an_answer_of_a_member_through_an_aggregated_address(self):
        _, body = self.answers(f'/areas/vehicle/configurations/{self.ALIAS}:foo',
                               f'/apps/{self.RAW}/configurations/foo', 404)
        self.assertEqual(body['parameters']['entity_id'], self.ALIAS)

    def test_a_data_value_that_spells_the_peer_address_stays(self):
        topic = '/data/dup/text'
        viewer = None

        def read():
            nonlocal viewer
            viewer = self.c.request('viewer', 'GET', f'/apps/{self.ALIAS}{topic}')
            return viewer.status_code == 200
        wait_until(read, message='a data read of the aliased app')
        direct = peer_get(f'/apps/{self.RAW}{topic}')
        self.assertEqual(direct.status_code, 200, direct.text[:300])
        self.assertEqual(direct.json()['data'], {'data': DUP_TEXT}, direct.text[:300])
        self.assertEqual(direct.json()['x-medkit']['entity_id'], self.RAW)
        body = viewer.json()
        self.assertEqual(body['data'], {'data': DUP_TEXT}, viewer.text[:400])
        self.assertEqual(body['x-medkit']['entity_id'], self.ALIAS, viewer.text[:400])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_p, gw_f, gw_q):
        for proc in (gw_p, gw_f, gw_q):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
