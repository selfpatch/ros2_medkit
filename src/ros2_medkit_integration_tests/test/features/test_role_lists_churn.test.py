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

"""Entities that appear and vanish while the gateway runs.

Every step sends the same request before the change, after it and after the entity is
gone, as admin and as a narrowed viewer. A new entity is closed until an entry
matches it, and open from the first request after it appears when one does. In the
second gateway pair a peer's app collides with a local id, so the remote id changes;
the entry names an id, and each id gets what its own owner serves.
"""

import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import (
    start_demo_node,
    stop_process,
    TREE_APPS,
    TREE_AREAS,
    TREE_MANIFEST,
    write_manifest,
)

PORT_G = get_test_port(0)
PORT_P = get_test_port(1)
PORT_Q = get_test_port(2)
PEER_DOMAIN = str(get_test_domain_id(1))

MANIFEST = write_manifest(
    TREE_MANIFEST.replace('unmanifested_nodes: warn', 'unmanifested_nodes: include_as_orphan'))

# The viewer reads the plant area and every app whose id starts with `granted_`.
LISTS_G = {('viewer', 'GET'): ['/areas/plant', '/apps/granted_*']}
# The viewer reads one app id; the peer prefix of a collision is another id.
LISTS_P = {('viewer', 'GET'): ['/apps/shared', '/faults']}

PROBE = 'demo_role_probe_node'
TEMP = 'demo_engine_temp_sensor'


@pytest.mark.launch_test
def generate_test_description():
    gateway_g = create_gateway_node(
        port=PORT_G, name='ch_g',
        extra_params=gateway_params(
            LISTS_G, prefix='ch_g',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': MANIFEST}))
    gateway_p = create_gateway_node(
        port=PORT_P, name='ch_p',
        extra_params=gateway_params(
            LISTS_P, prefix='ch_p',
            extra={
                'discovery.mode': 'runtime_only',
                'aggregation.enabled': True,
                'aggregation.timeout_ms': 5000,
                'aggregation.announce': False,
                'aggregation.discover': False,
                'aggregation.peer_urls': [f'http://localhost:{PORT_Q}'],
                'aggregation.peer_names': ['peer_gateway'],
            }))
    gateway_q = create_gateway_node(
        name='ch_q', port=PORT_Q, extra_env={'ROS_DOMAIN_ID': PEER_DOMAIN})
    nodes = create_demo_nodes(['rpm_sensor', 'calibration'])
    return launch.LaunchDescription([
        gateway_g, gateway_p, gateway_q,
        launch.actions.TimerAction(period=2.0, actions=[*nodes, create_fault_manager_node()]),
        launch_testing.actions.ReadyToTest(),
    ]), {'gw_g': gateway_g, 'gw_p': gateway_p, 'gw_q': gateway_q}


_clients = {}


def client(name, port):
    if name not in _clients:
        _clients[name] = RoleClient(port, prefix=name, fixture=name)
    return _clients[name]


def wait_for(condition, what, timeout=45.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.5)
    raise AssertionError(f'{what} not seen within {timeout}s')


def app_ids(c):
    response = c.request('admin', 'GET', '/apps')
    return {a['id'] for a in response.json().get('items', [])} if response.ok else set()


def topics(response):
    return {i['id'] for i in response.json().get('items', [])} if response.ok else set()


class TestGateway:
    """Phases of one address on one gateway."""

    def setUp(self):
        self.c = client('ch_g', PORT_G)
        self.c.wait_for_discovery(required_apps=TREE_APPS, required_areas=TREE_AREAS)
        self.nodes = []

    def tearDown(self):
        for node in self.nodes:
            stop_process(node)

    def start(self, executable, name, namespace, env=None):
        node = start_demo_node(executable, name, namespace, env)
        self.nodes.append(node)
        return node

    def stop(self, node):
        stop_process(node)
        self.nodes.remove(node)


class TestUndeclaredNodeInHybrid(TestGateway, unittest.TestCase):

    def test_a_node_no_entry_matches_stays_closed_before_after_and_gone(self):
        c, path = self.c, '/apps/other_node/data'
        self.assertEqual(c.request('admin', 'GET', path).status_code, 404)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)))
        node = self.start(PROBE, 'other_node', '/late')
        wait_for(lambda: 'other_node' in app_ids(c), 'other_node as an app')
        self.assertEqual(c.request('admin', 'GET', path).status_code, 200)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)))
        self.stop(node)
        wait_for(lambda: 'other_node' not in app_ids(c), 'other_node gone')
        self.assertEqual(c.request('admin', 'GET', path).status_code, 404)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)))

    def test_a_node_an_entry_matches_is_open_from_the_first_request_after_it_appears(self):
        c, path = self.c, '/apps/granted_node/data'
        before = c.request('viewer', 'GET', path)
        self.assertEqual(c.request('admin', 'GET', path).status_code, 404)
        self.assertFalse(is_rbac_denied(before))
        self.assertEqual(before.status_code, 404)
        node = self.start(PROBE, 'granted_node', '/late')
        wait_for(lambda: 'granted_node' in app_ids(c), 'granted_node as an app')
        after = c.request('viewer', 'GET', path)
        self.assertFalse(is_rbac_denied(after))
        self.assertEqual(after.status_code, 200)
        wait_for(lambda: '/late/battery' in topics(c.request('viewer', 'GET', path)),
                 'granted_node data')
        self.stop(node)
        wait_for(lambda: 'granted_node' not in app_ids(c), 'granted_node gone')
        gone = c.request('viewer', 'GET', path)
        self.assertFalse(is_rbac_denied(gone))
        self.assertEqual(gone.status_code, 404)


class TestDeclaredAppComesOnline(TestGateway, unittest.TestCase):

    def test_an_app_under_a_granted_area_is_covered_offline_and_online(self):
        c = self.c
        inside, outside = '/apps/a-temp/data', '/apps/a-probe/data'
        for path, allowed in ((inside, True), (outside, False)):
            self.assertEqual(c.request('admin', 'GET', path).status_code, 200)
            self.assertEqual(is_rbac_denied(c.request('viewer', 'GET', path)), not allowed)
        temp = self.start(TEMP, 'temp_sensor', '/powertrain/engine')
        probe = self.start(PROBE, 'role_probe', '/probe')
        wait_for(lambda: '/powertrain/engine/temperature' in topics(
            c.request('admin', 'GET', inside)), 'a-temp online')
        wait_for(lambda: '/probe/battery' in topics(c.request('admin', 'GET', outside)),
                 'a-probe online')
        online = c.request('viewer', 'GET', inside)
        self.assertEqual(online.status_code, 200)
        self.assertIn('/powertrain/engine/temperature', topics(online))
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', outside)))
        self.stop(temp)
        self.stop(probe)
        wait_for(lambda: not topics(c.request('admin', 'GET', inside)), 'a-temp offline')
        self.assertEqual(c.request('viewer', 'GET', inside).status_code, 200)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', outside)))


class TestPeerIdCollision(unittest.TestCase):
    """A peer's app and a local app with one id: the remote id changes while both exist."""

    SHARED = '/apps/shared/data'
    RENAMED = '/apps/peer_gateway__shared/data'

    def setUp(self):
        self.c = client('ch_p', PORT_P)
        wait_for(lambda: self.c.request('admin', 'GET', '/health').ok, 'gateway P')
        self.nodes = []

    def tearDown(self):
        for node in self.nodes:
            stop_process(node)

    def read(self, role, path):
        response = self.c.request(role, 'GET', path)
        return is_rbac_denied(response), response.status_code, topics(response)

    def test_each_id_gets_what_its_owner_serves_at_each_step(self):
        c = self.c
        # Nothing named `shared` anywhere: the entry names an id with no entity.
        self.assertEqual(self.read('admin', self.SHARED)[1], 404)
        self.assertEqual(self.read('viewer', self.SHARED)[:2], (False, 404))
        self.assertEqual(self.read('viewer', self.RENAMED)[:2], (True, 403))

        # The peer runs the only `shared`: it keeps the plain id and the entry opens it.
        remote = start_demo_node(TEMP, 'shared', '/remote', {'ROS_DOMAIN_ID': PEER_DOMAIN})
        self.nodes.append(remote)
        wait_for(lambda: '/remote/temperature' in self.read('admin', self.SHARED)[2],
                 'the peer app as shared')
        self.assertNotIn('peer_gateway__shared', app_ids(c))
        denied, status, listed = self.read('viewer', self.SHARED)
        self.assertEqual((denied, status), (False, 200))
        self.assertEqual(listed, self.read('admin', self.SHARED)[2])
        self.assertEqual(self.read('viewer', self.RENAMED)[:2], (True, 403))

        # A local `shared` appears: the remote one is renamed. The entry is about the id.
        local = start_demo_node(PROBE, 'shared', '/local')
        self.nodes.append(local)
        wait_for(lambda: 'peer_gateway__shared' in app_ids(c), 'the renamed peer app')
        wait_for(lambda: '/local/battery' in self.read('admin', self.SHARED)[2],
                 'the local app as shared')
        denied, status, listed = self.read('viewer', self.SHARED)
        self.assertEqual((denied, status), (False, 200))
        self.assertIn('/local/battery', listed)
        self.assertNotIn('/remote/temperature', listed)
        self.assertIn('/remote/temperature', self.read('admin', self.RENAMED)[2])
        self.assertEqual(self.read('viewer', self.RENAMED)[:2], (True, 403))

        # The local app goes away: the remote one gets its plain id back.
        stop_process(local)
        self.nodes.remove(local)
        wait_for(lambda: 'peer_gateway__shared' not in app_ids(c), 'the rename undone')
        wait_for(lambda: '/remote/temperature' in self.read('admin', self.SHARED)[2],
                 'the peer app as shared again')
        denied, status, listed = self.read('viewer', self.SHARED)
        self.assertEqual((denied, status), (False, 200))
        self.assertIn('/remote/temperature', listed)
        self.assertEqual(self.read('viewer', self.RENAMED)[:2], (True, 403))

        # The peer's app goes away too.
        stop_process(remote)
        self.nodes.remove(remote)
        wait_for(lambda: 'shared' not in app_ids(c), 'shared gone')
        self.assertEqual(self.read('viewer', self.SHARED)[:2], (False, 404))
        self.assertEqual(self.read('viewer', self.RENAMED)[:2], (True, 403))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_g, gw_p, gw_q):
        for proc in (gw_g, gw_p, gw_q):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
