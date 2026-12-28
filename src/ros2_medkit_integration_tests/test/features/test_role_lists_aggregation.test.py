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

import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import write_manifest

PORT_P = get_test_port(0)
PORT_Q = get_test_port(1)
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
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: vehicle
apps:
  - id: p_probe
    name: "Local probe"
    is_located_on: vehicle-ecu
    ros_binding: {node_name: role_probe, namespace: /probe}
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
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: vehicle
  - id: other-ecu
    name: "Other ECU"
    area: vehicle
apps:
  - id: q_temp
    name: "Peer temperature"
    is_located_on: vehicle-ecu
    ros_binding: {node_name: temp_sensor, namespace: /powertrain/engine}
  - id: q_rpm
    name: "Peer RPM"
    is_located_on: other-ecu
    ros_binding: {node_name: rpm_sensor, namespace: /powertrain/engine}
  - id: q_probe
    name: "Peer probe"
    is_located_on: other-ecu
    ros_binding: {node_name: role_probe, namespace: /probe}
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

OWN = '/powertrain/engine/temperature'
FOREIGN = '/powertrain/engine/rpm'
INT32 = {'type': 'std_msgs/msg/Int32', 'data': {'data': 3}}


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
    gateway_q = create_gateway_node(
        name='ag_q', port=PORT_Q, extra_env=peer_env,
        extra_params={'discovery.mode': 'hybrid', 'discovery.manifest_path': Q_MANIFEST})
    local = create_demo_nodes(['role_probe'])
    remote = create_demo_nodes(['temp_sensor', 'rpm_sensor', 'role_probe'], extra_env=peer_env)
    return launch.LaunchDescription([
        gateway_p, gateway_q,
        launch.actions.TimerAction(
            period=2.0, actions=[*local, *remote, create_fault_manager_node()]),
        launch_testing.actions.ReadyToTest(),
    ]), {'gw_p': gateway_p, 'gw_q': gateway_q}


_state = {}


def front():
    if 'client' not in _state:
        c = RoleClient(PORT_P, prefix='ag_p', fixture='ag_p')
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            try:
                apps = c.request('admin', 'GET', '/apps')
                ids = {a['id'] for a in apps.json().get('items', [])} if apps.ok else set()
                if {'p_probe', 'q_temp', 'q_rpm', 'q_probe'} <= ids and \
                        OWN in listed(c, '/apps/q_temp/data') and \
                        '/probe/battery' in listed(c, '/apps/p_probe/data') and \
                        OWN in listed(c, '/components/vehicle-ecu/data'):
                    break
            except requests.RequestException:
                pass
            time.sleep(1.0)
        else:
            raise AssertionError('merged tree not complete')
        _state['client'] = c
    return _state['client']


def listed(c, path):
    response = c.request('admin', 'GET', path)
    return {i['id'] for i in response.json().get('items', [])} if response.ok else set()


def wait_until(condition, what, timeout=30.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.25)
    raise AssertionError(f'{what} not seen within {timeout}s')


def peer_get(path):
    return requests.get(f'{PEER_URL}{path}', timeout=15)


def peer_publishers(topic):
    """Return how many publishers the peer's own graph shows for ``topic``."""
    response = peer_get(f'/apps/q_temp/data{topic}')
    assert response.status_code == 200, response.text
    return response.json()['x-medkit'].get('publisher_count', 0)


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
        wait_until(lambda: self.peer_value() != before, 'the allowed write on the peer')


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
                   'the allowed write on the peer')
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


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_p, gw_q):
        for proc in (gw_p, gw_q):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
