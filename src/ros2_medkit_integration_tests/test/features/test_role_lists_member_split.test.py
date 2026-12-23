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

"""A role list reads ``<member>:<item>`` as the family's handler does.

Component ``solo`` hosts one app, ``a-solo``, on a probe node with a parameter named
``gain`` and one named ``solo:gain``. The configuration handler reads ``solo:gain`` on
``solo`` as that parameter's own name, because ``solo`` is the entity and not a member.
The operation handler splits every ID of an aggregated component at its first colon, the
component's own ID included.
"""

import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port
from ros2_medkit_test_utils.launch_helpers import create_gateway_node
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT = get_test_port()

MANIFEST = write_manifest("""\
manifest_version: "1.0"
metadata:
  name: "member-split"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
components:
  - id: solo
    name: "solo"
apps:
  - id: a-solo
    name: "a-solo"
    is_located_on: solo
    ros_binding: {node_name: role_probe, namespace: /solo}
""")

CONFIGS = '/components/solo/configurations'
OPERATIONS = '/components/solo/operations'

LISTS = {
    ('viewer', 'GET'): [
        f'{CONFIGS}/gain',
        f'{OPERATIONS}/probe_ping',
        f'{OPERATIONS}/a-*',
    ],
    ('operator', 'GET'): [f'{CONFIGS}/solo:gain'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}


@pytest.mark.launch_test
def generate_test_description():
    gateway = create_gateway_node(
        port=PORT, name='ms_gw',
        extra_params=gateway_params(
            LISTS, prefix='ms',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': MANIFEST}))
    probe = launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='role_probe', namespace='/solo', output='screen',
        parameters=[{'extra_params': ['gain', 'solo:gain']}])
    return launch.LaunchDescription([
        gateway,
        probe,
        launch_testing.actions.ReadyToTest(),
    ]), {'gw': gateway}


_state = {}


def gateway():
    if 'c' not in _state:
        c = RoleClient(PORT, prefix='ms')
        c.wait_for_discovery(required_apps={'a-solo'})

        def listed():
            response = c.request('admin', 'GET', OPERATIONS)
            return response.ok and {'probe_ping', 'probe_param_calls'} <= {
                i['id'] for i in response.json().get('items', [])}

        wait_until(listed, timeout=60.0, interval=0.5, message='operations of solo not listed')
        _state['c'] = c
    return _state['c']


class TestConfigurationOwnId(unittest.TestCase):
    """``solo:gain`` on ``solo`` is a parameter of that name, not ``gain`` of a member."""

    def setUp(self):
        self.c = gateway()

    def value(self, role, param_id):
        response = self.c.request(role, 'GET', f'{CONFIGS}/{param_id}')
        self.assertEqual(response.status_code, 200, f'{role} {param_id}: {response.text[:300]}')
        return response.json()['data']

    def test_admin_reads_two_parameters(self):
        self.assertEqual(self.value('admin', 'gain'), 'gain')
        self.assertEqual(self.value('admin', 'solo:gain'), 'solo:gain')
        self.assertEqual(self.value('admin', 'a-solo:gain'), 'gain')

    def test_a_grant_on_gain_does_not_open_the_parameter_named_solo_gain(self):
        self.assertEqual(self.value('viewer', 'gain'), 'gain')
        self.assertEqual(self.value('viewer', 'a-solo:gain'), 'gain')
        response = self.c.request('viewer', 'GET', f'{CONFIGS}/solo:gain')
        self.assertTrue(is_rbac_denied(response), f'{response.status_code} {response.text[:300]}')

    def test_a_grant_on_the_literal_name_opens_it(self):
        self.assertEqual(self.value('operator', 'solo:gain'), 'solo:gain')


class TestOperationSplit(unittest.TestCase):
    """The operation handler splits every ID of ``solo`` at its first colon."""

    def setUp(self):
        self.c = gateway()

    def test_the_component_own_id_is_a_member_half(self):
        member = self.c.request('admin', 'GET', f'{OPERATIONS}/a-solo:probe_ping')
        self.assertEqual(member.status_code, 200, member.text[:300])
        # The handler reads it as `probe_ping` owned by `solo`, which owns none.
        admin = self.c.request('admin', 'GET', f'{OPERATIONS}/solo:probe_ping')
        self.assertEqual(admin.status_code, 404, admin.text[:300])
        viewer = self.c.request('viewer', 'GET', f'{OPERATIONS}/solo:probe_ping')
        self.assertFalse(is_rbac_denied(viewer), viewer.text[:300])
        self.assertEqual(viewer.status_code, 404, viewer.text[:300])

    def test_an_entry_without_a_member_half_matches_the_item_half(self):
        path = f'{OPERATIONS}/a-solo:probe_param_calls'
        self.assertEqual(self.c.request('admin', 'GET', path).status_code, 200)
        response = self.c.request('viewer', 'GET', path)
        self.assertTrue(is_rbac_denied(response), f'{response.status_code} {response.text[:300]}')
        allowed = self.c.request('viewer', 'GET', f'{OPERATIONS}/a-solo:probe_ping')
        self.assertEqual(allowed.status_code, 200, allowed.text[:300])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=gw)
