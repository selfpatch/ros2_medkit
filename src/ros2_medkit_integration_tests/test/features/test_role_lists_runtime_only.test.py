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

"""Entity entries on a gateway that discovers from the ROS graph alone.

In ``runtime_only`` an app id is the bare node name, the one component is the host
machine, and there are no areas. A host-component entry covers the apps only while
``discovery.runtime.default_component.enabled`` is true, and an area entry starts
and grants nothing. The gateway logs one warning at startup for each entry that
names a specific app or an area.
"""

import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import get_test_port
from ros2_medkit_test_utils.launch_helpers import create_demo_nodes, create_fault_manager_node
from ros2_medkit_test_utils.role_access import RoleClient
from ros2_medkit_test_utils.role_fixtures import (
    admin_reaches,
    check_rows,
    TREE_MANIFEST,
    write_manifest,
)
from ros2_medkit_test_utils.startup_probe import closed_params, output_so_far, running_gateway

PORT = get_test_port()
HOST_ENABLED = 'discovery.runtime.default_component.enabled'

WARNED_APP = '/apps/rpm_sensor/faults'
WARNED_AREA = '/areas/powertrain'
WILDCARD_AREA = '/areas/*'


@pytest.mark.launch_test
def generate_test_description():
    nodes = create_demo_nodes(['temp_sensor', 'rpm_sensor'])
    return launch.LaunchDescription([
        *nodes, create_fault_manager_node(), launch_testing.actions.ReadyToTest()]), {}


def params(host_enabled, mode=None, **extra):
    values = closed_params(PORT, **extra)
    values[HOST_ENABLED] = host_enabled
    if mode is not None:
        values['discovery.mode'] = mode
    return values


def wait_for_nodes(client):
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        response = client.request('admin', 'GET', '/apps')
        ids = {a['id'] for a in response.json().get('items', [])}
        if {'temp_sensor', 'rpm_sensor'} <= ids:
            return
        time.sleep(0.5)
    raise AssertionError('demo nodes not discovered')


def host_id(client):
    items = client.request('admin', 'GET', '/components').json()['items']
    assert len(items) == 1, items
    return items[0]['id']


def lists_for(host):
    return {
        'auth.roles.viewer.GET': [f'/components/{host}', WARNED_APP, WARNED_AREA, WILDCARD_AREA],
    }


def warnings_for(output, entry):
    quoted = f'entry "{entry}"'
    return [line for line in output.splitlines() if '[WARN]' in line and quoted in line]


class TestRuntimeOnly(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # The host component id is the machine's name; read it from a plain gateway.
        with running_gateway(params(True), PORT):
            c = RoleClient(PORT, prefix='probe')
            wait_for_nodes(c)
            cls.host = host_id(c)

    def _rows(self, host_covers):
        return [
            ('viewer', 'GET', f'/components/{self.host}/data', True),
            ('viewer', 'GET', '/apps/rpm_sensor/faults', True),
            ('viewer', 'GET', '/apps/temp_sensor/data', host_covers),
            ('viewer', 'GET', '/apps/rpm_sensor/data', host_covers),
            ('viewer', 'GET', '/apps/rpm_sensor/operations', host_covers),
            ('viewer', 'GET', '/apps/temp_sensor/faults', host_covers),
            ('viewer', 'GET', '/apps', False),
            ('viewer', 'GET', '/functions/powertrain', False),
            ('viewer', 'GET', '/faults', False),
            ('operator', 'GET', '/apps/temp_sensor/data', True),
        ]

    def test_host_entry_covers_the_apps_while_the_host_component_exists(self):
        with running_gateway(params(True, **lists_for(self.host)), PORT) as process:
            c = RoleClient(PORT, prefix='probe')
            wait_for_nodes(c)
            allowed, refused = check_rows(self, c, self._rows(True))
            self.assertGreater(allowed, 4)
            self.assertGreater(refused, 2)
            output = output_so_far(process)
        self.assertEqual(len(warnings_for(output, WARNED_APP)), 1, output)
        self.assertEqual(len(warnings_for(output, WARNED_AREA)), 1, output)
        self.assertEqual(len(warnings_for(output, WILDCARD_AREA)), 1, output)
        self.assertEqual(len(warnings_for(output, f'/components/{self.host}')), 0, output)

    def test_without_the_host_component_the_entry_covers_nothing(self):
        with running_gateway(params(False, **lists_for(self.host)), PORT) as process:
            c = RoleClient(PORT, prefix='probe')
            wait_for_nodes(c)
            self.assertEqual(c.request('admin', 'GET', '/components').json()['items'], [])
            rows = [
                ('viewer', 'GET', '/apps/rpm_sensor/faults', True),
                ('viewer', 'GET', '/apps/rpm_sensor/data', False),
                ('viewer', 'GET', '/apps/temp_sensor/data', False),
                ('viewer', 'GET', '/apps/temp_sensor/faults', False),
                ('viewer', 'GET', '/apps/rpm_sensor/operations', False),
            ]
            allowed, refused = check_rows(self, c, rows)
            self.assertGreater(allowed, 0)
            self.assertGreater(refused, 3)
            # The entry names a component that does not exist: no component answers.
            response = c.request('viewer', 'GET', f'/components/{self.host}')
            self.assertEqual(response.status_code, 404)
            output = output_so_far(process)
        self.assertEqual(len(warnings_for(output, WARNED_APP)), 1, output)

    def test_an_area_entry_grants_nothing(self):
        lists = {'auth.roles.viewer.GET': [WARNED_AREA, '/faults']}
        with running_gateway(params(True, **lists), PORT):
            c = RoleClient(PORT, prefix='probe')
            wait_for_nodes(c)
            self.assertEqual(c.request('admin', 'GET', '/areas').json()['items'], [])
            admin_reaches(c, 'GET', '/apps/temp_sensor/data')
            rows = [
                ('viewer', 'GET', '/apps/temp_sensor/data', False),
                ('viewer', 'GET', f'/components/{self.host}/data', False),
                ('viewer', 'GET', '/functions/powertrain/data', False),
                ('viewer', 'GET', '/faults', True),
            ]
            allowed, refused = check_rows(self, c, rows)
            self.assertGreater(allowed, 0)
            self.assertGreater(refused, 2)

    def test_other_discovery_modes_do_not_warn(self):
        lists = {'auth.roles.viewer.GET': [WARNED_APP, WARNED_AREA, '/faults']}
        for mode in ('hybrid', 'manifest_only'):
            extra = dict(lists)
            extra['discovery.manifest_path'] = write_manifest(TREE_MANIFEST)
            extra['discovery.manifest_strict_validation'] = False
            with self.subTest(mode=mode):
                with running_gateway(params(True, mode=mode, **extra), PORT) as process:
                    output = output_so_far(process)
                self.assertEqual(warnings_for(output, WARNED_APP), [], output)
                self.assertEqual(warnings_for(output, WARNED_AREA), [], output)
