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

"""What ``auth.hide_inaccessible`` leaves as it is, shown with names outside the role's view.

References to other entities (``depends-on``, ``is-located-on``), a fault's
``reporting_sources``, the entity hint of a global fault stream frame and the lifecycle
action links of a ``status`` answer keep naming what the role is refused. Each name is shown
outside the view first: admin reads it and RBAC refuses the role on it.
"""

import json
import os
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_port,
    get_time_scale,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, reached, RoleClient
from ros2_medkit_test_utils.role_fixtures import TREE_MANIFEST, TREE_NODES, write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT = get_test_port(0)

# The tree of the role-list tests, with a-calib depending on a-rpm.
MANIFEST = write_manifest(TREE_MANIFEST.replace(
    '    is_located_on: both\n', '    is_located_on: both\n    depends_on: [a-rpm]\n'))

# The viewer reads the global fault list, the whole a-calib, the whole plugin_orphan, whose
# parent component exists nowhere, and the faults of shelf, whose apps it does not see. The
# operator also reads the status of plugin_ids.
LISTS = {
    ('viewer', 'GET'): ['/faults', '/apps/a-calib', '/apps/plugin_orphan',
                        '/components/shelf/faults'],
    ('operator', 'GET'): ['/apps/plugin_ids/status'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}

RPM_NODE = '/powertrain/engine/rpm_sensor'
# The nodes of a-temp and a-mon, the two apps on shelf.
SHELF_NODES = {'/powertrain/engine/temp_sensor', '/powertrain/engine/temp_monitor'}
TRANSITIONS = {'start', 'restart', 'force-restart', 'shutdown', 'force-shutdown'}


def plugin_path():
    return os.path.join(get_package_prefix('ros2_medkit_integration_tests'), 'lib',
                        'ros2_medkit_integration_tests', 'liblist_test_plugin.so')


@pytest.mark.launch_test
def generate_test_description():
    gateway = create_gateway_node(
        port=PORT, name='hu_gw',
        extra_env={'LIST_TEST_PLUGIN_ORPHAN_ENTITY': '1', 'LIST_TEST_PLUGIN_LIFECYCLE': '1'},
        extra_params=gateway_params(
            LISTS, prefix='hu_gw',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': MANIFEST,
                   'auth.hide_inaccessible': True,
                   'plugins': ['list_test'], 'plugins.list_test.path': plugin_path()}))
    return launch.LaunchDescription([
        gateway,
        *create_demo_nodes(TREE_NODES), create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), {'gw': gateway}


_client = []


def client():
    if not _client:
        c = RoleClient(PORT, prefix='hu_gw')
        c.wait_for_discovery(required_apps={'a-calib', 'a-rpm', 'plugin_ids', 'plugin_orphan'})
        _client.append(c)
    return _client[0]


def report_fault(code, source):
    subprocess.run(
        ['ros2', 'service', 'call', '/fault_manager/report_fault',
         'ros2_medkit_msgs/srv/ReportFault',
         f"{{fault_code: '{code}', event_type: 0, severity: 2, description: 'd', "
         f"source_id: '{source}'}}"],
        check=True, capture_output=True, timeout=60 * get_time_scale())


def rel(href):
    assert href.startswith(API_BASE_PATH), href
    return href[len(API_BASE_PATH):]


class TestWhatTheFlagLeaves(unittest.TestCase):

    def setUp(self):
        self.c = client()

    def outside(self, role, path, admin_status=200):
        """Assert admin gets ``admin_status`` on ``path`` and RBAC refuses ``role`` on it."""
        self.assertEqual(self.c.request('admin', 'GET', path).status_code, admin_status, path)
        self.assertTrue(is_rbac_denied(self.c.request(role, 'GET', path)), path)

    def body(self, role, path):
        response = self.c.request(role, 'GET', path)
        self.assertEqual(response.status_code, 200, f'{role} {path}: {response.text[:200]}')
        return response.json()

    def ids(self, role, path):
        return {i['id'] for i in self.body(role, path)['items']}

    def wait_for(self, predicate, what):
        return wait_until(predicate, timeout=60.0, interval=0.5, message=f'{what} did not happen')

    def test_depends_on_names_a_dependency_outside_the_view(self):
        self.outside('viewer', '/apps/a-rpm')
        hidden = f'{API_BASE_PATH}/apps/a-rpm'
        for role in ('admin', 'viewer'):
            with self.subTest(role=role):
                self.assertEqual(self.body(role, '/apps/a-calib')['_links']['depends-on'],
                                 [hidden])
        # The relation list behind the same reference is filtered.
        self.assertEqual(self.ids('admin', '/apps/a-calib/depends-on'), {'a-rpm'})
        self.assertEqual(self.ids('viewer', '/apps/a-calib/depends-on'), set())

    def test_is_located_on_names_a_component_outside_the_view(self):
        self.outside('viewer', '/components/list_plugin_ghost', admin_status=404)
        hidden = f'{API_BASE_PATH}/components/list_plugin_ghost'
        for role in ('admin', 'viewer'):
            body = self.body(role, '/apps/plugin_orphan')
            with self.subTest(role=role):
                self.assertEqual(body['is-located-on'], hidden)
                self.assertEqual(body['_links']['is-located-on'], hidden)

    def test_a_fault_names_reporting_sources_outside_the_view(self):
        code = 'HU_SHARED_FAULT'
        for app in ('a-temp', 'a-mon'):
            self.outside('viewer', f'/apps/{app}')
        for node in sorted(SHELF_NODES):
            report_fault(code, node)
        path = f'/components/shelf/faults/{code}'
        last = []

        def both_sources():
            response = self.c.request('admin', 'GET', path)
            last[:] = [response.status_code, response.text[:600]]
            if response.status_code != 200:
                return None
            sources = response.json().get('x-medkit', {}).get('reporting_sources', [])
            return response.json() if SHELF_NODES <= set(sources) else None

        try:
            admin = self.wait_for(both_sources, 'the fault held by both sources')
        except AssertionError as error:
            raise AssertionError(f'{error}: last admin answer {last}')
        viewer = self.body('viewer', path)
        self.assertEqual(sorted(viewer['x-medkit']['reporting_sources']),
                         sorted(admin['x-medkit']['reporting_sources']))
        item = next(i for i in self.body('viewer', '/components/shelf/faults')['items']
                    if i['fault_code'] == code)
        self.assertTrue(SHELF_NODES <= set(item['reporting_sources']), item)

    def test_the_global_fault_stream_names_a_reporter_outside_the_view(self):
        code = 'HU_STREAM_FAULT'
        self.outside('viewer', '/apps/a-rpm')
        frame = None
        deadline = time.monotonic() + 60 * get_time_scale()
        with requests.get(f'{self.c.base}/faults/stream', headers=self.c.headers('viewer'),
                          stream=True, timeout=(5, 30 * get_time_scale())) as stream:
            self.assertEqual(stream.status_code, 200)
            report_fault(code, RPM_NODE)
            for line in stream.iter_lines(decode_unicode=True):
                if line and line.startswith('data: '):
                    event = json.loads(line[len('data: '):])
                    if event.get('fault', {}).get('fault_code') == code:
                        frame = event
                        break
                if time.monotonic() > deadline:
                    break
        self.assertIsNotNone(frame, 'no frame for the reported fault')
        self.assertEqual(frame['x-medkit'], {'entity_type': 'apps', 'entity_id': 'a-rpm'})

    def test_lifecycle_links_name_transitions_the_role_may_not_call(self):
        path = '/apps/plugin_ids/status'
        admin = self.body('admin', path)
        links = {k: v for k, v in admin.items() if k != 'status'}
        self.assertEqual(set(links), TRANSITIONS)
        self.assertEqual(self.body('operator', path), admin)
        for href in links.values():
            with self.subTest(href=href):
                as_admin = self.c.request('admin', 'PUT', rel(href))
                self.assertTrue(reached(as_admin) and not is_rbac_denied(as_admin),
                                as_admin.status_code)
                self.assertTrue(is_rbac_denied(self.c.request('operator', 'PUT', rel(href))))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=gw)
