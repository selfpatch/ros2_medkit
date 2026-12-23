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

"""Keep a hidden entity out of the answers about a fault it shares with a visible one.

The operator sees only ``owner-a``; the configurator sees ``owner-b`` too. Both apps report
one record, and admin locks ``owner-b``.
"""

import subprocess
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port, get_time_scale
from ros2_medkit_test_utils.launch_helpers import create_fault_manager_node, create_gateway_node
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT = get_test_port(0)
SEEN, HIDDEN = 'owner-a', 'owner-b'
MANIFEST = write_manifest("""
manifest_version: "1.0"
metadata:
  name: "shared-faults"
  version: "1.0.0"
components:
  - id: hub
    name: "Hub"
apps:
""" + ''.join(f'  - id: {app}\n    name: "{app}"\n    external: true\n    is_located_on: hub\n'
              for app in (SEEN, HIDDEN)))
LISTS = {
    ('viewer', 'GET'): ['/faults'],
    ('operator', 'GET'): [f'/apps/{SEEN}'],
    ('operator', 'DELETE'): [f'/apps/{SEEN}/faults/*'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('configurator', 'GET'): [f'/apps/{HIDDEN}'],
    ('configurator', 'POST'): [''],
    ('configurator', 'PUT'): [''],
    ('configurator', 'DELETE'): [''],
}


@pytest.mark.launch_test
def generate_test_description():
    gateway = create_gateway_node(
        port=PORT, name='hide_shared',
        extra_params=gateway_params(LISTS, prefix='hide_shared', extra={
            'discovery.manifest_path': MANIFEST,
            'auth.hide_inaccessible': True,
            'locking.enabled': True}))
    return launch.LaunchDescription([
        gateway, create_fault_manager_node(), launch_testing.actions.ReadyToTest(),
    ]), {'gateway': gateway}


def report(code, source):
    subprocess.run(
        ['ros2', 'service', 'call', '/fault_manager/report_fault',
         'ros2_medkit_msgs/srv/ReportFault',
         f"{{fault_code: '{code}', event_type: 0, severity: 2, description: 'd',"
         f" source_id: '{source}'}}"],
        check=True, capture_output=True, timeout=30 * get_time_scale())


class TestSharedFaults(unittest.TestCase):

    def setUp(self):
        self.c = RoleClient(PORT, prefix='hide_shared')
        self.addCleanup(self.c.close)
        self.c.wait_for_discovery(required_apps=(SEEN, HIDDEN))

    def raise_fault(self, code, sources):
        for source in sources:
            report(code, source)

        def one_record():
            items = self.c.request('admin', 'GET', '/faults?status=all').json().get('items', [])
            return [sorted(i['reporting_sources']) for i in items
                    if i['fault_code'] == code] == [sorted(sources)]

        wait_until(one_record, timeout=30.0, message=f'{code} of {sources} is not one record')

    def test_a_lock_on_a_hidden_holder_refuses_without_naming_it(self):
        self.raise_fault('SHARED', [SEEN, HIDDEN])
        self.assertTrue(is_rbac_denied(self.c.request('operator', 'GET', f'/apps/{HIDDEN}')))
        lock = self.c.request('admin', 'POST', f'/apps/{HIDDEN}/locks',
                              json={'lock_expiration': 300}, headers={'X-Client-Id': 'locker'})
        self.assertEqual(lock.status_code, 201, lock.text)
        lock_id = lock.json()['id']
        path = f'/apps/{SEEN}/faults/SHARED'
        clearer = {'X-Client-Id': 'clearer'}

        # A role that sees the holder is told which entity is locked.
        for role in ('admin', 'configurator'):
            named = self.c.request(role, 'DELETE', path, headers=clearer)
            self.assertEqual(named.status_code, 409, named.text)
            self.assertEqual(named.json()['parameters']['entity_id'], HIDDEN, role)

        refused = self.c.request('operator', 'DELETE', path, headers=clearer)
        self.assertEqual(refused.status_code, 409, refused.text)
        self.assertEqual(refused.json()['error_code'], named.json()['error_code'])
        for secret in (HIDDEN, lock_id):
            self.assertNotIn(secret, refused.text)

        unlocked = self.c.request('admin', 'DELETE', f'/apps/{HIDDEN}/locks/{lock_id}',
                                  headers={'X-Client-Id': 'locker'})
        self.assertEqual(unlocked.status_code, 204, unlocked.text)
        cleared = self.c.request('operator', 'DELETE', path, headers=clearer)
        self.assertEqual(cleared.status_code, 204, cleared.text)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gateway):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=gateway)
