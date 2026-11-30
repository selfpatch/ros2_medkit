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

"""Locks over an id an App and a Component share: faults, and an App that left.

Hybrid discovery. The manifest declares the external Components ``ext_unit``,
``ghost``, ``shade`` and ``wraith``. The test data provider plugin introspects
an external App ``ext_unit`` on its own Component ``test_plc``: the App and the
Component of one id are unrelated, and both claim a fault reported under the
bare id. The test creates the ROS nodes ``ghost``, ``shade`` and ``wraith``,
served as runtime Apps of those ids, and destroys them.

- A ``faults`` lock on either entity of an id blocks a clear of the fault by
  other clients through both.
- A ``bulk-data`` lock on an App keeps guarding the files of its id after the
  App left discovery, until the lock expires.
- The lock of an App that left is listed, extended and released through the
  lock routes of the Component that still holds its id. While the App holds
  the id, its lock is not the Component's.
- A ``faults`` lock on Component x keeps the server-wide ``DELETE /faults`` of
  other clients off a fault App x reported.
"""

import os
import shutil
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch_testing
import rclpy
import requests
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

EXT = 'ext_unit'
GHOST = 'ghost'
SHADE = 'shade'
WRAITH = 'wraith'
NODE_NAMESPACE = '/transient'

MANIFEST = """
manifest_version: "1.0"
metadata:
  name: "shared-id-locks"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
  inherit_runtime_resources: true
areas:
  - id: cell
    name: "Cell"
    namespace: /cell
components:
  - id: ext_unit
    name: "External unit"
    area: cell
    external: true
  - id: ghost
    name: "Ghost housing"
    area: cell
    external: true
  - id: shade
    name: "Shade housing"
    area: cell
    external: true
  - id: wraith
    name: "Wraith housing"
    area: cell
    external: true
"""

WORKDIR = tempfile.mkdtemp(prefix='medkit_shared_id_locks_')
MANIFEST_PATH = os.path.join(WORKDIR, 'manifest.yaml')
with open(MANIFEST_PATH, 'w', encoding='utf-8') as manifest_file:
    manifest_file.write(MANIFEST)


def _plugin_path(so_name):
    prefix = get_package_prefix('ros2_medkit_gateway')
    return os.path.join(prefix, 'lib', 'ros2_medkit_gateway', so_name)


def _error_code(response):
    try:
        return response.json().get('error_code')
    except ValueError:
        return None


def generate_test_description():
    return create_test_launch(
        demo_nodes=[],
        fault_manager=True,
        fault_manager_params={'confirmation_threshold': -2},
        gateway_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': MANIFEST_PATH,
            'discovery.manifest_strict_validation': False,
            'bulk_data.storage_dir': os.path.join(WORKDIR, 'bulk'),
            'bulk_data.categories': ['calibration'],
            'plugins': ['test_data_provider'],
            'plugins.test_data_provider.path': _plugin_path('libtest_data_provider_plugin.so'),
            'plugins.test_data_provider.app_id': EXT,
        },
    )


class TestSharedIdLocks(GatewayTestCase):
    """Faults and bulk data of one id, locked through one of its holders."""

    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {EXT}
    REQUIRED_AREAS = {'cell'}

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        comps = [c['id'] for c in
                 requests.get(f'{cls.BASE_URL}/components', timeout=5).json().get('items', [])]
        for comp in (EXT, GHOST, SHADE, WRAITH):
            assert comp in comps, f'manifest component {comp} missing: {comps}'
        rclpy.init()
        cls._node = rclpy.create_node('shared_id_locks_fault_reporter')
        cls._report = cls._node.create_client(ReportFault, '/fault_manager/report_fault')
        assert cls._report.wait_for_service(timeout_sec=15.0), 'report_fault not available'
        # A response sent before the client's reader matched is lost: call
        # until one call is answered.
        deadline = time.monotonic() + 30.0
        answered = False
        while not answered and time.monotonic() < deadline:
            req = ReportFault.Request()
            req.fault_code = 'LOCK_TEST_PRIME'
            req.event_type = ReportFault.Request.EVENT_FAILED
            req.severity = Fault.SEVERITY_ERROR
            req.source_id = 'lock_test_prime'
            future = cls._report.call_async(req)
            rclpy.spin_until_future_complete(cls._node, future, timeout_sec=2.0)
            answered = future.done()
        assert answered, 'report_fault never answered'

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()
        rclpy.shutdown()
        shutil.rmtree(WORKDIR, ignore_errors=True)

    def _report_fault(self, source_id, code, times=4):
        for _ in range(times):
            req = ReportFault.Request()
            req.fault_code = code
            req.event_type = ReportFault.Request.EVENT_FAILED
            req.severity = Fault.SEVERITY_ERROR
            req.source_id = source_id
            future = self._report.call_async(req)
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
            self.assertTrue(future.done(), f'report_fault {code}: no answer')
            self.assertTrue(future.result().accepted, f'report_fault {code}: refused')

    def _lock(self, collection, entity_id, client, scopes):
        r = requests.post(
            f'{self.BASE_URL}/{collection}/{entity_id}/locks',
            json={'lock_expiration': 300, 'scopes': scopes},
            headers={'X-Client-Id': client}, timeout=5)
        self.assertEqual(r.status_code, 201, f'lock {collection}/{entity_id}: {r.text}')
        lock_id = r.json()['id']
        self.addCleanup(
            requests.delete, f'{self.BASE_URL}/{collection}/{entity_id}/locks/{lock_id}',
            headers={'X-Client-Id': client}, timeout=5)
        return lock_id

    def _fault_codes(self, path):
        return [f.get('fault_code') for f in self.get_json(f'{path}/faults').get('items', [])]

    def _wait_until_app_left(self, app_id):
        """Block until ``app_id`` is no App, while a Component still holds the id."""
        self.poll_endpoint_until(
            '/apps',
            lambda d: d if app_id not in [a['id'] for a in d.get('items', [])] else None,
            timeout=30.0)
        detail = requests.get(f'{self.BASE_URL}/apps/{app_id}', timeout=5)
        self.assertEqual(detail.status_code, 400, detail.text)
        self.assertIn('Component', detail.text)

    def test_component_faults_lock_guards_clear_through_unrelated_app(self):
        """A faults lock on Component x blocks a clear of its fault through App x."""
        app = self.get_json(f'/apps/{EXT}')
        located_on = app.get('is-located-on') or app.get('_links', {}).get('is-located-on', '')
        self.assertFalse(located_on.endswith(f'/components/{EXT}'),
                         f'the App {EXT} sits on the Component {EXT}: {app}')
        self._report_fault(EXT, 'COMP_LOCKED_FAULT')
        self.wait_for_fault(f'/components/{EXT}', 'COMP_LOCKED_FAULT')
        self._lock('components', EXT, 'client-a', ['faults'])

        own = requests.delete(
            f'{self.BASE_URL}/components/{EXT}/faults/COMP_LOCKED_FAULT',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        via_app = requests.delete(
            f'{self.BASE_URL}/apps/{EXT}/faults/COMP_LOCKED_FAULT',
            headers={'X-Client-Id': 'client-b'}, timeout=5)

        self.assertEqual(
            (own.status_code, _error_code(own)), (409, 'lock-broken'),
            f'DELETE /components/{EXT}/faults by client-b: {own.status_code} {own.text}')
        self.assertEqual(
            (via_app.status_code, _error_code(via_app)), (409, 'lock-broken'),
            f'DELETE /apps/{EXT}/faults/COMP_LOCKED_FAULT by client-b while client-a holds a '
            f'faults lock on /components/{EXT}: {via_app.status_code} {via_app.text}')

    def test_app_faults_lock_guards_clear_through_unrelated_component(self):
        """A faults lock on App x blocks a clear of its fault through Component x."""
        self._report_fault(EXT, 'APP_LOCKED_FAULT')
        self.wait_for_fault(f'/components/{EXT}', 'APP_LOCKED_FAULT')
        self._lock('apps', EXT, 'client-a', ['faults'])

        via_comp = requests.delete(
            f'{self.BASE_URL}/components/{EXT}/faults/APP_LOCKED_FAULT',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        listed = self._fault_codes(f'/components/{EXT}')

        self.assertEqual(
            (via_comp.status_code, _error_code(via_comp)), (409, 'lock-broken'),
            f'DELETE /components/{EXT}/faults/APP_LOCKED_FAULT by client-b while client-a holds '
            f'a faults lock on /apps/{EXT}: {via_comp.status_code} {via_comp.text}')
        self.assertIn('APP_LOCKED_FAULT', listed, 'the fault was cleared')

    def test_app_bulk_data_lock_guards_after_the_app_left(self):
        """A bulk-data lock on App x keeps guarding the file after App x left the cache."""
        ghost = rclpy.create_node(GHOST, namespace=NODE_NAMESPACE)
        try:
            self.poll_endpoint(f'/apps/{GHOST}', timeout=30.0)
            self._lock('apps', GHOST, 'client-a', ['bulk-data'])
            up = requests.post(
                f'{self.BASE_URL}/apps/{GHOST}/bulk-data/calibration',
                files={'file': ('cal.bin', b'\x01\x02', 'application/octet-stream')},
                headers={'X-Client-Id': 'client-a'}, timeout=5)
            self.assertEqual(up.status_code, 201, up.text)
            item = up.json()['id']
            present = requests.delete(
                f'{self.BASE_URL}/components/{GHOST}/bulk-data/calibration/{item}',
                headers={'X-Client-Id': 'client-b'}, timeout=5)
            self.assertEqual(
                (present.status_code, _error_code(present)), (409, 'lock-broken'),
                f'while App {GHOST} is present: {present.status_code} {present.text}')
        finally:
            ghost.destroy_node()

        self._wait_until_app_left(GHOST)
        after = requests.delete(
            f'{self.BASE_URL}/components/{GHOST}/bulk-data/calibration/{item}',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        listed = [i['id'] for i in
                  self.get_json(f'/components/{GHOST}/bulk-data/calibration').get('items', [])]

        self.assertEqual(
            (after.status_code, _error_code(after)), (409, 'lock-broken'),
            f'DELETE /components/{GHOST}/bulk-data by client-b after App {GHOST} left, with '
            f"client-a's bulk-data lock on it unexpired: {after.status_code} {after.text}")
        self.assertIn(item, listed, 'the file client-a uploaded under its lock was deleted')

    def test_owner_lists_and_releases_the_lock_of_an_app_that_left(self):
        """The owner of a lock on App x reaches it through Component x once App x left."""
        owner = {'X-Client-Id': 'client-a'}
        other = {'X-Client-Id': 'client-b'}
        locks = f'{self.BASE_URL}/components/{SHADE}/locks'
        shade = rclpy.create_node(SHADE, namespace=NODE_NAMESPACE)
        try:
            self.poll_endpoint(f'/apps/{SHADE}', timeout=30.0)
            lock_id = self._lock('apps', SHADE, 'client-a', ['bulk-data'])
            # While App x holds the id, its lock is not Component x's.
            present_list = requests.get(locks, headers=owner, timeout=5)
            present_release = requests.delete(f'{locks}/{lock_id}', headers=owner, timeout=5)
            self.assertEqual(
                (present_list.status_code, present_list.json().get('items')), (200, []),
                f'GET /components/{SHADE}/locks while App {SHADE} is present: {present_list.text}')
            self.assertEqual(
                present_release.status_code, 404,
                f'DELETE /components/{SHADE}/locks/{lock_id} while App {SHADE} is present: '
                f'{present_release.text}')
        finally:
            shade.destroy_node()

        self._wait_until_app_left(SHADE)
        list_app = requests.get(f'{self.BASE_URL}/apps/{SHADE}/locks', headers=owner, timeout=5)
        listed = requests.get(locks, headers=owner, timeout=5)
        before = requests.get(f'{locks}/{lock_id}', headers=owner, timeout=5)
        extended = requests.put(
            f'{locks}/{lock_id}', json={'lock_expiration': 900}, headers=owner, timeout=5)
        after = requests.get(f'{locks}/{lock_id}', headers=owner, timeout=5)
        foreign_release = requests.delete(f'{locks}/{lock_id}', headers=other, timeout=5)
        upload_held = requests.post(
            f'{self.BASE_URL}/components/{SHADE}/bulk-data/calibration',
            files={'file': ('cal.bin', b'\x03', 'application/octet-stream')},
            headers=other, timeout=5)
        released = requests.delete(f'{locks}/{lock_id}', headers=owner, timeout=5)
        listed_after = requests.get(locks, headers=owner, timeout=5)
        upload_free = requests.post(
            f'{self.BASE_URL}/components/{SHADE}/bulk-data/calibration',
            files={'file': ('cal.bin', b'\x04', 'application/octet-stream')},
            headers=other, timeout=5)

        self.assertEqual(list_app.status_code, 400, f'GET /apps/{SHADE}/locks: {list_app.text}')
        self.assertEqual(
            (listed.status_code, [(lk.get('id'), lk.get('owned')) for lk in
                                  listed.json().get('items', [])]),
            (200, [(lock_id, True)]), f'GET /components/{SHADE}/locks: {listed.text}')
        self.assertEqual(before.status_code, 200, f'GET {lock_id}: {before.text}')
        self.assertEqual(extended.status_code, 204, f'PUT {lock_id}: {extended.text}')
        self.assertGreater(
            after.json().get('lock_expiration', ''), before.json().get('lock_expiration', ''),
            f'the extend did not move the expiration: {before.text} -> {after.text}')
        self.assertEqual(
            foreign_release.status_code, 403,
            f'DELETE {lock_id} by client-b, which does not own it: {foreign_release.text}')
        self.assertEqual(
            (upload_held.status_code, _error_code(upload_held)), (409, 'lock-broken'),
            f'POST /components/{SHADE}/bulk-data by client-b while the lock is held: '
            f'{upload_held.status_code} {upload_held.text}')
        self.assertEqual(
            released.status_code, 204, f'DELETE {lock_id} by its owner: {released.text}')
        self.assertEqual(
            (listed_after.status_code, listed_after.json().get('items')), (200, []),
            f'GET /components/{SHADE}/locks after the release: {listed_after.text}')
        self.assertEqual(
            upload_free.status_code, 201,
            f'POST /components/{SHADE}/bulk-data by client-b after the release: '
            f'{upload_free.text}')

    def test_server_wide_clear_keeps_a_fault_whose_app_namesake_is_locked(self):
        """A faults lock on Component x keeps DELETE /faults of client-b off App x's fault."""
        wraith = rclpy.create_node(WRAITH, namespace=NODE_NAMESPACE)
        try:
            app = self.poll_endpoint(f'/apps/{WRAITH}', timeout=30.0)
            located_on = app.get('is-located-on') or app.get('_links', {}).get('is-located-on', '')
            self.assertFalse(located_on.endswith(f'/components/{WRAITH}'),
                             f'the App {WRAITH} sits on the Component {WRAITH}: {app}')
            self._report_fault(f'{NODE_NAMESPACE}/{WRAITH}', 'WRAITH_FAULT')
            self.wait_for_fault(f'/apps/{WRAITH}', 'WRAITH_FAULT')
            self._lock('components', WRAITH, 'client-a', ['faults'])

            cleared = requests.delete(
                f'{self.BASE_URL}/faults', headers={'X-Client-Id': 'client-b'}, timeout=10)
            listed = self._fault_codes(f'/apps/{WRAITH}')
        finally:
            wraith.destroy_node()

        self.assertEqual(cleared.status_code, 204, f'DELETE /faults: {cleared.text}')
        self.assertIn(
            'WRAITH_FAULT', listed,
            f'DELETE /faults by client-b cleared the fault App {WRAITH} reported while client-a '
            f'holds a faults lock on /components/{WRAITH}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
