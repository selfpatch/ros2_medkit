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

"""The retention priority on the rosbag list, and which entity lists and downloads a recording.

The fault manager runs with the rules ``severity.CRITICAL.priority: 900`` and
``defaults.priority: 10``. Faults are reported for two demo apps, A (``temp_sensor``) and B
(``rpm_sensor``); the lidar demo node only feeds the recorded topic. Two nodes of this test have
names that share a prefix with A. The result is read from ``GET .../bulk-data/rosbags``, the
downloads, and the fault manager's own ``list_rosbags`` service.
"""

import shutil
import tempfile
import unittest

import launch_testing
import rclpy
from rclpy.node import Node
import requests
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ListRosbags, ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

APP_A = 'temp_sensor'
APP_B = 'rpm_sensor'
FQN_A = '/powertrain/engine/temp_sensor'
FQN_B = '/powertrain/engine/rpm_sensor'
NAMESPACE = '/powertrain/engine'
# A's FQN starts with this one's, and this one's starts with A's.
PREFIX_APP = 'temp'
SUFFIX_APP = 'temp_sensor_x'
# A node one namespace level below A.
CHILD_APP = 'child'
CHILD_FQN = FQN_A + '/' + CHILD_APP
FM_APP = 'fault_manager'
LIDAR_APP = 'lidar_sensor'
LIDAR_OWN_FAULT = 'LIDAR_CALIBRATION_REQUIRED'
CRITICAL_PRIORITY = 900
DEFAULT_PRIORITY = 10
LIST_TIMEOUT_SEC = 30.0
LOG_TIMEOUT_SEC = 30.0

ROSBAG_STORAGE_PATH = tempfile.mkdtemp(prefix='rosbag_e2e_priority_list_')


def generate_test_description():
    return create_test_launch(
        demo_nodes=[LIDAR_APP, APP_A, APP_B],
        # Healthy lidar: its scan is the recorded topic, the test reports the faults.
        lidar_faulty=False,
        fault_manager=True,
        fault_manager_params={
            'confirmation_threshold': -1,
            'snapshots.rosbag.duration_sec': 5.0,
            # Long enough for a second fault to join a running recording.
            'snapshots.rosbag.duration_after_sec': 2.0,
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': ROSBAG_STORAGE_PATH,
            'snapshots.rosbag.retention.severity.CRITICAL.priority': CRITICAL_PRIORITY,
            'snapshots.rosbag.retention.defaults.priority': DEFAULT_PRIORITY,
        },
    )


def _items(listing):
    return listing.get('items', [])


def _bulk_data_uris(value):
    """Yield every bulk_data_uri in a fault response."""
    if isinstance(value, dict):
        for key, item in value.items():
            if key == 'bulk_data_uri':
                yield item
            else:
                yield from _bulk_data_uris(item)
    elif isinstance(value, list):
        for item in value:
            yield from _bulk_data_uris(item)


def _codes(item):
    return item.get('x-medkit', {}).get('fault_codes', [])


class TestRosbagPriorityList(GatewayTestCase):
    """Priority per recording, the fault manager's App, and the download scope."""

    MIN_EXPECTED_APPS = 7
    REQUIRED_APPS = {LIDAR_APP, APP_A, APP_B, FM_APP, PREFIX_APP, SUFFIX_APP, CHILD_APP}

    warn_id = None

    @classmethod
    def setUpClass(cls):
        # The prefix nodes exist before the discovery wait, so the gateway serves them as Apps.
        rclpy.init()
        cls.driver = Node('_priority_list_driver')
        cls.prefix_node = Node(PREFIX_APP, namespace=NAMESPACE)
        cls.suffix_node = Node(SUFFIX_APP, namespace=NAMESPACE)
        cls.child_node = Node(CHILD_APP, namespace=FQN_A)
        cls.report_client = cls.driver.create_client(ReportFault, '/fault_manager/report_fault')
        cls.list_client = cls.driver.create_client(ListRosbags, '/fault_manager/list_rosbags')
        super().setUpClass()
        assert cls.report_client.wait_for_service(timeout_sec=20.0), \
            'report_fault service not available'
        assert cls.list_client.wait_for_service(timeout_sec=20.0), \
            'list_rosbags service not available'

    @classmethod
    def tearDownClass(cls):
        cls.child_node.destroy_node()
        cls.suffix_node.destroy_node()
        cls.prefix_node.destroy_node()
        cls.driver.destroy_node()
        rclpy.shutdown()
        super().tearDownClass()

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.driver, future, timeout_sec=10.0)
        self.assertIsNotNone(future.result(), 'the service call timed out')
        return future.result()

    def _report(self, fault_code, severity, source):
        request = ReportFault.Request()
        request.fault_code = fault_code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = severity
        request.description = 'priority list e2e'
        request.source_id = source
        self.assertTrue(self._call(self.report_client, request).accepted)

    def _listing(self, app):
        return _items(self.get_json(f'/apps/{app}/bulk-data/rosbags'))

    def _ids(self, app):
        return {item['id'] for item in self._listing(app)}

    def _wait_descriptor(self, endpoint, fault_code, predicate=None):
        """Return the first descriptor of `endpoint` with `fault_code` that meets `predicate`."""
        def find(listing):
            for item in _items(listing):
                if fault_code in _codes(item) and (predicate is None or predicate(item)):
                    return item
            return None
        return self.poll_endpoint_until(f'{endpoint}/bulk-data/rosbags', find,
                                        timeout=LIST_TIMEOUT_SEC)

    def _status(self, path):
        return requests.get(f'{self.BASE_URL}{path}', timeout=30).status_code

    def test_01_each_recording_carries_its_priority(self):
        """A CRITICAL and a WARN recording of one app list 900 and 10.

        @verifies REQ_INTEROP_072
        """
        # The lidar's own fault records at startup. Its listing means the faults below meet an
        # idle capture.
        self._wait_descriptor(f'/apps/{LIDAR_APP}', LIDAR_OWN_FAULT)
        self._report('E2E_CRIT', Fault.SEVERITY_CRITICAL, FQN_A)
        critical = self._wait_descriptor(f'/apps/{APP_A}', 'E2E_CRIT')
        self._report('E2E_WARN', Fault.SEVERITY_WARN, FQN_A)
        warn = self._wait_descriptor(f'/apps/{APP_A}', 'E2E_WARN')
        type(self).warn_id = warn['id']

        self.assertNotEqual(critical['id'], warn['id'])
        self.assertEqual(critical['x-medkit'].get('priority'), CRITICAL_PRIORITY, critical)
        self.assertEqual(warn['x-medkit'].get('priority'), DEFAULT_PRIORITY, warn)

    def test_02_the_priority_follows_the_current_severity(self):
        """The WARN fault reported again as CRITICAL: the same recording now lists 900.

        @verifies REQ_INTEROP_072
        """
        self.assertIsNotNone(self.warn_id, 'the WARN recording of test_01 is missing')
        before = self._ids(APP_A)
        self._report('E2E_WARN', Fault.SEVERITY_CRITICAL, FQN_A)
        self._wait_descriptor(
            f'/apps/{APP_A}', 'E2E_WARN',
            lambda item: item['id'] == self.warn_id
            and item['x-medkit'].get('priority') == CRITICAL_PRIORITY)

        # A recording the re-report started would be listed by the time a later one is: the
        # capture records one window at a time.
        self._report('E2E_PROBE', Fault.SEVERITY_WARN, FQN_A)
        probe = self._wait_descriptor(f'/apps/{APP_A}', 'E2E_PROBE')
        self.assertNotIn('E2E_WARN', _codes(probe))
        self.assertEqual(self._ids(APP_A), before | {probe['id']})
        holding = [item['id'] for item in self._listing(APP_A) if 'E2E_WARN' in _codes(item)]
        self.assertEqual(holding, [self.warn_id])

    def test_03_a_shared_recording_lists_under_both_apps(self, proc_output):
        """A WARN fault of A and a CRITICAL fault of B share one recording, 900 under both.

        @verifies REQ_INTEROP_072
        @verifies REQ_INTEROP_073
        """
        self._report('A_LOW', Fault.SEVERITY_WARN, FQN_A)
        proc_output.assertWaitFor("fault 'A_LOW' confirmed, flushing buffer to bag",
                                  timeout=LOG_TIMEOUT_SEC)
        self._report('Z_HIGH', Fault.SEVERITY_CRITICAL, FQN_B)
        proc_output.assertWaitFor("Fault 'Z_HIGH' confirmed during post-fault recording",
                                  timeout=LOG_TIMEOUT_SEC)

        under_a = self._wait_descriptor(f'/apps/{APP_A}', 'A_LOW')
        under_b = self._wait_descriptor(f'/apps/{APP_B}', 'Z_HIGH')
        self.assertEqual(under_a['id'], under_b['id'])
        self.assertEqual(under_a['x-medkit'].get('priority'), CRITICAL_PRIORITY, under_a)
        self.assertEqual(under_b['x-medkit'].get('priority'), CRITICAL_PRIORITY, under_b)
        for app in (APP_A, APP_B):
            self.assertEqual(self._status(f'/apps/{app}/bulk-data/rosbags/{under_a["id"]}'), 200,
                             app)

    def test_04_a_fault_of_two_apps_downloads_under_both(self):
        """One fault reported by A and B lists and downloads under both, not under a prefix name.

        @verifies REQ_INTEROP_073
        """
        self._report('E2E_TWO', Fault.SEVERITY_ERROR, FQN_A)
        self._report('E2E_TWO', Fault.SEVERITY_ERROR, FQN_B)

        def with_manifest(item):
            return item['x-medkit'].get('manifest') is True

        under_a = self._wait_descriptor(f'/apps/{APP_A}', 'E2E_TWO', with_manifest)
        under_b = self._wait_descriptor(f'/apps/{APP_B}', 'E2E_TWO', with_manifest)
        recording_id = under_a['id']
        self.assertEqual(under_b['id'], recording_id)

        for app in (APP_A, APP_B):
            base = f'/apps/{app}/bulk-data/rosbags/{recording_id}'
            self.assertEqual(self._status(base), 200, app)
            self.assertEqual(self._status(f'{base}/manifest'), 200, app)
        for app in (PREFIX_APP, SUFFIX_APP):
            self.assertNotIn(recording_id, self._ids(app), app)
            base = f'/apps/{app}/bulk-data/rosbags/{recording_id}'
            self.assertEqual(self._status(base), 404, app)
            self.assertEqual(self._status(f'{base}/manifest'), 404, app)

    def test_05_the_fault_manager_app_lists_every_recording(self):
        """The fault manager's App lists the other apps' recordings and downloads them.

        @verifies REQ_INTEROP_072
        @verifies REQ_INTEROP_073
        """
        others = set()
        for app in (LIDAR_APP, APP_A, APP_B):
            others |= self._ids(app)
        listing = self._listing(FM_APP)
        self.assertTrue(others, 'the other apps list no recording')
        self.assertEqual({item['id'] for item in listing}, others)

        shared = next(item for item in listing if 'A_LOW' in _codes(item))
        self.assertEqual(sorted(_codes(shared)), ['A_LOW', 'Z_HIGH'])
        self.assertEqual(shared['x-medkit'].get('priority'), CRITICAL_PRIORITY)
        self.assertEqual(shared['x-medkit'].get('storage_files'), 1, shared)
        base = f'/apps/{FM_APP}/bulk-data/rosbags/{shared["id"]}'
        response = requests.get(f'{self.BASE_URL}{base}', timeout=30)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(len(response.content), shared['size'])
        self.assertEqual(self._status(f'{base}/manifest'), 200)

        host = None
        for component in _items(self.get_json('/components')):
            hosts = _items(self.get_json(f'/components/{component["id"]}/hosts'))
            if any(app.get('id') == FM_APP for app in hosts):
                host = component['id']
                break
        self.assertIsNotNone(host, 'no component hosts the fault manager')
        hosted = _items(self.get_json(f'/components/{host}/bulk-data/rosbags'))
        self.assertEqual({item['id'] for item in hosted}, others)

    def test_06_the_service_lists_every_recording_for_an_empty_entity(self):
        """list_rosbags with all_recordings and no entity returns every recording.

        @verifies REQ_INTEROP_072
        """
        request = ListRosbags.Request()
        request.entity_fqn = ''
        request.all_recordings = True
        response = self._call(self.list_client, request)
        self.assertTrue(response.success, response.error_message)
        self.assertEqual(len(response.priorities), len(response.fault_codes))
        listed = {item['id']: item for item in self._listing(FM_APP)}
        self.assertEqual(set(response.recording_ids), set(listed))
        for recording_id, priority in zip(response.recording_ids, response.priorities):
            self.assertEqual(priority, listed[recording_id]['x-medkit']['priority'], recording_id)

    def test_07_the_parent_downloads_what_its_fault_route_advertises(self):
        """A fault of A's child alone: A's fault route advertises the recording; it downloads.

        @verifies REQ_INTEROP_073
        """
        self._report('CHILD_ONLY', Fault.SEVERITY_ERROR, CHILD_FQN)
        recording_id = self._wait_descriptor(f'/apps/{CHILD_APP}', 'CHILD_ONLY')['id']

        fault = self.get_json(f'/apps/{APP_A}/faults/CHILD_ONLY')
        advertised = f'/apps/{APP_A}/bulk-data/rosbags/{recording_id}'
        self.assertIn(advertised, [uri.replace('/api/v1', '') for uri in _bulk_data_uris(fault)])
        self.assertEqual(self._status(advertised), 200)

    def test_08_a_fault_of_the_child_and_another_app_is_both_apps(self):
        """A fault of A's child and of B: a record belongs to every app holding one of its sources.

        A's scope holds the child's path, B's holds B: both show the fault and download its bag.

        @verifies REQ_INTEROP_073
        """
        self._report('CHILD_AND_B', Fault.SEVERITY_ERROR, CHILD_FQN)
        self._report('CHILD_AND_B', Fault.SEVERITY_ERROR, FQN_B)
        recording_id = self._wait_descriptor(f'/apps/{APP_B}', 'CHILD_AND_B')['id']

        self.assertIn(recording_id, self._ids(APP_A))
        self.assertEqual(self._status(f'/apps/{APP_A}/faults/CHILD_AND_B'), 200)
        for app in (APP_A, APP_B):
            base = f'/apps/{app}/bulk-data/rosbags/{recording_id}'
            self.assertEqual(self._status(base), 200, app)
            self.assertEqual(self._status(f'{base}/manifest'), 200, app)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Post-shutdown checks."""

    def test_exit_codes(self, proc_info):
        """Gateway and fault manager exit cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)

    def test_cleanup_temp_directory(self):
        """Remove this run's bag storage."""
        shutil.rmtree(ROSBAG_STORAGE_PATH, ignore_errors=True)
