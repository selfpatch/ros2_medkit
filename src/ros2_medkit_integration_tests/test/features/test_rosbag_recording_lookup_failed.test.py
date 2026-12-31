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

"""Rosbag routes for a stored recording whose directory cannot be looked up.

The storage directory is replaced by a symbolic link to itself: every lookup under it fails
with ELOOP, also for root, and the fault manager keeps the rows. The recording still exists,
so no route may answer the 404 that says it does not, and DELETE deletes nothing. The listing
names it as a SOVD DataError in x-medkit.errors.
"""

import os
import tempfile
import unittest

import launch_testing
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ClearFault, ListRosbags, ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

APP = 'temp_sensor'
APP_FQN = '/powertrain/engine/temp_sensor'
FAULT_CODE = 'LOOKUP_FAILS'
DELETE_CODE = 'DELETE_LOOKUP_FAILS'
LIDAR_APP = 'lidar_sensor'
LIDAR_OWN_FAULT = 'LIDAR_CALIBRATION_REQUIRED'
NOT_FOUND_VENDOR_CODE = 'x-medkit-recording-not-found'
UNAVAILABLE_VENDOR_CODE = 'x-medkit-recording-unavailable'
LIST_TIMEOUT_SEC = 30.0

# The storage directory sits in a directory of the test, so the loop leaves the rest reachable.
STORAGE_PATH = os.path.join(tempfile.mkdtemp(prefix='rosbag_e2e_lookup_failed_'), 'bags')


def generate_test_description():
    return create_test_launch(
        # Healthy lidar: its scan is the recorded topic, the test reports the fault.
        demo_nodes=[LIDAR_APP, APP],
        lidar_faulty=False,
        fault_manager=True,
        fault_manager_params={
            'confirmation_threshold': -1,
            'snapshots.rosbag.duration_sec': 2.0,
            # The window records the scan also when the lidar's own recording emptied the buffer.
            'snapshots.rosbag.duration_after_sec': 1.0,
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': STORAGE_PATH,
            # A cleared fault keeps its recording, so a client deletes it.
            'snapshots.rosbag.auto_cleanup': False,
        },
    )


def recording_of(fault_code):
    """Return a listing predicate that gives the id of the item holding `fault_code`."""
    def find(listing):
        for item in listing.get('items', []):
            if fault_code in item.get('x-medkit', {}).get('fault_codes', []):
                return item['id']
        return None
    return find


class TestRosbagRecordingLookupFailed(GatewayTestCase):
    """One stored recording behind a directory loop."""

    MIN_EXPECTED_APPS = 2
    REQUIRED_APPS = {LIDAR_APP, APP}

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.driver = Node('_lookup_failed_driver')
        cls.report_client = cls.driver.create_client(ReportFault, '/fault_manager/report_fault')
        cls.list_client = cls.driver.create_client(ListRosbags, '/fault_manager/list_rosbags')
        cls.clear_client = cls.driver.create_client(ClearFault, '/fault_manager/clear_fault')
        super().setUpClass()
        assert cls.report_client.wait_for_service(timeout_sec=20.0), \
            'report_fault service not available'
        assert cls.list_client.wait_for_service(timeout_sec=20.0), \
            'list_rosbags service not available'
        assert cls.clear_client.wait_for_service(timeout_sec=20.0), \
            'clear_fault service not available'

    @classmethod
    def tearDownClass(cls):
        cls.driver.destroy_node()
        rclpy.shutdown()
        super().tearDownClass()

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.driver, future, timeout_sec=10.0)
        self.assertIsNotNone(future.result(), 'the service call timed out')
        return future.result()

    def _assert_not_absent(self, endpoint):
        response = self.get_raw(endpoint, expected_status=503, timeout=15)
        self.assertNotEqual(response.json().get('vendor_code'), NOT_FOUND_VENDOR_CODE,
                            response.text)

    def _record(self, fault_code):
        """Confirm `fault_code` for the app and return the id of its listed recording."""
        # The lidar's own fault records at startup; the fault below meets an idle capture.
        self.poll_endpoint_until(f'/apps/{LIDAR_APP}/bulk-data/rosbags',
                                 recording_of(LIDAR_OWN_FAULT), timeout=LIST_TIMEOUT_SEC)
        request = ReportFault.Request()
        request.fault_code = fault_code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'lookup failed e2e'
        request.source_id = APP_FQN
        self.assertTrue(self._call(self.report_client, request).accepted)
        return self.poll_endpoint_until(
            f'/apps/{APP}/bulk-data/rosbags', recording_of(fault_code), timeout=LIST_TIMEOUT_SEC)

    def test_delete_does_not_claim_absence(self):
        """DELETE answers 503 and deletes nothing; once the directory is back it deletes.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record(DELETE_CODE)
        clear = ClearFault.Request()
        clear.fault_code = DELETE_CODE
        self.assertTrue(self._call(self.clear_client, clear).success)
        base = f'/apps/{APP}/bulk-data/rosbags/{recording_id}'
        directory = os.path.join(STORAGE_PATH, recording_id)
        self.assertTrue(os.path.isdir(directory), directory)

        os.rename(STORAGE_PATH, STORAGE_PATH + '.real')
        os.symlink(os.path.basename(STORAGE_PATH), STORAGE_PATH)
        try:
            response = self.delete_request(base, expected_status=503, timeout=15)
            self.assertNotEqual(response.json().get('vendor_code'), NOT_FOUND_VENDOR_CODE,
                                response.text)
            listed = self._call(self.list_client, ListRosbags.Request(entity_fqn=APP_FQN))
            self.assertTrue(listed.success, listed.error_message)
            self.assertEqual(list(listed.unavailable_recording_ids), [recording_id])
        finally:
            os.remove(STORAGE_PATH)
            os.rename(STORAGE_PATH + '.real', STORAGE_PATH)

        self.assertTrue(os.path.isdir(directory), directory)
        self.assertIn(recording_id,
                      [item['id'] for item in self.get_json(f'/apps/{APP}/bulk-data/rosbags',
                                                            timeout=15)['items']])
        self.delete_request(base, expected_status=204, timeout=15)
        self.assertIsNone(recording_of(DELETE_CODE)(
            self.get_json(f'/apps/{APP}/bulk-data/rosbags', timeout=15)))

    def test_routes_do_not_claim_absence(self):
        """Manifest and file answer 503, the listing names the recording as a DataError.

        @verifies REQ_INTEROP_072
        @verifies REQ_INTEROP_073
        """
        recording_id = self._record(FAULT_CODE)
        base = f'/apps/{APP}/bulk-data/rosbags/{recording_id}'
        self.get_raw(f'{base}/manifest')

        os.rename(STORAGE_PATH, STORAGE_PATH + '.real')
        os.symlink(os.path.basename(STORAGE_PATH), STORAGE_PATH)
        try:
            self._assert_not_absent(f'{base}/manifest')
            self._assert_not_absent(f'{base}/files/0')
            listing = self.get_json(f'/apps/{APP}/bulk-data/rosbags', timeout=15)
            self.assertNotIn(recording_id, [item['id'] for item in listing['items']])
            errors = listing.get('x-medkit', {}).get('errors', [])
            self.assertEqual(len(errors), 1, listing)
            self.assertEqual(errors[0]['path'], '/items')
            self.assertEqual(errors[0]['error']['error_code'], 'vendor-error')
            self.assertEqual(errors[0]['error']['vendor_code'], UNAVAILABLE_VENDOR_CODE)
            self.assertEqual(errors[0]['error']['parameters'], {'recording_id': recording_id})
            self.assertTrue(errors[0]['error']['message'])
            listed = self._call(self.list_client, ListRosbags.Request(entity_fqn=APP_FQN))
            self.assertTrue(listed.success, listed.error_message)
            self.assertEqual(list(listed.recording_ids), [])
            self.assertEqual(list(listed.unavailable_recording_ids), [recording_id])
        finally:
            os.remove(STORAGE_PATH)
            os.rename(STORAGE_PATH + '.real', STORAGE_PATH)

        # The rows were kept: the recording is served and listed again.
        self.get_raw(f'{base}/manifest')
        listing = self.get_json(f'/apps/{APP}/bulk-data/rosbags', timeout=15)
        self.assertIn(recording_id, [item['id'] for item in listing['items']])
        self.assertNotIn('errors', listing.get('x-medkit', {}))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Post-shutdown checks."""

    def test_exit_codes(self, proc_info):
        """Every process exits cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
