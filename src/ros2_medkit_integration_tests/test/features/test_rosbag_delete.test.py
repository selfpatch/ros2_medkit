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

"""DELETE of one rosbag recording through the bulk-data API.

A real gateway and a real fault manager, with no retention parameters. A clear keeps the
recording (``auto_cleanup`` off), so a client deletes it once every linked fault is CLEARED or
HEALED. The audit log records confirmations only and fails closed. Two fault codes have their own
thresholds: DEL_HEALS heals on one PASSED report; DEL_PENDING confirms on the second FAILED report
and heals at a counter of 2, so it can rest PREFAILED and PREPASSED. A recording past 1 MB is
split; the split case publishes a blob topic for that.
"""

import os
import signal
import sqlite3
import tempfile
import threading
import time
import unittest

import launch_testing
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
import requests
from ros2_medkit_msgs.srv import ClearFault, DeleteRosbag, GetFault, ListRosbags, ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_time_scale
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

from std_msgs.msg import String

APP_A = 'temp_sensor'
APP_B = 'rpm_sensor'
FQN_A = '/powertrain/engine/temp_sensor'
FQN_B = '/powertrain/engine/rpm_sensor'
FM_APP = 'fault_manager'
LIDAR_APP = 'lidar_sensor'
LIDAR_OWN_FAULT = 'LIDAR_CALIBRATION_REQUIRED'
SCAN_TOPIC = '/perception/lidar/scan'
SEVERITY_ERROR = 2

SCALE = get_time_scale()
WAIT_SEC = 60.0 * SCALE
SERVICE_SEC = 30.0 * SCALE
HTTP_SEC = 30.0 * SCALE

# 200 KB each, about 4 MB together: several storage files of the 1 MB split.
BLOB_TOPIC = '/rosbag_delete_probe/blob'
BLOB_BYTES = 200 * 1024
BLOB_COUNT = 20

ROOT = tempfile.mkdtemp(prefix='rosbag_e2e_delete_')
STORAGE = os.path.join(ROOT, 'bags')
AUDIT_DB = os.path.join(ROOT, 'audit.db')
THRESHOLDS = os.path.join(ROOT, 'fault_codes.yaml')
with open(THRESHOLDS, 'w') as _file:
    _file.write('DEL_HEALS:\n'
                '  confirmation_threshold: -1\n'
                '  healing_enabled: true\n'
                '  healing_threshold: 0\n'
                'DEL_PENDING:\n'
                '  confirmation_threshold: -2\n'
                '  healing_enabled: true\n'
                '  healing_threshold: 2\n')

AUDIT_FAILURE = "Failed to append the rosbag_deleted audit records of recording '{}'"


def generate_test_description():
    return create_test_launch(
        demo_nodes=[LIDAR_APP, APP_A, APP_B],
        # Healthy lidar: its scan is the recorded topic, the test reports the faults.
        lidar_faulty=False,
        fault_manager=True,
        fault_manager_params={
            'confirmation_threshold': -1,
            # A fault confirmed again records again, so a newer recording can take its cap.
            'snapshots.recapture_cooldown_sec': 0.0,
            'snapshots.rosbag.duration_sec': 3.0,
            # Long enough for a second fault to join a running recording.
            'snapshots.rosbag.duration_after_sec': 2.0,
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': STORAGE,
            'snapshots.rosbag.max_bag_size_mb': 1,
            'snapshots.rosbag.auto_cleanup': False,
            'snapshots.rosbag.include_topics': [SCAN_TOPIC, BLOB_TOPIC],
            'fault_thresholds.config_file': THRESHOLDS,
            'audit_log.enabled': True,
            'audit_log.transitions': 'confirmed_only',
            'audit_log.fail_closed': True,
            'audit_log.database_path': AUDIT_DB,
        },
    )


def _items(listing):
    return listing.get('items', [])


def _codes(item):
    return item.get('x-medkit', {}).get('fault_codes', [])


def _poll(predicate, timeout=WAIT_SEC, interval=0.1):
    """Return True once `predicate()` is true, False at the deadline."""
    deadline = time.monotonic() + timeout
    waiter = threading.Event()
    while True:
        if predicate():
            return True
        if time.monotonic() >= deadline:
            return False
        waiter.wait(interval)


class TestRosbagDelete(GatewayTestCase):
    """Delete one recording: status, scope, lock, audit and the fault manager's answers."""

    MIN_EXPECTED_APPS = 4
    REQUIRED_APPS = {LIDAR_APP, APP_A, APP_B, FM_APP}

    active_id = None
    pending_id = None

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('_rosbag_delete_driver')
        # Before the fault manager starts: an explicit topic is subscribed when it is found then.
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=BLOB_COUNT)
        cls.blob_pub = cls.node.create_publisher(String, BLOB_TOPIC, qos)
        cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
        cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
        cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
        cls.list_client = cls.node.create_client(ListRosbags, '/fault_manager/list_rosbags')
        cls.delete_client = cls.node.create_client(DeleteRosbag, '/fault_manager/delete_rosbag')
        super().setUpClass()
        for client in (cls.report_client, cls.clear_client, cls.get_client, cls.list_client):
            assert client.wait_for_service(timeout_sec=SERVICE_SEC), client.srv_name
        cls._wait_idle_capture()

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        super().tearDownClass()

    @classmethod
    def _wait_idle_capture(cls):
        """Wait for the lidar's own startup recording, so each fault below starts its own."""
        url = f'{cls.BASE_URL}/apps/{LIDAR_APP}/bulk-data/rosbags'

        def listed():
            try:
                response = requests.get(url, timeout=5)
            except requests.exceptions.RequestException:
                return False
            return response.status_code == 200 and any(
                LIDAR_OWN_FAULT in _codes(item) for item in _items(response.json()))
        assert _poll(listed), f'{LIDAR_OWN_FAULT} was never recorded'

    # ------------------------------------------------------------------
    # The fault manager's services
    # ------------------------------------------------------------------

    def _call(self, client, request, timeout=SERVICE_SEC):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertIsNotNone(future.result(), f'{client.srv_name} did not answer')
        return future.result()

    def _report(self, code, source=FQN_A, passed=False):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = (ReportFault.Request.EVENT_PASSED if passed
                              else ReportFault.Request.EVENT_FAILED)
        request.severity = SEVERITY_ERROR
        request.description = 'rosbag delete e2e'
        request.source_id = source
        self.assertTrue(self._call(self.report_client, request).accepted, code)

    def _clear(self, code):
        request = ClearFault.Request()
        request.fault_code = code
        self.assertTrue(self._call(self.clear_client, request).success, code)

    def _status(self, code):
        request = GetFault.Request()
        request.fault_code = code
        response = self._call(self.get_client, request)
        self.assertTrue(response.success, response.error_message)
        return response.fault.status

    def _assert_status(self, code, status):
        self.assertEqual(self._status(code), status, code)

    def _rows(self, recording_id):
        """Return the sorted fault codes of every row of the recording."""
        request = ListRosbags.Request()
        request.all_recordings = True
        response = self._call(self.list_client, request)
        self.assertTrue(response.success, response.error_message)
        return sorted(code for code, rid in zip(response.fault_codes, response.recording_ids)
                      if rid == recording_id)

    def _delete_request(self, recording_id, scope):
        self.assertTrue(self.delete_client.wait_for_service(timeout_sec=SERVICE_SEC),
                        'the delete_rosbag service never appeared')
        request = DeleteRosbag.Request()
        request.recording_id = recording_id
        request.scope_fault_codes = list(scope)
        return request

    # ------------------------------------------------------------------
    # HTTP and disk
    # ------------------------------------------------------------------

    def _listing(self, app):
        return _items(self.get_json(f'/apps/{app}/bulk-data/rosbags', timeout=HTTP_SEC))

    def _descriptor(self, app, recording_id):
        return next((item for item in self._listing(app) if item['id'] == recording_id), None)

    def _wait_recording(self, code, app=APP_A, exclude=()):
        """Return the first descriptor of `code` the app lists, skipping the ids in `exclude`."""
        def find(listing):
            return next((item for item in _items(listing)
                         if code in _codes(item) and item['id'] not in exclude), None)
        return self.poll_endpoint_until(f'/apps/{app}/bulk-data/rosbags', find,
                                        timeout=WAIT_SEC, interval=0.2)

    def _record(self, code, source=FQN_A, app=APP_A, reports=1):
        """Confirm `code` and return the id of its recording, listed under `app`."""
        for _ in range(reports):
            self._report(code, source)
        recording_id = self._wait_recording(code, app)['id']
        self._assert_status(code, 'CONFIRMED')
        self.assertTrue(os.path.isdir(self._dir(recording_id)), recording_id)
        return recording_id

    def _record_cleared(self, code):
        """Record `code` and clear it: a recording that only its CLEARED fault links."""
        recording_id = self._record(code)
        self._clear(code)
        self._assert_status(code, 'CLEARED')
        self.assertEqual(self._rows(recording_id), [code])
        return recording_id

    def _delete(self, app, recording_id, headers=None):
        return requests.delete(f'{self.BASE_URL}/apps/{app}/bulk-data/rosbags/{recording_id}',
                               headers=headers or {}, timeout=HTTP_SEC)

    def _dir(self, recording_id):
        return os.path.join(STORAGE, recording_id)

    def _assert_gone(self, recording_id, apps=(APP_A,)):
        """Check the rows, the listings, the download, then within a deadline the directory."""
        self.assertEqual(self._rows(recording_id), [])
        for app in apps + (FM_APP,):
            self.assertIsNone(self._descriptor(app, recording_id), app)
        download = requests.get(f'{self.BASE_URL}/apps/{FM_APP}/bulk-data/rosbags/{recording_id}',
                                timeout=HTTP_SEC)
        self.assertEqual(download.status_code, 404, download.text)
        self.assertTrue(_poll(lambda: not os.path.exists(self._dir(recording_id))),
                        f'{self._dir(recording_id)} is still on disk')

    def _assert_kept(self, recording_id, rows, app=APP_A):
        self.assertEqual(self._rows(recording_id), sorted(rows))
        self.assertIsNotNone(self._descriptor(app, recording_id), recording_id)
        self.assertTrue(os.path.isdir(self._dir(recording_id)), recording_id)

    def _assert_refused_active(self, response, codes):
        self.assertEqual(response.status_code, 409, response.text)
        body = response.json()
        self.assertEqual(body.get('error_code'), 'precondition-not-fulfilled', body)
        self.assertEqual(sorted(body.get('parameters', {}).get('fault_codes', [])), sorted(codes),
                         body)

    def _audit_events(self, recording_id):
        """Return (fault_code, status, source_id) of the rosbag_deleted events of the recording."""
        conn = sqlite3.connect(AUDIT_DB, timeout=30)
        try:
            rows = conn.execute(
                'SELECT fault_code, status, source_id, description FROM audit_log '
                "WHERE transition = 'rosbag_deleted' ORDER BY seq").fetchall()
        finally:
            conn.close()
        return [(code, status, source) for code, status, source, description in rows
                if description == f'rosbag {recording_id} deleted']

    # ------------------------------------------------------------------
    # Tests
    # ------------------------------------------------------------------

    def test_01_an_active_fault_keeps_its_recording(self):
        """A CONFIRMED fault: 409 naming it, not deletable; the recording stays.

        @verifies REQ_INTEROP_072
        @verifies REQ_INTEROP_075
        """
        recording_id = self._record('DEL_ACTIVE')
        type(self).active_id = recording_id
        descriptor = self._descriptor(APP_A, recording_id)
        self.assertIs(descriptor['x-medkit'].get('deletable'), False, descriptor)

        self._assert_refused_active(self._delete(APP_A, recording_id), ['DEL_ACTIVE'])
        self._assert_kept(recording_id, ['DEL_ACTIVE'])
        self.assertEqual(self._audit_events(recording_id), [])

    def test_02_a_cleared_faults_recording_is_deleted(self):
        """The same fault cleared: deletable, 204, then gone from every view and from disk.

        @verifies REQ_INTEROP_072
        @verifies REQ_INTEROP_075
        """
        recording_id = self.active_id
        self.assertIsNotNone(recording_id, 'the recording of test_01 is missing')
        self.assertEqual(self._rows(recording_id), ['DEL_ACTIVE'])
        self._clear('DEL_ACTIVE')
        self._assert_status('DEL_ACTIVE', 'CLEARED')
        descriptor = self._descriptor(APP_A, recording_id)
        self.assertIs(descriptor['x-medkit'].get('deletable'), True, descriptor)

        response = self._delete(APP_A, recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self._assert_gone(recording_id)
        self.assertEqual(self._audit_events(recording_id),
                         [('DEL_ACTIVE', 'CLEARED', 'delete_rosbag')])

    def test_03_a_deleted_recording_and_a_fault_code_are_not_found(self):
        """A second DELETE and a fault code as the id: 404.

        @verifies REQ_INTEROP_075
        """
        self.assertIsNotNone(self.active_id, 'the recording of test_01 is missing')
        self.assertEqual(self._rows(self.active_id), [])
        response = self._delete(APP_A, self.active_id)
        self.assertEqual(response.status_code, 404, response.text)

        recording_id = self._record_cleared('DEL_BY_CODE')
        response = self._delete(APP_A, 'DEL_BY_CODE')
        self.assertEqual(response.status_code, 404, response.text)
        self._assert_kept(recording_id, ['DEL_BY_CODE'])

    def test_04_a_healed_faults_recording_is_deleted(self):
        """A fault that healed: 204.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record('DEL_HEALS')
        self._report('DEL_HEALS', passed=True)
        self._assert_status('DEL_HEALS', 'HEALED')
        self.assertIs(self._descriptor(APP_A, recording_id)['x-medkit'].get('deletable'), True)

        response = self._delete(APP_A, recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self._assert_gone(recording_id)

    def test_05_a_shared_recording_waits_for_every_fault(self, proc_output, fault_manager_node):
        """A burst of a cleared and a CONFIRMED fault: 409 naming the CONFIRMED one, then 204.

        @verifies REQ_INTEROP_075
        """
        self._report('SHARED_A', FQN_A)
        proc_output.assertWaitFor("fault 'SHARED_A' confirmed, flushing buffer to bag",
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self._report('SHARED_B', FQN_B)
        proc_output.assertWaitFor("Fault 'SHARED_B' confirmed during post-fault recording",
                                  process=fault_manager_node, timeout=WAIT_SEC)
        recording_id = self._wait_recording('SHARED_A')['id']
        self.assertEqual(self._wait_recording('SHARED_B', APP_B)['id'], recording_id)
        self._clear('SHARED_A')
        self._assert_status('SHARED_A', 'CLEARED')
        self._assert_status('SHARED_B', 'CONFIRMED')
        self.assertEqual(self._rows(recording_id), ['SHARED_A', 'SHARED_B'])
        self.assertIs(self._descriptor(APP_A, recording_id)['x-medkit'].get('deletable'), False)

        self._assert_refused_active(self._delete(APP_A, recording_id), ['SHARED_B'])
        self._assert_kept(recording_id, ['SHARED_A', 'SHARED_B'])

        self._clear('SHARED_B')
        self.assertIs(self._descriptor(APP_B, recording_id)['x-medkit'].get('deletable'), True)
        response = self._delete(APP_A, recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self._assert_gone(recording_id, apps=(APP_A, APP_B))
        # confirmed_only mode: one event per linked fault all the same.
        self.assertEqual(sorted(self._audit_events(recording_id)),
                         [('SHARED_A', 'CLEARED', 'delete_rosbag'),
                          ('SHARED_B', 'CLEARED', 'delete_rosbag')])

    def test_06_a_prefailed_fault_keeps_its_recording(self):
        """A cleared fault reported FAILED once more rests PREFAILED: 409 naming it.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record('DEL_PENDING', reports=2)
        type(self).pending_id = recording_id
        self._clear('DEL_PENDING')
        self._report('DEL_PENDING')
        self._assert_status('DEL_PENDING', 'PREFAILED')

        self._assert_refused_active(self._delete(APP_A, recording_id), ['DEL_PENDING'])
        self._assert_kept(recording_id, ['DEL_PENDING'])

    def test_07_a_prepassed_fault_keeps_its_recording(self):
        """The PREFAILED fault reported PASSED until it rests PREPASSED: 409 naming it.

        @verifies REQ_INTEROP_075
        """
        recording_id = self.pending_id
        self.assertIsNotNone(recording_id, 'the recording of test_06 is missing')
        self._assert_status('DEL_PENDING', 'PREFAILED')
        # The counter goes -1, 0, 1; the fault heals only at 2.
        for _ in range(2):
            self._report('DEL_PENDING', passed=True)
        self._assert_status('DEL_PENDING', 'PREPASSED')

        self._assert_refused_active(self._delete(APP_A, recording_id), ['DEL_PENDING'])
        self._assert_kept(recording_id, ['DEL_PENDING'])

    def test_08_a_split_recording_goes_whole(self):
        """A recording of several storage files: 204, every file and the directory gone.

        @verifies REQ_INTEROP_075
        """
        self.assertTrue(_poll(lambda: self.blob_pub.get_subscription_count() > 0),
                        f'the capture never subscribed to {BLOB_TOPIC}')
        message = String()
        message.data = 'x' * BLOB_BYTES
        for _ in range(BLOB_COUNT):
            self.blob_pub.publish(message)
            self.assertTrue(self.blob_pub.wait_for_all_acked(Duration(seconds=SERVICE_SEC)),
                            'the capture did not take a blob')
        recording_id = self._record('DEL_SPLIT')
        storage_files = [name for name in os.listdir(self._dir(recording_id))
                         if name.endswith('.mcap')]
        self.assertGreater(len(storage_files), 1, storage_files)
        self.assertEqual(self._descriptor(APP_A, recording_id)['x-medkit'].get('storage_files'),
                         len(storage_files))
        self._clear('DEL_SPLIT')
        self._assert_status('DEL_SPLIT', 'CLEARED')

        response = self._delete(APP_A, recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self._assert_gone(recording_id)

    def test_09_an_app_outside_the_scope_gets_404(self):
        """A deletable recording of A, deleted under B: 404, and it stays.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record_cleared('DEL_SCOPE')
        self.assertIsNone(self._descriptor(APP_B, recording_id))

        response = self._delete(APP_B, recording_id)
        self.assertEqual(response.status_code, 404, response.text)
        self._assert_kept(recording_id, ['DEL_SCOPE'])

    def test_10_the_fault_manager_app_deletes_any_recording(self):
        """DELETE on the fault manager's App: 204.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record_cleared('DEL_VIA_FM')
        self.assertIsNotNone(self._descriptor(FM_APP, recording_id))

        response = self._delete(FM_APP, recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self._assert_gone(recording_id)

    def test_11_a_lock_of_another_client_refuses(self):
        """Another client holds the App's lock: the lock error, nothing deleted.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record_cleared('DEL_LOCKED')
        lock = requests.post(f'{self.BASE_URL}/apps/{APP_A}/locks', json={'lock_expiration': 300},
                             headers={'X-Client-Id': 'holder'}, timeout=HTTP_SEC)
        self.assertEqual(lock.status_code, 201, lock.text)
        lock_id = lock.json()['id']
        try:
            response = self._delete(APP_A, recording_id, headers={'X-Client-Id': 'other'})
            self.assertEqual(response.status_code, 409, response.text)
            self.assertEqual(response.json().get('error_code'), 'lock-broken', response.text)
            self._assert_kept(recording_id, ['DEL_LOCKED'])
        finally:
            released = requests.delete(f'{self.BASE_URL}/apps/{APP_A}/locks/{lock_id}',
                                       headers={'X-Client-Id': 'holder'}, timeout=HTTP_SEC)
            self.assertEqual(released.status_code, 204, released.text)

    def test_12_a_link_gone_from_the_scope_is_not_found(self, proc_output, fault_manager_node):
        """The only in-scope link went after the scope was read: not_found, nothing removed."""
        self._report('RELINK_X', FQN_A)
        proc_output.assertWaitFor("fault 'RELINK_X' confirmed, flushing buffer to bag",
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self._report('RELINK_Y', FQN_B)
        proc_output.assertWaitFor("Fault 'RELINK_Y' confirmed during post-fault recording",
                                  process=fault_manager_node, timeout=WAIT_SEC)
        shared = self._wait_recording('RELINK_Y', APP_B)['id']
        self.assertEqual(self._rows(shared), ['RELINK_X', 'RELINK_Y'])
        # A newer recording of X takes X's only slot (max_bags_per_fault 1): its link goes.
        self._clear('RELINK_X')
        self._report('RELINK_X', FQN_A)
        newer = self._wait_recording('RELINK_X', exclude=(shared,))['id']
        self.assertNotEqual(newer, shared)
        self.assertEqual(self._rows(shared), ['RELINK_Y'])
        self._clear('RELINK_Y')
        self._assert_status('RELINK_X', 'CONFIRMED')
        self._assert_status('RELINK_Y', 'CLEARED')

        response = self._call(self.delete_client, self._delete_request(shared, ['RELINK_X']))
        self.assertFalse(response.success)
        self.assertEqual(response.error_code, 'not_found', response.error_message)
        self._assert_kept(shared, ['RELINK_Y'], app=APP_B)

    def test_13_a_failed_audit_append_stops_the_delete(self, proc_output, fault_manager_node):
        """Another writer holds the audit database: storage_unavailable, nothing deleted."""
        recording_id = self._record_cleared('DEL_AUDIT_LOCKED')
        request = self._delete_request(recording_id, ['DEL_AUDIT_LOCKED'])
        # The log's busy timeout is 5 s; the writer holds the lock until the answer is in.
        holder = sqlite3.connect(AUDIT_DB, timeout=30, isolation_level=None)
        try:
            holder.execute('BEGIN IMMEDIATE')
            future = self.delete_client.call_async(request)
            proc_output.assertWaitFor(AUDIT_FAILURE.format(recording_id),
                                      process=fault_manager_node, timeout=WAIT_SEC)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=SERVICE_SEC)
            response = future.result()
            self.assertIsNotNone(response, 'delete_rosbag did not answer')
            self.assertFalse(response.success)
            self.assertEqual(response.error_code, 'storage_unavailable', response.error_message)
        finally:
            holder.execute('ROLLBACK')
            holder.close()
        self._assert_kept(recording_id, ['DEL_AUDIT_LOCKED'])
        self.assertEqual(self._audit_events(recording_id), [])

        response = self._delete(APP_A, recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self._assert_gone(recording_id)
        self.assertEqual(self._audit_events(recording_id),
                         [('DEL_AUDIT_LOCKED', 'CLEARED', 'delete_rosbag')])

    def test_99_a_stopped_fault_manager_answers_503(self, proc_info, fault_manager_node):
        """The fault manager process stopped: 503.

        @verifies REQ_INTEROP_075
        """
        recording_id = self._record_cleared('DEL_FM_DOWN')
        os.kill(fault_manager_node.process_details['pid'], signal.SIGTERM)
        proc_info.assertWaitForShutdown(process=fault_manager_node, timeout=WAIT_SEC)

        response = self._delete(APP_A, recording_id)
        self.assertEqual(response.status_code, 503, response.text)
        self.assertEqual(response.json().get('error_code'), 'service-unavailable', response.text)
        self.assertTrue(os.path.isdir(self._dir(recording_id)), recording_id)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Post-shutdown checks."""

    def test_exit_codes(self, proc_info):
        """Gateway and fault manager exit cleanly; the fault manager stopped on SIGTERM."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
