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

"""
A clear that the storage committed always gets its audit record and its event.

A failed fault read: the test renames a column that every fault read uses and
the clear's own write does not. The ClearFault that meets it must fail with
nothing committed. Once the column is back, a ClearFault clears the fault with
exactly one audit record and one CLEARED event.

A failed symptom clear: a trigger refuses the clear of a symptom that the
correlation rule clears with its root cause. The root cause is cleared first,
so its clear is committed: it must get its audit record and its event, and the
event must not list the symptom. When the refused symptom is the second one, the
answer and the event list the first one, which was cleared.

A refused status update: the clear deletes the snapshots and updates the status
in one transaction, so a trigger that refuses the update keeps the snapshots.
"""

import os
import shutil
import sqlite3
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault, FaultEvent
from ros2_medkit_msgs.srv import ClearFault, ReportFault
from sensor_msgs.msg import Temperature

EVENT_TOPIC = '/fault_manager/events'
EVENT_TIMEOUT_SEC = 30.0
# Read by every fault read, and not by the clear's write.
RENAMED_COLUMN = 'last_passed_ns'
# A root cause and a symptom of the estop_cascade rule in test_correlation.yaml.
ROOT_CODE = 'ESTOP_001'
SYMPTOM_CODE = 'MOTOR_COMM_1'
REFUSED = 'refused by the test'
# Captured for every confirmed fault, as the only snapshot topic.
SNAPSHOT_TOPIC = '/clear_test/reading'
PUBLISH_PERIOD_SEC = 0.05

_temp_dirs = []


def _faults_db():
    return os.path.join(_temp_dirs[0], 'faults.db')


def _audit_db():
    return os.path.join(_temp_dirs[0], 'fault_audit.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager with the audit log and the correlation rules on."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='clear_storage_failed_'))
    correlation_config = os.path.join(
        get_package_share_directory('ros2_medkit_fault_manager'), 'test', 'test_correlation.yaml')
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _faults_db(),
            'confirmation_threshold': -1,
            'auto_confirm_after_sec': 0.0,
            'snapshots.enabled': True,
            'snapshots.default_topics': [SNAPSHOT_TOPIC],
            'snapshots.background_capture': False,
            'snapshots.timeout_sec': 3.0,
            'audit_log.enabled': True,
            'correlation.config_file': correlation_config,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestClearStorageFailed(unittest.TestCase):
    """A committed clear is announced; a clear that is not committed is not."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_clear_storage_failed_client')
            cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
            cls.reading_publisher = cls.node.create_publisher(Temperature, SNAPSHOT_TOPIC, 10)
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            cls.events = []
            cls.events_lock = threading.Lock()
            cls.event_sub = cls.node.create_subscription(
                FaultEvent, EVENT_TOPIC, cls._on_event, 100)
            for client in (cls.report_client, cls.clear_client):
                assert client.wait_for_service(timeout_sec=EVENT_TIMEOUT_SEC), \
                    f'{client.srv_name} not available'
            # An empty fault_code is rejected before the storage is touched.
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.clear_client, ClearFault.Request())):
                assert cls._answered(client, request) is not None, \
                    f'{client.srv_name} never answered a call'
            # An event sent before the subscription matched is lost.
            deadline = time.monotonic() + EVENT_TIMEOUT_SEC
            while time.monotonic() < deadline and cls.node.count_publishers(EVENT_TOPIC) == 0:
                rclpy.spin_once(cls.node, timeout_sec=0.1)
            assert cls.node.count_publishers(EVENT_TOPIC) > 0, 'the event publisher never matched'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_event(cls, msg):
        with cls.events_lock:
            cls.events.append(msg)

    @classmethod
    def _answered(cls, client, request):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + EVENT_TIMEOUT_SEC
        while time.monotonic() < deadline:
            future = client.call_async(request)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=2.0)
            if future.done():
                return future.result()
        return None

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=EVENT_TIMEOUT_SEC)
        self.assertTrue(future.done(), f'{client.srv_name} got no answer')
        return future.result()

    def _report(self, code):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'clear storage failed test'
        request.source_id = '/clear_test'
        self.assertTrue(self._call(self.report_client, request).accepted)

    def _clear(self, code):
        request = ClearFault.Request()
        request.fault_code = code
        return self._call(self.clear_client, request)

    def _events(self, code, event_type):
        with self.events_lock:
            return [e for e in self.events
                    if e.fault.fault_code == code and e.event_type == event_type]

    def _wait_event(self, code, event_type):
        deadline = time.monotonic() + EVENT_TIMEOUT_SEC
        while time.monotonic() < deadline:
            found = self._events(code, event_type)
            if found:
                return found[0]
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return None

    def _drain_events(self, sentinel):
        """Confirm `sentinel` and wait for its event: one publisher delivers in order."""
        self._report(sentinel)
        self.assertIsNotNone(self._wait_event(sentinel, FaultEvent.EVENT_CONFIRMED),
                             'the sentinel was never announced')

    @staticmethod
    def _sql(sql, *args):
        conn = sqlite3.connect(_faults_db(), isolation_level=None, timeout=30.0)
        try:
            return conn.execute(sql, args).fetchall()
        finally:
            conn.close()

    def _status(self, code):
        return self._sql('SELECT status FROM faults WHERE fault_code = ?', code)[0][0]

    @staticmethod
    def _audited_clears(code):
        conn = sqlite3.connect(_audit_db(), timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status FROM audit_log '
                "WHERE fault_code = ? AND transition = 'cleared' ORDER BY seq", (code,)).fetchall()
        finally:
            conn.close()

    def test_01_failed_read_clears_nothing(self):
        code = 'CLEAR_READ_FAILS'
        self._report(code)
        self._sql(f'ALTER TABLE faults RENAME COLUMN {RENAMED_COLUMN} TO renamed_by_test')
        try:
            refused = self._clear(code)
        finally:
            self._sql(f'ALTER TABLE faults RENAME COLUMN renamed_by_test TO {RENAMED_COLUMN}')
        self.assertFalse(refused.success, 'a clear whose read failed answered success')
        self.assertIn(RENAMED_COLUMN, refused.message)
        self.assertEqual(self._status(code), Fault.STATUS_CONFIRMED,
                         'a clear whose read failed was committed')
        self.assertEqual(self._audited_clears(code), [])

        cleared = self._clear(code)
        self.assertTrue(cleared.success, cleared.message)
        self.assertIsNotNone(self._wait_event(code, FaultEvent.EVENT_CLEARED))
        self._drain_events('CLEAR_READ_FAILS_SENTINEL')
        self.assertEqual(len(self._events(code, FaultEvent.EVENT_CLEARED)), 1)
        self.assertEqual(self._audited_clears(code), [('clear_service', Fault.STATUS_CLEARED)])

    def test_02_failed_symptom_clear_still_announces_the_root(self):
        self._report(ROOT_CODE)
        self._report(SYMPTOM_CODE)
        self._sql('CREATE TRIGGER refuse_symptom_clear BEFORE UPDATE OF status ON faults '
                  f"WHEN OLD.fault_code = '{SYMPTOM_CODE}' "
                  f"BEGIN SELECT RAISE(ABORT, '{REFUSED}'); END")
        try:
            answer = self._clear(ROOT_CODE)
        finally:
            self._sql('DROP TRIGGER refuse_symptom_clear')
        self.assertFalse(answer.success, 'the refused symptom clear was not reported')
        self.assertIn(REFUSED, answer.message)
        # The root cause was cleared before the symptom: that clear is committed.
        self.assertEqual(self._status(ROOT_CODE), Fault.STATUS_CLEARED)
        self.assertEqual(self._status(SYMPTOM_CODE), Fault.STATUS_CONFIRMED)

        event = self._wait_event(ROOT_CODE, FaultEvent.EVENT_CLEARED)
        self.assertIsNotNone(event, 'the committed clear of the root cause was not announced')
        self.assertEqual(event.fault.status, Fault.STATUS_CLEARED)
        self.assertEqual(list(event.auto_cleared_codes), [],
                         'the event lists a symptom whose clear was refused')
        self._drain_events('CLEAR_SYMPTOM_SENTINEL')
        self.assertEqual(len(self._events(ROOT_CODE, FaultEvent.EVENT_CLEARED)), 1)
        self.assertEqual(self._audited_clears(ROOT_CODE),
                         [('clear_service', Fault.STATUS_CLEARED)])
        self.assertEqual(self._audited_clears(SYMPTOM_CODE), [])

    def test_03_refused_status_update_keeps_the_snapshots(self):
        code = 'CLEAR_KEEPS_SNAPSHOTS'
        reading = Temperature()
        reading.temperature = 42.0
        # Publishes while the test spins, so the capture finds a message.
        publish_timer = self.node.create_timer(
            PUBLISH_PERIOD_SEC, lambda: self.reading_publisher.publish(reading))
        self.addCleanup(self.node.destroy_timer, publish_timer)
        self._report(code)

        def snapshots():
            return self._sql('SELECT COUNT(*) FROM snapshots WHERE fault_code = ?', code)[0][0]
        deadline = time.monotonic() + EVENT_TIMEOUT_SEC
        while time.monotonic() < deadline and snapshots() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        captured = snapshots()
        self.assertGreater(captured, 0, 'the confirmation captured no snapshot')

        self._sql('CREATE TRIGGER refuse_status_update BEFORE UPDATE OF status ON faults '
                  f"WHEN OLD.fault_code = '{code}' "
                  f"BEGIN SELECT RAISE(ABORT, '{REFUSED}'); END")
        try:
            refused = self._clear(code)
        finally:
            self._sql('DROP TRIGGER refuse_status_update')
        self.assertFalse(refused.success, 'a refused clear answered success')
        self.assertIn(REFUSED, refused.message)
        self.assertEqual(self._status(code), Fault.STATUS_CONFIRMED)
        self.assertEqual(snapshots(), captured, 'a refused clear deleted the snapshots')

        cleared = self._clear(code)
        self.assertTrue(cleared.success, cleared.message)
        self.assertEqual(self._status(code), Fault.STATUS_CLEARED)
        self.assertEqual(snapshots(), 0, 'the clear kept the snapshots')

    def test_04_refused_second_symptom_keeps_the_first_in_the_answer(self):
        # Muted in report order, so the auto-clear clears them in that order.
        first, second = 'MOTOR_COMM_4', 'DRIVE_4'
        cleared_before = len(self._events(ROOT_CODE, FaultEvent.EVENT_CLEARED))
        self._report(ROOT_CODE)
        self._report(first)
        self._report(second)
        self._sql('CREATE TRIGGER refuse_second_symptom_clear BEFORE UPDATE OF status ON faults '
                  f"WHEN OLD.fault_code = '{second}' "
                  f"BEGIN SELECT RAISE(ABORT, '{REFUSED}'); END")
        try:
            answer = self._clear(ROOT_CODE)
        finally:
            self._sql('DROP TRIGGER refuse_second_symptom_clear')
        self.assertEqual(self._status(first), Fault.STATUS_CLEARED,
                         'the first symptom was not cleared; the test shows nothing')
        self.assertEqual(self._status(second), Fault.STATUS_CONFIRMED)
        self.assertFalse(answer.success, 'the refused symptom clear was not reported')
        self.assertIn(REFUSED, answer.message)
        self.assertEqual(list(answer.auto_cleared_codes), [first],
                         'the answer does not list the symptom that was cleared')

        deadline = time.monotonic() + EVENT_TIMEOUT_SEC
        while (time.monotonic() < deadline
               and len(self._events(ROOT_CODE, FaultEvent.EVENT_CLEARED)) == cleared_before):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        events = self._events(ROOT_CODE, FaultEvent.EVENT_CLEARED)[cleared_before:]
        self.assertEqual([list(e.auto_cleared_codes) for e in events], [[first]])
        self.assertEqual(self._audited_clears(first),
                         [('correlation_auto_clear', Fault.STATUS_CLEARED)])
        self.assertEqual(self._audited_clears(second), [])


@launch_testing.post_shutdown_test()
class TestClearStorageFailedShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
