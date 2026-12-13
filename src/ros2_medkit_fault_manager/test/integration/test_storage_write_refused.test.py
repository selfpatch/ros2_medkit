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
A write the SQLite storage refuses fails that request, not the process.

The test holds the write lock of the fault database from its own connection.
The database is in WAL mode, so the node still reads, and its next write waits
out the busy timeout and fails with "database is locked". ReportFault must
answer accepted=false, the time-based confirmation timer must log and keep
running, and both must work again once the lock is released.
"""

import os
import re
import shutil
import sqlite3
import tempfile
import time
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ListFaults, ReportFault

# sqlite3_busy_timeout(db_, 5000) in sqlite_fault_storage.cpp.
BUSY_TIMEOUT_SEC = 5.0

# One busy timeout for the refusal, one more as margin for sanitizer builds.
REFUSAL_DEADLINE_SEC = 2 * BUSY_TIMEOUT_SEC

# Below -1, so a first FAILED stays PREFAILED and only the timer confirms it.
CONFIRMATION_THRESHOLD = -2
AUTO_CONFIRM_SEC = 3.0

# The timer runs once a second: the window, one tick, one busy timeout, then margin.
TIMER_DEADLINE_SEC = AUTO_CONFIRM_SEC + 1.0 + BUSY_TIMEOUT_SEC + 20.0

ALL_STATUSES = ['PREFAILED', 'PREPASSED', 'CONFIRMED', 'HEALED', 'CLEARED']

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on a SQLite file the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='storage_write_refused_'))

    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'confirmation_threshold': CONFIRMATION_THRESHOLD,
            'auto_confirm_after_sec': AUTO_CONFIRM_SEC,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )

    return (
        LaunchDescription([
            fault_manager_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'fault_manager_node': fault_manager_node},
    )


class WriteLock:
    """The write lock of the fault database, held from the test's own connection."""

    def __init__(self, path):
        self._conn = sqlite3.connect(path, isolation_level=None, timeout=30.0)
        # WAL mode: other connections keep reading, every writer waits.
        self._conn.execute('BEGIN EXCLUSIVE')

    def release(self):
        self._conn.execute('ROLLBACK')
        self._conn.close()


class TestStorageWriteRefused(unittest.TestCase):
    """A refused write fails one request or one timer pass, and the node keeps serving."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_storage_write_refused_client')
            cls.report_client = cls.node.create_client(
                ReportFault, '/fault_manager/report_fault')
            cls.list_client = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
            assert cls.report_client.wait_for_service(timeout_sec=30.0), \
                'report_fault service not available'
            assert cls.list_client.wait_for_service(timeout_sec=30.0), \
                'list_faults service not available'
            # An empty fault_code is rejected before any write; ListFaults only reads.
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.list_client, ListFaults.Request())):
                assert cls._wait_until_answered(client, request), \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _wait_until_answered(cls, client, request, timeout_sec=30.0):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            future = client.call_async(request)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=2.0)
            if future.done():
                return True
        return False

    def _call(self, client, request, timeout_sec=30.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)
        return future.result() if future.done() else None

    def _report_failed(self, fault_code, timeout_sec=30.0):
        request = ReportFault.Request()
        request.fault_code = fault_code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'storage write refused test'
        request.source_id = '/storage_test'
        return self._call(self.report_client, request, timeout_sec)

    def _codes(self, statuses):
        request = ListFaults.Request()
        request.statuses = statuses
        response = self._call(self.list_client, request)
        self.assertIsNotNone(response, 'ListFaults got no answer: the fault manager stopped')
        return [fault.fault_code for fault in response.faults]

    def _wait_for_status(self, fault_code, status, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if fault_code in self._codes([status]):
                return True
            rclpy.spin_once(self.node, timeout_sec=0.2)
        return False

    def test_01_report_under_lock_is_refused_then_stored(self, proc_output, fault_manager_node):
        """Under the lock ReportFault answers accepted=false and reads go on; then it stores."""
        code = 'STORAGE_LOCKED_REPORT'
        lock = WriteLock(_db_path())
        try:
            started = time.monotonic()
            response = self._report_failed(code, timeout_sec=REFUSAL_DEADLINE_SEC)
            elapsed = time.monotonic() - started
            self.assertIsNotNone(
                response,
                f'ReportFault got no answer within {REFUSAL_DEADLINE_SEC}s: the refused write '
                'ended the fault manager')
            self.assertFalse(response.accepted, 'a write the storage refused was accepted')
            self.assertLessEqual(elapsed, REFUSAL_DEADLINE_SEC)
            proc_output.assertWaitFor(
                expected_output=re.compile(r'ReportFault failed: .*database is locked'),
                process=fault_manager_node, timeout=10.0)

            self.assertNotIn(code, self._codes(ALL_STATUSES),
                             'the refused report is listed although its write failed')
        finally:
            lock.release()

        response = self._report_failed(code)
        self.assertIsNotNone(response, 'ReportFault got no answer after the lock was released')
        self.assertTrue(response.accepted, 'the report after the lock was released was refused')
        self.assertIn(code, self._codes(ALL_STATUSES),
                      'the report after the lock was released was not stored')

    def test_02_timer_under_lock_logs_and_retries(self, proc_output, fault_manager_node):
        """The confirmation timer logs the refused write, changes nothing, and confirms after."""
        code = 'STORAGE_LOCKED_TIMER'
        response = self._report_failed(code)
        self.assertIsNotNone(response, 'ReportFault got no answer')
        self.assertTrue(response.accepted)

        lock = WriteLock(_db_path())
        try:
            self.assertIn(code, self._codes(['PREFAILED']),
                          'the fault left PREFAILED before the lock was taken')
            proc_output.assertWaitFor(
                expected_output=re.compile(r'auto_confirm timer failed.*database is locked'),
                process=fault_manager_node, timeout=TIMER_DEADLINE_SEC)

            self.assertIn(code, self._codes(['PREFAILED']),
                          'the refused confirmation changed the fault')
            self.assertNotIn(code, self._codes(['CONFIRMED']),
                             'the fault confirmed although the write was refused')
        finally:
            lock.release()

        self.assertTrue(
            self._wait_for_status(code, 'CONFIRMED', TIMER_DEADLINE_SEC),
            'the timer did not confirm the fault after the lock was released')


@launch_testing.post_shutdown_test()
class TestStorageWriteRefusedShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
