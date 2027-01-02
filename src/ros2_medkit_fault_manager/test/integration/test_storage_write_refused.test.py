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
A write the SQLite storage refuses delays the request; it does not refuse it.

The test holds the write lock of the fault database from its own connection.
The database is in WAL mode, so the node still reads and its writes are
refused. ReportFault must not answer accepted=false: the report waits and is
stored once the lock is released. Each outage logs one ERROR and its end one
INFO. That ERROR also covers the time-based confirmation: ticks refused during
the outage log no ERROR of their own. The timer keeps running and confirms
once the lock is released.
"""

import os
import re
import shutil
import sys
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
from ros2_medkit_msgs.srv import ListFaults, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    ALL_STATUSES, call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    RESEND_AFTER_RELEASE_SEC, STORAGE_UNAVAILABLE, WriteLock, WRITES_RESUMED)

# Below -1, so a first FAILED stays PREFAILED and only the timer confirms it.
CONFIRMATION_THRESHOLD = -2
AUTO_CONFIRM_SEC = 3.0

# The timer runs once a second: the window, one tick, then margin for sanitizer builds.
TIMER_DEADLINE_SEC = AUTO_CONFIRM_SEC + 1.0 + 20.0

# How long the fault manager may take to log that the storage refuses writes.
OUTAGE_LOG_SEC = 10.0

# Ticks refused while the lock is held.
REFUSED_TICKS = 3
# Every ERROR line that reports a refused write or a failed timer pass.
OUTAGE_ERROR = re.compile(r'\[ERROR\].*(storage unavailable|timer failed|Timer tick failed)')
# The writer's DEBUG line for a tick the storage refused.
TICK_REFUSED = re.compile(r'Tick refused by the fault storage')

# Commit after the release: one writer back-off, then margin for sanitizer builds.
STORE_DEADLINE_SEC = 15.0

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
        ros_arguments=['--log-level', 'fault_manager.writer:=debug'],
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


class TestStorageWriteRefused(unittest.TestCase):
    """A refused write delays a report or one timer pass, and the node keeps serving."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_storage_write_refused_client')
            cls.report_client = report_client(cls.node)
            cls.list_client = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
            assert cls.report_client.wait_for_service(timeout_sec=30.0), \
                'report_fault service not available'
            assert cls.list_client.wait_for_service(timeout_sec=30.0), \
                'list_faults service not available'
            # An empty fault_code is rejected before any write; ListFaults only reads.
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.list_client, ListFaults.Request())):
                assert call_until_answered(cls.node, client, request) is not None, \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _codes(self, statuses):
        request = ListFaults.Request()
        request.statuses = statuses
        response = call(self.node, self.list_client, request)
        self.assertIsNotNone(response, 'ListFaults got no answer: the fault manager stopped')
        return [fault.fault_code for fault in response.faults]

    def _wait_for_status(self, fault_code, status, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if fault_code in self._codes([status]):
                return True
            rclpy.spin_once(self.node, timeout_sec=0.2)
        return False

    def _wait_for_line_count(self, reporter, proc_output, process, pattern, count, timeout_sec):
        """Spin the reporter until `pattern` matched `count` lines of the node's output."""
        return reporter.spin_until(
            lambda: count_lines(proc_output, process, pattern) >= count, timeout_sec)

    def _outage(self, cycle, proc_output, fault_manager_node):
        """Report three codes under the lock; none is refused, all are stored after it."""
        codes = [f'STORAGE_LOCKED_{cycle}_{i}' for i in range(3)]
        reporter = Reporter(self.node, self.report_client)
        lock = WriteLock(_db_path())
        try:
            for code in codes:
                reporter.send(failed_request(code, description='storage write refused test'))
            self.assertTrue(
                self._wait_for_line_count(reporter, proc_output, fault_manager_node,
                                          STORAGE_UNAVAILABLE, cycle, OUTAGE_LOG_SEC),
                f'outage {cycle}: the fault manager never logged that the storage refuses writes')
            self.assertEqual(reporter.refused(), [],
                             'a report was answered accepted=false while writes were refused')
            listed = self._codes(ALL_STATUSES)
            for code in codes:
                self.assertFalse(reporter.answered(code),
                                 f'{code} was answered although its write was refused')
                self.assertNotIn(code, listed, f'{code} is listed although its write was refused')
        finally:
            lock.release()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(reporter.spin_until(reporter.all_answered, STORE_DEADLINE_SEC),
                        f'outage {cycle}: a report got no answer after the lock was released')
        self.assertEqual(reporter.refused(), [], 'a report was answered accepted=false')
        listed = self._codes(ALL_STATUSES)
        for code in codes:
            self.assertIn(code, listed, f'{code} was not stored after the lock was released')
        self.assertTrue(
            self._wait_for_line_count(reporter, proc_output, fault_manager_node,
                                      WRITES_RESUMED, cycle, OUTAGE_LOG_SEC),
            f'outage {cycle}: the fault manager never logged that writes resumed')

    def test_01_reports_under_lock_wait_and_are_stored(self, proc_output, fault_manager_node):
        """Two outages in a row: nothing refused, all stored, one ERROR and one INFO each."""
        self._outage(1, proc_output, fault_manager_node)
        self._outage(2, proc_output, fault_manager_node)
        self.assertEqual(count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE), 2,
                         'expected one "storage unavailable" ERROR per outage')
        self.assertEqual(count_lines(proc_output, fault_manager_node, WRITES_RESUMED), 2,
                         'expected one "storage writes resumed" INFO per outage')

    def test_02_timer_under_lock_logs_one_error(self, proc_output, fault_manager_node):
        """Refused confirmation passes log one ERROR, change nothing, and confirm after."""
        code = 'STORAGE_LOCKED_TIMER'
        reporter = Reporter(self.node, self.report_client)
        reporter.send(failed_request(code, description='storage write refused test'))
        self.assertTrue(reporter.spin_until(reporter.all_answered, STORE_DEADLINE_SEC),
                        'ReportFault got no answer')
        self.assertEqual(reporter.answers(code)[0], True)

        errors_before = count_lines(proc_output, fault_manager_node, OUTAGE_ERROR)
        resumed_before = count_lines(proc_output, fault_manager_node, WRITES_RESUMED)
        refused_before = count_lines(proc_output, fault_manager_node, TICK_REFUSED)
        lock = WriteLock(_db_path())
        try:
            self.assertIn(code, self._codes(['PREFAILED']),
                          'the fault left PREFAILED before the lock was taken')
            self.assertTrue(
                reporter.spin_until(
                    lambda: (count_lines(proc_output, fault_manager_node, TICK_REFUSED)
                             - refused_before >= REFUSED_TICKS
                             or count_lines(proc_output, fault_manager_node, OUTAGE_ERROR)
                             - errors_before >= 2),
                    TIMER_DEADLINE_SEC + REFUSED_TICKS),
                f'{REFUSED_TICKS} confirmation passes were not refused while the lock was held')
            errors = count_lines(proc_output, fault_manager_node, OUTAGE_ERROR) - errors_before
            self.assertEqual(errors, 1, f'{errors} ERROR lines for one outage of the timer')
            proc_output.assertWaitFor(
                expected_output=re.compile(r'\[ERROR\].*storage unavailable.*database is locked'),
                process=fault_manager_node, timeout=1.0)

            self.assertIn(code, self._codes(['PREFAILED']),
                          'the refused confirmation changed the fault')
            self.assertNotIn(code, self._codes(['CONFIRMED']),
                             'the fault confirmed although the write was refused')
        finally:
            lock.release()

        self.assertTrue(
            self._wait_for_status(code, 'CONFIRMED', TIMER_DEADLINE_SEC),
            'the timer did not confirm the fault after the lock was released')
        self.assertTrue(
            self._wait_for_line_count(reporter, proc_output, fault_manager_node, WRITES_RESUMED,
                                      resumed_before + 1, OUTAGE_LOG_SEC),
            'the end of the timer outage was not logged')
        self.assertEqual(
            count_lines(proc_output, fault_manager_node, OUTAGE_ERROR) - errors_before, 1,
            'the timer logged an ERROR after the outage ended')


@launch_testing.post_shutdown_test()
class TestStorageWriteRefusedShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
