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
Reads and writes that change nothing answer at once while another process holds the write lock.

The test stores one fault, then holds the write lock and sends a second report,
which waits. ListFaults and GetFault of the stored fault must each answer
within READ_BOUND_SEC. After the release the waiting report is stored.

GetRosbag of a recording whose bag file is gone deletes the stale row; under
the lock it answers within READ_BOUND_SEC, and a ListFaults sent after it too.

A PASSED for an unknown code and for a CLEARED code writes nothing, and each
answers accepted=true within READ_BOUND_SEC under the lock, also from a second
client while a FAILED of another code waits for the lock.
"""

import os
import shutil
import sqlite3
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
from ros2_medkit_msgs.srv import ClearFault, GetFault, GetRosbag, ListFaults, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    ALL_STATUSES, call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    RESEND_AFTER_RELEASE_SEC, STORAGE_UNAVAILABLE, WriteLock)

READ_BOUND_SEC = 1.0
STORED_CODE = 'READ_STORED'
WAITING_CODE = 'READ_WAITING'
STALE_RECORDING = 'read_stale_recording'
CLEARED_CODE = 'READ_CLEARED'
BEHIND_WAITING_CODE = 'READ_BEHIND_WAITING'
BEHIND_CLEARED_CODE = 'READ_BEHIND_CLEARED'
BEHIND_UNKNOWN_CODE = 'READ_BEHIND_NEVER_REPORTED'
UNKNOWN_CODE = 'READ_NEVER_REPORTED'
DEADLINE_SEC = 30.0

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on a SQLite file the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='reads_during_refused_write_'))
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestReadsDuringRefusedWrite(unittest.TestCase):
    """A refused write does not hold up reads."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_reads_during_refused_write_client')
            cls.report_client = report_client(cls.node)
            cls.second_client = report_client(cls.node)
            cls.list_client = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            cls.rosbag_client = cls.node.create_client(GetRosbag, '/fault_manager/get_rosbag')
            clients = (cls.report_client, cls.second_client, cls.list_client, cls.get_client,
                       cls.clear_client, cls.rosbag_client)
            for client in clients:
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.second_client, ReportFault.Request()),
                                    (cls.list_client, ListFaults.Request()),
                                    (cls.get_client, GetFault.Request()),
                                    (cls.clear_client, ClearFault.Request()),
                                    (cls.rosbag_client, GetRosbag.Request())):
                assert call_until_answered(cls.node, client, request) is not None, \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _timed(self, client, request):
        started = time.monotonic()
        response = call(self.node, client, request, timeout_sec=DEADLINE_SEC)
        return response, time.monotonic() - started

    def test_reads_answer_while_a_write_waits(self, proc_output, fault_manager_node):
        stored = Reporter(self.node, self.report_client)
        stored.send(failed_request(STORED_CODE))
        self.assertTrue(stored.spin_until(stored.all_answered, DEADLINE_SEC),
                        'first report unanswered')
        self.assertEqual(stored.answers(STORED_CODE)[0], True)

        waiting = Reporter(self.node, self.report_client)
        lock = WriteLock(_db_path())
        try:
            waiting.send(failed_request(WAITING_CODE))
            # One resend: the fault manager had the report for one ack timeout.
            self.assertTrue(
                waiting.spin_until(lambda: waiting.sends(WAITING_CODE) >= 2, DEADLINE_SEC))

            list_request = ListFaults.Request()
            list_request.statuses = ALL_STATUSES
            listed, list_sec = self._timed(self.list_client, list_request)
            get_request = GetFault.Request()
            get_request.fault_code = STORED_CODE
            got, get_sec = self._timed(self.get_client, get_request)

            self.assertIsNotNone(listed, 'ListFaults got no answer')
            self.assertLessEqual(list_sec, READ_BOUND_SEC, f'ListFaults took {list_sec:.2f}s')
            self.assertIn(STORED_CODE, [f.fault_code for f in listed.faults])
            self.assertIsNotNone(got, 'GetFault got no answer')
            self.assertLessEqual(get_sec, READ_BOUND_SEC, f'GetFault took {get_sec:.2f}s')
            self.assertTrue(got.success, got.error_message)

            self.assertFalse(waiting.answered(WAITING_CODE),
                             'the report was answered under the lock')
            self.assertGreaterEqual(
                count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE), 1,
                'the fault manager never logged that the storage refuses writes')
        finally:
            lock.release()
        waiting.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(waiting.spin_until(waiting.all_answered, DEADLINE_SEC),
                        'the waiting report got no answer after the release')
        self.assertEqual(waiting.answers(WAITING_CODE)[0], True)
        get_request = GetFault.Request()
        get_request.fault_code = WAITING_CODE
        got = call(self.node, self.get_client, get_request)
        self.assertIsNotNone(got)
        self.assertTrue(got.success, 'the waiting report was not stored after the release')

    def test_stale_rosbag_row_does_not_hold_the_executor(self):
        conn = sqlite3.connect(_db_path(), isolation_level=None, timeout=30.0)
        try:
            conn.execute(
                'INSERT INTO rosbag_files (fault_code, recording_id, file_path, format, '
                'duration_sec, size_bytes, created_at_ns) VALUES (?, ?, ?, ?, ?, ?, ?)',
                ('READ_STALE', STALE_RECORDING, '/nonexistent/read_stale_bag', 'mcap', 1.0, 10, 1))
        finally:
            conn.close()
        lock = WriteLock(_db_path())
        try:
            request = GetRosbag.Request()
            request.recording_id = STALE_RECORDING
            rosbag, rosbag_sec = self._timed(self.rosbag_client, request)
            listed, list_sec = self._timed(self.list_client, ListFaults.Request())
        finally:
            lock.release()
        self.assertIsNotNone(rosbag, 'GetRosbag got no answer')
        self.assertLessEqual(rosbag_sec, READ_BOUND_SEC, f'GetRosbag took {rosbag_sec:.2f}s')
        self.assertFalse(rosbag.success, 'a recording without its bag file was served')
        self.assertIsNotNone(listed, 'ListFaults got no answer')
        self.assertLessEqual(list_sec, READ_BOUND_SEC,
                             f'ListFaults after GetRosbag took {list_sec:.2f}s')

    def test_passed_that_changes_nothing_answers_under_lock(self):
        cleared = Reporter(self.node, self.report_client)
        cleared.send(failed_request(CLEARED_CODE))
        self.assertTrue(cleared.spin_until(cleared.all_answered, DEADLINE_SEC), 'no answer')
        clear = ClearFault.Request()
        clear.fault_code = CLEARED_CODE
        answer = call(self.node, self.clear_client, clear)
        self.assertIsNotNone(answer, 'ClearFault got no answer')
        self.assertTrue(answer.success, answer.message)

        lock = WriteLock(_db_path())
        try:
            for code in (UNKNOWN_CODE, CLEARED_CODE):
                request = failed_request(code)
                request.event_type = ReportFault.Request.EVENT_PASSED
                passed, passed_sec = self._timed(self.report_client, request)
                self.assertIsNotNone(passed, f'PASSED {code} got no answer under the lock')
                self.assertLessEqual(passed_sec, READ_BOUND_SEC,
                                     f'PASSED {code} took {passed_sec:.2f}s under the lock')
                self.assertTrue(passed.accepted, f'PASSED {code} was refused')
        finally:
            lock.release()

    def test_passed_that_changes_nothing_answers_behind_a_waiting_report(
            self, proc_output, fault_manager_node):
        cleared = Reporter(self.node, self.report_client)
        cleared.send(failed_request(BEHIND_CLEARED_CODE))
        self.assertTrue(cleared.spin_until(cleared.all_answered, DEADLINE_SEC), 'no answer')
        clear = ClearFault.Request()
        clear.fault_code = BEHIND_CLEARED_CODE
        answer = call(self.node, self.clear_client, clear)
        self.assertIsNotNone(answer, 'ClearFault got no answer')
        self.assertTrue(answer.success, answer.message)

        before = count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
        waiting = Reporter(self.node, self.report_client)
        lock = WriteLock(_db_path())
        try:
            waiting.send(failed_request(BEHIND_WAITING_CODE))
            self.assertTrue(
                waiting.spin_until(
                    lambda: count_lines(proc_output, fault_manager_node,
                                        STORAGE_UNAVAILABLE) > before,
                    DEADLINE_SEC),
                'the fault manager never logged that the storage refuses writes')
            for code in (BEHIND_UNKNOWN_CODE, BEHIND_CLEARED_CODE):
                request = failed_request(code)
                request.event_type = ReportFault.Request.EVENT_PASSED
                passed, passed_sec = self._timed(self.second_client, request)
                self.assertIsNotNone(passed, f'PASSED {code} got no answer behind the FAILED')
                self.assertLessEqual(passed_sec, READ_BOUND_SEC,
                                     f'PASSED {code} took {passed_sec:.2f}s behind the FAILED')
                self.assertTrue(passed.accepted, f'PASSED {code} was refused')
            self.assertFalse(waiting.answered(BEHIND_WAITING_CODE),
                             'the FAILED was answered under the lock')
        finally:
            lock.release()
        waiting.resend_after_sec = RESEND_AFTER_RELEASE_SEC
        self.assertTrue(waiting.spin_until(waiting.all_answered, DEADLINE_SEC),
                        'the FAILED got no answer after the release')


@launch_testing.post_shutdown_test()
class TestReadsDuringRefusedWriteShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
