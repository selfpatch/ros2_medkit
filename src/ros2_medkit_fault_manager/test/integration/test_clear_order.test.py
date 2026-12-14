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
A ClearFault never overtakes an earlier report of the same code.

(a) Under the write lock a CRITICAL FAILED for a code is sent. Once the fault
manager logs that the storage refuses writes, it holds the report, and a
ClearFault for the code is sent. The clear cannot commit within
clear_timeout_sec, so it answers success=false; it is never applied later.
After the release the report is stored and the fault stays CONFIRMED.

(b) Without a lock, FAILED, its answer, then ClearFault: the fault ends CLEARED.
DDS does not order the requests of two services, so the clear waits for the
report's answer.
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
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ClearFault, GetFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    RESEND_AFTER_RELEASE_SEC, STORAGE_UNAVAILABLE, WriteLock)

CLEAR_TIMEOUT_SEC = 1.0
# A refused clear answers within this time of its send.
CLEAR_ANSWER_BOUND_SEC = CLEAR_TIMEOUT_SEC + 1.5
DEADLINE_SEC = 30.0

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager with a short clear timeout on a SQLite file the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='clear_order_'))
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'clear_timeout_sec': CLEAR_TIMEOUT_SEC,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestClearOrder(unittest.TestCase):
    """Report and clear keep their order."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_clear_order_client')
            cls.report_client = report_client(cls.node)
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            for client in (cls.report_client, cls.clear_client, cls.get_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.clear_client, ClearFault.Request()),
                                    (cls.get_client, GetFault.Request())):
                assert call_until_answered(cls.node, client, request) is not None, \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _status(self, code):
        request = GetFault.Request()
        request.fault_code = code
        response = call(self.node, self.get_client, request)
        self.assertIsNotNone(response, f'GetFault {code} got no answer')
        self.assertTrue(response.success, f'{code}: {response.error_message}')
        return response.fault.status

    def _spin_until_done(self, reporter, future, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and not future.done():
            reporter.spin()
        return future.result() if future.done() else None

    def test_a_clear_under_lock_fails_and_is_never_applied(self, proc_output, fault_manager_node):
        code = 'CLEAR_ORDER_LOCKED'
        reporter = Reporter(self.node, self.report_client)
        lock = WriteLock(_db_path())
        try:
            reporter.send(failed_request(code, severity=Fault.SEVERITY_CRITICAL))
            self.assertTrue(
                reporter.spin_until(
                    lambda: count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE) >= 1,
                    DEADLINE_SEC),
                'the fault manager never logged that the storage refuses writes')
            clear = ClearFault.Request()
            clear.fault_code = code
            sent_at = time.monotonic()
            future = self.clear_client.call_async(clear)
            answer = self._spin_until_done(reporter, future, DEADLINE_SEC)
            answer_sec = time.monotonic() - sent_at
            self.assertIsNotNone(answer, 'ClearFault got no answer while the lock was held')
            self.assertLessEqual(answer_sec, CLEAR_ANSWER_BOUND_SEC,
                                 f'the refused clear answered after {answer_sec:.2f}s')
            self.assertFalse(answer.success, 'a clear that could not commit answered success')
            self.assertNotEqual(answer.message, '', 'the refused clear gave no reason')
            self.assertFalse(reporter.answered(code), 'the report was answered under the lock')
        finally:
            lock.release()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC),
                        'the report got no answer after the release')
        self.assertEqual(reporter.answers(code)[0], True, 'the report was refused')
        # Writes run in arrival order: once this later report is answered, a clear still queued
        # would have run.
        marker = 'CLEAR_ORDER_MARKER'
        reporter.send(failed_request(marker))
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(marker), DEADLINE_SEC),
                        'the marker report got no answer')
        cleared = re.compile(rf'Fault cleared: {code}\b')
        self.assertEqual(count_lines(proc_output, fault_manager_node, cleared), 0,
                         'the refused clear was applied after it was answered')
        self.assertEqual(self._status(code), Fault.STATUS_CONFIRMED,
                         'the refused clear was applied after it was answered')

    def test_b_clear_after_report_clears(self):
        code = 'CLEAR_ORDER_FREE'
        reporter = Reporter(self.node, self.report_client)
        reporter.send(failed_request(code, severity=Fault.SEVERITY_CRITICAL))
        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC), 'no answer')
        self.assertEqual(reporter.answers(code)[0], True, 'the report was refused')
        clear = ClearFault.Request()
        clear.fault_code = code
        answer = call(self.node, self.clear_client, clear)
        self.assertIsNotNone(answer, 'ClearFault got no answer')
        self.assertTrue(answer.success, answer.message)
        self.assertEqual(self._status(code), Fault.STATUS_CLEARED)


@launch_testing.post_shutdown_test()
class TestClearOrderShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
