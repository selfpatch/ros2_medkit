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
A burst of reports while writes wait counts each report once.

The test holds the write lock while one client sends 35 codes from several
sources and resends each one until it was sent six times, as the FaultReporter
does. With confirmation_threshold -2 one FAILED leaves a fault PREFAILED, so a
resend counted as a second event shows up as CONFIRMED. After the release the
latest request of every code is answered accepted=true within a bound, with
no further resend, and every fault is PREFAILED with occurrence_count 1.
"""

import os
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
from ros2_medkit_msgs.srv import GetFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, failed_request, report_client, Reporter, RESEND_AFTER_RELEASE_SEC,
    WriteLock)

CONFIRMATION_THRESHOLD = -2
CODES = 35
SOURCES = 5
# Requests per code while the lock is held: far more than one answer per code would overflow the
# client's queue.
SENDS = 6
# Every answer arrives within this time of the release.
ANSWER_BOUND_SEC = 2.0
SEND_DEADLINE_SEC = 60.0

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on a SQLite file the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='report_burst_slow_write_'))
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'confirmation_threshold': CONFIRMATION_THRESHOLD,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestReportBurstSlowWrite(unittest.TestCase):
    """Resends of a waiting report merge into it."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_burst_slow_write_client')
            cls.report_client = report_client(cls.node)
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            for client in (cls.report_client, cls.get_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            assert call_until_answered(
                cls.node, cls.report_client, ReportFault.Request()) is not None
            assert call_until_answered(cls.node, cls.get_client, GetFault.Request()) is not None
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_burst_counts_each_report_once(self):
        codes = [f'BURST_{i:02d}' for i in range(CODES)]
        reporter = Reporter(self.node, self.report_client)
        lock = WriteLock(_db_path())
        try:
            for i, code in enumerate(codes):
                reporter.send(failed_request(code, source_id=f'/burst_source_{i % SOURCES}'))
            self.assertTrue(
                reporter.spin_until(lambda: all(reporter.sends(c) >= SENDS for c in codes),
                                    SEND_DEADLINE_SEC),
                'the client did not resend every code while the lock was held')
        finally:
            lock.release()
        released_at = time.monotonic()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        sends = {code: reporter.sends(code) for code in codes}
        self.assertTrue(reporter.spin_until(reporter.all_answered, SEND_DEADLINE_SEC),
                        'a report got no answer after the lock was released')
        self.assertEqual(reporter.refused(), [], 'a report was answered accepted=false')
        latest = max(reporter.first_answer_at(code) for code in codes) - released_at
        self.assertLessEqual(latest, ANSWER_BOUND_SEC,
                             f'the last answer came {latest:.2f}s after the release')
        resent = [code for code in codes if reporter.sends(code) != sends[code]]
        self.assertEqual(resent, [],
                         'a code was sent again after the release: its answer was lost')
        for code in codes:
            self.assertIs(reporter.latest_answer(code), True,
                          f'{code}: the latest request got no accepted=true answer')

        for code in codes:
            request = GetFault.Request()
            request.fault_code = code
            response = call(self.node, self.get_client, request)
            self.assertIsNotNone(response, f'GetFault {code} got no answer')
            self.assertTrue(response.success, f'{code}: {response.error_message}')
            self.assertEqual(response.fault.status, Fault.STATUS_PREFAILED,
                             f'{code} was confirmed: a resend counted as a second report')
            self.assertEqual(response.fault.occurrence_count, 1,
                             f'{code} is not in its first occurrence')


@launch_testing.post_shutdown_test()
class TestReportBurstSlowWriteShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
