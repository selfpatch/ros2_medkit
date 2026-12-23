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
More distinct waiting reports than report_fault_queue_depth: none is lost, none counts twice.

The test holds the write lock while a client sends 8 distinct codes and
resends each one. A report past the queue depth gets no answer and a WARN, so
the client sends it again after the release. In the end every code is stored
once: PREFAILED under confirmation_threshold -2. Runs at depth 5 and at depth 1.
"""

import os
import re
import shutil
import sys
import tempfile
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import GetFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    RESEND_AFTER_RELEASE_SEC, WriteLock)

CONFIRMATION_THRESHOLD = -2
CODES = 8
QUEUE_FULL = re.compile(r'ReportFault queue full')
SEND_DEADLINE_SEC = 30.0
# Depth 1 stores about two codes per resend round of RESEND_AFTER_RELEASE_SEC.
STORE_DEADLINE_SEC = 90.0

_temp_dirs = []


# keep_alive below parametrize: parametrize rebuilds the description per value.
@launch_testing.parametrize('queue_depth', [5, 1])
@launch_testing.markers.keep_alive
def generate_test_description(queue_depth):
    """Launch the fault manager with a small report queue on a SQLite file the test can lock."""
    temp_dir = tempfile.mkdtemp(prefix=f'report_queue_bound_{queue_depth}_')
    _temp_dirs.append(temp_dir)
    db_path = os.path.join(temp_dir, 'faults.db')
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': db_path,
            'confirmation_threshold': CONFIRMATION_THRESHOLD,
            'report_fault_queue_depth': queue_depth,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node, 'queue_depth': queue_depth, 'db_path': db_path},
    )


class TestReportQueueBound(unittest.TestCase):
    """Reports past the queue bound are resent and stored once."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_queue_bound_client')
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

    def test_overflow_is_resent_and_stored_once(self, proc_output, fault_manager_node, queue_depth,
                                                db_path):
        codes = [f'QUEUE_{queue_depth}_{i}' for i in range(CODES)]
        reporter = Reporter(self.node, self.report_client)
        lock = WriteLock(db_path)
        try:
            for code in codes:
                reporter.send(failed_request(code))
            self.assertTrue(
                reporter.spin_until(lambda: all(reporter.sends(c) >= 2 for c in codes),
                                    SEND_DEADLINE_SEC),
                'the client did not resend every code while the lock was held')
            self.assertTrue(
                reporter.spin_until(
                    lambda: count_lines(proc_output, fault_manager_node, QUEUE_FULL) >= 1,
                    SEND_DEADLINE_SEC),
                f'{CODES} distinct reports waited at depth {queue_depth} with no queue-full WARN')
        finally:
            lock.release()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(reporter.spin_until(reporter.all_answered, STORE_DEADLINE_SEC),
                        f'unanswered: {[c for c in codes if not reporter.answered(c)]}')
        self.assertEqual(reporter.refused(), [], 'a report was answered accepted=false')
        for code in codes:
            request = GetFault.Request()
            request.fault_code = code
            response = call(self.node, self.get_client, request)
            self.assertIsNotNone(response, f'GetFault {code} got no answer')
            self.assertTrue(response.success, f'{code}: {response.error_message}')
            self.assertEqual(response.fault.status, Fault.STATUS_PREFAILED,
                             f'{code} was confirmed: one report counted twice')
            self.assertEqual(response.fault.occurrence_count, 1,
                             f'{code} is not in its first occurrence')


@launch_testing.post_shutdown_test()
class TestReportQueueBoundShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        # The parametrized suite runs this once per launch; a directory may already be gone.
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
