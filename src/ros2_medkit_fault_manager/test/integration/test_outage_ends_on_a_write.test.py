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
Only a write ends a storage outage; a read-only timer pass does not.

Time-based confirmation runs every second and confirms nothing in this test,
so each pass only reads. While the test holds the SQLite write lock, a
ClearFault is refused until its deadline: one ERROR reports the outage, and no
write waits behind it. Timer passes then run under the lock and log no INFO.
After the release the next report is written and one INFO reports the end. A
second lock is a second outage with its own ERROR and INFO.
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
from ros2_medkit_msgs.srv import ClearFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    STORAGE_UNAVAILABLE, WriteLock, WRITES_RESUMED)

# Longer than the test: the timer pass confirms nothing.
AUTO_CONFIRM_SEC = 600.0
OUTAGES = 2
# Timer passes that run under the lock before the test releases it.
PASSES_UNDER_LOCK = 2
TICK_DONE = re.compile(r'Tick done')
CLEAR_TIMEOUT_SEC = 0.5
CODE = 'OUTAGE_WRITE'
DEADLINE_SEC = 30.0

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager with time-based confirmation on a SQLite file."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='outage_ends_on_a_write_'))
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'auto_confirm_after_sec': AUTO_CONFIRM_SEC,
            'clear_timeout_sec': CLEAR_TIMEOUT_SEC,
            'snapshots.enabled': False,
        }],
        ros_arguments=['--log-level', 'fault_manager.writer:=debug'],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestOutageEndsOnAWrite(unittest.TestCase):
    """The end of an outage is seen at the writer's next call with write access."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_outage_ends_on_a_write_client')
            cls.report_client = report_client(cls.node)
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            for client in (cls.report_client, cls.clear_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            assert call_until_answered(cls.node, cls.report_client,
                                       ReportFault.Request()) is not None, \
                'ReportFault never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin_until(self, predicate):
        deadline = time.monotonic() + DEADLINE_SEC
        while time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return predicate()

    def test_each_outage_logs_its_start_and_end(self, proc_output, fault_manager_node):
        def count(pattern):
            return count_lines(proc_output, fault_manager_node, pattern)

        reporter = Reporter(self.node, self.report_client)
        reporter.send(failed_request(CODE))
        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC), 'no answer')
        errors = count(STORAGE_UNAVAILABLE)
        resumed = count(WRITES_RESUMED)
        for outage in range(1, OUTAGES + 1):
            ended_before = resumed + outage - 1
            lock = WriteLock(_db_path())
            try:
                request = ClearFault.Request()
                request.fault_code = CODE
                answer = call(self.node, self.clear_client, request, timeout_sec=DEADLINE_SEC)
                self.assertIsNotNone(answer, f'outage {outage}: ClearFault got no answer')
                self.assertFalse(answer.success, f'outage {outage}: the clear passed the lock')
                self.assertTrue(
                    self._spin_until(lambda: count(STORAGE_UNAVAILABLE) >= errors + outage),
                    f'outage {outage}: the refused clear logged no ERROR')
                passes = count(TICK_DONE)
                self._spin_until(lambda: count(TICK_DONE) >= passes + PASSES_UNDER_LOCK
                                 or count(WRITES_RESUMED) > ended_before)
                self.assertEqual(count(WRITES_RESUMED), ended_before,
                                 f'outage {outage}: "writes resumed" while the lock was held')
                self.assertGreaterEqual(count(TICK_DONE), passes + PASSES_UNDER_LOCK,
                                        f'outage {outage}: no timer pass ran under the lock')
            finally:
                lock.release()
            after = Reporter(self.node, self.report_client)
            after.send(failed_request(f'{CODE}_AFTER_{outage}'))
            self.assertTrue(after.spin_until(after.all_answered, DEADLINE_SEC),
                            f'outage {outage}: the report after the release got no answer')
            self.assertTrue(self._spin_until(lambda: count(WRITES_RESUMED) > ended_before),
                            f'outage {outage}: the report after the release logged no INFO')
        self.assertEqual(count(STORAGE_UNAVAILABLE), errors + OUTAGES, 'an outage logged twice')
        self.assertEqual(count(WRITES_RESUMED), resumed + OUTAGES, 'an end logged twice')


@launch_testing.post_shutdown_test()
class TestOutageEndsOnAWriteShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
