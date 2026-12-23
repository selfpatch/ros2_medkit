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
A newer timer tick runs after the reports that arrived before it.

Fault X is PREFAILED. While the test holds the write lock, it moves X's last
FAILED back past the auto-confirm window, so X is due for the time-based
confirmation. A report of another code waits for the lock, a tick queues
behind it, then a FAILED of X refreshes it, then more ticks queue. After the
release the refresh is written before the newest tick, so that tick finds X
refreshed and does not confirm it.
"""

import os
import re
import shutil
import sys
import tempfile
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
    call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    STORAGE_UNAVAILABLE, WriteLock)

# Below -2: the refresh, a second FAILED, leaves the fault PREFAILED.
CONFIRMATION_THRESHOLD = -3
# Longer than the test: only a moved timestamp makes a fault due.
AUTO_CONFIRM_SEC = 60.0
BACKDATE_NS = int(2 * AUTO_CONFIRM_SEC * 1e9)
DUE_CODE = 'TICK_ORDER_DUE'
BLOCKING_CODE = 'TICK_ORDER_BLOCKING'
MARKER_CODE = 'TICK_ORDER_MARKER'
# The writer's DEBUG line for a tick it queued.
TICK_QUEUED = re.compile(r'Tick queued')
DEADLINE_SEC = 30.0

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager with auto-confirm on a SQLite file the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='tick_order_'))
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
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestTickOrder(unittest.TestCase):
    """A stale tick does not confirm a fault refreshed after it."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_tick_order_client')
            cls.report_client = report_client(cls.node)
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            for client in (cls.report_client, cls.get_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            for client, request in ((cls.report_client, ReportFault.Request()),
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

    def test_refresh_before_newer_tick(self, proc_output, fault_manager_node):
        reporter = Reporter(self.node, self.report_client)
        reporter.send(failed_request(DUE_CODE))
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(DUE_CODE), DEADLINE_SEC))
        self.assertEqual(self._status(DUE_CODE), Fault.STATUS_PREFAILED)

        outages = count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            lock.execute(
                'UPDATE faults SET last_failed_ns = last_failed_ns - ? WHERE fault_code = ?',
                (BACKDATE_NS, DUE_CODE))
            reporter.send(failed_request(BLOCKING_CODE))
            self.assertTrue(
                reporter.spin_until(
                    lambda: count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
                    > outages, DEADLINE_SEC),
                'the fault manager never logged that the storage refuses writes')
            queued = count_lines(proc_output, fault_manager_node, TICK_QUEUED)
            self.assertTrue(
                reporter.spin_until(
                    lambda: count_lines(proc_output, fault_manager_node, TICK_QUEUED) > queued,
                    DEADLINE_SEC),
                'no tick was queued behind the waiting report')
            refresh = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
            refresh.send(failed_request(DUE_CODE))
            queued = count_lines(proc_output, fault_manager_node, TICK_QUEUED)
            self.assertTrue(
                reporter.spin_until(
                    lambda: count_lines(proc_output, fault_manager_node, TICK_QUEUED) > queued + 1,
                    DEADLINE_SEC),
                'no tick was queued after the refresh')
        finally:
            lock.commit()

        self.assertTrue(refresh.spin_until(lambda: refresh.answered(DUE_CODE), DEADLINE_SEC),
                        'the refresh got no answer after the release')
        # Writes run in arrival order: once this report is answered, every queued tick ran.
        reporter.send(failed_request(MARKER_CODE))
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(MARKER_CODE), DEADLINE_SEC),
                        'the marker report got no answer')
        self.assertEqual(self._status(DUE_CODE), Fault.STATUS_PREFAILED,
                         'a tick queued before the refresh confirmed the refreshed fault')


@launch_testing.post_shutdown_test()
class TestTickOrderShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
