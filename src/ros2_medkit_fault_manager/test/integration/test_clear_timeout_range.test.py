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
clear_timeout_sec over its range, at the real node.

The default is 3.0 s. The lowest value, 0.1, makes a clear under the write
lock fail fast. NaN, 0 and 1000 are clamped into [0.1, 60] with a WARN that
names the value in effect, and the node runs with it.
"""

import os
import re
import sys
import tempfile
import time
import unittest

import launch
from launch import LaunchDescription
import launch_testing.actions
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.srv import ClearFault, GetFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call_until_answered, failed_request, FaultManagerProcess, report_client, Reporter,
    write_params, WriteLock)

EFFECTIVE = re.compile(r'Clear timeout: ([0-9.]+) s')
# The fastest refused clear still waits for one storage attempt.
FAST_CLEAR_BOUND_SEC = 1.0
DEADLINE_SEC = 30.0


def generate_test_description():
    """Start only a placeholder: the test starts the fault manager itself, once per value."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class TestClearTimeoutRange(unittest.TestCase):
    """Each clear_timeout_sec takes effect, clamped where it is out of range."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('test_clear_timeout_range_client')
        cls.report = report_client(cls.node)
        cls.clear = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
        cls.get = cls.node.create_client(GetFault, '/fault_manager/get_fault')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _start(self, value=None):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        db_path = os.path.join(tmp.name, 'faults.db')
        params = {'storage_type': 'sqlite', 'database_path': db_path,
                  'snapshots.enabled': 'false'}
        if value is not None:
            params['clear_timeout_sec'] = value
        fault_manager = FaultManagerProcess(write_params(os.path.join(tmp.name, 'params.yaml'),
                                                         params))
        self.addCleanup(fault_manager.kill)
        self.assertTrue(fault_manager.wait_for_line(EFFECTIVE, DEADLINE_SEC),
                        'the fault manager did not log its clear timeout:\n'
                        + fault_manager.output()[-4000:])
        for client in (self.report, self.clear, self.get):
            self.assertTrue(client.wait_for_service(timeout_sec=DEADLINE_SEC),
                            f'{client.srv_name} not available')
        # The graph can still list a stopped node's service: wait until this one answers.
        self.assertIsNotNone(
            call_until_answered(self.node, self.get, GetFault.Request(), DEADLINE_SEC),
            'the fault manager did not answer after its start')
        return fault_manager, db_path

    def _effective(self, fault_manager):
        return float(EFFECTIVE.search(fault_manager.output()).group(1))

    def _stop(self, fault_manager):
        self.assertEqual(fault_manager.interrupt(DEADLINE_SEC), 0,
                         fault_manager.output()[-4000:])

    def test_default_is_three_seconds(self):
        fault_manager, _ = self._start()
        self.assertEqual(self._effective(fault_manager), 3.0)
        self._stop(fault_manager)

    def test_lowest_value_fails_a_clear_fast(self):
        fault_manager, db_path = self._start('0.1')
        self.assertEqual(self._effective(fault_manager), 0.1)
        reporter = Reporter(self.node, self.report)
        code = 'CLEAR_TIMEOUT_FAST'
        reporter.send(failed_request(code))
        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC), 'no answer')
        lock = WriteLock(db_path)
        try:
            request = ClearFault.Request()
            request.fault_code = code
            sent_at = time.monotonic()
            future = self.clear.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=DEADLINE_SEC)
            answer_sec = time.monotonic() - sent_at
        finally:
            lock.release()
        self.assertTrue(future.done(), 'ClearFault got no answer under the lock')
        self.assertFalse(future.result().success, 'a clear under the lock answered success')
        self.assertLessEqual(answer_sec, FAST_CLEAR_BOUND_SEC,
                             f'the clear answered after {answer_sec:.2f}s')
        self._stop(fault_manager)

    def test_out_of_range_values_are_clamped(self):
        for value, effective in (('.nan', 0.1), ('0.0', 0.1), ('1000.0', 60.0)):
            with self.subTest(value=value):
                fault_manager, _ = self._start(value)
                warn = re.compile(rf'\[WARN\].*clear_timeout_sec.*Clamping to {effective:.1f}')
                self.assertTrue(fault_manager.wait_for_line(warn, DEADLINE_SEC),
                                f'no WARN naming {effective} for {value}:\n'
                                + fault_manager.output()[-4000:])
                self.assertEqual(self._effective(fault_manager), effective)
                self._stop(fault_manager)
