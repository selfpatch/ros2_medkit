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
A report the fault manager answered accepted=true is on disk.

A trigger makes the commit of the report take about two seconds. The test
reports a CRITICAL fault and sends SIGKILL to the fault manager as soon as the
answer arrives. A fault manager started again on the same SQLite file must
hold the fault as CONFIRMED.
"""

import os
import sys
import tempfile
import unittest

import launch
from launch import LaunchDescription
import launch_testing.actions
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import GetFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, failed_request, FaultManagerProcess, report_client, Reporter,
    slow_commit, write_params)

CODE = 'ANSWERED_THEN_KILLED'
DEADLINE_SEC = 30.0


def generate_test_description():
    """Start only a placeholder: the test starts the fault manager itself, twice."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class TestAnswerImpliesCommitted(unittest.TestCase):
    """SIGKILL right after the answer loses nothing."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.db_path = os.path.join(cls.tmp.name, 'faults.db')
        cls.params = write_params(os.path.join(cls.tmp.name, 'params.yaml'), {
            'storage_type': 'sqlite',
            'database_path': cls.db_path,
            'snapshots.enabled': 'false',
        })
        rclpy.init()
        cls.node = Node('test_answer_implies_committed_client')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.tmp.cleanup()

    def _start(self):
        fault_manager = FaultManagerProcess(self.params)
        self.addCleanup(fault_manager.kill)
        report = report_client(self.node)
        get = self.node.create_client(GetFault, '/fault_manager/get_fault')
        self.addCleanup(self.node.destroy_client, report)
        self.addCleanup(self.node.destroy_client, get)
        self.assertTrue(report.wait_for_service(timeout_sec=DEADLINE_SEC),
                        'report_fault not available')
        self.assertTrue(get.wait_for_service(timeout_sec=DEADLINE_SEC), 'get_fault not available')
        # The graph can still list a killed node's service: wait until this one answers.
        self.assertIsNotNone(call_until_answered(self.node, get, GetFault.Request(), DEADLINE_SEC),
                             'the fault manager did not answer after its start')
        return fault_manager, report, get

    def test_killed_after_answer_keeps_the_fault(self):
        fault_manager, report, _ = self._start()
        slow_commit(self.db_path, CODE)
        reporter = Reporter(self.node, report, resend_after_sec=DEADLINE_SEC)
        reporter.send(failed_request(CODE, severity=Fault.SEVERITY_CRITICAL))
        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC), 'no answer')
        fault_manager.kill()
        self.assertEqual(reporter.answers(CODE)[0], True, 'the report was refused')

        _, _, get = self._start()
        request = GetFault.Request()
        request.fault_code = CODE
        response = call(self.node, get, request)
        self.assertIsNotNone(response, 'GetFault got no answer after the restart')
        self.assertTrue(response.success,
                        f'the answered report was lost: {response.error_message}')
        self.assertEqual(response.fault.status, Fault.STATUS_CONFIRMED)
