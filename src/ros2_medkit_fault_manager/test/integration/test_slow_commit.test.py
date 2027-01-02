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
Reads wait at most for the commit in progress, and a resend during it counts once.

A trigger makes the insert of one code take about two seconds. A ListFaults
sent during that commit answers within the commit time plus READ_MARGIN_SEC.
A FaultReporter-style client resends every 0.5 s during the commit; with
confirmation_threshold -2 a resend counted as a second event confirms the fault.

A ClearFault sent during that commit, with clear_timeout_sec CLEAR_TIMEOUT_SEC,
is past its deadline when the commit ends. It answers success=false, and a
report sent after it is answered with the fault still not cleared. When another
slow report waits between that commit and the clear, the clear answers before
that report's batch ends.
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
from ros2_medkit_msgs.srv import ClearFault, GetFault, ListFaults, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, count_lines, failed_request, report_client, Reporter, slow_commit,
    wait_write_locked)

CONFIRMATION_THRESHOLD = -2
READ_CODE = 'SLOW_COMMIT_READ'
RESEND_CODE = 'SLOW_COMMIT_RESEND'
CLEAR_SLOW_CODE = 'SLOW_COMMIT_BEFORE_CLEAR'
CLEAR_STORED_CODE = 'SLOW_COMMIT_CLEAR_TARGET'
CLEAR_AFTER_CODE = 'SLOW_COMMIT_AFTER_CLEAR'
EXPIRE_FIRST_CODE = 'SLOW_COMMIT_EXPIRE_FIRST'
EXPIRE_SECOND_CODE = 'SLOW_COMMIT_EXPIRE_SECOND'
EXPIRE_STORED_CODE = 'SLOW_COMMIT_EXPIRE_TARGET'
SECOND_QUEUED = re.compile(rf'Report {EXPIRE_SECOND_CODE} queued')
CLEAR_TIMEOUT_SEC = 0.1
READ_MARGIN_SEC = 1.0
DEADLINE_SEC = 30.0

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on a SQLite file the test can slow down."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='slow_commit_'))
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'confirmation_threshold': CONFIRMATION_THRESHOLD,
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


class TestSlowCommit(unittest.TestCase):
    """A slow commit delays reads by at most its own length."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_slow_commit_client')
            cls.report_client = report_client(cls.node)
            # A second client has its own writer GUID: the fault manager sees another client.
            cls.second_client = report_client(cls.node)
            cls.list_client = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            for client in (cls.report_client, cls.second_client, cls.list_client, cls.get_client,
                           cls.clear_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.second_client, ReportFault.Request()),
                                    (cls.list_client, ListFaults.Request()),
                                    (cls.get_client, GetFault.Request()),
                                    (cls.clear_client, ClearFault.Request())):
                assert call_until_answered(cls.node, client, request) is not None, \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _fault(self, code):
        request = GetFault.Request()
        request.fault_code = code
        response = call(self.node, self.get_client, request)
        self.assertIsNotNone(response, f'GetFault {code} got no answer')
        self.assertTrue(response.success, f'{code}: {response.error_message}')
        return response.fault

    def test_list_waits_at_most_for_the_commit(self):
        slow_commit(_db_path(), READ_CODE)
        reporter = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        sent_at = time.monotonic()
        reporter.send(failed_request(READ_CODE))
        self.assertTrue(wait_write_locked(_db_path(), DEADLINE_SEC),
                        'the fault manager never started the slow write')
        list_sent_at = time.monotonic()
        listed = call(self.node, self.list_client, ListFaults.Request(), timeout_sec=DEADLINE_SEC)
        list_sec = time.monotonic() - list_sent_at
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(READ_CODE), DEADLINE_SEC),
                        'the slow report got no answer')
        commit_sec = reporter.first_answer_at(READ_CODE) - sent_at
        self.assertIsNotNone(listed, 'ListFaults got no answer during the commit')
        self.assertLessEqual(list_sec, commit_sec + READ_MARGIN_SEC,
                             f'ListFaults took {list_sec:.2f}s during a {commit_sec:.2f}s commit')

    def test_resend_during_the_commit_counts_once(self):
        slow_commit(_db_path(), RESEND_CODE)
        reporter = Reporter(self.node, self.report_client)
        reporter.send(failed_request(RESEND_CODE))
        self.assertTrue(wait_write_locked(_db_path(), DEADLINE_SEC),
                        'the fault manager never started the slow write')
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(RESEND_CODE), DEADLINE_SEC),
                        'the slow report got no answer')
        self.assertGreaterEqual(reporter.sends(RESEND_CODE), 2,
                                'the client did not resend during the commit')
        reporter.resend_after_sec = DEADLINE_SEC
        fault = self._fault(RESEND_CODE)
        self.assertEqual(fault.status, Fault.STATUS_PREFAILED,
                         'a resend during the commit counted as a second event')
        self.assertEqual(fault.occurrence_count, 1, 'the fault is not in its first occurrence')

    def test_clear_past_its_deadline_in_the_queue_is_not_applied(self):
        stored = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        stored.send(failed_request(CLEAR_STORED_CODE))
        self.assertTrue(stored.spin_until(stored.all_answered, DEADLINE_SEC), 'no answer')
        slow_commit(_db_path(), CLEAR_SLOW_CODE)
        slow = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        slow.send(failed_request(CLEAR_SLOW_CODE))
        self.assertTrue(wait_write_locked(_db_path(), DEADLINE_SEC),
                        'the fault manager never started the slow write')
        clear = ClearFault.Request()
        clear.fault_code = CLEAR_STORED_CODE
        cleared = call(self.node, self.clear_client, clear, timeout_sec=DEADLINE_SEC)
        self.assertIsNotNone(cleared, 'ClearFault got no answer')
        self.assertTrue(slow.spin_until(slow.all_answered, DEADLINE_SEC),
                        'the slow report got no answer')
        self.assertFalse(cleared.success, 'a clear past its deadline was applied')
        after = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        after.send(failed_request(CLEAR_AFTER_CODE))
        self.assertTrue(after.spin_until(after.all_answered, DEADLINE_SEC),
                        'the report after the clear got no answer')
        self.assertEqual(self._fault(CLEAR_STORED_CODE).status, Fault.STATUS_PREFAILED,
                         'the clear past its deadline was applied')

    def test_clear_expires_before_the_next_batch(self, proc_output, fault_manager_node):
        stored = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        stored.send(failed_request(EXPIRE_STORED_CODE))
        self.assertTrue(stored.spin_until(stored.all_answered, DEADLINE_SEC), 'no answer')
        slow_commit(_db_path(), EXPIRE_FIRST_CODE)
        slow_commit(_db_path(), EXPIRE_SECOND_CODE)
        first = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        second = Reporter(self.node, self.second_client, resend_after_sec=DEADLINE_SEC)
        first.send(failed_request(EXPIRE_FIRST_CODE))
        self.assertTrue(wait_write_locked(_db_path(), DEADLINE_SEC),
                        'the fault manager never started the first slow write')
        queued = count_lines(proc_output, fault_manager_node, SECOND_QUEUED)
        second.send(failed_request(EXPIRE_SECOND_CODE))
        self.assertTrue(
            second.spin_until(
                lambda: count_lines(proc_output, fault_manager_node, SECOND_QUEUED) > queued,
                DEADLINE_SEC),
            'the second report never reached the writer')
        clear = ClearFault.Request()
        clear.fault_code = EXPIRE_STORED_CODE
        clear_future = self.clear_client.call_async(clear)
        self.assertFalse(first.answered(EXPIRE_FIRST_CODE),
                         'the first slow write ended before the clear was sent')
        self.assertTrue(
            second.spin_until(lambda: clear_future.done() or second.answered(EXPIRE_SECOND_CODE),
                              DEADLINE_SEC),
            'neither the clear nor the second report got an answer')
        late = "the clear answered only after the second report's batch"
        self.assertTrue(clear_future.done(), late)
        self.assertFalse(second.answered(EXPIRE_SECOND_CODE), late)
        self.assertFalse(clear_future.result().success, 'a clear past its deadline was applied')
        self.assertTrue(first.spin_until(lambda: first.answered(EXPIRE_FIRST_CODE), DEADLINE_SEC),
                        'the first slow report got no answer')
        self.assertTrue(
            second.spin_until(lambda: second.answered(EXPIRE_SECOND_CODE), DEADLINE_SEC),
            'the second slow report got no answer')
        self.assertEqual(self._fault(EXPIRE_STORED_CODE).status, Fault.STATUS_PREFAILED,
                         'the clear past its deadline was applied')


@launch_testing.post_shutdown_test()
class TestSlowCommitShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
