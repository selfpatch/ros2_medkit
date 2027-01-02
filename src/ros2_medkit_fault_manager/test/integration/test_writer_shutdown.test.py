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
SIGINT ends the fault manager cleanly and answers the write in progress.

The test holds the write lock and sends three reports, which wait. SIGINT must
end the fault manager with exit code 0 within SHUTDOWN_SEC. The lock is
released and a fault manager started again on the same file gets the client's
resends: each report is stored once, PREFAILED under confirmation_threshold -2.

A trigger makes the commit of one report take about two seconds, and SIGINT
arrives during it. The client gets accepted=true before the process ends, and
the fault is stored once.

A burst of BURST_SIZE codes is written behind the slow report, and SIGINT
arrives during the slow commit. The client resends every 0.5 s and keeps only
the answer to its latest request, as the FaultReporter does. Every code's
latest request is answered accepted=true, by this fault manager or, for what it
did not commit, by the next one, and each code is stored once.

A constructor that throws after the services exist ends the process with exit
code 1 and no crash.
"""

import os
import re
import signal
import sqlite3
import subprocess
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
    RESEND_AFTER_RELEASE_SEC, slow_commit, wait_write_locked, write_params, WriteLock)

CODES = ['SHUTDOWN_0', 'SHUTDOWN_1', 'SHUTDOWN_2']
SLOW_CODE = 'SHUTDOWN_SLOW'
BURST_SIZE = 20
BURST_CODES = [f'SHUTDOWN_BURST_{i}' for i in range(BURST_SIZE)]
BURST_SLOW_CODE = 'SHUTDOWN_BURST_SLOW'
STARTUP_FAILED = re.compile(
    r'\[FATAL\].*Fault manager did not start: .*no such collation sequence')
# An answer sent before the exit reaches the client within this time.
ANSWER_AFTER_EXIT_SEC = 5.0
SHUTDOWN_SEC = 10.0
DEADLINE_SEC = 30.0


def generate_test_description():
    """Start only a placeholder: each test starts its own fault managers, seven in all."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class TestWriterShutdown(unittest.TestCase):
    """A batch being retried does not hold up the shutdown, and nothing is half applied."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.db_path = os.path.join(cls.tmp.name, 'faults.db')
        cls.params = write_params(os.path.join(cls.tmp.name, 'params.yaml'), {
            'storage_type': 'sqlite',
            'database_path': cls.db_path,
            'confirmation_threshold': -2,
            'snapshots.enabled': 'false',
        })
        rclpy.init()
        cls.node = Node('test_writer_shutdown_client')
        cls.report = report_client(cls.node)
        cls.get = cls.node.create_client(GetFault, '/fault_manager/get_fault')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.tmp.cleanup()

    def _start(self):
        fault_manager = FaultManagerProcess(self.params)
        self.addCleanup(fault_manager.kill)
        for client in (self.report, self.get):
            self.assertTrue(client.wait_for_service(timeout_sec=DEADLINE_SEC),
                            f'{client.srv_name} not available')
        # The graph can still list a stopped node's service: wait until this one answers.
        self.assertIsNotNone(
            call_until_answered(self.node, self.get, GetFault.Request(), DEADLINE_SEC),
            'the fault manager did not answer after its start')
        return fault_manager

    def _fault(self, code):
        request = GetFault.Request()
        request.fault_code = code
        response = call(self.node, self.get, request)
        self.assertIsNotNone(response, f'GetFault {code} got no answer')
        self.assertTrue(response.success, f'{code} was not stored: {response.error_message}')
        return response.fault

    def test_sigint_during_commit_answers_it(self):
        fault_manager = self._start()
        slow_commit(self.db_path, SLOW_CODE)
        reporter = Reporter(self.node, self.report, resend_after_sec=DEADLINE_SEC)
        reporter.send(failed_request(SLOW_CODE))
        self.assertTrue(wait_write_locked(self.db_path, DEADLINE_SEC),
                        'the fault manager never started the slow write')
        exit_code = fault_manager.interrupt(SHUTDOWN_SEC)
        self.assertIsNotNone(exit_code, f'the fault manager outlived SIGINT by {SHUTDOWN_SEC}s:\n'
                             + fault_manager.output()[-4000:])
        self.assertEqual(exit_code, 0, fault_manager.output()[-4000:])
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(SLOW_CODE),
                                            ANSWER_AFTER_EXIT_SEC),
                        'the write in progress at the shutdown was not answered')
        self.assertIs(reporter.latest_answer(SLOW_CODE), True)

        self._start()
        fault = self._fault(SLOW_CODE)
        self.assertEqual(fault.status, Fault.STATUS_PREFAILED, 'the slow report was applied twice')
        self.assertEqual(fault.occurrence_count, 1, 'the fault is not in its first occurrence')

    def test_sigint_while_writes_wait(self):
        fault_manager = self._start()
        lock = WriteLock(self.db_path)
        try:
            reporter = Reporter(self.node, self.report)
            for code in CODES:
                reporter.send(failed_request(code))
            self.assertTrue(reporter.spin_until(lambda: all(reporter.sends(c) >= 2 for c in CODES),
                                                DEADLINE_SEC))
            self.assertEqual(reporter.refused(), [], 'a report was refused under the lock')
            exit_code = fault_manager.interrupt(SHUTDOWN_SEC)
            self.assertIsNotNone(
                exit_code,
                f'the fault manager outlived SIGINT by {SHUTDOWN_SEC}s:\n'
                + fault_manager.output()[-4000:])
            self.assertEqual(exit_code, 0, fault_manager.output()[-4000:])
            self.assertEqual(reporter.refused(), [], 'a report was refused at the shutdown')
        finally:
            lock.release()
        # The start writes the schema, so it cannot run under the lock.
        self._start()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(
            reporter.spin_until(reporter.all_answered,
                                3 * RESEND_AFTER_RELEASE_SEC + DEADLINE_SEC),
            f'unanswered: {[c for c in CODES if not reporter.answered(c)]}')
        self.assertEqual(reporter.refused(), [], 'a report was refused after the restart')
        for code in CODES:
            request = GetFault.Request()
            request.fault_code = code
            response = call(self.node, self.get, request)
            self.assertIsNotNone(response, f'GetFault {code} got no answer')
            self.assertTrue(response.success, f'{code} was not stored: {response.error_message}')
            self.assertEqual(response.fault.status, Fault.STATUS_PREFAILED,
                             f'{code} was applied twice')
            self.assertEqual(response.fault.occurrence_count, 1,
                             f'{code} is not in its first occurrence')

    def test_sigint_during_a_burst_answers_what_it_committed(self):
        fault_manager = self._start()
        slow_commit(self.db_path, BURST_SLOW_CODE)
        reporter = Reporter(self.node, self.report, latest_only=True)
        # The slow code goes last, so the burst is written with it, or after it.
        codes = [*BURST_CODES, BURST_SLOW_CODE]
        for code in codes:
            reporter.send(failed_request(code))
        self.assertTrue(wait_write_locked(self.db_path, DEADLINE_SEC),
                        'the fault manager never started the slow write')
        self.assertTrue(
            reporter.spin_until(
                lambda: all(reporter.sends(c) >= 2 or reporter.answered(c) for c in codes),
                DEADLINE_SEC),
            'the client did not resend during the commit')
        fault_manager.proc.send_signal(signal.SIGINT)
        self.assertTrue(reporter.spin_until(lambda: fault_manager.proc.poll() is not None,
                                            SHUTDOWN_SEC),
                        f'the fault manager outlived SIGINT by {SHUTDOWN_SEC}s:\n'
                        + fault_manager.output()[-4000:])
        self.assertEqual(fault_manager.proc.returncode, 0, fault_manager.output()[-4000:])
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(BURST_SLOW_CODE),
                                            ANSWER_AFTER_EXIT_SEC),
                        'the write in progress at the shutdown was not answered:\n'
                        + fault_manager.output()[-4000:])

        self._start()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC
        self.assertTrue(
            reporter.spin_until(reporter.all_answered,
                                3 * RESEND_AFTER_RELEASE_SEC + DEADLINE_SEC),
            f'unanswered: {[c for c in codes if not reporter.answered(c)]}')
        for code in codes:
            self.assertIs(reporter.latest_answer(code), True,
                          f'{code}: the latest request got no accepted=true answer')
            self.assertEqual(self._fault(code).status, Fault.STATUS_PREFAILED,
                             f'{code} was applied twice')

    def test_constructor_failure_exits_one(self):
        # The fault manager's connection lacks this collation: its first read of capture_id
        # fails, in the constructor, after the services are created.
        db_path = os.path.join(self.tmp.name, 'unknown_collation.db')
        conn = sqlite3.connect(db_path)
        try:
            conn.create_collation('test_only', lambda a, b: (a > b) - (a < b))
            conn.execute('PRAGMA journal_mode=WAL')
            conn.execute('CREATE TABLE snapshots (id INTEGER PRIMARY KEY AUTOINCREMENT, '
                         'fault_code TEXT NOT NULL, topic TEXT NOT NULL, '
                         'message_type TEXT NOT NULL, data TEXT NOT NULL, '
                         'captured_at_ns INTEGER NOT NULL, '
                         'capture_id INTEGER NOT NULL DEFAULT 0 COLLATE test_only)')
            conn.commit()
        finally:
            conn.close()
        params = write_params(os.path.join(self.tmp.name, 'failing_params.yaml'), {
            'storage_type': 'sqlite',
            'database_path': db_path,
            'snapshots.enabled': 'true',
        })
        fault_manager = FaultManagerProcess(params)
        self.addCleanup(fault_manager.kill)
        try:
            exit_code = fault_manager.proc.wait(timeout=DEADLINE_SEC)
        except subprocess.TimeoutExpired:
            exit_code = None
        self.assertEqual(exit_code, 1, fault_manager.output()[-4000:])
        self.assertTrue(fault_manager.wait_for_line(STARTUP_FAILED, DEADLINE_SEC),
                        fault_manager.output()[-4000:])
