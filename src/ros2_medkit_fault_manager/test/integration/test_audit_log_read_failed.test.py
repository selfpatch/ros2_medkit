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
Reads that fail at startup never cost the audit log a record.

An unreadable audit chain head: the fault manager runs once to create its audit
log, then the test zeroes the page of the audit_chain_head table. The schema
stays readable, so the head read prepares and fails at sqlite3_step. The second
start must stop with that error, not continue the chain from the genesis hash.

A failed fault read at the startup reclassification: a HEALED fault is
reclassified as CLEARED when healing is off. The test renames a column that the
reclassification does not use and every fault read does. The start fails; once
the column is back, the next start must leave the fault CLEARED with exactly one
audit record of that reclassification.
"""

import os
import re
import signal
import sqlite3
import subprocess
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch
from launch import LaunchDescription
import launch_testing.actions
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import GetFault, ReportFault

STARTED = re.compile(r'FaultManager node started')
AUDIT_ENABLED = re.compile(r'Fault audit log enabled')
NOT_STARTED = re.compile(r'Fault manager did not start: audit: failed to read')
EVENT_TIMEOUT_SEC = 60.0
# Read by every fault read, and not by the reclassification.
RENAMED_COLUMN = 'last_passed_ns'
READ_FAILED = re.compile(r'Fault manager did not start: .*no such column: ' + RENAMED_COLUMN)
HEALED_CODE = 'RECLASSIFY_READ_FAILS'


def generate_test_description():
    """Start only a placeholder: the test starts the fault manager itself, twice."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class FaultManagerRun:
    """One fault manager process. A thread reads its output lines."""

    def __init__(self, exe, params_file):
        self.proc = subprocess.Popen(
            [exe, '--ros-args', '-r', '__node:=fault_manager', '--params-file', params_file],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self._lines = []
        self._closed = False
        self._changed = threading.Condition()
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        for line in self.proc.stdout:
            with self._changed:
                self._lines.append(line)
                self._changed.notify_all()
        with self._changed:
            self._closed = True
            self._changed.notify_all()

    def wait_line(self, patterns):
        """Return the first line that matches one of the patterns; None at exit or deadline."""
        deadline = time.monotonic() + EVENT_TIMEOUT_SEC
        with self._changed:
            while True:
                for line in self._lines:
                    if any(pattern.search(line) for pattern in patterns):
                        return line
                remaining = deadline - time.monotonic()
                if self._closed or remaining <= 0:
                    return None
                self._changed.wait(remaining)

    def output(self):
        with self._changed:
            return ''.join(self._lines)

    def stop(self):
        """Stop with SIGINT and return the exit code."""
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
        return self.proc.wait(timeout=EVENT_TIMEOUT_SEC)

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self._reader.join(timeout=EVENT_TIMEOUT_SEC)


class TestAuditLogReadFailed(unittest.TestCase):
    """An unreadable audit chain head stops the start."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.faults_db = os.path.join(tmp.name, 'faults.db')
        self.audit_db = os.path.join(tmp.name, 'fault_audit.db')
        self.params = os.path.join(tmp.name, 'params.yaml')
        self._write_params(healing=False)
        self.exe = os.path.join(get_package_prefix('ros2_medkit_fault_manager'),
                                'lib', 'ros2_medkit_fault_manager', 'fault_manager_node')

    def _write_params(self, healing):
        with open(self.params, 'w') as f:
            f.write('fault_manager:\n'
                    '  ros__parameters:\n'
                    '    storage_type: sqlite\n'
                    f'    database_path: {self.faults_db}\n'
                    '    confirmation_threshold: -1\n'
                    f"    healing_enabled: {'true' if healing else 'false'}\n"
                    '    healing_threshold: 1\n'
                    '    audit_log.enabled: true\n'
                    f'    audit_log.database_path: {self.audit_db}\n')

    def _start(self):
        run = FaultManagerRun(self.exe, self.params)
        self.addCleanup(run.kill)
        return run

    def _rename_column(self, old, new):
        conn = sqlite3.connect(self.faults_db, isolation_level=None, timeout=30.0)
        try:
            conn.execute(f'ALTER TABLE faults RENAME COLUMN {old} TO {new}')
        finally:
            conn.close()

    def _heal(self, code):
        """Report `code` FAILED, then PASSED until it is HEALED. Healing must be on."""
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        node = Node('test_audit_log_read_failed_client')
        self.addCleanup(node.destroy_node)
        report = node.create_client(ReportFault, '/fault_manager/report_fault')
        get = node.create_client(GetFault, '/fault_manager/get_fault')

        def call(client, request):
            # A reply sent before the reply reader matched is lost: call until one is answered.
            deadline = time.monotonic() + EVENT_TIMEOUT_SEC
            while time.monotonic() < deadline:
                future = client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
                if future.done():
                    return future.result()
            self.fail(f'{client.srv_name} never answered')

        def send(event_type):
            request = ReportFault.Request()
            request.fault_code = code
            request.event_type = event_type
            request.severity = Fault.SEVERITY_ERROR
            request.description = 'reclassified at startup'
            request.source_id = '/audit_test'
            self.assertTrue(call(report, request).accepted)

        def status():
            request = GetFault.Request()
            request.fault_code = code
            answer = call(get, request)
            self.assertTrue(answer.success, answer.error_message)
            return answer.fault.status

        send(ReportFault.Request.EVENT_FAILED)
        self.assertEqual(status(), Fault.STATUS_CONFIRMED)
        # Each PASSED moves the debounce counter one step towards healing_threshold.
        for _ in range(3):
            if status() == Fault.STATUS_HEALED:
                break
            send(ReportFault.Request.EVENT_PASSED)
        self.assertEqual(status(), Fault.STATUS_HEALED)

    def _audited_clears(self, code):
        conn = sqlite3.connect(self.audit_db, timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status FROM audit_log '
                "WHERE fault_code = ? AND transition = 'cleared' ORDER BY seq", (code,)).fetchall()
        finally:
            conn.close()

    def test_reclassification_is_audited_when_a_fault_read_fails(self):
        self._write_params(healing=True)
        first = self._start()
        self.assertIsNotNone(first.wait_line([STARTED]), first.output())
        self._heal(HEALED_CODE)
        self.assertEqual(first.stop(), 0, first.output())

        # Healing off: the next start reclassifies the HEALED fault.
        self._write_params(healing=False)
        self._rename_column(RENAMED_COLUMN, 'renamed_by_test')
        second = self._start()
        line = second.wait_line([STARTED, READ_FAILED])
        self.assertIsNotNone(line, second.output())
        self.assertRegex(line, READ_FAILED, 'the start did not meet the failed read')
        self.assertEqual(second.proc.wait(timeout=EVENT_TIMEOUT_SEC), 1, second.output())

        self._rename_column('renamed_by_test', RENAMED_COLUMN)
        third = self._start()
        self.assertIsNotNone(third.wait_line([STARTED]), third.output())
        self.assertEqual(third.stop(), 0, third.output())
        conn = sqlite3.connect(self.faults_db, timeout=30.0)
        try:
            stored = conn.execute('SELECT status FROM faults WHERE fault_code = ?',
                                  (HEALED_CODE,)).fetchall()
        finally:
            conn.close()
        self.assertEqual(stored, [(Fault.STATUS_CLEARED,)])
        self.assertEqual(self._audited_clears(HEALED_CODE),
                         [('startup_reclassify', Fault.STATUS_CLEARED)],
                         'the committed reclassification has no audit record')

    def _zero_head_page(self):
        conn = sqlite3.connect(self.audit_db)
        try:
            # Moves every page into the database file, so the WAL holds no newer copy.
            conn.execute('PRAGMA wal_checkpoint(TRUNCATE)')
            (page_size,) = conn.execute('PRAGMA page_size').fetchone()
            (root_page,) = conn.execute(
                "SELECT rootpage FROM sqlite_master WHERE name = 'audit_chain_head'").fetchone()
        finally:
            conn.close()
        self.assertGreater(root_page, 1, 'the head table shares the schema page')
        with open(self.audit_db, 'r+b') as f:
            f.seek((root_page - 1) * page_size)
            f.write(b'\0' * page_size)

    def test_unreadable_chain_head_stops_the_start(self):
        first = self._start()
        self.assertIsNotNone(first.wait_line([STARTED]), first.output())
        self.assertEqual(first.stop(), 0, first.output())

        self._zero_head_page()

        second = self._start()
        line = second.wait_line([AUDIT_ENABLED, NOT_STARTED])
        self.assertIsNotNone(line, second.output())
        self.assertRegex(line, NOT_STARTED, 'the start went on with an unreadable chain head')
        self.assertEqual(second.proc.wait(timeout=EVENT_TIMEOUT_SEC), 1, second.output())
