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
No write comes between a report's change and the read that announces it.

A TCP proxy owned by the test sits between the fault manager and the server. The second FAILED
report confirms the fault. The proxy holds the read of the fault that follows the report's
UPDATE in the same transaction. Meanwhile another session updates the fault's row, and a
ClearFault of the code is sent. The other session must wait for the report's commit, and the
clear must run after the report. Once the proxy lets the read go on, the report is announced as
it left the fault: CONFIRMED, with its own description. The CLEARED event follows it.

A report whose commit outcome is unknown is decided by a later read, and the later writes of
its code wait for that decision. In the other cases the second FAILED report has an unknown
outcome: the server commits it and the proxy cuts the reply to its COMMIT, or the proxy cuts the
COMMIT before the server sees it. A later write of the code follows, a ClearFault or a FAILED
report with another description. While the server is cut off, the fault manager logs that the
write waits. Then the proxy cuts the read of the queued report in that write's next attempt
alone, so the write could go through first. It must still wait: the report is announced, or
written again when the server did not commit it, before the later write is applied.

A per_source code has a record of source A, CLEARED, and one of source B, CONFIRMED. A report
of A has an unknown outcome because the server never sees its COMMIT. A ClearFault of the code
without a source must wait for it: before the report is written again, A is CLEARED and the
clear would pick B. After it, both records are active and the clear is refused as ambiguous. A
report of B does not wait for the queued report of A.

ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
The test runs in its own database.
"""

import os
import pathlib
import shutil
import sqlite3
import sys
import tempfile
import threading
import time
import unittest
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import psycopg2
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault, FaultEvent
from ros2_medkit_msgs.srv import ClearFault, ReportFault

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy is importable only after the sys.path line above.
from pg_cut_proxy import (  # noqa: E402, I100
    CommitCutProxy, CUT_AT_STATEMENT, CUT_BEFORE_COMMIT, CUT_COMMIT_REPLY, HOLD_AT_STATEMENT)

CODE = 'CHANGED_BEFORE_READ'
REPLY_LOST_CODE = 'CLEAR_AFTER_STORED'
COMMIT_LOST_CLEAR_CODE = 'CLEAR_AFTER_NOT_STORED'
COMMIT_LOST_REPORT_CODE = 'REPORT_AFTER_NOT_STORED'
# per_source: each source has its own record of this code.
PER_SOURCE_CODE = 'PER_SOURCE_AFTER_NOT_STORED'
SOURCE = '/changed_before_read_test'
SOURCE_A = '/changed_before_read_a'
SOURCE_B = '/changed_before_read_b'
DESCRIPTION = 'changed before read test'
OTHER_DESCRIPTION = 'written by another session'
EVENT_TOPIC = '/fault_manager/events'
WAIT_SEC = 60.0
# A condition that asks the fault manager is checked at most this often.
POLL_SEC = 0.1
FAILED_UPDATE = b'UPDATE faults SET severity'
# Sent at the start of each bounded transaction, before its statements.
TRANSACTION_START = b'statement_timeout'
# The clear reads the fault in its own transaction, after the transaction id.
CLEAR_TRANSACTION = b'txid_current'
LATER_DESCRIPTION = 'reported after the queued report'
QUEUE_EMPTY = 'The write queue is empty again'
# Only FaultStorage reads of one fault end their column list so.
FAULT_READ = b'confirmed_at_ns FROM faults WHERE fault_code'

_case = {}


def _admin(statement):
    conn = psycopg2.connect(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    try:
        conn.autocommit = True
        with conn.cursor() as cur:
            cur.execute(statement)
    finally:
        conn.close()


def _database_url(netloc=None):
    parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    parts = parts._replace(path='/' + _case['database'])
    if netloc is not None:
        parts = parts._replace(netloc=netloc)
    return urllib.parse.urlunsplit(parts)


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager behind the proxy, with the audit log on."""
    _case['temp_dir'] = tempfile.mkdtemp(prefix='report_changed_before_read_pg_')
    _case['database'] = 'report_changed_before_read_' + uuid.uuid4().hex[:12]
    _admin('CREATE DATABASE ' + _case['database'])
    thresholds = os.path.join(_case['temp_dir'], 'thresholds.yaml')
    with open(thresholds, 'w') as handle:
        handle.write(f'{PER_SOURCE_CODE}:\n  per_source: true\n')
    parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    proxy = CommitCutProxy(parts.hostname, parts.port or 5432)
    proxy.accept_connections()
    _case['proxy'] = proxy
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'postgres',
            'database_url': _database_url(
                f'{parts.username}:{parts.password}@127.0.0.1:{proxy.port}'),
            # The first FAILED leaves the fault PREFAILED, the second confirms it.
            'confirmation_threshold': -2,
            # Longer than the 5 s reconnection backoff: the clear waits for the server.
            'clear_timeout_sec': 30.0,
            # No time-based confirmation and no correlation: only the queue's own timer ticks.
            'auto_confirm_after_sec': 0.0,
            'audit_log.enabled': True,
            'audit_log.database_path': os.path.join(_case['temp_dir'], 'fault_audit.db'),
            'fault_thresholds.config_file': thresholds,
        }],
        # The waiting writes are logged at debug level.
        ros_arguments=['--log-level', 'fault_manager:=debug'],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestReportChangedBeforeReadPostgres(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_changed_before_read_pg_client')
            cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            cls.events = []
            cls.events_lock = threading.Lock()
            cls.event_sub = cls.node.create_subscription(
                FaultEvent, EVENT_TOPIC, cls._on_event, 100)
            assert cls.report_client.wait_for_service(timeout_sec=WAIT_SEC), \
                'report_fault not available'
            assert cls.clear_client.wait_for_service(timeout_sec=WAIT_SEC), \
                'clear_fault not available'
            # An empty fault_code is rejected before the storage is touched.
            assert cls._answered(ReportFault.Request()) is not None, 'report_fault never answered'
            deadline = time.monotonic() + WAIT_SEC
            while time.monotonic() < deadline and cls.node.count_publishers(EVENT_TOPIC) == 0:
                rclpy.spin_once(cls.node, timeout_sec=0.1)
            assert cls.node.count_publishers(EVENT_TOPIC) > 0, 'the event publisher never matched'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_event(cls, msg):
        with cls.events_lock:
            cls.events.append(msg)

    @classmethod
    def _answered(cls, request):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + WAIT_SEC
        while time.monotonic() < deadline:
            future = cls.report_client.call_async(request)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=2.0)
            if future.done():
                return future.result()
        return None

    @staticmethod
    def _failed_report(code=CODE, description=DESCRIPTION, source=SOURCE):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = description
        request.source_id = source
        return request

    def _connect(self):
        conn = psycopg2.connect(_database_url())
        self.addCleanup(conn.close)
        return conn

    def _poll(self, condition, what):
        """Check condition() every POLL_SEC, spinning in between, until it is truthy; return it."""
        deadline = time.monotonic() + WAIT_SEC
        while time.monotonic() < deadline:
            value = condition()
            if value:
                return value
            pause_end = time.monotonic() + POLL_SEC
            while time.monotonic() < pause_end:
                rclpy.spin_once(self.node, timeout_sec=max(0.0, pause_end - time.monotonic()))
        self.fail(f'timed out waiting for {what}')

    @staticmethod
    def _waits_on_lock(monitor, pid):
        with monitor.cursor() as cur:
            cur.execute("SELECT wait_event_type = 'Lock' FROM pg_stat_activity WHERE pid = %s",
                        (pid,))
            row = cur.fetchone()
        return bool(row and row[0])

    def _events(self, code=CODE):
        with self.events_lock:
            return [e for e in self.events if e.fault.fault_code == code]

    def _audited_confirmations(self, code=CODE):
        conn = sqlite3.connect(os.path.join(_case['temp_dir'], 'fault_audit.db'), timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status FROM audit_log '
                "WHERE fault_code = ? AND transition = 'confirmed'",
                (code,)).fetchall()
        finally:
            conn.close()

    @staticmethod
    def _direct(code):
        """Return (status, description) of the fault, read past the proxy."""
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status, description FROM faults WHERE fault_code = %s',
                            (code,))
                return cur.fetchone()
        finally:
            conn.close()

    @staticmethod
    def _direct_record(code, owner):
        """Return (status, description) of the record of `code` and `owner`, past the proxy."""
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status, description FROM faults '
                            'WHERE fault_code = %s AND owner = %s', (code, owner))
                return cur.fetchone()
        finally:
            conn.close()

    @staticmethod
    def _count(proc_output, process, text):
        """Count the lines of `process` so far that hold `text`."""
        output = ''.join(io.text.decode(errors='replace') for io in proc_output[process])
        return output.count(text)

    def test_1_report_is_announced_as_it_left_the_fault(self):
        response = self._answered(self._failed_report())
        self.assertIsNotNone(response, 'the first report got no answer')
        self.assertTrue(response.accepted, 'the first report was refused')

        monitor = self._connect()
        monitor.autocommit = True
        writer = self._connect()
        writer.autocommit = True
        with writer.cursor() as cur:
            cur.execute('SELECT pg_backend_pid()')
            writer_pid = cur.fetchone()[0]

        proxy = _case['proxy']
        proxy.arm(FAILED_UPDATE, HOLD_AT_STATEMENT, at=FAULT_READ)
        report = self.report_client.call_async(self._failed_report())
        self._poll(proxy.held.is_set, 'the proxy to hold the read in the report transaction')

        written = threading.Event()

        def write_row():
            with writer.cursor() as cur:
                cur.execute('UPDATE faults SET description = %s WHERE fault_code = %s',
                            (OTHER_DESCRIPTION, CODE))
            written.set()

        threading.Thread(target=write_row, daemon=True).start()
        self._poll(lambda: written.is_set() or self._waits_on_lock(monitor, writer_pid),
                   'the other session to write or to wait')
        self.assertFalse(written.is_set(),
                         'another session wrote the row while the report transaction was open')
        clear = self.clear_client.call_async(ClearFault.Request(fault_code=CODE))
        proxy.release()

        rclpy.spin_until_future_complete(self.node, report, timeout_sec=WAIT_SEC)
        self.assertTrue(report.done(), 'the report got no answer')
        self.assertTrue(report.result().accepted, 'the report was refused')
        self._poll(written.is_set, 'the other session to write after the report committed')
        rclpy.spin_until_future_complete(self.node, clear, timeout_sec=WAIT_SEC)
        self.assertTrue(clear.done(), 'the clear got no answer')
        self.assertTrue(clear.result().success, clear.result().message)

        self._poll(lambda: [e for e in self._events() if e.event_type == FaultEvent.EVENT_CLEARED],
                   'the CLEARED event')
        events = [e for e in self._events()
                  if e.event_type in (FaultEvent.EVENT_CONFIRMED, FaultEvent.EVENT_CLEARED)]
        self.assertEqual([e.event_type for e in events],
                         [FaultEvent.EVENT_CONFIRMED, FaultEvent.EVENT_CLEARED],
                         'the clear was announced before the report it follows')
        confirmed = events[0].fault
        self.assertEqual((confirmed.status, confirmed.description),
                         (Fault.STATUS_CONFIRMED, DESCRIPTION),
                         'the report was announced with a state it did not make')
        self._poll(self._audited_confirmations, 'the audit record of the confirmation')
        self.assertEqual(self._audited_confirmations(), [(SOURCE, 'CONFIRMED')])

    def _later_write_waits(self, proc_output, process, code, cut_at, send_later, waits):
        """
        Queue the second FAILED of `code` with an unknown outcome, then send a later write of it.

        `waits` is the line the later write logs while it waits. Return the later write's future
        once it is answered and the queued report is decided.
        """
        response = self._answered(self._failed_report(code))
        self.assertIsNotNone(response, 'the first report got no answer')
        self.assertTrue(response.accepted, 'the first report was refused')

        proxy = _case['proxy']
        proxy.arm((FAILED_UPDATE, code.encode()), cut_at)
        response = self._answered(self._failed_report(code))
        self.assertIsNotNone(response, 'the cut report got no answer')
        self.assertFalse(response.accepted,
                         'a report whose commit outcome is unknown was answered accepted=true')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the commit')

        seen = self._count(proc_output, process, waits)
        emptied = self._count(proc_output, process, QUEUE_EMPTY)
        later = send_later()
        # Retried in place from here on: no tick runs before the later write.
        self._poll(lambda: self._count(proc_output, process, waits) > seen,
                   'the later write to wait for the queued report')
        proxy.arm(TRANSACTION_START, CUT_AT_STATEMENT, at=FAULT_READ, unless=CLEAR_TRANSACTION,
                  keep_accepting=True)
        proxy.accept_connections()
        rclpy.spin_until_future_complete(self.node, later, timeout_sec=WAIT_SEC)
        self.assertTrue(later.done(), 'the later write got no answer')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the read of the queued report')
        self._poll(lambda: self._count(proc_output, process, QUEUE_EMPTY) > emptied,
                   'the queued report to be decided')
        return later

    def _check_confirmed_then_cleared(self, code):
        kinds = (FaultEvent.EVENT_CONFIRMED, FaultEvent.EVENT_CLEARED)
        self._poll(lambda: [e for e in self._events(code) if e.event_type == kinds[1]],
                   f'the CLEARED event of {code}')
        self.assertEqual([e.event_type for e in self._events(code) if e.event_type in kinds],
                         [FaultEvent.EVENT_CONFIRMED, FaultEvent.EVENT_CLEARED],
                         'the clear was applied before the report that came first')
        self.assertEqual(self._direct(code)[0], Fault.STATUS_CLEARED)
        self.assertEqual(self._audited_confirmations(code), [(SOURCE, 'CONFIRMED')])

    def _clear(self, code):
        return lambda: self.clear_client.call_async(ClearFault.Request(fault_code=code))

    @staticmethod
    def _clear_waits(code):
        return (f"ClearFault of '{code}' waits: an earlier write of the code has an unknown "
                'commit outcome')

    @staticmethod
    def _report_waits(code, owner):
        return (f"ReportFault of '{code}' waits: an earlier write of its record (owner {owner}) "
                'has an unknown commit outcome')

    def test_2_clear_waits_for_a_stored_report_of_unknown_outcome(self, proc_output,
                                                                  fault_manager_node):
        clear = self._later_write_waits(proc_output, fault_manager_node, REPLY_LOST_CODE,
                                        CUT_COMMIT_REPLY, self._clear(REPLY_LOST_CODE),
                                        self._clear_waits(REPLY_LOST_CODE))
        self.assertTrue(clear.result().success, clear.result().message)
        self._check_confirmed_then_cleared(REPLY_LOST_CODE)

    def test_3_clear_waits_for_a_report_the_server_did_not_commit(self, proc_output,
                                                                  fault_manager_node):
        clear = self._later_write_waits(proc_output, fault_manager_node, COMMIT_LOST_CLEAR_CODE,
                                        CUT_BEFORE_COMMIT, self._clear(COMMIT_LOST_CLEAR_CODE),
                                        self._clear_waits(COMMIT_LOST_CLEAR_CODE))
        self.assertTrue(clear.result().success, clear.result().message)
        self._check_confirmed_then_cleared(COMMIT_LOST_CLEAR_CODE)

    def test_4_report_waits_for_a_report_the_server_did_not_commit(self, proc_output,
                                                                   fault_manager_node):
        code = COMMIT_LOST_REPORT_CODE
        later = self._later_write_waits(
            proc_output, fault_manager_node, code, CUT_BEFORE_COMMIT,
            lambda: self.report_client.call_async(self._failed_report(code, LATER_DESCRIPTION)),
            self._report_waits(code, '*'))
        self.assertTrue(later.result().accepted, 'the later report was refused')
        self.assertEqual(self._direct(code), (Fault.STATUS_CONFIRMED, LATER_DESCRIPTION),
                         'the report that came first was applied after the later one')
        self.assertEqual(self._audited_confirmations(code), [(SOURCE, 'CONFIRMED')])

    def _cut_report_of(self, code, source):
        """Send a FAILED of `code` from `source` whose COMMIT the server never sees."""
        proxy = _case['proxy']
        proxy.arm((FAILED_UPDATE, code.encode()), CUT_BEFORE_COMMIT)
        response = self._answered(self._failed_report(code, source=source))
        self.assertIsNotNone(response, 'the cut report got no answer')
        self.assertFalse(response.accepted,
                         'a report whose commit outcome is unknown was answered accepted=true')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the commit')

    def _after_the_cut(self, proc_output, process, queued, send_later):
        """
        Send a later write while the server is cut off, then let the server answer again.

        Once the writer took the write (`queued` is logged), the proxy cuts the read of the queued
        report in the next attempt alone. Return the later write's future once it is answered and
        the queued report is decided.
        """
        seen = self._count(proc_output, process, queued)
        emptied = self._count(proc_output, process, QUEUE_EMPTY)
        later = send_later()
        self._poll(lambda: self._count(proc_output, process, queued) > seen,
                   'the writer to take the later write')
        proxy = _case['proxy']
        proxy.arm(TRANSACTION_START, CUT_AT_STATEMENT, at=FAULT_READ, unless=CLEAR_TRANSACTION,
                  keep_accepting=True)
        proxy.accept_connections()
        rclpy.spin_until_future_complete(self.node, later, timeout_sec=WAIT_SEC)
        self.assertTrue(later.done(), 'the later write got no answer')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the read of the queued report')
        self._poll(lambda: self._count(proc_output, process, QUEUE_EMPTY) > emptied,
                   'the queued report to be decided')
        return later

    def test_5_unscoped_clear_waits_for_a_report_of_another_record(self, proc_output,
                                                                   fault_manager_node):
        code = PER_SOURCE_CODE
        process = fault_manager_node
        response = self._answered(self._failed_report(code, source=SOURCE_A))
        self.assertTrue(response is not None and response.accepted, 'the report of A failed')
        scoped = self.clear_client.call_async(
            ClearFault.Request(fault_code=code, source_id=SOURCE_A))
        rclpy.spin_until_future_complete(self.node, scoped, timeout_sec=WAIT_SEC)
        self.assertTrue(scoped.done() and scoped.result().success, 'the clear of A failed')
        for _ in range(2):
            response = self._answered(self._failed_report(code, source=SOURCE_B))
            self.assertTrue(response is not None and response.accepted, 'a report of B failed')
        self.assertEqual(self._direct_record(code, SOURCE_A)[0], Fault.STATUS_CLEARED)
        self.assertEqual(self._direct_record(code, SOURCE_B)[0], Fault.STATUS_CONFIRMED)

        self._cut_report_of(code, SOURCE_A)
        self.assertEqual(self._direct_record(code, SOURCE_A)[0], Fault.STATUS_CLEARED,
                         'the server committed a report whose COMMIT it never saw')
        clear_waits = self._count(proc_output, process, self._clear_waits(code))
        clear = self._after_the_cut(proc_output, process, f'ClearFault of {code} queued',
                                    self._clear(code))
        self.assertFalse(clear.result().success,
                         'the clear picked one record while a report of another one was in doubt')
        self.assertIn('ambiguous', clear.result().message)
        self.assertEqual(self._direct_record(code, SOURCE_B)[0], Fault.STATUS_CONFIRMED)
        self.assertEqual(self._direct_record(code, SOURCE_A)[0], Fault.STATUS_PREFAILED,
                         'the report the server did not commit was not written again once')
        self.assertGreater(self._count(proc_output, process, self._clear_waits(code)), clear_waits,
                           'the clear did not wait for the queued report')

        # A is PREFAILED: the cut report confirms it when it is written again.
        self._cut_report_of(code, SOURCE_A)
        report_waits = self._count(proc_output, process, f"ReportFault of '{code}' waits")
        later = self._after_the_cut(
            proc_output, process, f'Report {code} queued',
            lambda: self.report_client.call_async(
                self._failed_report(code, LATER_DESCRIPTION, source=SOURCE_B)))
        self.assertTrue(later.result().accepted, 'the report of B was refused')
        self.assertEqual(self._count(proc_output, process, f"ReportFault of '{code}' waits"),
                         report_waits, 'the report of B waited for the queued report of A')
        self.assertEqual(self._direct_record(code, SOURCE_B),
                         (Fault.STATUS_CONFIRMED, LATER_DESCRIPTION))
        self.assertEqual(self._direct_record(code, SOURCE_A)[0], Fault.STATUS_CONFIRMED,
                         'the report the server did not commit was not written again once')


@launch_testing.post_shutdown_test()
class TestReportChangedBeforeReadPostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _case['proxy'].refuse_connections()
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
