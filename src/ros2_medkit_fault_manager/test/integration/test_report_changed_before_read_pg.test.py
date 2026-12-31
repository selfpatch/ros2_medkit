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
A stored report whose fault changed before a read succeeded is audited, not announced.

The second FAILED report confirms the fault, and the test cancels the read after
its commit, as in test_report_read_failed_pg. The table lock stays. A ClearFault
reads the queued report first: the test cancels that read too, then releases the
lock, and the clear goes through. A later read finds the fault CLEARED. The
confirmation gets its audit record; no CONFIRMED event is published for it.

The fault manager reads the queue once a second while it is not empty. The test
sends the ClearFault while the report still waits on its read, so the node serves
the clear right after the report, before that timer reads the queue.

ROS2_MEDKIT_TEST_PG_CONN names the server, as
`postgresql://user:password@host:port/database`. The test runs in its own database.
"""

import os
import re
import shutil
import sqlite3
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

CODE = 'CHANGED_BEFORE_READ'
# A CRITICAL report of this code confirms at once; its event follows the queue's.
SIGN_CODE = 'CHANGED_BEFORE_READ_SIGN'
SOURCE = '/changed_before_read_test'
EVENT_TOPIC = '/fault_manager/events'
WAIT_SEC = 60.0
STORED_UNREAD = re.compile(r"ReportFault of '" + CODE + r"' is stored, its read failed")
QUEUE_READ_FAILED = re.compile(r'1 queued write\(s\) not announced yet, the read failed')
AUDITED_NOT_ANNOUNCED = re.compile(
    r"ReportFault of '" + CODE + r"' audited, not announced: the fault changed after it was")

_case = {}


def _admin(statement):
    conn = psycopg2.connect(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    try:
        conn.autocommit = True
        with conn.cursor() as cur:
            cur.execute(statement)
    finally:
        conn.close()


def _database_url():
    parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    return urllib.parse.urlunsplit(parts._replace(path='/' + _case['database']))


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on its own database, with the audit log on and no tick timer."""
    _case['temp_dir'] = tempfile.mkdtemp(prefix='report_changed_before_read_pg_')
    _case['database'] = 'report_changed_before_read_' + uuid.uuid4().hex[:12]
    _admin('CREATE DATABASE ' + _case['database'])
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'postgres',
            'database_url': _database_url(),
            # The first FAILED leaves the fault PREFAILED, the second confirms it.
            'confirmation_threshold': -2,
            # No time-based confirmation and no correlation: no tick reads the queue.
            'auto_confirm_after_sec': 0.0,
            'audit_log.enabled': True,
            'audit_log.database_path': os.path.join(_case['temp_dir'], 'fault_audit.db'),
        }],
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
    def _failed_report(code, severity):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = severity
        request.description = 'changed before read test'
        request.source_id = SOURCE
        return request

    def _connect(self):
        conn = psycopg2.connect(_database_url())
        self.addCleanup(conn.close)
        return conn

    def _poll(self, condition, what):
        """Spin until condition() returns a truthy value; return it."""
        deadline = time.monotonic() + WAIT_SEC
        while time.monotonic() < deadline:
            value = condition()
            if value:
                return value
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.fail(f'timed out waiting for {what}')

    def _waiting_on_lock(self, monitor, query_prefix, exclude):
        """Return the pid of a fault manager backend that waits on a lock in such a query."""
        with monitor.cursor() as cur:
            cur.execute(
                'SELECT pid FROM pg_stat_activity WHERE datname = current_database() '
                "AND wait_event_type = 'Lock' AND query LIKE %s AND NOT (pid = ANY(%s))",
                (query_prefix + '%', list(exclude) or [0]))
            row = cur.fetchone()
        return row[0] if row else None

    def _cancel_waiting_read(self, monitor, own_pids, what):
        reader = self._poll(
            lambda: self._waiting_on_lock(monitor, 'SELECT fault_code, severity', own_pids), what)
        with monitor.cursor() as cur:
            cur.execute('SELECT pg_cancel_backend(%s)', (reader,))

    def _events(self, code, event_type):
        with self.events_lock:
            return [e for e in self.events
                    if e.fault.fault_code == code and e.event_type == event_type]

    def _audited_confirmations(self):
        conn = sqlite3.connect(os.path.join(_case['temp_dir'], 'fault_audit.db'), timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status FROM audit_log '
                "WHERE fault_code = ? AND transition = 'confirmed'",
                (CODE,)).fetchall()
        finally:
            conn.close()

    def test_changed_fault_is_audited_not_announced(self, proc_output, fault_manager_node):
        response = self._answered(self._failed_report(CODE, Fault.SEVERITY_ERROR))
        self.assertIsNotNone(response, 'the first report got no answer')
        self.assertTrue(response.accepted, 'the first report was refused')

        monitor = self._connect()
        monitor.autocommit = True
        row_holder = self._connect()
        table_locker = self._connect()
        own_pids = []
        for conn in (monitor, row_holder, table_locker):
            with conn.cursor() as cur:
                cur.execute('SELECT pg_backend_pid()')
                own_pids.append(cur.fetchone()[0])

        with row_holder.cursor() as cur:
            cur.execute('SELECT 1 FROM faults WHERE fault_code = %s FOR UPDATE', (CODE,))
        future = self.report_client.call_async(self._failed_report(CODE, Fault.SEVERITY_ERROR))
        self._poll(lambda: self._waiting_on_lock(monitor, 'UPDATE faults', own_pids),
                   'the report UPDATE to wait on the held row')

        granted = threading.Event()

        def lock_table():
            with table_locker.cursor() as cur:
                cur.execute('LOCK TABLE faults IN ACCESS EXCLUSIVE MODE')
            granted.set()

        locker = threading.Thread(target=lock_table, daemon=True)
        locker.start()
        self._poll(lambda: self._waiting_on_lock(monitor, 'LOCK TABLE faults', []),
                   'the table lock to queue behind the report')
        row_holder.commit()
        self._poll(granted.is_set, 'the table lock to be granted after the report commits')
        # Queued behind the report, which waits on its read: the node serves it next.
        clear_future = self.clear_client.call_async(ClearFault.Request(fault_code=CODE))
        self._cancel_waiting_read(monitor, own_pids,
                                  'the read after the commit to wait on the table lock')
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=WAIT_SEC)
        self.assertTrue(future.done(), 'the second report got no answer')
        self.assertTrue(future.result().accepted,
                        'a report the storage committed was answered accepted=false')
        proc_output.assertWaitFor(expected_output=STORED_UNREAD, process=fault_manager_node,
                                  timeout=WAIT_SEC)

        # The lock stays: the clear reads the queued report first, and that read fails too.
        self._cancel_waiting_read(monitor, own_pids,
                                  'the read of the queued report in the clear to wait on the lock')
        proc_output.assertWaitFor(expected_output=QUEUE_READ_FAILED, process=fault_manager_node,
                                  timeout=WAIT_SEC)
        table_locker.rollback()
        locker.join(timeout=WAIT_SEC)
        rclpy.spin_until_future_complete(self.node, clear_future, timeout_sec=WAIT_SEC)
        self.assertTrue(clear_future.done(), 'the clear got no answer')
        self.assertTrue(clear_future.result().success,
                        'the clear failed: ' + clear_future.result().message)

        # A later read of the queued report finds the fault CLEARED.
        sign = self._answered(self._failed_report(SIGN_CODE, Fault.SEVERITY_CRITICAL))
        self.assertIsNotNone(sign, 'the sign report got no answer')
        self.assertTrue(sign.accepted, 'the sign report was refused')
        proc_output.assertWaitFor(expected_output=AUDITED_NOT_ANNOUNCED,
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self._poll(self._audited_confirmations, 'the audit record of the stored confirmation')
        self.assertEqual(self._audited_confirmations(), [(SOURCE, 'CONFIRMED')])
        self._poll(lambda: self._events(SIGN_CODE, FaultEvent.EVENT_CONFIRMED),
                   'the CONFIRMED event of the sign report')
        self.assertEqual(self._events(CODE, FaultEvent.EVENT_CONFIRMED), [],
                         'a confirmation the clear overtook was announced')


@launch_testing.post_shutdown_test()
class TestReportChangedBeforeReadPostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
