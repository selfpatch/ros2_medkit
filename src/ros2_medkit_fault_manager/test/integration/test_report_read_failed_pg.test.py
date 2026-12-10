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
A report that PostgreSQL committed is accepted, also when the read after it fails.

The second FAILED report confirms the fault. The test holds the fault's row, so
the report's UPDATE waits; it then queues an ACCESS EXCLUSIVE lock on the faults
table behind that UPDATE and releases the row. The report commits, the lock is
granted, and the read after the commit waits on it. The test cancels that read:
an SQL error on a live connection. The report must be accepted. Once the lock is
gone, a later read announces the confirmation: one CONFIRMED event, one audit
record and a snapshot capture. The fault manager runs with the default timers, and
the test sends no further report or clear: the read that announces it is the fault
manager's own. The event carries the time of the commit.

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
from ros2_medkit_msgs.srv import ReportFault
from sensor_msgs.msg import Temperature

CODE = 'READ_BACK_FAILS'
SOURCE = '/read_back_test'
EVENT_TOPIC = '/fault_manager/events'
SNAPSHOT_TOPIC = '/read_back_test/reading'
PUBLISH_PERIOD_SEC = 0.05
WAIT_SEC = 60.0
STORED_UNREAD = re.compile(r"ReportFault of '" + CODE + r"' is stored, its read failed")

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
    """Launch the fault manager on its own database, with the audit log and captures on."""
    _case['temp_dir'] = tempfile.mkdtemp(prefix='report_read_failed_pg_')
    _case['database'] = 'report_read_failed_' + uuid.uuid4().hex[:12]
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
            'snapshots.enabled': True,
            'snapshots.default_topics': [SNAPSHOT_TOPIC],
            'snapshots.background_capture': False,
            'snapshots.timeout_sec': 3.0,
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


class TestReportReadFailedPostgres(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_read_failed_pg_client')
            cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
            cls.reading_publisher = cls.node.create_publisher(Temperature, SNAPSHOT_TOPIC, 10)
            cls.publish_timer = cls.node.create_timer(PUBLISH_PERIOD_SEC, cls._publish_reading)
            cls.events = []
            cls.events_lock = threading.Lock()
            cls.event_sub = cls.node.create_subscription(
                FaultEvent, EVENT_TOPIC, cls._on_event, 100)
            assert cls.report_client.wait_for_service(timeout_sec=WAIT_SEC), \
                'report_fault not available'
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
    def _publish_reading(cls):
        cls.reading_publisher.publish(Temperature(temperature=21.5))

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
    def _failed_report():
        request = ReportFault.Request()
        request.fault_code = CODE
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'read back test'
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

    def _confirmed_events(self):
        with self.events_lock:
            return [e for e in self.events
                    if e.fault.fault_code == CODE and e.event_type == FaultEvent.EVENT_CONFIRMED]

    def _audited_confirmations(self):
        conn = sqlite3.connect(os.path.join(_case['temp_dir'], 'fault_audit.db'), timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status FROM audit_log '
                "WHERE fault_code = ? AND transition = 'confirmed'",
                (CODE,)).fetchall()
        finally:
            conn.close()

    def _snapshot_count(self, monitor):
        with monitor.cursor() as cur:
            cur.execute('SELECT count(*) FROM snapshots WHERE fault_code = %s', (CODE,))
            return cur.fetchone()[0]

    def test_committed_report_is_accepted_and_announced(self, proc_output, fault_manager_node):
        response = self._answered(self._failed_report())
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
        future = self.report_client.call_async(self._failed_report())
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
        reader = self._poll(
            lambda: self._waiting_on_lock(monitor, 'SELECT fault_code, severity', own_pids),
            'the read after the commit to wait on the table lock')
        with monitor.cursor() as cur:
            cur.execute('SELECT pg_cancel_backend(%s)', (reader,))

        rclpy.spin_until_future_complete(self.node, future, timeout_sec=WAIT_SEC)
        self.assertTrue(future.done(), 'the second report got no answer')
        table_locker.rollback()
        locker.join(timeout=WAIT_SEC)
        self.assertTrue(future.result().accepted,
                        'a report the storage committed was answered accepted=false')
        proc_output.assertWaitFor(expected_output=STORED_UNREAD, process=fault_manager_node,
                                  timeout=WAIT_SEC)

        event = self._poll(self._confirmed_events, 'the CONFIRMED event of the stored report')[0]
        # The confirming report set last_occurred to its own time.
        self.assertEqual((event.timestamp.sec, event.timestamp.nanosec),
                         (event.fault.last_occurred.sec, event.fault.last_occurred.nanosec),
                         'the event of a stored report does not carry the time of its commit')
        # The audit append follows the event.
        self._poll(self._audited_confirmations, 'the audit record of the stored report')
        self.assertEqual(self._audited_confirmations(), [(SOURCE, 'CONFIRMED')])
        self._poll(lambda: self._snapshot_count(monitor) > 0, 'the capture of the confirmation')
        self.assertEqual(len(self._confirmed_events()), 1)


@launch_testing.post_shutdown_test()
class TestReportReadFailedPostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
