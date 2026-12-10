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
A report whose read fails commits nothing; the writer sends it again and announces it once.

A TCP proxy owned by the test sits between the fault manager and the server. The second FAILED
report confirms the fault. The proxy cuts the connection at the read of the fault that follows
the report's UPDATE in the same transaction, so the server never sees that read and rolls the
transaction back. The report must stay unanswered, be written when the server answers again,
and be accepted: one CONFIRMED event, one audit record and a capture.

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
from ros2_medkit_msgs.srv import ReportFault
from sensor_msgs.msg import Temperature

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy is importable only after the sys.path line above.
from pg_cut_proxy import CommitCutProxy, CUT_AT_STATEMENT  # noqa: E402, I100

CODE = 'READ_IN_REPORT_FAILS'
SOURCE = '/read_in_report_test'
EVENT_TOPIC = '/fault_manager/events'
SNAPSHOT_TOPIC = '/read_in_report_test/reading'
PUBLISH_PERIOD_SEC = 0.05
WAIT_SEC = 60.0
# A condition that asks the fault manager is checked at most this often.
POLL_SEC = 0.1
FAILED_UPDATE = b'UPDATE faults SET severity'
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
    """Launch the fault manager behind the proxy, with the audit log and captures on."""
    _case['temp_dir'] = tempfile.mkdtemp(prefix='report_read_failed_pg_')
    _case['database'] = 'report_read_failed_' + uuid.uuid4().hex[:12]
    _admin('CREATE DATABASE ' + _case['database'])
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
        request.description = 'read in report test'
        request.source_id = SOURCE
        return request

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
    def _stored():
        """Return the status of the fault, read past the proxy."""
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status FROM faults WHERE fault_code = %s', (CODE,))
                return cur.fetchone()[0]
        finally:
            conn.close()

    @staticmethod
    def _snapshot_count():
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT count(*) FROM snapshots WHERE fault_code = %s', (CODE,))
                return cur.fetchone()[0]
        finally:
            conn.close()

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

    def test_report_whose_read_fails_is_written_again_and_announced_once(self):
        response = self._answered(self._failed_report())
        self.assertIsNotNone(response, 'the first report got no answer')
        self.assertTrue(response.accepted, 'the first report was refused')
        self.assertEqual(self._stored(), Fault.STATUS_PREFAILED)

        proxy = _case['proxy']
        proxy.arm(FAILED_UPDATE, CUT_AT_STATEMENT, at=FAULT_READ)
        future = self.report_client.call_async(self._failed_report())
        self._poll(proxy.cut.is_set, 'the proxy to cut the read in the report transaction')
        self.assertFalse(future.done(), 'a report whose transaction was cut was answered')
        self.assertEqual(self._stored(), Fault.STATUS_PREFAILED,
                         'the report was committed before its read')

        proxy.accept_connections()
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=WAIT_SEC)
        self.assertTrue(future.done(), 'the report got no answer after the server came back')
        self.assertTrue(future.result().accepted, 'the report written again was refused')
        self.assertEqual(self._stored(), Fault.STATUS_CONFIRMED)

        self._poll(self._confirmed_events, 'the CONFIRMED event of the report')
        # The audit append follows the event.
        self._poll(self._audited_confirmations, 'the audit record of the confirmation')
        self.assertEqual(self._audited_confirmations(), [(SOURCE, 'CONFIRMED')])
        self._poll(lambda: self._snapshot_count() > 0, 'the capture of the confirmation')
        self.assertEqual(len(self._confirmed_events()), 1)


@launch_testing.post_shutdown_test()
class TestReportReadFailedPostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _case['proxy'].refuse_connections()
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
