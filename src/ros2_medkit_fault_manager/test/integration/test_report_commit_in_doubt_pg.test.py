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
A report whose PostgreSQL commit has an unknown outcome, against a real fault_manager_node.

A TCP proxy owned by the test sits between the fault manager and the server. It cuts the
connection at the COMMIT of one FAILED report. In the first case that report confirms the fault,
and the server commits it before the cut, so its reply never reaches the fault manager. In the
second case the fault was cleared first, the report would reopen it, and the server never sees
the COMMIT. The report is answered accepted=false either way. A later read decides: a committed
report is announced, and the fault manager writes one that was not committed again itself, once.
In the third case the proxy holds the COMMIT and keeps the server's connection open, so the server
still runs the transaction when the fault manager asks. The test then sends the held COMMIT: the
report must be stored, and announced once.

The retention rules are invalid, so a confirmation raises ROSBAG_RETENTION_CONFIG_INVALID again.
In the third case a per_source code has two active records, and the cut report confirms one of
them. Before the fault manager reconnects, the test changes that record in the server, so the
later read audits the confirmation and announces nothing. Only the retention pass then sees the
confirmation: it reads the candidate by its owner, and an unscoped read of the code would be
ambiguous.

In the fourth case a per_source code has a record of source A and one of source B. A report of A
is cut before the server sees its COMMIT. It is written again once, into the record of A: B does
not change and no shared record of the code appears.

ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
The test runs in its own database.
"""

import os
import pathlib
import re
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
from sensor_msgs.msg import Temperature

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy is importable only after the sys.path line above.
from pg_cut_proxy import (  # noqa: E402, I100
    CommitCutProxy, CUT_BEFORE_COMMIT, CUT_COMMIT_REPLY, CUT_HOLD_COMMIT)

REPLY_LOST_CODE = 'COMMIT_REPLY_LOST'
COMMIT_LOST_CODE = 'COMMIT_LOST'
HELD_CODE = 'COMMIT_HELD'
# A CRITICAL report of this code confirms at once; the test sends it once the server answers again.
SIGN_CODE = 'COMMIT_IN_DOUBT_SIGN'
SOURCE = '/commit_in_doubt_test'
EVENT_TOPIC = '/fault_manager/events'
SNAPSHOT_TOPIC = '/commit_in_doubt_test/reading'
# per_source: each source has its own record of this code.
CANDIDATE_CODE = 'COMMIT_IN_DOUBT_PER_SOURCE'
CANDIDATE_SOURCE = '/commit_in_doubt_a'
OTHER_SOURCE = '/commit_in_doubt_b'
# per_source, confirmed by the third FAILED of a record.
REWRITE_CODE = 'COMMIT_LOST_PER_SOURCE'
OWN_CODE = 'ROSBAG_RETENTION_CONFIG_INVALID'
PUBLISH_PERIOD_SEC = 0.05
WAIT_SEC = 60.0
# A condition that asks the fault manager is checked at most this often.
POLL_SEC = 0.1
FAILED_UPDATE = b'UPDATE faults SET severity'


def _audited_not_announced(code):
    return re.compile(r"ReportFault of '" + code + r"' audited, not announced")


def _written_again(code):
    return re.compile(r"ReportFault of '" + code + r"' was not committed, writing it again")


def _decided(code):
    return re.compile(r"ReportFault of '" + code + r"' (was not committed|may be lost)")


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
    _case['temp_dir'] = tempfile.mkdtemp(prefix='report_commit_in_doubt_pg_')
    _case['database'] = 'report_commit_in_doubt_' + uuid.uuid4().hex[:12]
    _admin('CREATE DATABASE ' + _case['database'])
    thresholds = os.path.join(_case['temp_dir'], 'thresholds.yaml')
    with open(thresholds, 'w') as handle:
        handle.write(f'{CANDIDATE_CODE}:\n  per_source: true\n'
                     f'{REWRITE_CODE}:\n  per_source: true\n  confirmation_threshold: -3\n')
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
            'fault_thresholds.config_file': thresholds,
            # A negative priority is invalid: the rules are not used, the own fault is raised.
            'snapshots.rosbag.enabled': True,
            'snapshots.rosbag.topics': SNAPSHOT_TOPIC,
            'snapshots.rosbag.format': 'sqlite3',
            'snapshots.rosbag.storage_path': os.path.join(_case['temp_dir'], 'bags'),
            'snapshots.rosbag.retention.defaults.priority': -1,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestReportCommitInDoubtPostgres(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_commit_in_doubt_pg_client')
            cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            cls.reading_publisher = cls.node.create_publisher(Temperature, SNAPSHOT_TOPIC, 10)
            cls.publish_timer = cls.node.create_timer(PUBLISH_PERIOD_SEC, cls._publish_reading)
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
    def _publish_reading(cls):
        cls.reading_publisher.publish(Temperature(temperature=21.5))

    @classmethod
    def _on_event(cls, msg):
        with cls.events_lock:
            cls.events.append(msg)

    @classmethod
    def _call(cls, client, request):
        """Call once; return the answer, or None when none came in 2 s."""
        future = client.call_async(request)
        rclpy.spin_until_future_complete(cls.node, future, timeout_sec=2.0)
        return future.result() if future.done() else None

    @classmethod
    def _answered(cls, request):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + WAIT_SEC
        while time.monotonic() < deadline:
            response = cls._call(cls.report_client, request)
            if response is not None:
                return response
        return None

    @staticmethod
    def _failed_report(code, severity=Fault.SEVERITY_ERROR, source=SOURCE):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = severity
        request.description = 'commit in doubt test'
        request.source_id = source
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

    def _accepted_once(self, request):
        """
        Send the report until it is accepted.

        After a cut the fault manager refuses requests until its reconnection backoff ends; a
        refused report stores nothing.
        """
        def accepted():
            response = self._answered(request)
            return response is not None and response.accepted
        self._poll(accepted, f'{request.fault_code} to be accepted')

    def _direct_status(self, code, owner='*'):
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status FROM faults WHERE fault_code = %s AND owner = %s',
                            (code, owner))
                row = cur.fetchone()
                return row[0] if row else None
        finally:
            conn.close()

    def _last_occurred(self, code, owner):
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT last_occurred_ns FROM faults '
                            'WHERE fault_code = %s AND owner = %s', (code, owner))
                return cur.fetchone()[0]
        finally:
            conn.close()

    def _snapshot_count(self, code):
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT count(*) FROM snapshots WHERE fault_code = %s', (code,))
                return cur.fetchone()[0]
        finally:
            conn.close()

    def _confirmed_events(self, code):
        with self.events_lock:
            return [e for e in self.events
                    if e.fault.fault_code == code and e.event_type == FaultEvent.EVENT_CONFIRMED]

    def _audited(self, code, transition):
        conn = sqlite3.connect(os.path.join(_case['temp_dir'], 'fault_audit.db'), timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status FROM audit_log WHERE fault_code = ? AND transition = ?',
                (code, transition)).fetchall()
        finally:
            conn.close()

    def _cut_report(self, code, cut_at, source=SOURCE, before_reconnect=None):
        """Send a FAILED report of an existing fault with the proxy armed; return its answer."""
        proxy = _case['proxy']
        proxy.arm(FAILED_UPDATE, cut_at)
        response = self._answered(self._failed_report(code, source=source))
        self.assertIsNotNone(response, f'the cut report of {code} got no answer')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the connection')
        if before_reconnect is not None:
            before_reconnect()
        proxy.accept_connections()
        return response

    def test_1_commit_whose_reply_is_lost_is_announced(self):
        self._accepted_once(self._failed_report(REPLY_LOST_CODE))
        response = self._cut_report(REPLY_LOST_CODE, CUT_COMMIT_REPLY)
        self.assertFalse(response.accepted,
                         'a report whose commit outcome is unknown was answered accepted=true')
        self.assertEqual(self._direct_status(REPLY_LOST_CODE), 'CONFIRMED',
                         'the server did not commit the confirming report')

        self._accepted_once(self._failed_report(SIGN_CODE, Fault.SEVERITY_CRITICAL))
        self._poll(lambda: self._confirmed_events(REPLY_LOST_CODE),
                   f'the CONFIRMED event of the stored report of {REPLY_LOST_CODE}')
        # The audit append follows the event.
        self._poll(lambda: self._audited(REPLY_LOST_CODE, 'confirmed'),
                   'the audit record of the stored confirmation')
        self.assertEqual(self._audited(REPLY_LOST_CODE, 'confirmed'), [(SOURCE, 'CONFIRMED')])
        self._poll(lambda: self._snapshot_count(REPLY_LOST_CODE) > 0,
                   'the capture of the stored confirmation')
        self.assertEqual(len(self._confirmed_events(REPLY_LOST_CODE)), 1)

    def test_2_commit_the_server_never_saw_is_written_again(self, proc_output, fault_manager_node):
        self._accepted_once(self._failed_report(COMMIT_LOST_CODE))
        clear = self._poll(
            lambda: self._call(self.clear_client, ClearFault.Request(fault_code=COMMIT_LOST_CODE)),
            f'the clear of {COMMIT_LOST_CODE} to be answered')
        self.assertTrue(clear.success, clear.message)
        # Stored once, this report opens a new occurrence of the CLEARED fault, PREFAILED. Stored
        # twice, it confirms it.
        response = self._cut_report(COMMIT_LOST_CODE, CUT_BEFORE_COMMIT)
        self.assertFalse(response.accepted)
        self.assertEqual(self._direct_status(COMMIT_LOST_CODE), 'CLEARED',
                         'the server committed a report whose COMMIT it never saw')

        self._accepted_once(self._failed_report(SIGN_CODE, Fault.SEVERITY_CRITICAL))
        proc_output.assertWaitFor(expected_output=_written_again(COMMIT_LOST_CODE),
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self._poll(lambda: self._direct_status(COMMIT_LOST_CODE) != 'CLEARED',
                   'the report the server did not commit to be stored')
        self.assertEqual(self._direct_status(COMMIT_LOST_CODE), 'PREFAILED',
                         'the report the server did not commit was not stored exactly once')
        # The audit append follows the write.
        self._poll(lambda: len(self._audited(COMMIT_LOST_CODE, 'occurred')) == 2,
                   'the audit record of the occurrence the report opened')
        self.assertEqual(self._audited(COMMIT_LOST_CODE, 'occurred'), [(SOURCE, 'PREFAILED')] * 2)
        self.assertEqual(self._confirmed_events(COMMIT_LOST_CODE), [])
        self.assertEqual(self._audited(COMMIT_LOST_CODE, 'confirmed'), [])

        # One more FAILED confirms the occurrence that report opened.
        self._accepted_once(self._failed_report(COMMIT_LOST_CODE))
        self._poll(lambda: self._confirmed_events(COMMIT_LOST_CODE),
                   f'the CONFIRMED event of {COMMIT_LOST_CODE}')
        self._poll(lambda: self._audited(COMMIT_LOST_CODE, 'confirmed'),
                   'the audit record of the confirmation')
        self.assertEqual(self._audited(COMMIT_LOST_CODE, 'confirmed'), [(SOURCE, 'CONFIRMED')])
        self.assertEqual(len(self._confirmed_events(COMMIT_LOST_CODE)), 1)

    def test_3_unannounced_confirmation_of_a_per_source_record_reraises(
            self, proc_output, fault_manager_node):
        self._poll(lambda: self._direct_status(OWN_CODE) == 'CONFIRMED',
                   f'{OWN_CODE} to be raised for the invalid rules')
        clear = self._poll(
            lambda: self._call(self.clear_client, ClearFault.Request(fault_code=OWN_CODE)),
            f'the clear of {OWN_CODE} to be answered')
        self.assertTrue(clear.success, clear.message)
        self.assertEqual(self._direct_status(OWN_CODE), 'CLEARED')
        for source in (CANDIDATE_SOURCE, OTHER_SOURCE):
            self._accepted_once(self._failed_report(CANDIDATE_CODE, source=source))
            self.assertEqual(self._direct_status(CANDIDATE_CODE, source), 'PREFAILED')

        def change_the_record():
            # Stands for a later write the fault manager did not read first.
            conn = psycopg2.connect(_database_url())
            try:
                conn.autocommit = True
                with conn.cursor() as cur:
                    cur.execute('UPDATE faults SET last_passed_ns = last_passed_ns + 1 '
                                'WHERE fault_code = %s AND owner = %s',
                                (CANDIDATE_CODE, CANDIDATE_SOURCE))
                    self.assertEqual(cur.rowcount, 1)
            finally:
                conn.close()

        response = self._cut_report(CANDIDATE_CODE, CUT_COMMIT_REPLY, source=CANDIDATE_SOURCE,
                                    before_reconnect=change_the_record)
        self.assertFalse(response.accepted)
        self.assertEqual(self._direct_status(CANDIDATE_CODE, CANDIDATE_SOURCE), 'CONFIRMED',
                         'the server did not commit the confirming report')
        self.assertEqual(self._direct_status(CANDIDATE_CODE, OTHER_SOURCE), 'PREFAILED')

        proc_output.assertWaitFor(expected_output=_audited_not_announced(CANDIDATE_CODE),
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self.assertEqual(self._confirmed_events(CANDIDATE_CODE), [])
        self._poll(lambda: self._direct_status(OWN_CODE) == 'CONFIRMED',
                   f'{OWN_CODE} to be raised again for the unannounced confirmation')

    def _session_on_port(self, port):
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT count(*) FROM pg_stat_activity WHERE client_port = %s',
                            (port,))
                return cur.fetchone()[0]
        finally:
            conn.close()

    def test_3_commit_the_server_still_runs_is_written_again(self, proc_output,
                                                             fault_manager_node):
        self._accepted_once(self._failed_report(HELD_CODE))
        proxy = _case['proxy']
        proxy.arm((FAILED_UPDATE, HELD_CODE.encode()), CUT_HOLD_COMMIT)
        response = self._answered(self._failed_report(HELD_CODE))
        self.assertIsNotNone(response, 'the held report got no answer')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never held the COMMIT')
        self.assertFalse(response.accepted)

        # No request follows: the fault manager asks on its own.
        proc_output.assertWaitFor(expected_output=_decided(HELD_CODE), process=fault_manager_node,
                                  timeout=WAIT_SEC)
        proxy.release_held_commit()
        self._poll(lambda: self._session_on_port(proxy.held_commit_port) == 0,
                   'the session of the held COMMIT to end')
        self._poll(lambda: self._confirmed_events(HELD_CODE),
                   f'the CONFIRMED event of {HELD_CODE}')
        self.assertEqual(self._direct_status(HELD_CODE), 'CONFIRMED')
        # The audit append follows the event.
        self._poll(lambda: self._audited(HELD_CODE, 'confirmed'),
                   'the audit record of the confirmation')
        self.assertEqual(self._audited(HELD_CODE, 'confirmed'), [(SOURCE, 'CONFIRMED')])
        self.assertEqual(len(self._confirmed_events(HELD_CODE)), 1)
        proc_output.assertWaitFor(expected_output=_written_again(HELD_CODE),
                                  process=fault_manager_node, timeout=WAIT_SEC)

    def test_4_commit_the_server_never_saw_is_written_into_its_own_record(
            self, proc_output, fault_manager_node):
        code = REWRITE_CODE
        for source in (CANDIDATE_SOURCE, OTHER_SOURCE):
            self._accepted_once(self._failed_report(code, source=source))
            self.assertEqual(self._direct_status(code, source), 'PREFAILED')
        before = self._last_occurred(code, CANDIDATE_SOURCE)
        response = self._cut_report(code, CUT_BEFORE_COMMIT, source=CANDIDATE_SOURCE)
        self.assertFalse(response.accepted)
        self.assertEqual(self._last_occurred(code, CANDIDATE_SOURCE), before,
                         'the server committed a report whose COMMIT it never saw')

        self._accepted_once(self._failed_report(SIGN_CODE, Fault.SEVERITY_CRITICAL))
        proc_output.assertWaitFor(expected_output=_written_again(code),
                                  process=fault_manager_node, timeout=WAIT_SEC)
        # Written again with its own time, into some record of the code.
        self._poll(lambda: (self._last_occurred(code, CANDIDATE_SOURCE) != before
                            or self._direct_status(code) is not None),
                   f'the report of {code} to be written again')
        # Two FAILED of A are stored: still PREFAILED.
        self.assertEqual(self._direct_status(code, CANDIDATE_SOURCE), 'PREFAILED',
                         'the report the server did not commit was not stored exactly once')
        self.assertEqual(self._direct_status(code, OTHER_SOURCE), 'PREFAILED')
        self.assertIsNone(self._direct_status(code), 'the report was written into a shared record')

        # The third FAILED of A confirms it.
        self._accepted_once(self._failed_report(code, source=CANDIDATE_SOURCE))
        self.assertEqual(self._direct_status(code, CANDIDATE_SOURCE), 'CONFIRMED')
        self.assertEqual(self._direct_status(code, OTHER_SOURCE), 'PREFAILED')
        self.assertIsNone(self._direct_status(code))


@launch_testing.post_shutdown_test()
class TestReportCommitInDoubtPostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _case['proxy'].refuse_connections()
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
