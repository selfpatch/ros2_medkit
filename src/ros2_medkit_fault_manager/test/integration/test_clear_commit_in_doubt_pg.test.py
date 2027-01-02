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
A ClearFault whose PostgreSQL commit has an unknown outcome, against a real fault_manager_node.

A TCP proxy owned by the test sits between the fault manager and the server. It cuts the
connection at the COMMIT of one clear. In the first case the clear is of a root cause with a muted
symptom, and the server commits it before the cut, so its reply never reaches the fault manager.
In the second case the server never sees the COMMIT. The clear is answered success=false either
way. Once the server answers again, the fault manager asks it whether the clear committed: a
committed clear is announced with its symptoms, one that was not committed announces nothing.
No request follows the clear: the fault manager asks on its own. Two cases cut the clear of the
auto-cleared symptom instead, after the root cause's clear committed.

The fifth case cuts the connection while another session holds an open write on the snapshots
table, as a clear whose connection was lost can. The fault manager must answer over its new
connection: it creates no index that exists, so it does not wait for that write.

In the last case the proxy holds the COMMIT and keeps the server's connection open, so the server
still runs the clear, with its write on the snapshots table, when the fault manager asks over a new
connection. The test then sends the held COMMIT: what the fault manager announced must match what
the server stored.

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
import psycopg2.errors
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault, FaultEvent
from ros2_medkit_msgs.srv import ClearFault, ListFaults, ReportFault

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy is importable only after the sys.path line above.
from pg_cut_proxy import (  # noqa: E402, I100
    CommitCutProxy, CUT_BEFORE_COMMIT, CUT_COMMIT_REPLY, CUT_HOLD_COMMIT)

ROOT_CODE = 'CLEAR_IN_DOUBT_ROOT'
SYMPTOM_CODE = 'CLEAR_IN_DOUBT_SYMPTOM'
LOST_CODE = 'CLEAR_COMMIT_LOST'
RECONNECT_CODE = 'RECONNECT_UNDER_WRITE'
HELD_CODE = 'CLEAR_COMMIT_HELD'
RULE_ID = 'clear_in_doubt_cascade'
# Root cause and symptom pairs whose symptom clear is cut, each under a rule of its own. The cut
# finds the symptom's clear by its code, so no other code may contain it.
SYMPTOM_REPLY_LOST = ('REPLY_LOST_ROOT', 'REPLY_LOST_SYMPTOM')
SYMPTOM_COMMIT_LOST = ('COMMIT_LOST_ROOT', 'COMMIT_LOST_SYMPTOM')
SOURCE = '/clear_commit_in_doubt_test'
EVENT_TOPIC = '/fault_manager/events'
WAIT_SEC = 60.0
# Covers the 5 s reconnection backoff and one connect.
RECONNECT_SEC = 20.0
# A condition that asks the fault manager is checked at most this often.
POLL_SEC = 0.1
CLEAR_UPDATE = b'UPDATE faults SET status'
# The rule takes the default window, correlation.default_window_ms 500.
CORRELATION_CONFIG = f"""
correlation:
  enabled: true
  rules:
    - id: {RULE_ID}
      name: "Clear in doubt cascade"
      mode: hierarchical
      root_cause:
        codes: ["{ROOT_CODE}"]
      symptoms:
        - codes: ["{SYMPTOM_CODE}"]
      mute_symptoms: true
      auto_clear_with_root: true
    - id: symptom_reply_lost
      name: "Symptom reply lost"
      mode: hierarchical
      root_cause:
        codes: ["{SYMPTOM_REPLY_LOST[0]}"]
      symptoms:
        - codes: ["{SYMPTOM_REPLY_LOST[1]}"]
      mute_symptoms: true
      auto_clear_with_root: true
    - id: symptom_commit_lost
      name: "Symptom commit lost"
      mode: hierarchical
      root_cause:
        codes: ["{SYMPTOM_COMMIT_LOST[0]}"]
      symptoms:
        - codes: ["{SYMPTOM_COMMIT_LOST[1]}"]
      mute_symptoms: true
      auto_clear_with_root: true
"""


def _not_announced(code):
    return re.compile(r"ClearFault of '" + code + r"' \(owner [^)]*\) is not announced")


def _not_committed(code):
    return re.compile(r"ClearFault of '" + code
                      + r"' \(owner [^)]*\) is not announced: it was not committed")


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
    """Launch the fault manager behind the proxy, with one rule and the audit log on."""
    _case['temp_dir'] = tempfile.mkdtemp(prefix='clear_commit_in_doubt_pg_')
    _case['database'] = 'clear_commit_in_doubt_' + uuid.uuid4().hex[:12]
    _admin('CREATE DATABASE ' + _case['database'])
    config_file = os.path.join(_case['temp_dir'], 'correlation.yaml')
    with open(config_file, 'w') as handle:
        handle.write(CORRELATION_CONFIG)
    parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    proxy = CommitCutProxy(parts.hostname, parts.port or 5432)
    proxy.accept_connections()
    _case['proxy'] = proxy
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        arguments=['--ros-args', '--log-level', 'fault_manager:=debug'],
        parameters=[{
            'storage_type': 'postgres',
            'database_url': _database_url(
                f'{parts.username}:{parts.password}@127.0.0.1:{proxy.port}'),
            'correlation.config_file': config_file,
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


class TestClearCommitInDoubtPostgres(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_clear_commit_in_doubt_pg_client')
            cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
            cls.list_client = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            cls.events = []
            cls.events_lock = threading.Lock()
            cls.event_sub = cls.node.create_subscription(
                FaultEvent, EVENT_TOPIC, cls._on_event, 100)
            for client in (cls.report_client, cls.list_client, cls.clear_client):
                assert client.wait_for_service(timeout_sec=WAIT_SEC), \
                    f'{client.srv_name} not available'
            # An empty fault_code is rejected before the storage is touched.
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.clear_client, ClearFault.Request())):
                assert cls._answered(client, request) is not None, \
                    f'{client.srv_name} never answered'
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
    def _answered(cls, client, request, wait_sec=WAIT_SEC):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + wait_sec
        while time.monotonic() < deadline:
            future = client.call_async(request)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=2.0)
            if future.done():
                return future.result()
        return None

    @staticmethod
    def _failed_report(code):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'clear commit in doubt test'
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

    def _accepted_once(self, code):
        """
        Send a FAILED report of `code` until it is accepted.

        After a cut the fault manager refuses requests until its reconnection backoff ends; a
        refused report stores nothing.
        """
        def accepted():
            response = self._answered(self.report_client, self._failed_report(code))
            return response is not None and response.accepted
        self._poll(accepted, f'{code} to be accepted')

    def _muted(self, code=SYMPTOM_CODE):
        answer = self._answered(self.list_client, ListFaults.Request(include_muted=True))
        return [m for m in answer.muted_faults if m.fault_code == code] if answer else []

    def _direct_status(self, code):
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status FROM faults WHERE fault_code = %s', (code,))
                row = cur.fetchone()
                return row[0] if row else None
        finally:
            conn.close()

    def _cleared_events(self, code):
        with self.events_lock:
            return [e for e in self.events
                    if e.fault.fault_code == code and e.event_type == FaultEvent.EVENT_CLEARED]

    def _audited_clears(self, code):
        conn = sqlite3.connect(os.path.join(_case['temp_dir'], 'fault_audit.db'), timeout=30.0)
        try:
            return conn.execute(
                'SELECT source_id, status, occurred_at_ns FROM audit_log '
                "WHERE fault_code = ? AND transition = 'cleared'", (code,)).fetchall()
        finally:
            conn.close()

    def _cut_clear(self, code, cut_at, mark=CLEAR_UPDATE):
        """Send a ClearFault of `code` with the proxy armed; return its answer and its time, ns."""
        proxy = _case['proxy']
        proxy.arm(mark, cut_at)
        response = self._answered(self.clear_client, ClearFault.Request(fault_code=code))
        answered_ns = time.time_ns()
        self.assertIsNotNone(response, f'the cut clear of {code} got no answer')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the connection')
        proxy.accept_connections()
        return response, answered_ns

    def test_1_clear_whose_reply_is_lost_is_announced(self):
        self._accepted_once(ROOT_CODE)
        self._accepted_once(SYMPTOM_CODE)
        muted = self._poll(self._muted, f'{SYMPTOM_CODE} to be muted under its root cause')
        self.assertEqual([(m.root_cause_code, m.rule_id) for m in muted], [(ROOT_CODE, RULE_ID)])

        response, answered_ns = self._cut_clear(ROOT_CODE, CUT_COMMIT_REPLY)
        self.assertFalse(response.success,
                         'a clear whose commit outcome is unknown was answered success=true')
        self.assertEqual(self._direct_status(ROOT_CODE), 'CLEARED',
                         'the server did not commit the clear')
        self.assertEqual(self._direct_status(SYMPTOM_CODE), 'CONFIRMED')

        event = self._poll(lambda: self._cleared_events(ROOT_CODE),
                           f'the CLEARED event of the stored clear of {ROOT_CODE}')[0]
        self.assertEqual(event.fault.status, Fault.STATUS_CLEARED)
        self.assertEqual(list(event.auto_cleared_codes), [SYMPTOM_CODE])
        event_ns = event.timestamp.sec * 1_000_000_000 + event.timestamp.nanosec
        self.assertLess(event_ns, answered_ns,
                        'the event of the stored clear does not carry the time of its commit')
        self.assertEqual(self._direct_status(SYMPTOM_CODE), 'CLEARED',
                         'the symptom of the stored clear was not cleared')
        # The audit append of the root cause follows its event.
        audited = self._poll(lambda: self._audited_clears(ROOT_CODE),
                             'the audit record of the stored clear')
        self.assertEqual([(s, status) for s, status, _ in audited],
                         [('clear_service', Fault.STATUS_CLEARED)])
        self.assertLess(audited[0][2], answered_ns,
                        'the audit record of the stored clear does not carry its commit time')
        # A symptom cleared with its root cause names that mechanism, not the operator clear.
        self.assertEqual([(s, status) for s, status, _ in self._audited_clears(SYMPTOM_CODE)],
                         [('correlation_auto_clear', Fault.STATUS_CLEARED)])
        self.assertEqual(len(self._cleared_events(ROOT_CODE)), 1)

    def test_2_clear_the_server_never_saw_is_not_announced(self, proc_output,
                                                           fault_manager_node):
        self._accepted_once(LOST_CODE)
        response, _ = self._cut_clear(LOST_CODE, CUT_BEFORE_COMMIT)
        self.assertFalse(response.success)
        self.assertEqual(self._direct_status(LOST_CODE), 'CONFIRMED',
                         'the server committed a clear whose COMMIT it never saw')

        proc_output.assertWaitFor(expected_output=_not_announced(LOST_CODE),
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self.assertEqual(self._direct_status(LOST_CODE), 'CONFIRMED')
        self.assertEqual(self._cleared_events(LOST_CODE), [])
        self.assertEqual(self._audited_clears(LOST_CODE), [])

    def _cut_symptom_clear(self, pair, cut_at):
        """Clear the root cause of `pair`, cut at its symptom's clear; return the answer time."""
        root, symptom = pair
        self._accepted_once(root)
        self._accepted_once(symptom)
        self._poll(lambda: self._muted(symptom), f'{symptom} to be muted under {root}')
        response, answered_ns = self._cut_clear(
            root, cut_at, mark=(CLEAR_UPDATE, symptom.encode()))
        self.assertFalse(response.success,
                         'a clear whose symptom clear has an unknown outcome was answered '
                         'success=true')
        self.assertEqual(self._direct_status(root), 'CLEARED')
        root_event = self._poll(lambda: self._cleared_events(root),
                                f'the CLEARED event of {root}')[0]
        self.assertEqual(list(root_event.auto_cleared_codes), [],
                         'the root cause event lists a symptom whose clear has an unknown outcome')
        return answered_ns

    def test_3_symptom_clear_whose_reply_is_lost_is_announced(self):
        root, symptom = SYMPTOM_REPLY_LOST
        answered_ns = self._cut_symptom_clear(SYMPTOM_REPLY_LOST, CUT_COMMIT_REPLY)
        self.assertEqual(self._direct_status(symptom), 'CLEARED',
                         'the server did not commit the symptom clear')

        event = self._poll(lambda: self._cleared_events(symptom),
                           f'the CLEARED event of the stored clear of {symptom}')[0]
        self.assertEqual(event.fault.status, Fault.STATUS_CLEARED)
        self.assertEqual(list(event.auto_cleared_codes), [])
        event_ns = event.timestamp.sec * 1_000_000_000 + event.timestamp.nanosec
        self.assertLess(event_ns, answered_ns,
                        'the event of the stored symptom clear does not carry the time of its '
                        'commit')
        audited = self._poll(lambda: self._audited_clears(symptom),
                             'the audit record of the stored symptom clear')
        self.assertEqual([(s, status) for s, status, _ in audited],
                         [('correlation_auto_clear', Fault.STATUS_CLEARED)])
        self.assertLess(audited[0][2], answered_ns)
        self.assertEqual(len(self._cleared_events(symptom)), 1)
        self.assertEqual(len(self._cleared_events(root)), 1)

    def test_4_symptom_clear_the_server_never_saw_is_not_announced(self, proc_output,
                                                                   fault_manager_node):
        root, symptom = SYMPTOM_COMMIT_LOST
        self._cut_symptom_clear(SYMPTOM_COMMIT_LOST, CUT_BEFORE_COMMIT)
        self.assertEqual(self._direct_status(symptom), 'CONFIRMED',
                         'the server committed a symptom clear whose COMMIT it never saw')

        proc_output.assertWaitFor(expected_output=_not_announced(symptom),
                                  process=fault_manager_node, timeout=WAIT_SEC)
        self.assertEqual(self._direct_status(symptom), 'CONFIRMED')
        self.assertEqual(self._cleared_events(symptom), [])
        self.assertEqual(self._audited_clears(symptom), [])

    @staticmethod
    def _other_backends(conn, own_pids):
        with conn.cursor() as cur:
            cur.execute('SELECT pid FROM pg_stat_activity WHERE datname = current_database() '
                        'AND NOT (pid = ANY(%s))', (own_pids,))
            return {row[0] for row in cur.fetchall()}

    def test_5_reconnect_while_another_session_writes_snapshots_answers(self):
        self._accepted_once(RECONNECT_CODE)
        monitor = psycopg2.connect(_database_url())
        self.addCleanup(monitor.close)
        monitor.autocommit = True
        writer = psycopg2.connect(_database_url())
        self.addCleanup(writer.close)
        own_pids = [monitor.get_backend_pid(), writer.get_backend_pid()]
        before = self._other_backends(monitor, own_pids)
        try:
            with writer.cursor() as cur:
                # Left open: holds ROW EXCLUSIVE on snapshots.
                cur.execute('DELETE FROM snapshots WHERE fault_code = %s', (RECONNECT_CODE,))
            with monitor.cursor() as cur:
                cur.execute("SET lock_timeout = '200ms'")
                with self.assertRaises(psycopg2.errors.LockNotAvailable,
                                       msg='the open write does not block CREATE INDEX on '
                                           'snapshots; the test shows nothing'):
                    cur.execute('CREATE INDEX IF NOT EXISTS idx_snapshots_fault_code '
                                'ON snapshots(fault_code)')
                cur.execute('RESET lock_timeout')
            proxy = _case['proxy']
            proxy.refuse_connections()
            proxy.accept_connections()

            # Refused while the reconnection backoff runs.
            deadline = time.monotonic() + RECONNECT_SEC
            answers = []
            while time.monotonic() < deadline and not any(a.accepted for a in answers):
                answer = self._answered(self.report_client, self._failed_report(RECONNECT_CODE),
                                        wait_sec=deadline - time.monotonic())
                if answer is not None:
                    answers.append(answer)
            self.assertTrue(answers, 'the fault manager did not answer after a reconnect while '
                                     'another session wrote snapshots')
            self.assertTrue(any(a.accepted for a in answers),
                            'every report after the reconnect was refused')
            self.assertTrue(self._other_backends(monitor, own_pids) - before,
                            'the fault manager answered without a new connection')
        finally:
            writer.rollback()

    def _session_on_port(self, port):
        conn = psycopg2.connect(_database_url())
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT count(*) FROM pg_stat_activity WHERE client_port = %s',
                            (port,))
                return cur.fetchone()[0]
        finally:
            conn.close()

    def test_6_clear_the_server_still_runs_is_decided_by_its_outcome(self, proc_output,
                                                                     fault_manager_node):
        self._accepted_once(HELD_CODE)
        proxy = _case['proxy']
        proxy.arm((CLEAR_UPDATE, HELD_CODE.encode()), CUT_HOLD_COMMIT)
        response = self._answered(self.clear_client, ClearFault.Request(fault_code=HELD_CODE))
        self.assertIsNotNone(response, 'the held clear got no answer')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never held the COMMIT')
        self.assertFalse(response.success)

        proc_output.assertWaitFor(expected_output=_not_announced(HELD_CODE),
                                  process=fault_manager_node, timeout=WAIT_SEC)
        proxy.release_held_commit()
        self._poll(lambda: self._session_on_port(proxy.held_commit_port) == 0,
                   'the session of the held COMMIT to end')
        self.assertEqual(self._direct_status(HELD_CODE), 'CONFIRMED',
                         'the server committed a clear that was not announced')
        self.assertEqual(self._cleared_events(HELD_CODE), [])
        self.assertEqual(self._audited_clears(HELD_CODE), [])
        proc_output.assertWaitFor(expected_output=_not_committed(HELD_CODE),
                                  process=fault_manager_node, timeout=WAIT_SEC)


@launch_testing.post_shutdown_test()
class TestClearCommitInDoubtPostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _case['proxy'].refuse_connections()
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
