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
A symptom whose commit outcome is unknown is correlated as of its commit, not of its read.

A TCP proxy owned by the test sits between the fault manager and the server. A root cause is
reported, then its symptom, inside the rule's default 500 ms window. The server commits the
symptom, and the proxy cuts the connection before the reply to that COMMIT reaches the fault
manager, which answers accepted=false. The fault manager reconnects after its 5 s backoff, so the
symptom is read, and announced, seconds after the window ended. It must be muted as the symptom of
the root cause, and cleared with it.

ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
The test runs in its own database.
"""

import os
import pathlib
import re
import shutil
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
from ros2_medkit_msgs.srv import ClearFault, ListFaults, ReportFault

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy is importable only after the sys.path line above.
from pg_cut_proxy import CommitCutProxy, CUT_COMMIT_REPLY  # noqa: E402, I100

ROOT_CODE = 'LATE_ROOT'
SYMPTOM_CODE = 'LATE_SYMPTOM'
RULE_ID = 'late_cascade'
SOURCE = '/correlation_late_test'
EVENT_TOPIC = '/fault_manager/events'
WAIT_SEC = 60.0
# A condition that asks the fault manager is checked at most this often.
POLL_SEC = 0.1
WINDOW_SEC = 0.5
SYMPTOM_INSERT = b'INSERT INTO faults'
IN_DOUBT = re.compile(
    r"ReportFault of '" + SYMPTOM_CODE + r"' may be stored, the commit outcome is unknown")
# The rule takes the default window, correlation.default_window_ms 500.
CORRELATION_CONFIG = f"""
correlation:
  enabled: true
  rules:
    - id: {RULE_ID}
      name: "Late cascade"
      mode: hierarchical
      root_cause:
        codes: ["{ROOT_CODE}"]
      symptoms:
        - codes: ["{SYMPTOM_CODE}"]
      mute_symptoms: true
      auto_clear_with_root: true
"""

_case = {}


def _admin(statement):
    conn = psycopg2.connect(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    try:
        conn.autocommit = True
        with conn.cursor() as cur:
            cur.execute(statement)
    finally:
        conn.close()


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager behind the proxy, with one root cause to symptom rule."""
    _case['temp_dir'] = tempfile.mkdtemp(prefix='report_correlation_late_pg_')
    _case['database'] = 'report_correlation_late_' + uuid.uuid4().hex[:12]
    _admin('CREATE DATABASE ' + _case['database'])
    config_file = os.path.join(_case['temp_dir'], 'correlation.yaml')
    with open(config_file, 'w') as handle:
        handle.write(CORRELATION_CONFIG)
    parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    proxy = CommitCutProxy(parts.hostname, parts.port or 5432)
    proxy.accept_connections()
    _case['proxy'] = proxy
    netloc = f'{parts.username}:{parts.password}@127.0.0.1:{proxy.port}'
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'postgres',
            'database_url': urllib.parse.urlunsplit(
                parts._replace(netloc=netloc, path='/' + _case['database'])),
            'correlation.config_file': config_file,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestReportCorrelationLatePostgres(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_correlation_late_pg_client')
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
            assert cls._answered(cls.report_client, ReportFault.Request()) is not None, \
                'report_fault never answered'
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
    def _answered(cls, client, request):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + WAIT_SEC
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
        request.description = 'correlation late test'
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

    def _list(self, include_muted, statuses=()):
        request = ListFaults.Request(include_muted=include_muted, statuses=list(statuses))
        return self._answered(self.list_client, request)

    def _muted(self):
        answer = self._list(include_muted=True)
        return [m for m in answer.muted_faults if m.fault_code == SYMPTOM_CODE] if answer else []

    @staticmethod
    def _first_occurred(code):
        """Return when the first report of `code` was taken, in seconds, read past the proxy."""
        parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
        direct = parts._replace(path='/' + _case['database'])
        conn = psycopg2.connect(urllib.parse.urlunsplit(direct))
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT first_occurred_ns FROM faults WHERE fault_code = %s', (code,))
                return cur.fetchone()[0] / 1e9
        finally:
            conn.close()

    def _events(self, code, event_type):
        with self.events_lock:
            return [e for e in self.events
                    if e.fault.fault_code == code and e.event_type == event_type]

    def test_late_symptom_is_muted_and_cleared_with_its_root(self, proc_output,
                                                             fault_manager_node):
        root = self._answered(self.report_client, self._failed_report(ROOT_CODE))
        self.assertTrue(root is not None and root.accepted, 'the root cause report was refused')
        root_answered = time.monotonic()

        proxy = _case['proxy']
        proxy.arm(SYMPTOM_INSERT, CUT_COMMIT_REPLY)
        symptom = self._answered(self.report_client, self._failed_report(SYMPTOM_CODE))
        self.assertIsNotNone(symptom, 'the symptom report got no answer')
        self.assertFalse(symptom.accepted,
                         'a symptom report whose commit outcome is unknown was accepted')
        self.assertTrue(proxy.cut.is_set(), 'the proxy never cut the reply to the commit')
        proxy.accept_connections()
        proc_output.assertWaitFor(expected_output=IN_DOUBT, process=fault_manager_node,
                                  timeout=WAIT_SEC)
        committed_apart = self._first_occurred(SYMPTOM_CODE) - self._first_occurred(ROOT_CODE)
        self.assertLess(committed_apart, WINDOW_SEC,
                        'the symptom committed outside the window of its root cause')

        # Muted, or announced as a fault of its own: either shows that a read announced it.
        self._poll(lambda: self._muted() or self._events(SYMPTOM_CODE, FaultEvent.EVENT_CONFIRMED),
                   'the stored symptom to be announced')
        announced_after = time.monotonic() - root_answered
        self.assertGreater(announced_after, WINDOW_SEC,
                           'the symptom was read inside the window; the test shows nothing')
        self.assertEqual(self._events(SYMPTOM_CODE, FaultEvent.EVENT_CONFIRMED), [],
                         f'{SYMPTOM_CODE}, read {announced_after:.1f} s after its root cause, '
                         'was announced as a fault of its own')
        muted = self._muted()
        self.assertEqual([(m.root_cause_code, m.rule_id) for m in muted], [(ROOT_CODE, RULE_ID)])
        self.assertNotIn(SYMPTOM_CODE,
                         [f.fault_code for f in self._list(include_muted=False).faults])

        cleared = self._answered(self.clear_client, ClearFault.Request(fault_code=ROOT_CODE))
        self.assertIsNotNone(cleared, 'the clear got no answer')
        self.assertTrue(cleared.success, cleared.message)
        self.assertEqual(list(cleared.auto_cleared_codes), [SYMPTOM_CODE])
        self.assertIn(SYMPTOM_CODE,
                      [f.fault_code for f in self._list(False, ['CLEARED']).faults])
        self.assertEqual(len(self._events(ROOT_CODE, FaultEvent.EVENT_CONFIRMED)), 1)


@launch_testing.post_shutdown_test()
class TestReportCorrelationLatePostgresShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_cleanup(self):
        _case['proxy'].refuse_connections()
        _admin(f"DROP DATABASE IF EXISTS {_case['database']} WITH (FORCE)")
        shutil.rmtree(_case['temp_dir'], ignore_errors=True)
        self.assertFalse(os.path.exists(_case['temp_dir']))
