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
Severity of a fault that comes back, with reset_severity_on_recurrence: true.

A record keeps the highest severity while its fault lasts. After a clear the
first FAILED report sets the severity. After a heal the FAILED report that
confirms the record again sets it. Every case runs for a shared and for a
per-source record. SEVERITY_RECURRENCE_STORAGE names the storage. With postgres,
ROS2_MEDKIT_TEST_PG_CONN names the server and the test runs in its own database.
"""

import os
import shutil
import sys
import tempfile
import time
import unittest
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros2_medkit_msgs.msg import Fault, FaultEvent
from ros2_medkit_msgs.srv import ClearFault, GetFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rosbag_fm_harness import poll, time_scale  # noqa: E402
from service_round_trip import answer_once_each, wait_for_event_route  # noqa: E402

STORAGE = os.environ['SEVERITY_RECURRENCE_STORAGE']
TEMP_DIR = tempfile.mkdtemp(prefix='medkit_severity_recurrence_')
PG_DATABASE = 'severity_recurrence_' + uuid.uuid4().hex[:12]
TIMEOUT_SEC = 30.0 * time_scale()
SOURCE = '/robot/reporter'
PER_SOURCE_CODES = ('CLEAR_PER', 'HEAL_PER', 'BYPASS_PER', 'LASTS_PER')

WARN = Fault.SEVERITY_WARN
ERROR = Fault.SEVERITY_ERROR
CRITICAL = Fault.SEVERITY_CRITICAL


def pg_admin(statement):
    import psycopg2
    conn = psycopg2.connect(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
    try:
        conn.autocommit = True
        with conn.cursor() as cur:
            cur.execute(statement)
    finally:
        conn.close()


def storage_parameters():
    if STORAGE == 'postgres':
        pg_admin('CREATE DATABASE ' + PG_DATABASE)
        parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
        url = urllib.parse.urlunsplit(parts._replace(path='/' + PG_DATABASE))
        return {'storage_type': 'postgres', 'database_url': url}
    return {'storage_type': STORAGE, 'database_path': os.path.join(TEMP_DIR, 'faults.db')}


def generate_test_description():
    thresholds = os.path.join(TEMP_DIR, 'fault_thresholds.yaml')
    with open(thresholds, 'w') as f:
        for code in PER_SOURCE_CODES:
            f.write(f'{code}:\n  per_source: true\n')
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            **storage_parameters(),
            'reset_severity_on_recurrence': True,
            'confirmation_threshold': -2,
            'healing_enabled': True,
            'healing_threshold': 1,
            'fault_thresholds.config_file': thresholds,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestSeverityRecurrence(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('test_severity_recurrence_client')
        cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
        cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
        cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
        cls.events = []
        cls.event_sub = cls.node.create_subscription(
            FaultEvent, '/fault_manager/events', cls.events.append,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        clients = (cls.report_client, cls.get_client, cls.clear_client)
        for client in clients:
            assert client.wait_for_service(timeout_sec=TIMEOUT_SEC), client.srv_name
        answer_once_each(cls.node, clients, TIMEOUT_SEC)
        wait_for_event_route(cls.node, cls.report_client, cls.events, 'PRIME_', TIMEOUT_SEC)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=TIMEOUT_SEC)
        self.assertTrue(future.done(), f'{client.srv_name} timed out')
        return future.result()

    def _report(self, code, severity, event_type=ReportFault.Request.EVENT_FAILED):
        response = self._call(self.report_client, ReportFault.Request(
            fault_code=code, event_type=event_type, severity=severity,
            description=f'{code} report', source_id=SOURCE))
        self.assertTrue(response.accepted)

    def _passed(self, code):
        self._report(code, 0, ReportFault.Request.EVENT_PASSED)

    def _clear(self, code):
        response = self._call(self.clear_client, ClearFault.Request(
            fault_code=code, source_id=SOURCE))
        self.assertTrue(response.success, response.message)

    def _assert_fault(self, code, severity, status, occurrence):
        response = self._call(self.get_client, GetFault.Request(
            fault_code=code, source_id=SOURCE))
        self.assertTrue(response.success, response.error_message)
        fault = response.fault
        self.assertEqual(
            (fault.severity, fault.status, fault.occurrence_count),
            (severity, status, occurrence), code)

    def _confirmed_severities(self, code, count):
        """Return the severities of the first `count` CONFIRMED events of the code, in order."""
        def severities():
            return [e.fault.severity for e in list(self.events)
                    if e.fault.fault_code == code
                    and e.event_type == FaultEvent.EVENT_CONFIRMED]
        deadline = time.monotonic() + TIMEOUT_SEC
        while len(severities()) < count and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return severities()

    def test_cleared_fault_comes_back_with_its_report(self):
        for code in ('CLEAR_SHARED', 'CLEAR_PER'):
            with self.subTest(code=code):
                self._report(code, ERROR)
                self._report(code, ERROR)
                self._report(code, WARN)
                self._assert_fault(code, ERROR, Fault.STATUS_CONFIRMED, 1)
                self._clear(code)
                self._assert_fault(code, ERROR, Fault.STATUS_CLEARED, 1)
                self._report(code, WARN)
                self._assert_fault(code, WARN, Fault.STATUS_PREFAILED, 2)
                self._report(code, WARN)
                self._assert_fault(code, WARN, Fault.STATUS_CONFIRMED, 2)
                self.assertEqual(self._confirmed_severities(code, 2), [ERROR, WARN])
                self._report(code, ERROR)
                self._assert_fault(code, ERROR, Fault.STATUS_CONFIRMED, 2)

    def test_healed_fault_comes_back_with_the_confirming_report(self):
        for code in ('HEAL_SHARED', 'HEAL_PER'):
            with self.subTest(code=code):
                # CRITICAL confirms at -1, two PASSED heal at 1, three FAILED reach -2.
                self._report(code, CRITICAL)
                self._passed(code)
                self._passed(code)
                self._assert_fault(code, CRITICAL, Fault.STATUS_HEALED, 1)
                for _ in range(2):
                    self._report(code, WARN)
                    self._assert_fault(code, CRITICAL, Fault.STATUS_HEALED, 1)
                self._report(code, WARN)
                self._assert_fault(code, WARN, Fault.STATUS_CONFIRMED, 1)
                self.assertEqual(self._confirmed_severities(code, 2), [CRITICAL, WARN])

    def test_cleared_critical_does_not_bypass_the_debounce(self):
        for code in ('BYPASS_SHARED', 'BYPASS_PER'):
            with self.subTest(code=code):
                self._report(code, CRITICAL)
                self._assert_fault(code, CRITICAL, Fault.STATUS_CONFIRMED, 1)
                self._clear(code)
                self._report(code, WARN)
                self._assert_fault(code, WARN, Fault.STATUS_PREFAILED, 2)
                self._report(code, CRITICAL)
                self._assert_fault(code, CRITICAL, Fault.STATUS_CONFIRMED, 2)

    def test_mismatch_is_logged_only_while_the_fault_lasts(self, proc_output):
        self._report('LASTS_PER', CRITICAL)
        self._clear('LASTS_PER')
        self._report('LASTS_PER', WARN)
        self._report('LASTS_PER', CRITICAL)
        for _ in range(3):
            self._passed('LASTS_PER')
        self._assert_fault('LASTS_PER', CRITICAL, Fault.STATUS_HEALED, 2)
        self._report('LASTS_PER', WARN)

        # Output is one ordered stream: with this line here, a line of an earlier report is too.
        self._report('LASTS_PER', CRITICAL)
        self._report('LASTS_PER', ERROR)

        def lines():
            text = ''.join(io.text.decode(errors='replace') for io in proc_output)
            return [line for line in text.splitlines()
                    if "Fault 'LASTS_PER' reported with severity" in line]
        poll(lambda: any('severity ERROR' in line for line in lines()), TIMEOUT_SEC)
        self.assertTrue(any('severity ERROR' in line for line in lines()), lines())
        self.assertIn('while the fault lasts', lines()[-1])
        self.assertFalse(any('severity WARN' in line for line in lines()), lines())


@launch_testing.post_shutdown_test()
class TestSeverityRecurrenceShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

    def test_cleanup(self):
        shutil.rmtree(TEMP_DIR, ignore_errors=True)
        if STORAGE == 'postgres':
            pg_admin(f'DROP DATABASE IF EXISTS {PG_DATABASE} WITH (FORCE)')
