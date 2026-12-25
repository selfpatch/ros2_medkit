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
Reports wait through a PostgreSQL outage longer than the storage's own reconnect.

The fault manager runs in a database of its own on the server in
ROS2_MEDKIT_TEST_PG_CONN. The test closes the database to new connections and
ends the fault manager's session, then sends reports and keeps the database
closed while the client resends OUTAGE_SENDS times. One ERROR reports the
outage and no report is answered. After the database opens again every report
is answered accepted=true, stored once, and one INFO reports the end.

Time-based confirmation runs every second and confirms nothing, so each pass
only reads. With no report sent, closing the database makes a timer pass fail:
one ERROR reports the outage. After the database opens again a timer pass
succeeds and logs no INFO: it wrote nothing. The next report is written and one
INFO reports the end. A second closure is a second outage with its own ERROR
and INFO.

The role in ROS2_MEDKIT_TEST_PG_CONN needs the CREATEDB privilege.
"""

import os
import re
import sys
import time
import unittest
import uuid

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import GetFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, count_lines, failed_request, pg_base_conn, Postgres,
    report_client, Reporter, RESEND_AFTER_RELEASE_SEC, STORAGE_UNAVAILABLE, WRITES_RESUMED)

CODES = ['PG_OUTAGE_0', 'PG_OUTAGE_1', 'PG_OUTAGE_2']
# Resends while the database is closed: past the storage's reconnect round and its backoff.
OUTAGE_SENDS = 8
DEADLINE_SEC = 60.0
# Longer than the test: the timer pass confirms nothing.
AUTO_CONFIRM_SEC = 600.0
TICK_OUTAGES = 2
TICK_DONE = re.compile(r'Tick done')
ANY_ERROR = re.compile(r'\[ERROR\]')
_database = f'outage_{uuid.uuid4().hex[:12]}'


def _database_url():
    base, _, query = pg_base_conn().partition('?')
    url = f'{base.rsplit("/", 1)[0]}/{_database}?application_name={_database}'
    return f'{url}&{query}' if query else url


def _admin_execute(sql):
    admin = Postgres(pg_base_conn())
    try:
        return admin.execute(sql)
    finally:
        admin.close()


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager in a database of its own."""
    try:
        _admin_execute(f'CREATE DATABASE {_database}')
    except RuntimeError as e:
        raise RuntimeError('this test needs the CREATEDB privilege for the role in '
                           f'ROS2_MEDKIT_TEST_PG_CONN: {e}') from e
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'postgres',
            'database_url': _database_url(),
            'confirmation_threshold': -2,
            'auto_confirm_after_sec': AUTO_CONFIRM_SEC,
            'snapshots.enabled': False,
        }],
        ros_arguments=['--log-level', 'fault_manager.writer:=debug'],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestPostgresOutage(unittest.TestCase):
    """The writer's own retry carries reports through a long outage."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_postgres_outage_client')
            cls.report_client = report_client(cls.node)
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            for client in (cls.report_client, cls.get_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            assert call_until_answered(
                cls.node, cls.report_client, ReportFault.Request()) is not None
            assert call_until_answered(cls.node, cls.get_client, GetFault.Request()) is not None
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_outage_longer_than_reconnect(self, proc_output, fault_manager_node):
        errors = count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
        all_errors = count_lines(proc_output, fault_manager_node, ANY_ERROR)
        resumed = count_lines(proc_output, fault_manager_node, WRITES_RESUMED)
        reporter = Reporter(self.node, self.report_client)
        _admin_execute(f'ALTER DATABASE {_database} WITH ALLOW_CONNECTIONS false')
        try:
            ended = _admin_execute('SELECT pg_terminate_backend(pid) FROM pg_stat_activity '
                                   f"WHERE datname = '{_database}'")
            self.assertIn(['t'], ended, "the fault manager's session was not found")
            for code in CODES:
                reporter.send(failed_request(code))
            self.assertTrue(
                reporter.spin_until(
                    lambda: all(reporter.sends(c) >= OUTAGE_SENDS or reporter.answered(c)
                                for c in CODES),
                    DEADLINE_SEC),
                'the client did not resend while the database was closed')
            self.assertEqual([c for c in CODES if reporter.answered(c)], [],
                             'a report was answered while the database was closed')
            self.assertEqual(
                count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE) - errors, 1,
                'expected one ERROR for the outage')
        finally:
            _admin_execute(f'ALTER DATABASE {_database} WITH ALLOW_CONNECTIONS true')
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC),
                        f'unanswered: {[c for c in CODES if not reporter.answered(c)]}')
        self.assertEqual(reporter.refused(), [], 'a report was refused')
        for code in CODES:
            request = GetFault.Request()
            request.fault_code = code
            response = call(self.node, self.get_client, request)
            self.assertIsNotNone(response, f'GetFault {code} got no answer')
            self.assertTrue(response.success, f'{code} was not stored: {response.error_message}')
            self.assertEqual(response.fault.status, Fault.STATUS_PREFAILED,
                             f'{code} was applied twice')
            self.assertEqual(response.fault.occurrence_count, 1,
                             f'{code} is not in its first occurrence')
        self.assertTrue(
            reporter.spin_until(
                lambda: count_lines(proc_output, fault_manager_node, WRITES_RESUMED) > resumed,
                DEADLINE_SEC),
            'the end of the outage was not logged')
        self.assertEqual(
            count_lines(proc_output, fault_manager_node, ANY_ERROR) - all_errors, 1,
            'the outage logged more than one ERROR')

    def _spin_until(self, predicate):
        deadline = time.monotonic() + DEADLINE_SEC
        while time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return predicate()

    def test_read_only_pass_ends_no_outage(self, proc_output, fault_manager_node):
        def count(pattern):
            return count_lines(proc_output, fault_manager_node, pattern)

        errors = count(STORAGE_UNAVAILABLE)
        resumed = count(WRITES_RESUMED)
        for outage in range(1, TICK_OUTAGES + 1):
            ended_before = resumed + outage - 1
            _admin_execute(f'ALTER DATABASE {_database} WITH ALLOW_CONNECTIONS false')
            try:
                _admin_execute('SELECT pg_terminate_backend(pid) FROM pg_stat_activity '
                               f"WHERE datname = '{_database}'")
                self.assertTrue(
                    self._spin_until(lambda: count(STORAGE_UNAVAILABLE) >= errors + outage),
                    f'outage {outage}: the refused timer pass logged no ERROR')
                passes = count(TICK_DONE)
            finally:
                _admin_execute(f'ALTER DATABASE {_database} WITH ALLOW_CONNECTIONS true')
            self._spin_until(lambda: count(TICK_DONE) > passes
                             or count(WRITES_RESUMED) > ended_before)
            self.assertEqual(count(WRITES_RESUMED), ended_before,
                             f'outage {outage}: "writes resumed" after a read-only pass')
            self.assertGreater(count(TICK_DONE), passes,
                               f'outage {outage}: no timer pass ran after the reopen')
            reporter = Reporter(self.node, self.report_client)
            reporter.send(failed_request(f'PG_OUTAGE_AFTER_{outage}'))
            self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC),
                            f'outage {outage}: the report after the reopen got no answer')
            self.assertTrue(self._spin_until(lambda: count(WRITES_RESUMED) > ended_before),
                            f'outage {outage}: the report after the reopen logged no INFO')
        self.assertEqual(count(STORAGE_UNAVAILABLE), errors + TICK_OUTAGES,
                         'an outage logged twice')
        self.assertEqual(count(WRITES_RESUMED), resumed + TICK_OUTAGES, 'an end logged twice')


@launch_testing.post_shutdown_test()
class TestPostgresOutageShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly; the database is dropped."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_database_removed(self):
        _admin_execute(f'DROP DATABASE {_database} WITH (FORCE)')
