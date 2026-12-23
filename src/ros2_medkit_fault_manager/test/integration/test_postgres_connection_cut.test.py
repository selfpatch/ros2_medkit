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
A PostgreSQL connection cut between transactions loses no report and counts none twice.

The fault manager runs against the server in ROS2_MEDKIT_TEST_PG_CONN, in a
schema of its own. Ten reports are answered, then the test ends the fault
manager's server session with pg_terminate_backend, and ten more are sent. All
twenty must end accepted=true and stored once: PREFAILED under
confirmation_threshold -2.
"""

import os
import sys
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
    call, call_until_answered, failed_request, pg_base_conn, pg_schema_url, Postgres,
    report_client, Reporter)

DEADLINE_SEC = 30.0
_schema = f'connection_cut_{uuid.uuid4().hex[:12]}'


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager in a schema of its own."""
    admin = Postgres(pg_base_conn())
    try:
        admin.execute(f'CREATE SCHEMA {_schema}')
    finally:
        admin.close()
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'postgres',
            'database_url': pg_schema_url(_schema),
            'confirmation_threshold': -2,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestPostgresConnectionCut(unittest.TestCase):
    """Reports survive the loss of the server session."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_postgres_connection_cut_client')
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

    def _report_all(self, codes):
        reporter = Reporter(self.node, self.report_client)
        for code in codes:
            reporter.send(failed_request(code))
        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC),
                        f'unanswered: {[c for c in codes if not reporter.answered(c)]}')
        self.assertEqual(reporter.refused(), [], 'a report was refused')

    def test_cut_between_transactions(self):
        before = [f'CUT_BEFORE_{i}' for i in range(10)]
        after = [f'CUT_AFTER_{i}' for i in range(10)]
        self._report_all(before)

        admin = Postgres(pg_base_conn())
        try:
            ended = admin.execute(
                'SELECT pg_terminate_backend(pid) FROM pg_stat_activity '
                f"WHERE application_name = '{_schema}'")
        finally:
            admin.close()
        self.assertEqual(ended, [['t']], "the fault manager's session was not found")

        self._report_all(after)
        for code in before + after:
            request = GetFault.Request()
            request.fault_code = code
            response = call(self.node, self.get_client, request)
            self.assertIsNotNone(response, f'GetFault {code} got no answer')
            self.assertTrue(response.success, f'{code} was not stored: {response.error_message}')
            self.assertEqual(response.fault.status, Fault.STATUS_PREFAILED,
                             f'{code} was applied twice')
            self.assertEqual(response.fault.occurrence_count, 1,
                             f'{code} is not in its first occurrence')


@launch_testing.post_shutdown_test()
class TestPostgresConnectionCutShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly; the schema is dropped."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_schema_removed(self):
        admin = Postgres(pg_base_conn())
        try:
            admin.execute(f'DROP SCHEMA {_schema} CASCADE')
        finally:
            admin.close()
