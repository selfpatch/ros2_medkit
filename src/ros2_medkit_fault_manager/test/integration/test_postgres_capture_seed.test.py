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
A capture that seeds its ids at runtime blocks neither reads nor shutdown.

The fault manager starts in a database of its own on the server in
ROS2_MEDKIT_TEST_PG_CONN while that database is closed to new connections, so
the capture ids are seeded on the first capture. After the database opens, a
FAILED is stored. Another session locks the snapshots table against reads. A
second FAILED confirms the fault, and its capture reads the highest capture id
from that table. GetFault and ListFaults answer within READ_BOUND_SEC, and
SIGINT ends the node within STOP_BOUND_SEC.

The role in ROS2_MEDKIT_TEST_PG_CONN needs the CREATEDB privilege.
"""

import os
import re
import sys
import tempfile
import time
import unittest
import uuid

import launch
from launch import LaunchDescription
import launch_testing.actions
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.srv import GetFault, ListFaults

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    ALL_STATUSES, call, call_until_answered, failed_request, FaultManagerProcess, pg_base_conn,
    Postgres, report_client, Reporter, write_params)

CODE = 'PG_CAPTURE_SEED'
TOPIC = '/pg_capture_seed/data'
READ_BOUND_SEC = 1.0
STOP_BOUND_SEC = 10.0
# A call this long proves the bound broken; the test does not wait for the lock to end.
CALL_TIMEOUT_SEC = 5.0
DEADLINE_SEC = 30.0
SEED_DEFERRED = re.compile(r'snapshot capture ids are seeded on the first capture')
CAPTURE_SKIPPED = re.compile(rf"Skipping snapshot capture for fault '{CODE}'")
_database = f'capture_seed_{uuid.uuid4().hex[:12]}'


def _database_url(application_name):
    base, _, query = pg_base_conn().partition('?')
    url = f'{base.rsplit("/", 1)[0]}/{_database}?application_name={application_name}'
    return f'{url}&{query}' if query else url


def _admin_execute(sql):
    admin = Postgres(pg_base_conn())
    try:
        return admin.execute(sql)
    finally:
        admin.close()


def generate_test_description():
    """Start only a placeholder: the test starts its own fault manager."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class TestPostgresCaptureSeed(unittest.TestCase):
    """The seed read of a capture is bounded like every other read."""

    @classmethod
    def setUpClass(cls):
        try:
            _admin_execute(f'CREATE DATABASE {_database}')
        except RuntimeError as e:
            raise RuntimeError('this test needs the CREATEDB privilege for the role in '
                               f'ROS2_MEDKIT_TEST_PG_CONN: {e}') from e
        cls.tmp = tempfile.TemporaryDirectory()
        snapshot_config = os.path.join(cls.tmp.name, 'snapshots.yaml')
        with open(snapshot_config, 'w') as f:
            f.write(f'default_topics:\n  - {TOPIC}\n')
        cls.params = write_params(os.path.join(cls.tmp.name, 'params.yaml'), {
            'storage_type': 'postgres',
            'database_url': f"'{_database_url(_database)}'",
            'confirmation_threshold': -2,
            'snapshots.enabled': 'true',
            'snapshots.config_file': snapshot_config,
            'snapshots.timeout_sec': 1.0,
            'snapshots.background_capture': 'false',
            'snapshots.capture_pool_size': 1,
        })
        rclpy.init()
        cls.node = Node('test_postgres_capture_seed_client')
        cls.report = report_client(cls.node)
        cls.get = cls.node.create_client(GetFault, '/fault_manager/get_fault')
        cls.list = cls.node.create_client(ListFaults, '/fault_manager/list_faults')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.tmp.cleanup()
        _admin_execute(f'DROP DATABASE {_database} WITH (FORCE)')

    def _waits_on(self, table):
        """Tell whether the fault manager's session waits for a lock on `table`."""
        rows = Postgres(_database_url(f'{_database}_admin'))
        try:
            return rows.execute(
                'SELECT count(*) FROM pg_locks l JOIN pg_stat_activity a ON a.pid = l.pid '
                f"WHERE NOT l.granted AND a.application_name = '{_database}' "
                f"AND l.relation = '{table}'::regclass") != [['0']]
        finally:
            rows.close()

    def _timed(self, client, request):
        started = time.monotonic()
        response = call(self.node, client, request, timeout_sec=CALL_TIMEOUT_SEC)
        return response, time.monotonic() - started

    def test_runtime_seed_blocks_no_read_and_no_shutdown(self):
        _admin_execute(f'ALTER DATABASE {_database} WITH ALLOW_CONNECTIONS false')
        try:
            fault_manager = FaultManagerProcess(self.params)
            self.addCleanup(fault_manager.kill)
            self.assertTrue(
                fault_manager.wait_for_line(SEED_DEFERRED, DEADLINE_SEC),
                'the capture ids were not deferred:\n' + fault_manager.output()[-3000:])
        finally:
            _admin_execute(f'ALTER DATABASE {_database} WITH ALLOW_CONNECTIONS true')
        for client in (self.report, self.get, self.list):
            self.assertTrue(client.wait_for_service(timeout_sec=DEADLINE_SEC),
                            f'{client.srv_name} not available')
        self.assertIsNotNone(
            call_until_answered(self.node, self.get, GetFault.Request(), DEADLINE_SEC),
            'the fault manager did not answer after its start')

        reporter = Reporter(self.node, self.report, resend_after_sec=DEADLINE_SEC)
        reporter.send(failed_request(CODE))
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(CODE), DEADLINE_SEC),
                        'the first FAILED got no answer after the database opened')
        self.assertIs(reporter.latest_answer(CODE), True, 'the first FAILED was refused')

        locker = Postgres(_database_url(f'{_database}_test'))
        self.addCleanup(locker.close)
        locker.execute('BEGIN')
        locker.execute('LOCK TABLE snapshots IN ACCESS EXCLUSIVE MODE')
        try:
            confirming = Reporter(self.node, self.report, resend_after_sec=DEADLINE_SEC)
            confirming.send(failed_request(CODE))
            self.assertTrue(
                confirming.spin_until(lambda: confirming.answered(CODE), DEADLINE_SEC),
                'the confirming FAILED got no answer')
            self.assertTrue(
                confirming.spin_until(
                    lambda: fault_manager.count_lines(CAPTURE_SKIPPED) > 0
                    or self._waits_on('snapshots'), DEADLINE_SEC),
                'the capture never read the snapshots table:\n' + fault_manager.output()[-3000:])

            get_request = GetFault.Request()
            get_request.fault_code = CODE
            got, get_sec = self._timed(self.get, get_request)
            self.assertIsNotNone(got, f'GetFault got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(get_sec, READ_BOUND_SEC, f'GetFault took {get_sec:.2f}s')
            list_request = ListFaults.Request()
            list_request.statuses = ALL_STATUSES
            listed, list_sec = self._timed(self.list, list_request)
            self.assertIsNotNone(listed, f'ListFaults got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(list_sec, READ_BOUND_SEC, f'ListFaults took {list_sec:.2f}s')

            self.assertEqual(fault_manager.interrupt(STOP_BOUND_SEC), 0,
                             f'SIGINT did not end the node within {STOP_BOUND_SEC}s:\n'
                             + fault_manager.output()[-3000:])
        finally:
            locker.execute('COMMIT')
