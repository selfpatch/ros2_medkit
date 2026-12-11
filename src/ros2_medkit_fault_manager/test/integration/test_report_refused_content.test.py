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
A report the storage refuses for its content fails alone; the rest of its batch is stored.

A trigger refuses the insert of the fault POISON. Five codes, POISON among
them, are sent while the writes wait, so they are written as one batch. POISON
must answer accepted=false with an ERROR that names it; the other four answer
accepted=true and are stored once: PREFAILED under confirmation_threshold -2,
with occurrence_count 1.

SQLite holds the writes with the database write lock. With FAULT_TEST_STORAGE
set to postgres the test runs against the server in ROS2_MEDKIT_TEST_PG_CONN,
in a schema of its own, and holds the writes with a table lock.
"""

import os
import re
import shutil
import sqlite3
import sys
import tempfile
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
    report_client, Reporter, RESEND_AFTER_RELEASE_SEC, WriteLock)

POSTGRES = os.environ.get('FAULT_TEST_STORAGE') == 'postgres'
POISON = 'POISON'
CODES = ['CONTENT_A', 'CONTENT_B', POISON, 'CONTENT_C', 'CONTENT_D']
DEADLINE_SEC = 30.0

_temp_dirs = []
_schema = f'refused_content_{uuid.uuid4().hex[:12]}'


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on a storage the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='report_refused_content_'))
    if POSTGRES:
        admin = Postgres(pg_base_conn())
        try:
            admin.execute(f'CREATE SCHEMA {_schema}')
        finally:
            admin.close()
        storage = {'storage_type': 'postgres', 'database_url': pg_schema_url(_schema)}
    else:
        storage = {'storage_type': 'sqlite', 'database_path': _db_path()}
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[dict(storage, **{'snapshots.enabled': False, 'confirmation_threshold': -2})],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class SqliteStore:
    """Trigger and write lock on the SQLite file."""

    def refuse_poison(self):
        conn = sqlite3.connect(_db_path(), isolation_level=None, timeout=30.0)
        try:
            conn.execute(f'CREATE TRIGGER refuse_poison BEFORE INSERT ON faults '
                         f"WHEN NEW.fault_code = '{POISON}' "
                         f"BEGIN SELECT RAISE(ABORT, 'refused'); END")
        finally:
            conn.close()

    def lock(self):
        self._lock = WriteLock(_db_path())

    def release(self):
        self._lock.release()


class PostgresStore:
    """Trigger and table lock in the test's schema."""

    def __init__(self):
        self._conn = Postgres(pg_schema_url(_schema) + '_test')

    def refuse_poison(self):
        self._conn.execute(
            'CREATE FUNCTION refuse_poison() RETURNS trigger LANGUAGE plpgsql AS '
            "$$ BEGIN RAISE EXCEPTION 'refused'; END $$")
        self._conn.execute(
            'CREATE TRIGGER refuse_poison BEFORE INSERT ON faults FOR EACH ROW '
            f"WHEN (NEW.fault_code = '{POISON}') EXECUTE FUNCTION refuse_poison()")

    def lock(self):
        # Blocks inserts and updates, not reads.
        self._conn.execute('BEGIN')
        self._conn.execute('LOCK TABLE faults IN SHARE ROW EXCLUSIVE MODE')

    def release(self):
        self._conn.execute('ROLLBACK')

    def close(self):
        self._conn.close()


class TestReportRefusedContent(unittest.TestCase):
    """One refused report never blocks the others."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_refused_content_client')
            cls.report_client = report_client(cls.node)
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            for client in (cls.report_client, cls.get_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            assert call_until_answered(
                cls.node, cls.report_client, ReportFault.Request()) is not None
            # GetFault reads the schema: the fault manager has created it.
            assert call_until_answered(cls.node, cls.get_client, GetFault.Request()) is not None
            cls.store = PostgresStore() if POSTGRES else SqliteStore()
            cls.store.refuse_poison()
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        if POSTGRES:
            cls.store.close()
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_refused_report_fails_alone(self, proc_output, fault_manager_node):
        reporter = Reporter(self.node, self.report_client)
        self.store.lock()
        try:
            for code in CODES:
                reporter.send(failed_request(code))
            self.assertTrue(
                reporter.spin_until(lambda: all(reporter.sends(c) >= 2 for c in CODES),
                                    DEADLINE_SEC),
                'the client did not resend every code while the writes were held')
        finally:
            self.store.release()
        reporter.resend_after_sec = RESEND_AFTER_RELEASE_SEC

        self.assertTrue(reporter.spin_until(reporter.all_answered, DEADLINE_SEC),
                        f'unanswered: {[c for c in CODES if not reporter.answered(c)]}')
        self.assertEqual(reporter.answers(POISON)[0], False, 'the refused report was accepted')
        proc_output.assertWaitFor(expected_output=re.compile(rf'ERROR.*{POISON}'),
                                  process=fault_manager_node, timeout=10.0)
        for code in CODES:
            if code == POISON:
                continue
            self.assertEqual(reporter.answers(code), [True] * len(reporter.answers(code)),
                             f'{code} was refused with the report the storage refused')
            request = GetFault.Request()
            request.fault_code = code
            response = call(self.node, self.get_client, request)
            self.assertIsNotNone(response, f'GetFault {code} got no answer')
            self.assertTrue(response.success, f'{code} was not stored: {response.error_message}')
            self.assertEqual(response.fault.status, Fault.STATUS_PREFAILED,
                             f'{code} was applied twice around the refused report')
            self.assertEqual(response.fault.occurrence_count, 1,
                             f'{code} is not in its first occurrence')


@launch_testing.post_shutdown_test()
class TestReportRefusedContentShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_storage_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
        if POSTGRES:
            admin = Postgres(pg_base_conn())
            try:
                admin.execute(f'DROP SCHEMA {_schema} CASCADE')
            finally:
                admin.close()
