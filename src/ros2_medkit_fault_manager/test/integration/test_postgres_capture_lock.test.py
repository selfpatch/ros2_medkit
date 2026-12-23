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
A PostgreSQL lock held elsewhere that blocks a capture write does not block reads.

The fault manager runs against the server in ROS2_MEDKIT_TEST_PG_CONN, in a
schema of its own, and captures snapshots, a freeze frame and a rosbag of one
topic that the test publishes. Another session locks one capture table against
writes. A report confirms a fault, and the capture's write to that table waits
for the lock. Meanwhile GetFault and ListFaults answer within READ_BOUND_SEC.
A lock released within CAPTURE_BUDGET_SEC lets the capture be stored. A lock
held past it fails that write with its log line, and the write stores nothing.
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
from sensor_msgs.msg import Temperature

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    ALL_STATUSES, call, call_until_answered, failed_request, FaultManagerProcess, pg_base_conn,
    pg_schema_url, Postgres, report_client, Reporter, write_params)

TOPIC = '/pg_capture/data'
PUBLISH_PERIOD_SEC = 0.05
READ_BOUND_SEC = 1.0
# The capture write's wait for a lock, like SQLite's busy timeout.
CAPTURE_BUDGET_SEC = 5.0
# One attempt's lock wait plus the backoff and the log line.
GIVE_UP_SLACK_SEC = 1.5
# A call this long proves the bound broken; the test does not wait for the lock to end.
CALL_TIMEOUT_SEC = 5.0
DEADLINE_SEC = 30.0
_schema = f'capture_lock_{uuid.uuid4().hex[:12]}'


def generate_test_description():
    """Start only a placeholder: each test starts its own fault manager."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class TestPostgresCaptureLock(unittest.TestCase):
    """A capture write waits for a lock outside the storage mutex, for a bounded time."""

    @classmethod
    def setUpClass(cls):
        admin = Postgres(pg_base_conn())
        try:
            admin.execute(f'CREATE SCHEMA {_schema}')
        finally:
            admin.close()
        cls.tmp = tempfile.TemporaryDirectory()
        snapshot_config = os.path.join(cls.tmp.name, 'snapshots.yaml')
        with open(snapshot_config, 'w') as f:
            f.write(f'default_topics:\n  - {TOPIC}\n')
        cls.params = write_params(os.path.join(cls.tmp.name, 'params.yaml'), {
            'storage_type': 'postgres',
            'database_url': f"'{pg_schema_url(_schema)}'",
            'confirmation_threshold': -1,
            'snapshots.enabled': 'true',
            'snapshots.config_file': snapshot_config,
            'snapshots.timeout_sec': 3.0,
            'snapshots.background_capture': 'false',
            'snapshots.capture_pool_size': 1,
            'snapshots.rosbag.enabled': 'true',
            'snapshots.rosbag.duration_sec': 1.0,
            'snapshots.rosbag.duration_after_sec': 0.5,
            'snapshots.rosbag.topics': f"'{TOPIC}'",
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': os.path.join(cls.tmp.name, 'bags'),
            'snapshots.rosbag.auto_cleanup': 'false',
            'snapshots.rosbag.lazy_start': 'false',
        })
        rclpy.init()
        cls.node = Node('test_postgres_capture_lock_client')
        cls.report = report_client(cls.node)
        cls.get = cls.node.create_client(GetFault, '/fault_manager/get_fault')
        cls.list = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
        publisher = cls.node.create_publisher(Temperature, TOPIC, 10)
        reading = Temperature()
        reading.temperature = 21.5
        cls.publish_timer = cls.node.create_timer(PUBLISH_PERIOD_SEC,
                                                  lambda: publisher.publish(reading))

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.tmp.cleanup()
        admin = Postgres(pg_base_conn())
        try:
            admin.execute(f'DROP SCHEMA {_schema} CASCADE')
        finally:
            admin.close()

    def setUp(self):
        self.spinner = Reporter(self.node, self.report)
        self.admin = Postgres(pg_base_conn())
        self.addCleanup(self.admin.close)

    def _start(self):
        fault_manager = FaultManagerProcess(self.params)
        self.addCleanup(fault_manager.kill)
        for client in (self.report, self.get, self.list):
            self.assertTrue(client.wait_for_service(timeout_sec=DEADLINE_SEC),
                            f'{client.srv_name} not available')
        # The graph can still list a stopped node's service: wait until this one answers.
        self.assertIsNotNone(
            call_until_answered(self.node, self.get, GetFault.Request(), DEADLINE_SEC),
            'the fault manager did not answer after its start')
        return fault_manager

    def _lock(self, table):
        """Lock `table` against writes, not reads, from another session."""
        locker = Postgres(pg_schema_url(_schema) + '_test')
        self.addCleanup(locker.close)
        locker.execute('BEGIN')
        locker.execute(f'LOCK TABLE {table} IN SHARE ROW EXCLUSIVE MODE')
        return locker

    def _waits_on(self, table):
        """Tell whether the fault manager's session waits for a lock on `table`."""
        rows = self.admin.execute(
            'SELECT count(*) FROM pg_locks l JOIN pg_stat_activity a ON a.pid = l.pid '
            f"WHERE NOT l.granted AND a.application_name = '{_schema}' "
            f"AND l.relation = '{_schema}.{table}'::regclass")
        return rows != [['0']]

    def _rows(self, table, code):
        rows = self.admin.execute(
            f"SELECT count(*) FROM {_schema}.{table} WHERE fault_code = '{code}'")
        return int(rows[0][0])

    def _confirm_until_waiting(self, code, table):
        """Confirm `code`; return the time its capture was seen waiting for the lock on `table`."""
        reporter = Reporter(self.node, self.report)
        reporter.send(failed_request(code))
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(code), DEADLINE_SEC),
                        f'{code} got no answer')
        self.assertTrue(reporter.spin_until(lambda: self._waits_on(table), DEADLINE_SEC),
                        f'the capture never waited for the lock on {table}')
        return time.monotonic()

    def _timed(self, client, request):
        started = time.monotonic()
        response = call(self.node, client, request, timeout_sec=CALL_TIMEOUT_SEC)
        return response, time.monotonic() - started

    def _assert_reads_answer(self, code):
        get_request = GetFault.Request()
        get_request.fault_code = code
        got, get_sec = self._timed(self.get, get_request)
        self.assertIsNotNone(got, f'GetFault got no answer in {CALL_TIMEOUT_SEC}s')
        self.assertLessEqual(get_sec, READ_BOUND_SEC, f'GetFault took {get_sec:.2f}s')
        self.assertTrue(got.success, got.error_message)
        list_request = ListFaults.Request()
        list_request.statuses = ALL_STATUSES
        listed, list_sec = self._timed(self.list, list_request)
        self.assertIsNotNone(listed, f'ListFaults got no answer in {CALL_TIMEOUT_SEC}s')
        self.assertLessEqual(list_sec, READ_BOUND_SEC, f'ListFaults took {list_sec:.2f}s')

    def _reads_answer_and_capture_is_stored(self, table, code):
        self._start()
        locker = self._lock(table)
        try:
            waiting_at = self._confirm_until_waiting(code, table)
            self._assert_reads_answer(code)
            self.assertLess(time.monotonic() - waiting_at, CAPTURE_BUDGET_SEC - 1.0,
                            'the release would come after the capture budget')
        finally:
            locker.execute('COMMIT')
        self.assertTrue(
            self.spinner.spin_until(lambda: self._rows(table, code) > 0, DEADLINE_SEC),
            f'{table} got no row for {code} after the release')

    def test_snapshot_write(self):
        self._reads_answer_and_capture_is_stored('snapshots', 'PG_CAPTURE_SNAPSHOT')

    def test_freeze_frame_write(self):
        self._reads_answer_and_capture_is_stored('freeze_frames', 'PG_CAPTURE_FREEZE_FRAME')

    def test_rosbag_row_write(self):
        self._reads_answer_and_capture_is_stored('rosbag_files', 'PG_CAPTURE_ROSBAG')

    def _write_fails_past_the_budget(self, table, code, failed):
        fault_manager = self._start()
        locker = self._lock(table)
        try:
            waiting_at = self._confirm_until_waiting(code, table)
            deadline = time.monotonic() + DEADLINE_SEC
            while fault_manager.count_lines(failed) == 0 and time.monotonic() < deadline:
                self._assert_reads_answer(code)
            waited = time.monotonic() - waiting_at
            self.assertEqual(fault_manager.count_lines(failed), 1,
                             'the write did not fail:\n' + fault_manager.output()[-3000:])
            self.assertGreaterEqual(waited, CAPTURE_BUDGET_SEC - 1.0,
                                    f'the write gave up after {waited:.2f}s')
            self.assertLessEqual(waited, CAPTURE_BUDGET_SEC + GIVE_UP_SLACK_SEC,
                                 f'the write gave up after {waited:.2f}s')
        finally:
            locker.execute('COMMIT')
        self.assertEqual(self._rows(table, code), 0, f'the failed write stored {table} rows')

    def test_snapshot_write_past_the_budget(self):
        code = 'PG_CAPTURE_SNAPSHOT_LATE'
        self._write_fails_past_the_budget('snapshots', code, re.compile(
            rf"\[ERROR\].*Capture job for '{code}' threw: store_snapshots gave up waiting"))
        self.assertEqual(self._rows('freeze_frames', code), 0,
                         'a failed capture stored its freeze frame')

    def test_freeze_frame_write_past_the_budget(self):
        code = 'PG_CAPTURE_FREEZE_FRAME_LATE'
        self._write_fails_past_the_budget('freeze_frames', code, re.compile(
            rf"\[ERROR\].*Capture job for '{code}' threw: store_freeze_frame gave up waiting"))

    def test_rosbag_row_write_past_the_budget(self):
        self._write_fails_past_the_budget('rosbag_files', 'PG_CAPTURE_ROSBAG_LATE', re.compile(
            r'\[WARN\].*Failed to store rosbag metadata for '
            r'.*apply_rosbag_changes gave up waiting'))
