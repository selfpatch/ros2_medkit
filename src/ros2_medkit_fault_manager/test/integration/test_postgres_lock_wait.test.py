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
A PostgreSQL table lock held elsewhere bounds each storage call; reads, clears and SIGINT answer.

The fault manager runs against the server in ROS2_MEDKIT_TEST_PG_CONN, in a
schema of its own.

Another session holds a lock on the faults table that blocks writes, not
reads, while reports wait. GetFault and ListFaults answer within
READ_BOUND_SEC. A ClearFault with clear_timeout_sec 0.5 answers success=false
within CLEAR_BOUND_SEC. Then the session also locks snapshots, and the fault
manager's session ends: the schema check of its new connection waits for that
lock, and GetFault still answers within READ_BOUND_SEC. After the release the
same fault manager stores each waiting report once, and the refused clear is
not applied. Under a second lock
SIGINT ends the fault manager within SHUTDOWN_SEC, and a new fault manager gets
the client's resends and stores each report once.

A lock that blocks reads too (ACCESS EXCLUSIVE): GetFault and ListFaults each
answer an error within READ_BOUND_SEC, and answer normally after the release.
SIGINT while reads wait ends the fault manager within SHUTDOWN_SEC.
"""

import os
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
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ClearFault, GetFault, ListFaults

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    ALL_STATUSES, call, call_until_answered, failed_request, FaultManagerProcess, pg_base_conn,
    pg_schema_url, Postgres, report_client, Reporter, RESEND_AFTER_RELEASE_SEC,
    STORAGE_UNAVAILABLE, write_params)

STORED_CODE = 'PG_LOCK_STORED'
WAITING_CODES = ['PG_LOCK_WAITING_0', 'PG_LOCK_WAITING_1']
SENTINEL_CODE = 'PG_LOCK_AFTER_RELEASE'
SIGINT_CODES = ['PG_LOCK_SIGINT_0', 'PG_LOCK_SIGINT_1']
ACCESS_CODE = 'PG_LOCK_ACCESS_EXCLUSIVE'
# Reads queued behind the lock: the fault manager waits on it for most of the SIGINT check.
QUEUED_READS = 20
CLEAR_TIMEOUT_SEC = 0.5
CLEAR_BOUND_SEC = 1.5
READ_BOUND_SEC = 1.0
SHUTDOWN_SEC = 10.0
# A call this long proves the bound broken; the test does not wait for the lock to end.
CALL_TIMEOUT_SEC = 5.0
DEADLINE_SEC = 30.0
_schema = f'lock_wait_{uuid.uuid4().hex[:12]}'


def generate_test_description():
    """Start only a placeholder: the tests start the fault manager themselves, three times."""
    keep_alive = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return LaunchDescription([keep_alive, launch_testing.actions.ReadyToTest()])


class TestPostgresLockWait(unittest.TestCase):
    """No caller waits longer than one bounded write attempt."""

    @classmethod
    def setUpClass(cls):
        admin = Postgres(pg_base_conn())
        try:
            admin.execute(f'CREATE SCHEMA {_schema}')
        finally:
            admin.close()
        cls.tmp = tempfile.TemporaryDirectory()
        cls.params = write_params(os.path.join(cls.tmp.name, 'params.yaml'), {
            'storage_type': 'postgres',
            'database_url': f"'{pg_schema_url(_schema)}'",
            'confirmation_threshold': -2,
            'clear_timeout_sec': CLEAR_TIMEOUT_SEC,
            'snapshots.enabled': 'false',
        })
        rclpy.init()
        cls.node = Node('test_postgres_lock_wait_client')
        cls.report = report_client(cls.node)
        cls.get = cls.node.create_client(GetFault, '/fault_manager/get_fault')
        cls.list = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
        cls.clear = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')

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

    def _start(self):
        fault_manager = FaultManagerProcess(self.params)
        self.addCleanup(fault_manager.kill)
        for client in (self.report, self.get, self.list, self.clear):
            self.assertTrue(client.wait_for_service(timeout_sec=DEADLINE_SEC),
                            f'{client.srv_name} not available')
        # The graph can still list a stopped node's service: wait until this one answers.
        self.assertIsNotNone(
            call_until_answered(self.node, self.get, GetFault.Request(), DEADLINE_SEC),
            'the fault manager did not answer after its start')
        return fault_manager

    def _timed(self, client, request):
        started = time.monotonic()
        response = call(self.node, client, request, timeout_sec=CALL_TIMEOUT_SEC)
        return response, time.monotonic() - started

    def _fault(self, code):
        request = GetFault.Request()
        request.fault_code = code
        response = call(self.node, self.get, request)
        self.assertIsNotNone(response, f'GetFault {code} got no answer')
        self.assertTrue(response.success, f'{code} was not stored: {response.error_message}')
        return response.fault

    def _waits_for_lock(self, admin):
        rows = admin.execute('SELECT count(*) FROM pg_stat_activity '
                             f"WHERE wait_event_type = 'Lock' AND application_name = '{_schema}'")
        return rows != [['0']]

    def _writer_blocked(self, admin, fault_manager, errors_before):
        """Tell whether the fault manager's session waits for the lock or logged refused writes."""
        if fault_manager.count_lines(STORAGE_UNAVAILABLE) > errors_before:
            return True
        return self._waits_for_lock(admin)

    def test_access_exclusive_lock(self):
        fault_manager = self._start()
        stored = Reporter(self.node, self.report)
        stored.send(failed_request(ACCESS_CODE))
        self.assertTrue(stored.spin_until(stored.all_answered, DEADLINE_SEC), 'no answer')
        admin = Postgres(pg_base_conn())
        locker = Postgres(pg_schema_url(_schema) + '_test')
        self.addCleanup(admin.close)
        self.addCleanup(locker.close)
        get_request = GetFault.Request()
        get_request.fault_code = ACCESS_CODE
        list_request = ListFaults.Request()
        list_request.statuses = ALL_STATUSES

        locker.execute('BEGIN')
        locker.execute('LOCK TABLE faults IN ACCESS EXCLUSIVE MODE')
        try:
            got, get_sec = self._timed(self.get, get_request)
            self.assertIsNotNone(got, f'GetFault got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(get_sec, READ_BOUND_SEC, f'GetFault took {get_sec:.2f}s')
            self.assertFalse(got.success, 'GetFault answered success under ACCESS EXCLUSIVE')
            listed, list_sec = self._timed(self.list, list_request)
            self.assertIsNotNone(listed, f'ListFaults got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(list_sec, READ_BOUND_SEC, f'ListFaults took {list_sec:.2f}s')
            self.assertEqual(list(listed.faults), [],
                             'ListFaults answered faults under ACCESS EXCLUSIVE')
        finally:
            locker.execute('ROLLBACK')
        got = call(self.node, self.get, get_request)
        self.assertIsNotNone(got, 'GetFault got no answer after the release')
        self.assertTrue(got.success, f'GetFault after the release: {got.error_message}')
        listed = call(self.node, self.list, list_request)
        self.assertIsNotNone(listed, 'ListFaults got no answer after the release')
        self.assertIn(ACCESS_CODE, [f.fault_code for f in listed.faults],
                      'ListFaults after the release')

        locker.execute('BEGIN')
        locker.execute('LOCK TABLE faults IN ACCESS EXCLUSIVE MODE')
        try:
            for _ in range(QUEUED_READS):
                self.list.call_async(list_request)
            self.assertTrue(
                stored.spin_until(lambda: self._waits_for_lock(admin), DEADLINE_SEC),
                'no read of the fault manager waited for the lock')
            exit_code = fault_manager.interrupt(SHUTDOWN_SEC)
            self.assertIsNotNone(exit_code,
                                 f'the fault manager outlived SIGINT by {SHUTDOWN_SEC}s')
            self.assertEqual(exit_code, 0, fault_manager.output()[-4000:])
        finally:
            locker.execute('ROLLBACK')
            fault_manager.kill()

    def test_lock_held_elsewhere(self):
        fault_manager = self._start()
        stored = Reporter(self.node, self.report)
        stored.send(failed_request(STORED_CODE))
        self.assertTrue(stored.spin_until(stored.all_answered, DEADLINE_SEC), 'no answer')

        admin = Postgres(pg_base_conn())
        locker = Postgres(pg_schema_url(_schema) + '_test')
        self.addCleanup(admin.close)
        self.addCleanup(locker.close)
        # Blocks inserts and updates, not reads.
        locker.execute('BEGIN')
        locker.execute('LOCK TABLE faults IN SHARE ROW EXCLUSIVE MODE')
        reporter = Reporter(self.node, self.report)
        try:
            for code in WAITING_CODES:
                reporter.send(failed_request(code))
            self.assertTrue(
                reporter.spin_until(lambda: self._writer_blocked(admin, fault_manager, 0),
                                    DEADLINE_SEC),
                'the fault manager never tried to write under the lock')

            get_request = GetFault.Request()
            get_request.fault_code = STORED_CODE
            got, get_sec = self._timed(self.get, get_request)
            self.assertIsNotNone(got, f'GetFault got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(get_sec, READ_BOUND_SEC, f'GetFault took {get_sec:.2f}s')
            list_request = ListFaults.Request()
            list_request.statuses = ALL_STATUSES
            listed, list_sec = self._timed(self.list, list_request)
            self.assertIsNotNone(listed, f'ListFaults got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(list_sec, READ_BOUND_SEC, f'ListFaults took {list_sec:.2f}s')

            clear = ClearFault.Request()
            clear.fault_code = STORED_CODE
            cleared, clear_sec = self._timed(self.clear, clear)
            self.assertIsNotNone(cleared, f'ClearFault got no answer in {CALL_TIMEOUT_SEC}s')
            self.assertLessEqual(clear_sec, CLEAR_BOUND_SEC, f'ClearFault took {clear_sec:.2f}s')
            self.assertFalse(cleared.success, 'a clear under the lock answered success')

            self.assertFalse(any(reporter.answered(c) for c in WAITING_CODES),
                             'a report was answered under the lock')

            # The schema check creates indexes on snapshots: this lock makes it wait.
            locker.execute('LOCK TABLE snapshots IN SHARE ROW EXCLUSIVE MODE')
            ended = admin.execute('SELECT pg_terminate_backend(pid) FROM pg_stat_activity '
                                  f"WHERE application_name = '{_schema}'")
            self.assertIn(['t'], ended, "the fault manager's session was not found")
            # The first read can find the old connection broken; the next one connects again.
            for attempt in range(2):
                got, get_sec = self._timed(self.get, get_request)
                self.assertIsNotNone(got, f'GetFault {attempt} after the session ended got no '
                                          f'answer in {CALL_TIMEOUT_SEC}s')
                self.assertLessEqual(get_sec, READ_BOUND_SEC,
                                     f'GetFault {attempt} after the session ended took '
                                     f'{get_sec:.2f}s')
        finally:
            locker.execute('ROLLBACK')

        # Arrives after the clear: its answer means the clear's turn has passed.
        sentinel = Reporter(self.node, self.report)
        sentinel.send(failed_request(SENTINEL_CODE))
        self.assertTrue(
            self._spin_both(reporter, sentinel,
                            lambda: reporter.all_answered() and sentinel.all_answered()),
            f'unanswered after the release: '
            f'{[c for c in WAITING_CODES if not reporter.answered(c)]}')
        self.assertEqual(reporter.refused(), [], 'a report was refused')
        for code in WAITING_CODES:
            fault = self._fault(code)
            self.assertEqual(fault.status, Fault.STATUS_PREFAILED, f'{code} was applied twice')
            self.assertEqual(fault.occurrence_count, 1, f'{code} is not in its first occurrence')
        self.assertEqual(self._fault(STORED_CODE).status, Fault.STATUS_PREFAILED,
                         'the refused clear was applied after the release')

        errors_before = fault_manager.count_lines(STORAGE_UNAVAILABLE)
        locker.execute('BEGIN')
        locker.execute('LOCK TABLE faults IN SHARE ROW EXCLUSIVE MODE')
        waiting = Reporter(self.node, self.report)
        try:
            for code in SIGINT_CODES:
                waiting.send(failed_request(code))
            self.assertTrue(
                waiting.spin_until(
                    lambda: self._writer_blocked(admin, fault_manager, errors_before),
                    DEADLINE_SEC),
                'the fault manager never tried to write under the second lock')
            exit_code = fault_manager.interrupt(SHUTDOWN_SEC)
            self.assertIsNotNone(exit_code,
                                 f'the fault manager outlived SIGINT by {SHUTDOWN_SEC}s')
            self.assertEqual(exit_code, 0, fault_manager.output()[-4000:])
        finally:
            locker.execute('ROLLBACK')
            fault_manager.kill()

        self._start()
        waiting.resend_after_sec = RESEND_AFTER_RELEASE_SEC
        self.assertTrue(
            waiting.spin_until(waiting.all_answered, 3 * RESEND_AFTER_RELEASE_SEC + DEADLINE_SEC),
            f'unanswered: {[c for c in SIGINT_CODES if not waiting.answered(c)]}')
        self.assertEqual(waiting.refused(), [], 'a report was refused')
        for code in SIGINT_CODES:
            fault = self._fault(code)
            self.assertEqual(fault.status, Fault.STATUS_PREFAILED, f'{code} was applied twice')
            self.assertEqual(fault.occurrence_count, 1, f'{code} is not in its first occurrence')

    def _spin_both(self, first, second, predicate):
        deadline = time.monotonic() + 3 * RESEND_AFTER_RELEASE_SEC + DEADLINE_SEC
        while time.monotonic() < deadline and not predicate():
            first.spin()
            second.spin()
        return predicate()
