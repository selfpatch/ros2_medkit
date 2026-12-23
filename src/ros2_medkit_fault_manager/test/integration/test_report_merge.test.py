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
A resend merges into the same client's newest request; a report keeps its arrival time.

While the test holds the write lock, a request merges only into the same client's newest
request of its record, when it is identical to it and no ClearFault of the code came after
it. With confirmation_threshold -3, a resend counted as a new event confirms the fault.
Requests of two clients never merge, and neither do the requests of one client for two
records of a per_source code. A FAILED after the client's PASSED is a new event, and so is a
resend after a ClearFault, also when the report before the clear still waits in the queue or
the clear is of another record of the code. A ClearFault without a source of a code with two
active records is refused at once. A PASSED of another client behind a waiting FAILED of its
code is written after it. A report that waits for the lock keeps the time it arrived as its
event time.
"""

import os
import re
import shutil
import sys
import tempfile
import time
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ClearFault, GetFault, ReportFault

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fault_manager_harness import (  # noqa: E402, I100
    call, call_until_answered, count_lines, failed_request, report_client, Reporter,
    STORAGE_UNAVAILABLE, WriteLock)

CONFIRMATION_THRESHOLD = -3
# Confirms on one FAILED and heals on one PASSED.
REPORT_AGAIN_CODE = 'MERGE_REPORT_AGAIN'
# Confirms on two FAILED.
TWO_CLIENTS_CODE = 'MERGE_TWO_CLIENTS'
# Confirms on one FAILED and heals on one PASSED.
PASSED_BEHIND_CODE = 'MERGE_PASSED_BEHIND_FAILED'
# per_source: each source has its own record of these codes.
INTERLEAVED_CODE = 'MERGE_SOURCES_INTERLEAVED'
CLEAR_OTHER_CODE = 'MERGE_CLEAR_OF_OTHER_RECORD'
SOURCE_A = '/merge_record_a'
SOURCE_B = '/merge_record_b'
# Requests of one record, sent while the lock is held.
SENDS_PER_RECORD = 3
# Longer than any lock in this test: a clear waits for the release instead of failing.
CLEAR_TIMEOUT_SEC = 30.0
SENDS_PER_SOURCE = 5
# Sends of one code while the lock is held, 0.5 s apart.
TIMESTAMP_SENDS = 7
EVENT_TIME_BOUND_SEC = 0.5
DEADLINE_SEC = 30.0

_temp_dirs = []


def _queued(code):
    return re.compile(rf'Report {code} queued')


def _clear_queued(code):
    return re.compile(rf'ClearFault of {code} queued')


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on a SQLite file the test can lock."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='report_merge_'))
    thresholds = os.path.join(_temp_dirs[0], 'fault_thresholds.yaml')
    with open(thresholds, 'w') as f:
        f.write(f'{REPORT_AGAIN_CODE}:\n'
                '  confirmation_threshold: -1\n'
                '  healing_enabled: true\n'
                '  healing_threshold: 0\n'
                f'{TWO_CLIENTS_CODE}:\n'
                '  confirmation_threshold: -2\n'
                f'{PASSED_BEHIND_CODE}:\n'
                '  confirmation_threshold: -1\n'
                '  healing_enabled: true\n'
                '  healing_threshold: 0\n'
                f'{INTERLEAVED_CODE}:\n'
                '  per_source: true\n'
                f'{CLEAR_OTHER_CODE}:\n'
                '  per_source: true\n')
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'confirmation_threshold': CONFIRMATION_THRESHOLD,
            'clear_timeout_sec': CLEAR_TIMEOUT_SEC,
            'fault_thresholds.config_file': thresholds,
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


class TestReportMerge(unittest.TestCase):
    """Resends merge per client, and a waiting report keeps its arrival time."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_report_merge_client')
            cls.report_client = report_client(cls.node)
            # A second client has its own writer GUID: the fault manager sees another client.
            cls.second_client = report_client(cls.node)
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
            for client in (cls.report_client, cls.second_client, cls.get_client, cls.clear_client):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.second_client, ReportFault.Request()),
                                    (cls.get_client, GetFault.Request()),
                                    (cls.clear_client, ClearFault.Request())):
                assert call_until_answered(cls.node, client, request) is not None, \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _fault(self, code, source_id=''):
        request = GetFault.Request()
        request.fault_code = code
        request.source_id = source_id
        response = call(self.node, self.get_client, request)
        self.assertIsNotNone(response, f'GetFault {code} got no answer')
        self.assertTrue(response.success, f'{code}: {response.error_message}')
        return response.fault

    def _wait_outage(self, reporter, proc_output, process, before):
        self.assertTrue(
            reporter.spin_until(
                lambda: count_lines(proc_output, process, STORAGE_UNAVAILABLE) > before,
                DEADLINE_SEC),
            'the fault manager never logged that the storage refuses writes')

    def _spin_both(self, first, second, predicate):
        deadline = time.monotonic() + DEADLINE_SEC
        while time.monotonic() < deadline and not predicate():
            first.spin()
            second.spin()
        return predicate()

    def test_two_sources_resends_merge_per_source(self):
        code = 'MERGE_TWO_SOURCES'
        source_a = Reporter(self.node, self.report_client)
        source_b = Reporter(self.node, self.second_client)
        lock = WriteLock(_db_path())
        try:
            source_a.send(failed_request(code, source_id='/merge_source_a'))
            source_b.send(failed_request(code, source_id='/merge_source_b'))
            deadline = time.monotonic() + DEADLINE_SEC
            while time.monotonic() < deadline and not (
                    source_a.sends(code) >= SENDS_PER_SOURCE
                    and source_b.sends(code) >= SENDS_PER_SOURCE):
                source_a.spin()
                source_b.spin()
            self.assertGreaterEqual(source_a.sends(code), SENDS_PER_SOURCE)
            self.assertGreaterEqual(source_b.sends(code), SENDS_PER_SOURCE)
        finally:
            lock.release()
        source_a.resend_after_sec = source_b.resend_after_sec = DEADLINE_SEC
        deadline = time.monotonic() + DEADLINE_SEC
        while time.monotonic() < deadline and not (source_a.answered(code)
                                                   and source_b.answered(code)):
            source_a.spin()
            source_b.spin()
        self.assertIs(source_a.latest_answer(code), True, 'source a got no answer')
        self.assertIs(source_b.latest_answer(code), True, 'source b got no answer')
        fault = self._fault(code)
        self.assertEqual(fault.status, Fault.STATUS_PREFAILED,
                         'the resends of two sources counted as new events')
        self.assertEqual(sorted(fault.reporting_sources), ['/merge_source_a', '/merge_source_b'])
        self.assertEqual(fault.occurrence_count, 1,
                         'the fault is not in its first occurrence')

    def _spin_until(self, predicate):
        deadline = time.monotonic() + DEADLINE_SEC
        while time.monotonic() < deadline and not predicate():
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return predicate()

    def test_resends_of_one_client_for_two_records_merge_per_record(
            self, proc_output, fault_manager_node):
        code = INTERLEAVED_CODE
        marker = 'MERGE_SOURCES_MARKER'

        def count(pattern):
            return count_lines(proc_output, fault_manager_node, pattern)

        before = count(STORAGE_UNAVAILABLE)
        latest = {}
        lock = WriteLock(_db_path())
        try:
            for send in range(SENDS_PER_RECORD):
                for source in (SOURCE_A, SOURCE_B):
                    latest[source] = self.report_client.call_async(
                        failed_request(code, source_id=source))
                    if not send and source == SOURCE_A:
                        # The first report holds the writer in its retry; the rest wait behind.
                        self.assertTrue(
                            self._spin_until(lambda: count(STORAGE_UNAVAILABLE) > before),
                            'the fault manager never logged that the storage refuses writes')
            # One client's requests reach the writer in order: the marker comes after all of them.
            queued = count(_queued(marker))
            latest[marker] = self.report_client.call_async(failed_request(marker))
            self.assertTrue(self._spin_until(lambda: count(_queued(marker)) > queued),
                            'the marker never reached the writer')
        finally:
            lock.release()
        self.assertTrue(self._spin_until(lambda: all(f.done() for f in latest.values())),
                        'a latest request got no answer after the release')
        for name, future in latest.items():
            self.assertTrue(future.result().accepted, f'the latest request of {name} was refused')
        for source in (SOURCE_A, SOURCE_B):
            self.assertEqual(self._fault(code, source).status, Fault.STATUS_PREFAILED,
                             f'the resends of {source} counted as new events')

    def test_resend_across_a_clear_of_another_record_counts_again(
            self, proc_output, fault_manager_node):
        code = CLEAR_OTHER_CODE

        def count(pattern):
            return count_lines(proc_output, fault_manager_node, pattern)

        # Each request is answered before the next one is sent: none of them merges.
        for _ in range(-CONFIRMATION_THRESHOLD):
            response = call(self.node, self.report_client,
                            failed_request(code, source_id=SOURCE_A))
            self.assertTrue(response is not None and response.accepted, 'a report of A failed')
        response = call(self.node, self.report_client, failed_request(code, source_id=SOURCE_B))
        self.assertTrue(response is not None and response.accepted, 'the report of B failed')
        self.assertEqual(self._fault(code, SOURCE_A).status, Fault.STATUS_CONFIRMED)
        self.assertEqual(self._fault(code, SOURCE_B).status, Fault.STATUS_PREFAILED)

        unscoped = call(self.node, self.clear_client, ClearFault.Request(fault_code=code))
        self.assertIsNotNone(unscoped, 'the clear without a source got no answer')
        self.assertFalse(unscoped.success, 'a clear without a source picked one of two records')
        self.assertIn('ambiguous', unscoped.message)
        self.assertEqual(self._fault(code, SOURCE_A).status, Fault.STATUS_CONFIRMED)
        self.assertEqual(self._fault(code, SOURCE_B).status, Fault.STATUS_PREFAILED)

        reporter = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        before = count(STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            reporter.send(failed_request(code, source_id=SOURCE_B))
            self._wait_outage(reporter, proc_output, fault_manager_node, before)
            clears = count(_clear_queued(code))
            clear_future = self.clear_client.call_async(
                ClearFault.Request(fault_code=code, source_id=SOURCE_A))
            self.assertTrue(
                reporter.spin_until(lambda: count(_clear_queued(code)) > clears, DEADLINE_SEC),
                'the clear never reached the writer')
            queued = count(_queued(code))
            reporter.send(failed_request(code, source_id=SOURCE_B))
            self.assertTrue(
                reporter.spin_until(lambda: count(_queued(code)) > queued, DEADLINE_SEC),
                'the resend after the clear merged into the report before it')
        finally:
            lock.release()
        self.assertTrue(
            reporter.spin_until(
                lambda: reporter.latest_answer(code) is not None and clear_future.done(),
                DEADLINE_SEC),
            'the latest request or the clear got no answer after the release')
        self.assertIs(reporter.latest_answer(code), True, 'the latest request was refused')
        self.assertTrue(clear_future.result().success, clear_future.result().message)
        self.assertEqual(self._fault(code, SOURCE_A).status, Fault.STATUS_CLEARED)
        self.assertEqual(self._fault(code, SOURCE_B).status, Fault.STATUS_CONFIRMED,
                         'the resend across the clear of A merged into the report before it')

    def test_identical_reports_of_two_clients_count_twice(self, proc_output, fault_manager_node):
        code = TWO_CLIENTS_CODE
        first = Reporter(self.node, self.report_client)
        second = Reporter(self.node, self.second_client)
        before = count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            first.send(failed_request(code))
            self._wait_outage(first, proc_output, fault_manager_node, before)
            second.send(failed_request(code))
            self.assertTrue(
                self._spin_both(first, second,
                                lambda: first.sends(code) >= 2 and second.sends(code) >= 2),
                'the clients did not resend while the lock was held')
            # The second client sends last: its answer comes after both reports are written.
            first.resend_after_sec = DEADLINE_SEC
            sends = second.sends(code)
            self.assertTrue(self._spin_both(first, second, lambda: second.sends(code) > sends),
                            'the second client did not resend while the lock was held')
        finally:
            lock.release()
        second.resend_after_sec = DEADLINE_SEC
        self.assertTrue(self._spin_both(first, second, lambda: second.answered(code)),
                        'the second client got no answer after the release')
        self.assertIs(second.latest_answer(code), True, 'the second client was refused')
        self.assertEqual(self._fault(code).status, Fault.STATUS_CONFIRMED,
                         "the second client's report merged into the first client's")
        self.assertTrue(self._spin_both(first, second, lambda: first.answered(code)),
                        'the first client got no answer after the release')
        self.assertIs(first.latest_answer(code), True, 'the first client was refused')

    def test_failed_after_passed_is_a_new_event(self, proc_output, fault_manager_node):
        code = REPORT_AGAIN_CODE
        reporter = Reporter(self.node, self.report_client)
        before = count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            reporter.send(failed_request(code))
            self._wait_outage(reporter, proc_output, fault_manager_node, before)
            passed = failed_request(code)
            passed.event_type = ReportFault.Request.EVENT_PASSED
            reporter.send(passed)
            reporter.send(failed_request(code))
            self.assertTrue(reporter.spin_until(lambda: reporter.sends(code) >= 2, DEADLINE_SEC),
                            'the client did not resend the last FAILED while the lock was held')
        finally:
            lock.release()
        reporter.resend_after_sec = DEADLINE_SEC
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(code), DEADLINE_SEC),
                        'the last FAILED got no answer after the release')
        self.assertIs(reporter.latest_answer(code), True, 'the last FAILED got no answer')
        self.assertEqual(self._fault(code).status, Fault.STATUS_CONFIRMED,
                         'the FAILED after the PASSED merged into the first FAILED')

    def test_resend_after_clear_counts_again(self, proc_output, fault_manager_node):
        code = 'MERGE_RESEND_AFTER_CLEAR'
        reporter = Reporter(self.node, self.report_client)
        before = count_lines(proc_output, fault_manager_node, STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            reporter.send(failed_request(code))
            self._wait_outage(reporter, proc_output, fault_manager_node, before)
            clear = ClearFault.Request()
            clear.fault_code = code
            clear_future = self.clear_client.call_async(clear)
            # The second resend is sent after the clear has reached the fault manager.
            sends_at_clear = reporter.sends(code)
            self.assertTrue(reporter.spin_until(lambda: reporter.sends(code) > sends_at_clear + 1,
                                                DEADLINE_SEC),
                            'the client did not resend after the clear')
        finally:
            lock.release()
        reporter.resend_after_sec = DEADLINE_SEC
        # Two jobs: the one before the clear answers an earlier send, the one after it the latest.
        self.assertTrue(
            reporter.spin_until(
                lambda: reporter.latest_answer(code) is not None and clear_future.done(),
                DEADLINE_SEC),
            'the latest request or the clear got no answer after the release')
        self.assertIs(reporter.latest_answer(code), True, 'the latest request got no answer')
        self.assertTrue(clear_future.result().success, clear_future.result().message)
        self.assertEqual(self._fault(code).status, Fault.STATUS_PREFAILED,
                         'the resend after the clear merged into the report before it')

    def test_resend_after_clear_of_a_queued_report_counts_again(
            self, proc_output, fault_manager_node):
        ahead = 'MERGE_BATCH_AHEAD'
        code = 'MERGE_QUEUED_BEFORE_CLEAR'

        def count(pattern):
            return count_lines(proc_output, fault_manager_node, pattern)

        reporter = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        before = count(STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            reporter.send(failed_request(ahead))
            self._wait_outage(reporter, proc_output, fault_manager_node, before)
            # The batch of `ahead` is retried; the report of `code` waits in the queue behind it.
            queued = count(_queued(code))
            reporter.send(failed_request(code))
            self.assertTrue(
                reporter.spin_until(lambda: count(_queued(code)) > queued, DEADLINE_SEC),
                'the report never reached the writer')
            clears = count(_clear_queued(code))
            clear = ClearFault.Request()
            clear.fault_code = code
            clear_future = self.clear_client.call_async(clear)
            self.assertTrue(
                reporter.spin_until(lambda: count(_clear_queued(code)) > clears, DEADLINE_SEC),
                'the clear never reached the writer')
            reporter.send(failed_request(code))
            self.assertTrue(
                reporter.spin_until(lambda: count(_queued(code)) > queued + 1, DEADLINE_SEC),
                'the resend after the clear merged into the queued report')
        finally:
            lock.release()
        self.assertTrue(
            reporter.spin_until(
                lambda: reporter.latest_answer(code) is not None and clear_future.done(),
                DEADLINE_SEC),
            'the latest request or the clear got no answer after the release')
        self.assertIs(reporter.latest_answer(code), True, 'the latest request was refused')
        self.assertTrue(clear_future.result().success, clear_future.result().message)
        self.assertEqual(self._fault(code).status, Fault.STATUS_PREFAILED,
                         'the resend after the clear merged into the queued report')

    def test_passed_behind_a_waiting_failed_is_written(self, proc_output, fault_manager_node):
        code = PASSED_BEHIND_CODE

        def count(pattern):
            return count_lines(proc_output, fault_manager_node, pattern)

        failing = Reporter(self.node, self.report_client, resend_after_sec=DEADLINE_SEC)
        passing = Reporter(self.node, self.second_client, resend_after_sec=DEADLINE_SEC)
        before = count(STORAGE_UNAVAILABLE)
        lock = WriteLock(_db_path())
        try:
            failing.send(failed_request(code))
            self._wait_outage(failing, proc_output, fault_manager_node, before)
            queued = count(_queued(code))
            passed = failed_request(code)
            passed.event_type = ReportFault.Request.EVENT_PASSED
            passing.send(passed)
            self.assertTrue(
                self._spin_both(failing, passing,
                                lambda: passing.answered(code) or count(_queued(code)) > queued),
                'the PASSED never reached the fault manager')
        finally:
            lock.release()
        self.assertTrue(
            self._spin_both(failing, passing,
                            lambda: failing.answered(code) and passing.answered(code)),
            'a report got no answer after the release')
        self.assertIs(failing.latest_answer(code), True, 'the FAILED was refused')
        self.assertIs(passing.latest_answer(code), True, 'the PASSED was refused')
        self.assertEqual(self._fault(code).status, Fault.STATUS_HEALED,
                         'the PASSED was answered before the FAILED it followed was written')

    def test_waiting_report_keeps_its_arrival_time(self):
        code = 'MERGE_ARRIVAL_TIME'
        reporter = Reporter(self.node, self.report_client)
        lock = WriteLock(_db_path())
        try:
            sent_at = time.time()
            reporter.send(failed_request(code))
            self.assertTrue(reporter.spin_until(lambda: reporter.sends(code) >= TIMESTAMP_SENDS,
                                                DEADLINE_SEC),
                            'the client did not resend while the lock was held')
        finally:
            lock.release()
        reporter.resend_after_sec = DEADLINE_SEC
        self.assertTrue(reporter.spin_until(lambda: reporter.answered(code), DEADLINE_SEC),
                        'the report got no answer after the release')
        fault = self._fault(code)
        first = fault.first_occurred.sec + fault.first_occurred.nanosec * 1e-9
        self.assertLess(abs(first - sent_at), EVENT_TIME_BOUND_SEC,
                        f'first_occurred is {first - sent_at:.2f}s after the send')


@launch_testing.post_shutdown_test()
class TestReportMergeShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
