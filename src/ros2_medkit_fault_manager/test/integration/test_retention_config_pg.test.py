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
Own faults and the startup storage check against a PostgreSQL server unreachable at start.

A TCP proxy owned by the test sits between the fault manager and the server and refuses
connections until the test opens it. ROS2_MEDKIT_TEST_PG_CONN names the server, as
`postgresql://user:password@host:port/database`.
"""

import os
import pathlib
import re
import shutil
import socket
import sys
import threading
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
import psycopg2
import rclpy
from ros2_medkit_msgs.srv import GetFaultChecked, GetFaultManagerStatus, ListFaultsChecked

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy is importable only after the sys.path line above.
from pg_cut_proxy import CommitCutProxy, CUT_COMMIT_REPLY  # noqa: E402, I100
from rosbag_fm_harness import (  # noqa: E402
    EVENT_TIMEOUT_SEC, poll, RetentionCase, STORAGE_CHECK, STORAGE_CHECK_SKIPPED, STORAGE_CODE,
    STORE_MARKER_PREFIX, STORE_MARKER_STATE, store_markers,
)
import yaml  # noqa: E402

OWN_CODE = 'ROSBAG_RETENTION_CONFIG_INVALID'
ALL_STATUSES = ('PREFAILED', 'PREPASSED', 'CONFIRMED', 'HEALED', 'CLEARED')
# The fault whose confirmation the test cannot read back.
UNREAD_CODE = 'RETENTION_PIN_UNREAD'
OTHER_CODE = 'RETENTION_PIN_OTHER'
QUEUE_READ_FAILED = r'1 queued write\(s\) not announced yet, the read failed'
OWN_CLEARED = f'Fault cleared: {OWN_CODE} '
UNREAD_CONFIRMED = f'Published fault event: fault_confirmed for fault_code={UNREAD_CODE}$'
CLEAR_UPDATE = b'UPDATE faults SET status'
RETENTION_PASS_DONE = r'Retention config fault pass: nothing pending'
# Logged when a confirmation raises the fault again, or when it is too old to.
RAISE_DECIDED = (f'Published fault event: fault_confirmed for fault_code={OWN_CODE}$'
                 f"|the confirmation of '{UNREAD_CODE}' was committed before")
# The UPDATE of a FAILED report of a stored fault, and the one of a clear.
REPORT_STATEMENT = 'UPDATE faults SET severity'
CLEAR_STATEMENT = 'UPDATE faults SET status'
PASS_FAILED = r'Retention config fault pass failed, retrying'
STORAGE_CLEARED = f'Fault cleared: {STORAGE_CODE} '


class ReadAfterCommitCanceller:
    """
    Cancel the read that follows the commit of one report, on a live connection.

    The test holds the fault's row, so the report's UPDATE waits. It queues an ACCESS EXCLUSIVE
    lock on the faults table behind that UPDATE and releases the row. The report commits, the
    lock is granted, and the read after the commit waits on it until the test cancels it.
    """

    def __init__(self, url):
        self._monitor = psycopg2.connect(url)
        self._monitor.autocommit = True
        self._row_holder = psycopg2.connect(url)
        self._table_locker = psycopg2.connect(url)
        self._own_pids = []
        for conn in (self._monitor, self._row_holder, self._table_locker):
            with conn.cursor() as cur:
                cur.execute('SELECT pg_backend_pid()')
                self._own_pids.append(cur.fetchone()[0])
        self._granted = threading.Event()
        self._locker = threading.Thread(target=self._lock_table, daemon=True)

    def _lock_table(self):
        with self._table_locker.cursor() as cur:
            cur.execute('LOCK TABLE faults IN ACCESS EXCLUSIVE MODE')
        self._granted.set()

    def _waiting_on_lock(self, query_prefix, pids=None):
        """Return the pid of a backend that waits on a lock in a query with this prefix."""
        with self._monitor.cursor() as cur:
            if pids is None:
                cur.execute(
                    'SELECT pid FROM pg_stat_activity WHERE datname = current_database() '
                    "AND wait_event_type = 'Lock' AND query LIKE %s AND NOT (pid = ANY(%s))",
                    (query_prefix + '%', self._own_pids))
            else:
                cur.execute(
                    'SELECT pid FROM pg_stat_activity '
                    "WHERE wait_event_type = 'Lock' AND query LIKE %s AND pid = ANY(%s)",
                    (query_prefix + '%', pids))
            row = cur.fetchone()
        return row[0] if row else None

    def hold_row(self, code):
        with self._row_holder.cursor() as cur:
            cur.execute('SELECT 1 FROM faults WHERE fault_code = %s FOR UPDATE', (code,))

    def cancel_read_after_commit(self, before_cancel=None):
        """
        Release the row once the report waits on it; cancel its read after the commit.

        `before_cancel` runs while that read waits; its result is returned.
        """
        assert poll(lambda: self._waiting_on_lock('UPDATE faults')), \
            'the report UPDATE never waited on the held row'
        self._locker.start()
        assert poll(lambda: self._waiting_on_lock('LOCK TABLE faults', [self._own_pids[2]])), \
            'the table lock never queued behind the report'
        self._row_holder.commit()
        assert self._granted.wait(timeout=EVENT_TIMEOUT_SEC), \
            'the table lock was never granted after the report committed'
        assert poll(lambda: self._waiting_on_lock('SELECT fault_code, severity')), \
            'the read after the commit never waited on the table lock'
        result = before_cancel() if before_cancel is not None else None
        self.cancel_waiting_read()
        return result

    def cancel_waiting_read(self):
        """Cancel the next fault read that waits on the table lock."""
        assert poll(lambda: self._waiting_on_lock('SELECT fault_code, severity')), \
            'no fault read waited on the table lock'
        with self._monitor.cursor() as cur:
            cur.execute('SELECT pg_cancel_backend(%s)',
                        (self._waiting_on_lock('SELECT fault_code, severity'),))

    def release(self):
        self._table_locker.rollback()
        if self._locker.is_alive() or self._granted.is_set():
            self._locker.join()
        for conn in (self._monitor, self._row_holder, self._table_locker):
            conn.close()


class RowHolder:
    """Hold the row of one fault, so each write to it waits, and cancel the writes that wait."""

    def __init__(self, url, code):
        self._monitor = psycopg2.connect(url)
        self._monitor.autocommit = True
        self._holder = psycopg2.connect(url)
        with self._holder.cursor() as cur:
            cur.execute('SELECT 1 FROM faults WHERE fault_code = %s FOR UPDATE', (code,))
            assert cur.fetchone() is not None, f'{code} has no row to hold'

    def waiting(self, query_prefix):
        """Return the pid of a backend whose query with this prefix waits on a lock, or None."""
        with self._monitor.cursor() as cur:
            cur.execute(
                'SELECT pid FROM pg_stat_activity WHERE datname = current_database() '
                "AND wait_event_type = 'Lock' AND query LIKE %s", (query_prefix + '%',))
            row = cur.fetchone()
        return row[0] if row else None

    def cancel(self, pid):
        with self._monitor.cursor() as cur:
            cur.execute('SELECT pg_cancel_backend(%s)', (pid,))

    def release(self):
        self._holder.commit()

    def close(self):
        for conn in (self._monitor, self._holder):
            conn.close()


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TcpProxy:
    """Forward connections to a server while open; refuse them while closed."""

    def __init__(self, target_host, target_port):
        self._target = (target_host, target_port)
        self._lock = threading.Lock()
        self._listener = None
        self._sockets = []
        probe = socket.socket()
        probe.bind(('127.0.0.1', 0))
        self.port = probe.getsockname()[1]
        probe.close()

    def accept_connections(self):
        listener = socket.socket()
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(('127.0.0.1', self.port))
        listener.listen()
        with self._lock:
            self._listener = listener
        threading.Thread(target=self._accept, args=(listener,), daemon=True).start()

    def refuse_connections(self):
        with self._lock:
            listener, self._listener = self._listener, None
            sockets, self._sockets = self._sockets, []
        if listener is not None:
            # A shutdown wakes the thread blocked in accept(); a close alone keeps listening.
            try:
                listener.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            listener.close()
        for sock in sockets:
            for call in (lambda s=sock: s.shutdown(socket.SHUT_RDWR), sock.close):
                try:
                    call()
                except OSError:
                    pass

    def _accept(self, listener):
        while True:
            try:
                client, _ = listener.accept()
                upstream = socket.create_connection(self._target)
            except OSError:
                return
            with self._lock:
                self._sockets += [client, upstream]
            for source, sink in ((client, upstream), (upstream, client)):
                threading.Thread(target=self._pipe, args=(source, sink), daemon=True).start()

    @staticmethod
    def _pipe(source, sink):
        try:
            while True:
                data = source.recv(65536)
                if not data:
                    break
                sink.sendall(data)
        except OSError:
            pass
        for sock in (source, sink):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class TestRetentionConfigPostgres(RetentionCase):

    def setUp(self):
        super().setUp()
        base = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(base, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        self.database = 'retention_pin_' + uuid.uuid4().hex[:12]
        self._admin(base, 'CREATE DATABASE ' + self.database)
        self.addCleanup(self._admin, base, f'DROP DATABASE IF EXISTS {self.database} WITH (FORCE)')
        parts = urllib.parse.urlsplit(base)
        self.proxy = TcpProxy(parts.hostname, parts.port or 5432)
        self.addCleanup(self.proxy.refuse_connections)
        netloc = f'{parts.username}:{parts.password}@127.0.0.1:{self.proxy.port}'
        self.url = urllib.parse.urlunsplit(parts._replace(netloc=netloc, path='/' + self.database))
        self.direct_url = urllib.parse.urlunsplit(parts._replace(path='/' + self.database))

    @staticmethod
    def _admin(url, statement):
        conn = psycopg2.connect(url)
        try:
            conn.autocommit = True
            with conn.cursor() as cur:
                cur.execute(statement)
        finally:
            conn.close()

    def storage_params(self):
        return {'storage_type': 'postgres', 'database_url': self.url}

    def stored_rows(self):
        """Return (fault_code, file_path) of every rosbag row, read past the proxy."""
        conn = psycopg2.connect(self.direct_url)
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT fault_code, file_path FROM rosbag_files ORDER BY id')
                return cur.fetchall()
        finally:
            conn.close()

    def write_params(self, retention):
        path = os.path.join(os.path.dirname(self.db), 'retention.yaml')
        tree = {'fault_manager': {'ros__parameters': {'snapshots': {'rosbag': {
            'retention': retention}}}}}
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def own_status(self):
        for fault in self.client.list_faults(ALL_STATUSES):
            if fault.fault_code == OWN_CODE:
                return fault.status
        return None

    def wait_own_status(self, status):
        self.assertTrue(poll(lambda: self.own_status() == status),
                        f'{OWN_CODE} never became {status}')

    def wait_first_attempt_refused(self, fm):
        """Wait until the startup attempt has failed and been queued for a retry."""
        self.assertIsNotNone(fm.wait_line(r'Retention config fault pass: retrying'),
                             fm.output()[-3000:])

    def test_invalid_config_reported_once_the_server_is_reachable(self):
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=invalid) as fm:
            self.wait_first_attempt_refused(fm)
            self.assertIsNone(self.own_status())
            self.proxy.accept_connections()
            self.wait_own_status('CONFIRMED')
            self.assertEqual([fault.fault_code for fault in self.client.list_faults()],
                             [OWN_CODE])

    def test_stored_fault_cleared_once_the_server_is_reachable(self):
        self.proxy.accept_connections()
        with self.fm_run(params_file=self.write_params({'defaults': {'priority': -1}})):
            self.wait_own_status('CONFIRMED')
        self.proxy.refuse_connections()
        with self.fm_run(params_file=self.write_params({'defaults': {'priority': 1}})) as fm:
            self.wait_first_attempt_refused(fm)
            self.proxy.accept_connections()
            self.wait_own_status('CLEARED')

    def test_cleared_fault_raised_again_when_a_confirmation_read_fails(self):
        """A confirming report whose read fails with an SQL error still raises the fault again."""
        self.proxy.accept_connections()
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=invalid, confirmation_threshold=-2):
            self.wait_own_status('CONFIRMED')
            self.assertTrue(self.client.clear(OWN_CODE).success)
            self.wait_own_status('CLEARED')
            # PREFAILED: the row exists, and the next FAILED confirms it.
            self.assertTrue(self.client.report(UNREAD_CODE).accepted)

            canceller = ReadAfterCommitCanceller(self.direct_url)
            canceller.hold_row(UNREAD_CODE)
            future = self.client.report_async(UNREAD_CODE)
            try:
                canceller.cancel_read_after_commit()
                rclpy.spin_until_future_complete(self.client.node, future,
                                                 timeout_sec=EVENT_TIMEOUT_SEC)
                self.assertTrue(future.done(), 'the confirming report got no answer')
            finally:
                canceller.release()
            self.wait_own_status('CONFIRMED')

    def test_confirmation_committed_before_a_clear_does_not_raise_again(self):
        """
        A confirmation committed before a clear, and announced after it, does not raise it again.

        The read after the confirming report fails, so the report waits in the queue. The test
        sends the clear while that read still waits, so the node serves the clear next, before
        any timer. The clear reads the queue first; the test cancels that read too, then lets the
        clear through. The confirmation is announced after the clear.
        """
        self.proxy.accept_connections()
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=invalid, confirmation_threshold=-2) as fm:
            self.wait_own_status('CONFIRMED')
            # PREFAILED: the row exists, and the next FAILED confirms it.
            self.assertTrue(self.client.report(UNREAD_CODE).accepted)

            mark = fm.mark()
            canceller = ReadAfterCommitCanceller(self.direct_url)
            canceller.hold_row(UNREAD_CODE)
            report = self.client.report_async(UNREAD_CODE)
            try:
                clear = canceller.cancel_read_after_commit(
                    before_cancel=lambda: self.client.clear_async(OWN_CODE))
                rclpy.spin_until_future_complete(self.client.node, report,
                                                 timeout_sec=EVENT_TIMEOUT_SEC)
                self.assertTrue(report.done(), 'the confirming report got no answer')
                self.assertTrue(report.result().accepted)
                canceller.cancel_waiting_read()
                self.assertIsNotNone(fm.wait_line(QUEUE_READ_FAILED, since=mark),
                                     fm.output()[-3000:])
            finally:
                canceller.release()
            rclpy.spin_until_future_complete(self.client.node, clear,
                                             timeout_sec=EVENT_TIMEOUT_SEC)
            self.assertTrue(clear.done(), 'the clear got no answer')
            self.assertTrue(clear.result().success, clear.result().message)

            # A report of another fault reads the queue again, if no timer did.
            self.assertTrue(self.client.report(OTHER_CODE).accepted)
            self.assertIsNotNone(fm.wait_line(RAISE_DECIDED, since=mark), fm.output()[-3000:])
            lines = fm.output().splitlines()[mark:]
            cleared_at = next(i for i, line in enumerate(lines) if OWN_CLEARED in line)
            confirmed_at = next(i for i, line in enumerate(lines)
                                if re.search(UNREAD_CONFIRMED, line))
            self.assertLess(cleared_at, confirmed_at,
                            'the confirmation was announced before the clear')
            self.assertEqual(self.own_status(), 'CLEARED',
                             'a confirmation committed before the clear raised the fault again')

    def test_confirmation_queued_before_a_late_clear_does_not_raise_again(self):
        """
        A confirmation queued before a clear whose commit reply is lost does not raise it again.

        The read after the confirming report fails, so the report waits in the queue. The clear
        reads the queue first; the test cancels that read too. The server commits the clear, and
        the proxy drops its reply, so the clear waits in the queue behind the report. Once the
        server answers again, both are announced in commit order: the confirmation, then the
        clear.
        """
        parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
        cut_proxy = CommitCutProxy(parts.hostname, parts.port or 5432)
        cut_proxy.accept_connections()
        self.addCleanup(cut_proxy.refuse_connections)
        netloc = f'{parts.username}:{parts.password}@127.0.0.1:{cut_proxy.port}'
        self.url = urllib.parse.urlunsplit(parts._replace(netloc=netloc, path='/' + self.database))
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=invalid, confirmation_threshold=-2) as fm:
            self.wait_own_status('CONFIRMED')
            # PREFAILED: the row exists, and the next FAILED confirms it.
            self.assertTrue(self.client.report(UNREAD_CODE).accepted)

            mark = fm.mark()
            canceller = ReadAfterCommitCanceller(self.direct_url)
            canceller.hold_row(UNREAD_CODE)
            report = self.client.report_async(UNREAD_CODE)
            try:
                clear = canceller.cancel_read_after_commit(
                    before_cancel=lambda: self.client.clear_async(OWN_CODE))
                rclpy.spin_until_future_complete(self.client.node, report,
                                                 timeout_sec=EVENT_TIMEOUT_SEC)
                self.assertTrue(report.done(), 'the confirming report got no answer')
                self.assertTrue(report.result().accepted)
                canceller.cancel_waiting_read()
                self.assertIsNotNone(fm.wait_line(QUEUE_READ_FAILED, since=mark),
                                     fm.output()[-3000:])
                cut_proxy.arm(CLEAR_UPDATE, CUT_COMMIT_REPLY)
            finally:
                canceller.release()
            rclpy.spin_until_future_complete(self.client.node, clear,
                                             timeout_sec=EVENT_TIMEOUT_SEC)
            self.assertTrue(clear.done(), 'the clear got no answer')
            self.assertTrue(cut_proxy.cut.is_set(), 'the proxy never cut the clear')
            self.assertFalse(clear.result().success,
                             'a clear whose commit outcome is unknown was answered success=true')
            cut_proxy.accept_connections()

            self.assertIsNotNone(fm.wait_line(RETENTION_PASS_DONE, since=mark),
                                 fm.output()[-3000:])
            lines = fm.output().splitlines()[mark:]
            confirmed_at = next(i for i, line in enumerate(lines)
                                if re.search(UNREAD_CONFIRMED, line))
            cleared_at = next(i for i, line in enumerate(lines) if OWN_CLEARED in line)
            self.assertLess(confirmed_at, cleared_at,
                            'the queued confirmation was not announced before the late clear')
            self.assertEqual(self.own_status(), 'CLEARED',
                             'a confirmation committed before the clear raised the fault again:\n'
                             + '\n'.join(lines[-40:]))

    def test_storage_probe_releases_executor_while_fault_table_is_locked(self):
        def status():
            return self.client.call_node_service(
                GetFaultManagerStatus, 'get_status', GetFaultManagerStatus.Request())

        self.proxy.accept_connections()
        with self.fm_run():
            self.assertTrue(status().connected)
            locker = psycopg2.connect(self.direct_url)
            try:
                with locker.cursor() as cur:
                    cur.execute('LOCK TABLE faults IN ACCESS EXCLUSIVE MODE')
                blocked = status()
                self.assertFalse(blocked.connected)
                self.assertEqual(blocked.last_error, 'read_failed')
                # A parameter request must complete while the lock is still held.
                self.client.sync_with_fault_manager()
            finally:
                locker.close()
            self.assertTrue(status().connected)

    def test_storage_status_recovers_without_forgetting_skipped_startup_work(self):
        def status():
            return self.client.call_node_service(
                GetFaultManagerStatus, 'get_status', GetFaultManagerStatus.Request())

        def get_missing():
            return self.client.call_node_service(
                GetFaultChecked, 'get_fault_checked', GetFaultChecked.Request(fault_code='NONE'))

        with self.fm_run():
            down = status()
            self.assertFalse(down.connected)
            self.assertEqual(down.storage_type, 'postgres')
            self.assertTrue(down.near_miss_trim_skipped)
            self.assertTrue(down.healed_reclassification_skipped)
            self.assertTrue(down.identity_check_skipped)
            self.assertIn(down.last_connection_error, ('connection_failed', 'connection_refused'))
            self.assertNotIn(self.database, str(down))
            listing = self.client.call_node_service(
                ListFaultsChecked, 'list_faults_checked', ListFaultsChecked.Request())
            self.assertFalse(listing.success)
            detail = get_missing()
            self.assertFalse(detail.success)
            self.assertTrue(detail.storage_unavailable)
            self.assertEqual(detail.error_message, 'Fault storage unavailable')

            self.proxy.accept_connections()
            self.assertTrue(poll(lambda: status().connected, interval=0.5))
            up = status()
            self.assertTrue(up.near_miss_trim_skipped)
            self.assertTrue(up.healed_reclassification_skipped)
            self.assertTrue(up.identity_check_skipped)
            self.assertTrue(up.last_connection_error)
            detail = get_missing()
            self.assertFalse(detail.success)
            self.assertFalse(detail.storage_unavailable)

    def test_storage_check_skipped_while_the_server_is_unreachable(self):
        self.proxy.accept_connections()
        with self.fm_run() as fm:
            gone = self.record(fm, 'GONE', 0.25)
            kept = self.record(fm, 'KEPT', 0.25)
        shutil.rmtree(gone)
        rows = self.stored_rows()
        self.assertEqual(sorted(rows), [('GONE', gone), ('KEPT', kept)])
        self.proxy.refuse_connections()
        with self.fm_run() as fm:
            # The check logs before the node logs that it started.
            self.assertEqual(fm.count_lines(STORAGE_CHECK_SKIPPED), 1, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(STORAGE_CHECK), 0, fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            self.proxy.accept_connections()
            listings = []

            def listed():
                listings[:] = [self.client.list_rosbags(all_recordings=True)]
                return listings[0].success
            self.assertTrue(poll(listed, interval=0.5), listings[0].error_message)
            # The check runs once the server answers and removes the rows of the missing recording.
            self.assertEqual(list(listings[0].recording_ids), [os.path.basename(kept)])
            self.assertEqual(self.stored_rows(), [('KEPT', kept)])
            codes = [fault.fault_code for fault in self.client.list_faults(ALL_STATUSES)]
            self.assertIn('KEPT', codes)
            self.assertNotIn(STORAGE_CODE, codes)
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(STORAGE_CHECK), 1, fm.output()[-3000:])

    def list_once_the_server_answers(self):
        """Poll ListRosbags of every recording until it succeeds; return the recording ids."""
        listings = []

        def listed():
            listings[:] = [self.client.list_rosbags(all_recordings=True)]
            return listings[0].success
        self.assertTrue(poll(listed, interval=0.5), listings[0].error_message)
        return list(listings[0].recording_ids)

    def test_unmounted_disk_kept_when_the_server_answers_late(self):
        self.proxy.accept_connections()
        with self.fm_run() as fm:
            first = self.record(fm, 'FIRST', 0.25)
            second = self.record(fm, 'SECOND', 0.25)
        rows = self.stored_rows()
        self.unmount()
        self.proxy.refuse_connections()
        with self.fm_run() as fm:
            self.assertEqual(fm.count_lines(STORAGE_CHECK_SKIPPED), 1, fm.output()[-3000:])
            self.proxy.accept_connections()
            # Until the check has run, a missing directory keeps its rows.
            self.assertEqual(self.list_once_the_server_answers(), [])
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            check = fm.wait_line(STORAGE_CHECK)
            self.assertIsNotNone(check, fm.output()[-3000:])
            self.assertEqual((check.group(1), check.group(4)), ('2', 'false'), check.string)
            self.assertEqual(fm.wait_line(STORE_MARKER_STATE).group(1), 'missing')
            self.wait_storage_fault('CONFIRMED')
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            self.mount()
            self.assertEqual(sorted(self.list_once_the_server_answers()),
                             sorted(os.path.basename(path) for path in (first, second)))
            self.wait_storage_fault('CLEARED')
            self.assertEqual(fm.count_lines(STORAGE_CHECK), 1, fm.output()[-3000:])

    def test_recording_while_the_check_is_pending_does_not_find_the_store(self):
        self.proxy.accept_connections()
        with self.fm_run() as fm:
            self.record(fm, 'FIRST', 0.25)
            self.record(fm, 'SECOND', 0.25)
        rows = self.stored_rows()
        # A store from before the marker: no marker and no saved id.
        for store_id in store_markers(self.storage):
            os.remove(os.path.join(self.storage, STORE_MARKER_PREFIX + store_id))
        self._admin(self.direct_url, 'DELETE FROM rosbag_store')
        self.unmount()
        # A NULL id fails the read of the store id, which only the check does: the check stays
        # pending while reports and recordings are stored.
        self._admin(self.direct_url,
                    'ALTER TABLE rosbag_store ALTER COLUMN store_id DROP NOT NULL')
        self._admin(self.direct_url, 'INSERT INTO rosbag_store (id, store_id) VALUES (1, NULL)')
        self.proxy.refuse_connections()
        with self.fm_run() as fm:
            self.assertEqual(fm.count_lines(STORAGE_CHECK_SKIPPED), 1, fm.output()[-3000:])
            self.proxy.accept_connections()
            self.assertTrue(poll(lambda: self.client.get_fault('FIRST').success, interval=0.5),
                            fm.output()[-3000:])
            # Written onto the bare mount point before the check runs.
            fresh = self.record(fm, 'FRESH', 0.25)
            self.assertEqual(fm.count_lines(STORAGE_CHECK), 0, fm.output()[-3000:])
            mark = fm.mark()
            self._admin(self.direct_url, 'DELETE FROM rosbag_store')
            check = fm.wait_line(STORAGE_CHECK, since=mark)
            self.assertIsNotNone(check, fm.output()[-3000:])
            # Only the rows from before the start count: none of their directories exists.
            self.assertEqual(check.groups(), ('2', '2', '2', 'false'), check.string)
            self.assertEqual(sorted(self.stored_rows()), sorted(rows + [('FRESH', fresh)]))
            self.wait_storage_fault('CONFIRMED')
            self.assertEqual(sorted(self.stored_rows()), sorted(rows + [('FRESH', fresh)]))

    def test_late_clear_of_the_storage_fault_drops_its_pending_report(self):
        """
        A clear of the storage fault whose commit reply is lost drops the report still pending.

        The test holds the fault's row and cancels each report of it that waits there, so the
        report of the storage check stays pending. The clear waits on the row too. The server
        commits it and the proxy drops its reply. Once the server answers again, the clear is
        announced, and the pending report must not raise the fault again.
        """
        parts = urllib.parse.urlsplit(os.environ['ROS2_MEDKIT_TEST_PG_CONN'])
        cut_proxy = CommitCutProxy(parts.hostname, parts.port or 5432)
        cut_proxy.accept_connections()
        self.addCleanup(cut_proxy.refuse_connections)
        netloc = f'{parts.username}:{parts.password}@127.0.0.1:{cut_proxy.port}'
        self.url = urllib.parse.urlunsplit(parts._replace(netloc=netloc, path='/' + self.database))
        with self.fm_run() as fm:
            self.record(fm, 'FIRST', 0.25)
        self.unmount()
        with self.fm_run():
            self.wait_storage_fault('CONFIRMED')
        holder = RowHolder(self.direct_url, STORAGE_CODE)
        self.addCleanup(holder.close)
        cut_proxy.refuse_connections()
        with self.fm_run() as fm:
            self.assertEqual(fm.count_lines(STORAGE_CHECK_SKIPPED), 1, fm.output()[-3000:])
            cut_proxy.accept_connections()
            self.assertTrue(poll(lambda: holder.waiting(REPORT_STATEMENT)),
                            'the report of the storage check never waited on the held row\n'
                            + fm.output()[-3000:])
            cut_proxy.arm(CLEAR_UPDATE, CUT_COMMIT_REPLY)
            clear = self.client.clear_async(STORAGE_CODE)

            def clear_waits():
                report = holder.waiting(REPORT_STATEMENT)
                if report is not None:
                    holder.cancel(report)
                return holder.waiting(CLEAR_STATEMENT) is not None
            self.assertTrue(poll(clear_waits), 'the clear never waited on the held row\n'
                            + fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(PASS_FAILED), fm.output()[-3000:])
            mark = fm.mark()
            holder.release()
            rclpy.spin_until_future_complete(self.client.node, clear,
                                             timeout_sec=EVENT_TIMEOUT_SEC)
            self.assertTrue(clear.done(), 'the clear got no answer')
            self.assertTrue(cut_proxy.cut.is_set(), 'the proxy never cut the clear')
            self.assertFalse(clear.result().success,
                             'a clear whose commit outcome is unknown was answered success=true')
            cut_proxy.accept_connections()

            self.assertIsNotNone(fm.wait_line(RETENTION_PASS_DONE, since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(fm.count_lines(STORAGE_CLEARED, since=mark), 1, fm.output()[-3000:])
            self.assertEqual(self.storage_fault_statuses(), ['CLEARED'],
                             'the pending report raised the cleared fault again:\n'
                             + fm.output()[-3000:])

    def test_delete_refused_while_the_server_is_unreachable(self):
        self.proxy.accept_connections()
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            path = self.record(fm, 'UNREACHABLE', 0.25)
            self.assertTrue(self.client.clear('UNREACHABLE').success)
            self.assertEqual(self.client.get_fault('UNREACHABLE').fault.status, 'CLEARED')
            rows = self.stored_rows()
            self.assertEqual(rows, [('UNREACHABLE', path)])
            recording_id = os.path.basename(path)
            self.proxy.refuse_connections()
            refused = self.client.delete_rosbag(recording_id, ['UNREACHABLE'])
            self.assertFalse(refused.success)
            self.assertEqual(refused.error_code, 'storage_unavailable', refused.error_message)
            self.proxy.accept_connections()
            listings = []

            def listed():
                listings[:] = [self.client.list_rosbags(all_recordings=True)]
                return listings[0].success
            self.assertTrue(poll(listed, interval=0.5), listings[0].error_message)
            self.assertEqual(list(listings[0].recording_ids), [recording_id])
            self.assertEqual(self.stored_rows(), rows)
            self.assertTrue(os.path.isdir(path), f'{path} was removed:\n' + fm.output()[-3000:])
