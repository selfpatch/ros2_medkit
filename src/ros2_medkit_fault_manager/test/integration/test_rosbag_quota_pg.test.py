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
Rosbag retention against a real fault_manager_node on a real PostgreSQL server.

ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
Each test creates its own database on it. An unreachable server fails the test.
"""

import os
import pathlib
import re
import shutil
import socket
import struct
import sys
import threading
import time
import unittest
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
import psycopg2

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    bag_dirs, EVENT_TIMEOUT_SEC, HEALING, MESSAGE_SIZE, MIB, poll, RetentionCase, rules,
)

REFUSED_REMOVAL = r"Failed to remove the stale rows of recording '([^']+)'"
LISTED = r'ListRosbags returned \d+ rosbags for entity'
POLL_SEC = 0.05
RULE_PRIORITY = 42
# The fault manager's statements give up after this long on a lock the test holds.
LOCK_TIMEOUT_MS = 200
HEAL_FAILED = "Heal cleanup of the recordings of fault '{}' failed"
ATTACHED = "Fault '{}' confirmed during post-fault recording"
WINDOW_OPEN = r'Recording [\d.]+s more after fault confirmation'
WINDOW_CLOSED = "Post-fault window of '{}' closed"
FOUND_AGAIN = r"Rosbag storage path '[^']+' is available again"
MISSING_NOT_REMOVED = (r'Failed to remove the (?:stale rows of recording|rows of \d+ recordings '
                       r'whose directories are missing)')
# The statement of a path-scoped quota eviction. ClearFault can use the same
# statement, so the proxy also requires a swept bag parameter in that write.
EVICTION = (b"UPDATE rosbag_files SET removal_pending = 'pending' "
            b'WHERE fault_code = $1 AND file_path = $2')
# Server delay per reply while the proxy is slow. A sweep of SWEEP_RECORDINGS evictions then lasts
# seconds, and a clear needs a fraction of it.
REPLY_DELAY_SEC = 0.05
SWEEP_RECORDINGS = 20
SWEEP_MIB = 0.25
# A recording stored after the swept ones, larger than the excess the sweep starts with.
FREED_MIB = 4
SWEEPER_MIB = 5


class EvictionStream:
    """Recognize a swept path bound to the quota UPDATE across TCP read boundaries."""

    def __init__(self):
        self.buffer = bytearray()
        self.startup_done = False
        self.statements = {}

    def feed(self, data):
        self.buffer.extend(data)
        swept = []
        while True:
            header = 1 if self.startup_done else 0
            if len(self.buffer) < header + 4:
                break
            size = struct.unpack('!I', self.buffer[header:header + 4])[0]
            if size < 4 or size > 8 * 1024 * 1024:
                raise ValueError('invalid PostgreSQL frontend frame length')
            if len(self.buffer) < header + size:
                break
            kind = bytes(self.buffer[:header])
            body = bytes(self.buffer[header + 4:header + size])
            del self.buffer[:header + size]
            self.startup_done = True
            if kind == b'P':
                name, _, sql = body.partition(b'\0')
                self.statements[name] = EVICTION in sql.partition(b'\0')[0]
            elif kind == b'B':
                _, sep, rest = body.partition(b'\0')
                if sep:
                    statement, sep, params = rest.partition(b'\0')
                    if sep and self.statements.get(statement, False):
                        swept.extend(re.findall(rb'fault_SWEPT_[A-Za-z0-9_]+', params))
        return swept


class TestEvictionStream(unittest.TestCase):
    def test_split_parse_and_bind_select_only_swept_eviction(self):
        def frame(kind, body):
            return kind + struct.pack('!I', len(body) + 4) + body

        startup = struct.pack('!II', 8, 196608)
        parse = frame(b'P', b'quota\0' + EVICTION + b'\0\0')
        freed = frame(b'B', b'\0quota\0fault_FREED_0000000000000\0')
        swept = frame(b'B', b'\0quota\0/tmp/fault_SWEPT_03_0000000000000\0')
        stream = EvictionStream()
        wire = startup + parse + freed + swept
        found = []
        for offset in range(0, len(wire), 3):
            found.extend(stream.feed(wire[offset:offset + 3]))
        self.assertEqual(found, [b'fault_SWEPT_03_0000000000000'])


class SlowProxy:
    """
    Forward connections to the server; once slow, delay each server reply.

    Records the time each client write that holds EVICTION arrives, with the write.
    """

    def __init__(self, target_host, target_port):
        self._target = (target_host, target_port)
        self._lock = threading.Lock()
        self.slow = threading.Event()
        self.first_eviction = threading.Event()
        self.evictions = []
        self._listener = socket.socket()
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(('127.0.0.1', 0))
        self._listener.listen()
        self.port = self._listener.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def close(self):
        try:
            self._listener.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self._listener.close()

    def _accept(self):
        while True:
            try:
                client, _ = self._listener.accept()
                upstream = socket.create_connection(self._target)
            except OSError:
                return
            threading.Thread(target=self._pipe, args=(client, upstream, True), daemon=True).start()
            threading.Thread(target=self._pipe, args=(upstream, client, False),
                             daemon=True).start()

    def _pipe(self, source, sink, from_client):
        stream = EvictionStream() if from_client else None
        try:
            while True:
                data = source.recv(65536)
                if not data:
                    break
                if from_client:
                    for recording_id in stream.feed(data):
                        with self._lock:
                            self.evictions.append((time.monotonic(), recording_id))
                        self.first_eviction.set()
                if not from_client and self.slow.is_set():
                    # Simulates a slow server.
                    time.sleep(REPLY_DELAY_SEC)
                sink.sendall(data)
        except OSError:
            pass
        for sock in (source, sink):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def eviction_times(self, recording_id):
        with self._lock:
            return [at for at, data in self.evictions if recording_id.encode() in data]


class LockWaiterKiller:
    """Terminate each server backend of a database that waits on a lock, until the block ends."""

    def __init__(self, admin_url, database):
        self._admin_url = admin_url
        self._database = database
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self.killed = 0

    def _run(self):
        conn = psycopg2.connect(self._admin_url)
        try:
            conn.autocommit = True
            with conn.cursor() as cur:
                while not self._stop.is_set():
                    cur.execute('SELECT pg_terminate_backend(pid) FROM pg_stat_activity '
                                "WHERE datname = %s AND wait_event_type = 'Lock'",
                                (self._database,))
                    self.killed += sum(1 for (done,) in cur.fetchall() if done)
                    self._stop.wait(POLL_SEC)
        finally:
            conn.close()

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(timeout=10)


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagQuotaPostgres(RetentionCase):

    def setUp(self):
        super().setUp()
        base = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(base, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        self.admin_url = base
        self.database = 'rosbag_pin_' + uuid.uuid4().hex[:12]
        self._admin('CREATE DATABASE ' + self.database)
        self.addCleanup(self._admin, f'DROP DATABASE IF EXISTS {self.database} WITH (FORCE)')
        parts = urllib.parse.urlsplit(base)
        self.url = urllib.parse.urlunsplit(parts._replace(path='/' + self.database))

    def _admin(self, statement):
        conn = psycopg2.connect(self.admin_url)
        try:
            conn.autocommit = True
            with conn.cursor() as cur:
                cur.execute(statement)
        finally:
            conn.close()

    def storage_params(self):
        return {'storage_type': 'postgres', 'database_url': self.url}

    def use_proxy(self, proxy, target):
        # Inspect the SQL and parameters on this loopback test connection.
        # libpq otherwise prefers TLS when the local PostgreSQL offers it.
        if target.hostname not in ('127.0.0.1', 'localhost', '::1') and not (
                os.environ.get('GITHUB_ACTIONS') == 'true' and target.hostname == 'postgres'):
            self.skipTest('the SQL-inspecting quota proxy requires a local PostgreSQL server')
        query = dict(urllib.parse.parse_qsl(target.query))
        query['sslmode'] = 'disable'
        query['gssencmode'] = 'disable'
        self.url = urllib.parse.urlunsplit(target._replace(
            netloc=f'{target.username}:{target.password}@127.0.0.1:{proxy.port}',
            query=urllib.parse.urlencode(query)))

    def stored_rows(self):
        conn = psycopg2.connect(self.url)
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT fault_code, file_path FROM rosbag_files ORDER BY id')
                return cur.fetchall()
        finally:
            conn.close()

    def test_quota_evicts_oldest_first(self):
        self.check_quota_evicts_oldest_first()

    def test_critical_evicts_lower_priority(self):
        self.check_critical_evicts_lower_priority()

    def test_keep_first_plus_newest(self):
        self.check_keep_first_plus_newest()

    def test_heal_deletes(self):
        self.check_heal_deletes()

    def test_active_ages_out(self):
        self.check_active_ages_out()

    def test_unavailable_at_startup(self):
        self.check_unavailable_at_startup()

    def test_bare_mount_point_recording_is_not_the_disk(self):
        self.check_bare_mount_point_is_not_the_disk()

    def test_heal_removal_fails_then_confirms_again(self):
        """
        A heal with delete whose removal fails, then a new confirmation inside the same window.

        The primary and an attached code each confirm again inside the window: both keep a row.
        """
        codes = ('AGAIN_P', 'AGAIN_A')
        with self.failed_heal_run() as fm:
            mark, path = self.heal_with_failed_removal(fm, codes)
            for code in codes:
                self.assertTrue(self.client.report(code).accepted)
                self.assertEqual(self.client.get_fault(code).fault.status, 'CONFIRMED')
            self.stop_after_fence(fm, mark, path, codes[0], 'AGAIN_Z')
        self.assertEqual(sorted(self.stored_rows()),
                         [('AGAIN_A', path), ('AGAIN_P', path), ('AGAIN_Z', path)])
        self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def test_heal_removal_fails_without_a_new_confirmation(self):
        """
        A heal with delete whose removal fails, and no new confirmation inside the same window.

        The primary and an attached code stay healed until the stop: neither gets a row.
        """
        codes = ('ONCE_P', 'ONCE_A')
        with self.failed_heal_run() as fm:
            mark, path = self.heal_with_failed_removal(fm, codes)
            self.stop_after_fence(fm, mark, path, codes[0], 'ONCE_Z')
        self.assertEqual(self.stored_rows(), [('ONCE_Z', path)])
        self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def failed_heal_run(self):
        """Heal with delete, one capture worker, a window that outlasts the test, lock timeout."""
        self._admin(f"ALTER DATABASE {self.database} SET lock_timeout = '{LOCK_TIMEOUT_MS}ms'")
        return self.fm_run(**HEALING, **{'snapshots.capture_pool_size': 1,
                                         'snapshots.rosbag.duration_after_sec': EVENT_TIMEOUT_SEC,
                                         **rules({'defaults.on_healed': 'delete'})})

    def heal_with_failed_removal(self, fm, codes):
        """
        Open a window with codes[0], attach codes[1], then heal both while the test locks the rows.

        The removal fails at the database's lock timeout, after the delete action counted.
        Return the log mark and the recording path.
        """
        self.assert_rules_valid(fm)
        known = set(bag_dirs(self.storage))
        mark = fm.mark()
        self.client.publish_bytes(2, MESSAGE_SIZE)
        self.assertTrue(self.client.report(codes[0]).accepted)
        self.assertIsNotNone(fm.wait_line(WINDOW_OPEN, since=mark), fm.output()[-3000:])
        fresh = [name for name in bag_dirs(self.storage) if name not in known]
        self.assertEqual(len(fresh), 1, fresh)
        path = os.path.join(self.storage, fresh[0])
        self.assertTrue(self.client.report(codes[1]).accepted)
        self.assertIsNotNone(fm.wait_line(ATTACHED.format(codes[1]), since=mark),
                             fm.output()[-3000:])

        holder = psycopg2.connect(self.url)
        try:
            with holder.cursor() as cur:
                cur.execute('SET LOCAL lock_timeout = 0')
                cur.execute('LOCK TABLE rosbag_files IN ACCESS EXCLUSIVE MODE')
                for code in codes:
                    self.assertTrue(self.client.report_passed(code).accepted)
                    self.assertIsNotNone(fm.wait_line(HEAL_FAILED.format(code), since=mark),
                                         fm.output()[-3000:])
        finally:
            holder.rollback()
            holder.close()
        for code in codes:
            self.assertEqual(self.client.get_fault(code).fault.status, 'HEALED')
        return mark, path

    def stop_after_fence(self, fm, mark, path, primary, fence):
        """
        Confirm the fence code, then stop the fault manager and wait for the bag.

        With one capture worker the fence's attach line follows the earlier captures.
        """
        self.assertTrue(self.client.report(fence).accepted)
        self.assertIsNotNone(fm.wait_line(ATTACHED.format(fence), since=mark),
                             fm.output()[-3000:])
        self.assertEqual(fm.count_lines(WINDOW_CLOSED.format(primary), since=mark), 0,
                         'the post-fault window closed before the stop:\n' + fm.output()[-3000:])
        self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
        self.assertIsNotNone(
            fm.wait_line(r'Bag file completed: ' + re.escape(path), since=mark),
            fm.output()[-3000:])

    def test_missing_rows_not_removed_when_the_disk_is_back_keep_the_protection(self):
        """
        The disk is found again while the rows of HIDDEN cannot be removed: OLD stays protected.

        HIDDEN is recorded onto the bare mount point, which the mount then hides. The test locks
        its rows, so their removal fails at the lock timeout while reads and stores go on. A store
        then counts OLD only once HIDDEN's rows are gone.
        """
        quota = {'snapshots.rosbag.max_total_storage_mb': 3}
        with self.fm_run(**quota) as fm:
            old = self.record(fm, 'OLD', 1.5)
        self.unmount()
        rows = self.stored_rows()
        self._admin(f"ALTER DATABASE {self.database} SET lock_timeout = '{LOCK_TIMEOUT_MS}ms'")
        with self.fm_run(**quota) as fm:
            self.assert_started_unavailable(fm, rows)
            hidden = self.record(fm, 'HIDDEN', 1)
            os.rename(self.storage, self.storage + '.hidden')
            self.mount()
            mark = fm.mark()
            holder = psycopg2.connect(self.url)
            try:
                with holder.cursor() as cur:
                    cur.execute('SET LOCAL lock_timeout = 0')
                    cur.execute('SELECT id FROM rosbag_files WHERE fault_code = %s FOR UPDATE',
                                ('HIDDEN',))
                    self.client.list_rosbags()
                    for line in (FOUND_AGAIN, MISSING_NOT_REMOVED):
                        self.assertIsNotNone(fm.wait_line(line, since=mark), fm.output()[-3000:])
                    self.wait_storage_fault('CLEARED')
                    new = self.record(fm, 'NEW', 1)
                    self.assertIn(('OLD', old), self.stored_rows())
                    self.assertTrue(os.path.isdir(old), f'{old} was removed')
            finally:
                holder.rollback()
                holder.close()
            # A later pass removes HIDDEN's rows; its directory stays under the mount.
            expected = [('NEW', new), ('OLD', old)]
            self.assertTrue(poll(lambda: sorted(self.stored_rows()) == expected),
                            self.stored_rows())
            self.assertTrue(os.path.isdir(os.path.join(self.storage + '.hidden',
                                                       os.path.basename(hidden))))

    def test_clear_removes_the_row_and_the_directory(self):
        with self.fm_run() as fm:
            bag = self.record(fm, 'PG_A', 1)
            self.assert_recording_present('PG_A', bag)
            mark = fm.mark()
            self.assertTrue(self.client.clear('PG_A').success)
            self.assertFalse(self.client.get_rosbag('PG_A').success)
            # The line is logged once the directory is removed.
            self.assertIsNotNone(
                fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'PG_A'", since=mark),
                fm.output()[-3000:])
            self.assert_recording_gone('PG_A', bag)
            self.assertEqual(bag_dirs(self.storage), [])

    def test_clear_does_not_wait_for_a_quota_sweep(self):
        """A ClearFault during a long quota sweep answers before the sweep ends."""
        target = urllib.parse.urlsplit(self.url)
        proxy = SlowProxy(target.hostname, target.port)
        self.addCleanup(proxy.close)
        self.use_proxy(proxy, target)
        codes = [f'SWEPT_{index:02d}' for index in range(SWEEP_RECORDINGS)]
        quota_mib = SWEEP_RECORDINGS * SWEEP_MIB + 2
        # max_bags_per_fault stays 1: a larger cap keeps the recordings of a cleared fault, and
        # the clear then never reaches the retention.
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': int(quota_mib)}) as fm:
            swept = {code: self.record(fm, code, SWEEP_MIB) for code in codes}
            self.assertEqual(proxy.evictions, [])
            mark = fm.mark()
            # Alone it fits the quota; with any of the others it does not.
            self.client.publish_bytes(int((quota_mib - 0.1) * MIB) // MESSAGE_SIZE, MESSAGE_SIZE)
            proxy.slow.set()
            self.assertTrue(self.client.report('SWEEPER').accepted)
            self.assertTrue(proxy.first_eviction.wait(60), fm.output()[-3000:])
            answer = self.client.clear(codes[0])
            answered = time.monotonic()
            done = fm.wait_line(r'Bag file (?:created|completed): (\S*fault_SWEEPER_\d+)',
                                since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            proxy.slow.clear()
            self.assertTrue(answer.success, answer.message)
            for code in codes:
                self.assert_recording_gone(code, swept[code])
            evicted_after = [at for code in codes[1:]
                             for at in proxy.eviction_times(os.path.basename(swept[code]))
                             if at > answered]
            # The clear answered while most of the sweep was still to come.
            self.assertGreaterEqual(
                len(evicted_after), SWEEP_RECORDINGS // 2,
                f'{len(evicted_after)} of {len(proxy.evictions)} evictions came after the clear')

    def test_clear_during_a_sweep_stops_it_at_the_quota(self):
        """A ClearFault that frees the excess during a quota sweep ends the sweep's evictions."""
        self.check_clear_during_a_sweep()

    def test_clear_during_ranked_evictions_stops_them_at_the_quota(self):
        """With rules, a ClearFault that frees the excess ends the evictions the store picked."""
        self.check_clear_during_a_sweep(**rules({'severity.WARN.priority': 10,
                                                 'severity.ERROR.priority': 50,
                                                 'severity.CRITICAL.priority': 100}))

    def check_clear_during_a_sweep(self, **params):
        """Clear a recording that covers the excess once a slowed sweep has started evicting."""
        target = urllib.parse.urlsplit(self.url)
        proxy = SlowProxy(target.hostname, target.port)
        self.addCleanup(proxy.close)
        self.use_proxy(proxy, target)
        codes = [f'SWEPT_{index:02d}' for index in range(SWEEP_RECORDINGS)]
        quota_mib = SWEEP_RECORDINGS * SWEEP_MIB + FREED_MIB + 2
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': int(quota_mib),
                            **params}) as fm:
            swept = {code: self.record(fm, code, SWEEP_MIB) for code in codes}
            # The newest before the sweep, so the sweep reaches it last.
            freed = self.record(fm, 'FREED', FREED_MIB)
            self.assertEqual(proxy.evictions, [])
            mark = fm.mark()
            # The excess needs most of the swept recordings; FREED alone covers it.
            self.client.publish_bytes(int(SWEEPER_MIB * MIB) // MESSAGE_SIZE, MESSAGE_SIZE)
            proxy.slow.set()
            self.assertTrue(self.client.report('SWEEPER').accepted)
            self.assertTrue(proxy.first_eviction.wait(60), fm.output()[-3000:])
            answer = self.client.clear('FREED')
            answered = time.monotonic()
            done = fm.wait_line(r'Bag file (?:created|completed): (\S*fault_SWEEPER_\d+)',
                                since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            proxy.slow.clear()
            self.assertTrue(answer.success, answer.message)
            # The retention worker removes the directory after the clear answers.
            self.assertIsNotNone(
                fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'FREED'", since=mark),
                fm.output()[-3000:])
            self.assert_recording_gone('FREED', freed)
            times = {code: proxy.eviction_times(os.path.basename(swept[code])) for code in codes}
            evicted = [code for code in codes if times[code]]
            late = [code for code in evicted if max(times[code]) > answered]
            # Once the clear committed, the storage fits: only an eviction whose total was read
            # before the commit may follow it.
            self.assertLessEqual(len(late), 1, f'{late} were evicted after the clear answered')
            for code in codes:
                if code in evicted:
                    self.assert_recording_gone(code, swept[code])
                else:
                    self.assert_recording_present(code, swept[code])

    def test_stale_row_removal_loses_the_connection(self):
        """A stale-row removal that loses the connection keeps the rows; the listing answers."""
        answer = self.check_stale_row_removal_loses_the_connection()
        self.assertEqual(list(answer.priorities), [0])

    def test_stale_row_removal_loses_the_connection_with_rules(self):
        """With retention rules the listing reads priorities; a lost cleanup does not fail it."""
        answer = self.check_stale_row_removal_loses_the_connection(
            **rules({'defaults.priority': RULE_PRIORITY}))
        self.assertEqual(list(answer.priorities), [RULE_PRIORITY])

    def check_stale_row_removal_loses_the_connection(self, **overrides):
        """List two stale recordings and a healthy one while the cleanup loses the connection."""
        with self.fm_run(**overrides) as fm:
            stale = [self.record(fm, code, 1) for code in ('LOCKED_A', 'LOCKED_B')]
            healthy = self.record(fm, 'HEALTHY_A', 1)
            for path in stale:
                shutil.rmtree(path)
            mark = fm.mark()
            holder = psycopg2.connect(self.url)
            try:
                with holder.cursor() as cur:
                    # Reads go on. The fault manager's DELETE of these rows waits on the lock,
                    # and the killer then drops its connection.
                    cur.execute('SELECT id FROM rosbag_files WHERE fault_code IN %s FOR UPDATE',
                                (('LOCKED_A', 'LOCKED_B'),))
                    with LockWaiterKiller(self.admin_url, self.database) as killer:
                        answer = self.client.list_rosbags()
                    cur.execute('SELECT fault_code, file_path FROM rosbag_files ORDER BY id')
                    kept = cur.fetchall()
            finally:
                holder.rollback()
                holder.close()
            self.assertGreater(killer.killed, 0)
            # A read does not fail because its cleanup lost the connection.
            self.assertTrue(answer.success, answer.error_message)
            self.assertEqual(list(zip(answer.fault_codes, answer.file_paths)),
                             [('HEALTHY_A', healthy)])
            self.assertIsNotNone(
                fm.wait_line(REFUSED_REMOVAL + '.*failed to connect to PostgreSQL', since=mark),
                fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(LISTED, since=mark), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(REFUSED_REMOVAL, since=mark), 1, fm.output()[-3000:])
            self.assertEqual(kept, [('LOCKED_A', stale[0]), ('LOCKED_B', stale[1]),
                                    ('HEALTHY_A', healthy)])
            self.assertEqual(self.stored_rows(), kept)
        return answer

    def test_delete_of_a_cleared_recording(self):
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            bag = self.record(fm, 'PG_DELETE', 1)
            self.assertTrue(self.client.clear('PG_DELETE').success)
            self.assertEqual(self.client.get_fault('PG_DELETE').fault.status, 'CLEARED')
            self.assertEqual(self.stored_rows(), [('PG_DELETE', bag)])
            recording_id = os.path.basename(bag)
            mark = fm.mark()
            deleted = self.client.delete_rosbag(recording_id, ['PG_DELETE'])
            self.assertTrue(deleted.success, deleted.error_message)
            self.assertEqual(deleted.error_code, '')
            self.assertFalse(self.client.get_rosbag('PG_DELETE').success)
            # The worker logs the line once the directory is removed.
            removed = rf'Recording removed: {re.escape(recording_id)} \(DELETE\)'
            self.assertIsNotNone(fm.wait_line(removed, since=mark), fm.output()[-3000:])
            self.assertEqual(self.stored_rows(), [])
            self.assertFalse(os.path.exists(bag), f'{bag} is still on disk')
            self.assertEqual(bag_dirs(self.storage), [])
            again = self.client.delete_rosbag(recording_id, ['PG_DELETE'])
            self.assertFalse(again.success)
            self.assertEqual(again.error_code, 'not_found', again.error_message)
