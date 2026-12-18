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
A connection lost during the rosbag store transaction, on a real fault_manager_node and PostgreSQL.

A TCP proxy owned by the test sits between the fault manager and the server. It reads the
PostgreSQL protocol 3 messages and cuts the store transaction at a chosen point.
ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
Each test creates its own database on it.
"""

import json
import os
import pathlib
import re
import select
import shutil
import socket
import struct
import sys
import threading
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
import psycopg2

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    EVENT_TIMEOUT_SEC, FLOOR_PASS, MESSAGE_SIZE, MIB, poll, RetentionCase, rules,
)

CAPACITY_ENV = 'ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE'
FLOOR_MB = 64
FREE_REMOVAL = r'Recording removed: (\S+) \(min_free_disk_mb\)'

# The store transaction is the one that sends this statement, as a Parse or a Query message.
STORE_STATEMENT = b'INSERT INTO rosbag_files'
PENDING_INSERT_STATEMENT = b'removal_pending, directory_identity, publication_verified)'
# The transaction that forgets one missing directory's links.
FORGET_STATEMENT = b'DELETE FROM rosbag_files WHERE fault_code = $1 AND file_path = $2'
# The transaction that removes links one by one, as DeleteRosbag does.
LINK_DELETE_STATEMENT = b"UPDATE rosbag_files SET removal_pending = 'pending' WHERE fault_code"
DELETE_REMOVAL = r'Recording removed: {} \(DELETE\)'
IN_DOUBT_WARN = r"Recording '{path}' kept: the commit outcome of its rosbag metadata is unknown"
STALE_CLEANUP_WARN = r"(Stale rows|Failed to remove the stale rows) of recording '"
LISTED = r'ListRosbags returned \d+ rosbags for entity'


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


def _close(sock):
    for call in (lambda: sock.shutdown(socket.SHUT_RDWR), sock.close):
        try:
            call()
        except OSError:
            pass


class _Link:
    """One proxied connection: both sockets and the bytes not yet framed in each direction."""

    def __init__(self, client, server):
        self.client = client
        self.server = server
        self.from_client = bytearray()
        self.from_server = bytearray()
        self.startup_done = False
        self.backend_pid = None
        self.withhold = False

    def close(self):
        _close(self.server)
        _close(self.client)

    def frontend_messages(self):
        """Yield (type, body, raw) of each complete client message; the startup has no type."""
        while True:
            header = 0 if not self.startup_done else 1
            if len(self.from_client) < header + 4:
                return
            length = struct.unpack('!I', self.from_client[header:header + 4])[0]
            if len(self.from_client) < header + length:
                return
            raw = bytes(self.from_client[:header + length])
            del self.from_client[:header + length]
            self.startup_done = True
            yield raw[:header], raw[header + 4:], raw

    def backend_messages(self):
        """Yield (type, body, raw) of each complete server message."""
        while len(self.from_server) >= 5:
            length = struct.unpack('!I', self.from_server[1:5])[0]
            if len(self.from_server) < 1 + length:
                return
            raw = bytes(self.from_server[:1 + length])
            del self.from_server[:1 + length]
            yield raw[:1], raw[5:], raw


class PgCutProxy:
    """
    Forward PostgreSQL connections; once armed, cut the rosbag store transaction.

    The proxy picks the first transaction that sends the armed statement after arm(), then:
    COMMITTED forwards its COMMIT, withholds the server's CommandComplete and closes both sides;
    ABORTED closes the server side instead of forwarding COMMIT, then the client side;
    STATEMENT closes both sides instead of forwarding the statement. Later connections pass.
    """

    COMMITTED = 'committed'
    ABORTED = 'aborted'
    STATEMENT = 'statement'

    def __init__(self, target_host, target_port):
        self._target = (target_host, target_port)
        self._lock = threading.Lock()
        self._mode = None
        self._statement = STORE_STATEMENT
        self._skip_matches = 0
        self._picked = None
        self._links = []
        self.cut = threading.Event()
        self.cut_backend_pid = None
        self._listener = socket.socket()
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(('127.0.0.1', 0))
        self._listener.listen()
        self.port = self._listener.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def arm(self, mode, statement=STORE_STATEMENT, skip_matches=0):
        with self._lock:
            self._mode = mode
            self._statement = statement
            self._skip_matches = skip_matches
            self._picked = None
            self.cut_backend_pid = None
            self.cut.clear()

    def close(self):
        with self._lock:
            links, self._links = self._links, []
        # A shutdown wakes the thread blocked in accept(); a close alone keeps listening.
        _close(self._listener)
        for link in links:
            link.close()

    def _accept(self):
        while True:
            try:
                client, _ = self._listener.accept()
                server = socket.create_connection(self._target)
            except OSError:
                return
            link = _Link(client, server)
            with self._lock:
                self._links.append(link)
            threading.Thread(target=self._serve, args=(link,), daemon=True).start()

    def _serve(self, link):
        """Move whole messages both ways on one thread, so a cut sees both directions in order."""
        try:
            while True:
                readable, _, _ = select.select([link.client, link.server], [], [])
                for sock in readable:
                    data = sock.recv(65536)
                    if not data:
                        return
                    if sock is link.client:
                        link.from_client += data
                        for kind, body, raw in link.frontend_messages():
                            if not self._from_client(link, kind, body, raw):
                                return
                    else:
                        link.from_server += data
                        for kind, body, raw in link.backend_messages():
                            if not self._from_server(link, kind, body, raw):
                                return
        except (OSError, ValueError):
            pass
        finally:
            link.close()

    def _act(self, link):
        """Record the cut connection's backend and end the arming. Caller holds the lock."""
        self.cut_backend_pid = link.backend_pid
        self._mode = None
        self.cut.set()

    def _from_client(self, link, kind, body, raw):
        with self._lock:
            if (self._mode is not None and self._picked is None and kind in (b'P', b'Q')
                    and self._statement in body):
                if self._skip_matches > 0:
                    self._skip_matches -= 1
                else:
                    self._picked = link
                    if self._mode == self.STATEMENT:
                        link.close()
                        self._act(link)
                        return False
            is_commit = kind == b'Q' and body.rstrip(b'\0').strip().upper() == b'COMMIT'
            if self._mode is not None and self._picked is link and is_commit:
                if self._mode == self.ABORTED:
                    _close(link.server)
                    _close(link.client)
                    self._act(link)
                    return False
                link.withhold = True
        link.server.sendall(raw)
        return True

    def _from_server(self, link, kind, body, raw):
        if kind == b'K' and len(body) >= 4:
            link.backend_pid = struct.unpack('!i', body[:4])[0]
        if link.withhold:
            if kind == b'C' and body.startswith(b'COMMIT'):
                with self._lock:
                    link.close()
                    self._act(link)
                return False
            return True
        link.client.sendall(raw)
        return True


class TestRosbagCommitInDoubtPostgres(RetentionCase):

    def test_committed_publication_reply_still_runs_recording_floor(self):
        with self.fm_run() as fm:
            survivor = self.record(fm, 'SURVIVOR', 1)
            older = self.record(fm, 'OLDER', 1)
        survivor_bytes = sum(os.path.getsize(os.path.join(root, name))
                             for root, _, names in os.walk(survivor) for name in names)
        capacity = os.path.join(os.path.dirname(self.db), 'publication_capacity')
        pathlib.Path(capacity).write_text(f'{FLOOR_MB * MIB + 7 * MIB // 4 + survivor_bytes}\n')
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  **rules({'min_free_disk_mb': FLOOR_MB, 'sweep_interval_sec': 86400,
                           'fault_codes.SURVIVOR.priority': 100})}
        with self.fm_run(env_extra={CAPACITY_ENV: capacity}, **params) as fm:
            self.proxy.arm(PgCutProxy.COMMITTED,
                           b'UPDATE rosbag_files SET publication_verified = TRUE')
            mark = fm.mark()
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('NEW').accepted)
            self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC), fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line('awaits metadata publication retry', since=mark),
                                 fm.output()[-3000:])
            verified = self._query('SELECT publication_verified FROM rosbag_files '
                                   "WHERE fault_code = 'NEW'")
            self.assertEqual(verified, [(True,)])
            self.assertTrue(poll(lambda: not self.row_paths('OLDER') and not os.path.exists(older),
                                 timeout=30), fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(FREE_REMOVAL, since=mark), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FREE_REMOVAL, since=mark), 1)
            self.assertIsNotNone(fm.wait_line(FLOOR_PASS, since=mark), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FLOOR_PASS, since=mark), 1, fm.output()[-3000:])
            self.assertEqual(self.row_paths('SURVIVOR'), [survivor])
            self.assertTrue(os.path.isdir(survivor))

    def test_committed_recovery_reply_still_runs_recording_floor(self):
        with self.fm_run() as fm:
            survivor = self.record(fm, 'SURVIVOR', 1)
            older = self.record(fm, 'OLDER', 1)
            fresh = self.record(fm, 'RECOVERED', 1)
        self._execute('UPDATE rosbag_files SET publication_verified = FALSE '
                      "WHERE fault_code = 'RECOVERED'")
        capacity = os.path.join(os.path.dirname(self.db), 'recovery_capacity')
        survivor_bytes = sum(os.path.getsize(os.path.join(root, name))
                             for root, _, names in os.walk(survivor) for name in names)
        pathlib.Path(capacity).write_text(f'{FLOOR_MB * MIB + 7 * MIB // 4 + survivor_bytes}\n')
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  **rules({'min_free_disk_mb': FLOOR_MB, 'sweep_interval_sec': 86400,
                           'fault_codes.SURVIVOR.priority': 100})}
        self.proxy.arm(PgCutProxy.COMMITTED,
                       b'UPDATE rosbag_files SET publication_verified = TRUE')
        with self.fm_run(env_extra={CAPACITY_ENV: capacity}, **params) as fm:
            self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC), fm.output()[-3000:])
            verified = self._query('SELECT publication_verified FROM rosbag_files '
                                   "WHERE fault_code = 'RECOVERED'")
            self.assertEqual(verified, [(True,)])
            self.assertTrue(poll(lambda: not self.row_paths('OLDER') and not os.path.exists(older),
                                 timeout=30), fm.output()[-3000:])
            self.assertEqual(self.row_paths('RECOVERED'), [fresh])
            self.assertIsNotNone(fm.wait_line(FREE_REMOVAL), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FREE_REMOVAL), 1, fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(FLOOR_PASS), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FLOOR_PASS), 1, fm.output()[-3000:])
            self.assertEqual(self.row_paths('SURVIVOR'), [survivor])
            self.assertTrue(os.path.isdir(survivor))

    def setUp(self):
        super().setUp()
        base = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(base, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        self.admin_url = base
        parts = urllib.parse.urlsplit(base)
        if parts.hostname not in ('127.0.0.1', 'localhost', '::1') and not (
                os.environ.get('GITHUB_ACTIONS') == 'true' and parts.hostname == 'postgres'):
            self.skipTest('the SQL-inspecting fault proxy requires a local PostgreSQL server')
        self.database = 'rosbag_doubt_' + uuid.uuid4().hex[:12]
        self._admin('CREATE DATABASE ' + self.database)
        self.addCleanup(self._admin, f'DROP DATABASE IF EXISTS {self.database} WITH (FORCE)')
        self.direct_url = urllib.parse.urlunsplit(parts._replace(path='/' + self.database))
        self.proxy = PgCutProxy(parts.hostname, parts.port or 5432)
        self.addCleanup(self.proxy.close)
        # No SSL or GSS negotiation: the proxy reads plain protocol 3.
        netloc = f'{parts.username}:{parts.password}@127.0.0.1:{self.proxy.port}'
        self.url = urllib.parse.urlunsplit(parts._replace(
            netloc=netloc, path='/' + self.database, query='sslmode=disable&gssencmode=disable'))

    def _admin(self, statement):
        conn = psycopg2.connect(self.admin_url)
        try:
            conn.autocommit = True
            with conn.cursor() as cur:
                cur.execute(statement)
        finally:
            conn.close()

    def _query(self, statement, *args):
        conn = psycopg2.connect(self.direct_url)
        try:
            with conn.cursor() as cur:
                cur.execute(statement, args)
                return cur.fetchall()
        finally:
            conn.close()

    def _execute(self, statement):
        conn = psycopg2.connect(self.direct_url)
        try:
            conn.autocommit = True
            with conn.cursor() as cur:
                cur.execute(statement)
        finally:
            conn.close()

    def storage_params(self):
        return {'storage_type': 'postgres', 'database_url': self.url}

    def stored_rows(self):
        return self._query('SELECT fault_code, file_path FROM rosbag_files ORDER BY id')

    def store(self, fm, code):
        """Confirm `code` over 1 MiB of payload and return (bag path, mark) of its store."""
        mark = fm.mark()
        self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
        self.assertTrue(self.client.report(code).accepted)
        # Any outcome line of the store, so a wrong outcome fails on its assertion, not a timeout.
        bag = rf'(\S*fault_{code}_\d+)'
        outcome = fm.wait_line(
            rf"Bag file created: {bag}|Recording '{bag}' kept: |"
            rf"Failed to store rosbag metadata for '{bag}'", since=mark)
        self.assertIsNotNone(outcome, f'no store outcome for {code}:\n' + fm.output()[-3000:])
        return next(group for group in outcome.groups() if group), mark

    def cut_store(self, fm, code, mode):
        """Arm the proxy, store a recording of `code`, and return (bag path, mark)."""
        self.proxy.arm(mode)
        stored = self.store(fm, code)
        self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC), 'the proxy never cut the store:\n'
                        + fm.output()[-3000:])
        return stored

    def check_recovers(self, fm, code):
        """Check that the next fault's recording is stored normally after the reconnect."""
        self.assertTrue(poll(lambda: self.client.get_fault(code).success),
                        'the fault manager never reached the server again')
        path = self.record(fm, 'DOUBT_NEXT', 1)
        self.assertIn(('DOUBT_NEXT', path), self.stored_rows())

    def check_kept_once(self, fm, path, mark):
        """Check that one WARN names the kept recording and that it never counted as created."""
        self.assertTrue(os.path.isdir(path), f'{path} was removed:\n' + fm.output()[-3000:])
        escaped = re.escape(path)
        self.assertEqual(fm.count_lines(IN_DOUBT_WARN.format(path=escaped), since=mark), 1,
                         fm.output()[-3000:])
        self.assertEqual(fm.count_lines(rf'\[WARN\].*{escaped}', since=mark), 1,
                         fm.output()[-3000:])
        self.assertEqual(fm.count_lines(rf'Bag file created: {escaped}', since=mark), 0,
                         fm.output()[-3000:])

    def check_uncertain_partial_recovers(self, mode, read_only_root=False):
        """Cut the pending insert of a real partial bag, then restart on the same PostgreSQL DB."""
        with self.fm_run(without_permission_override=True,
                         **{'snapshots.rosbag.duration_after_sec': 1.0}) as fm:
            mark = fm.mark()
            self.client.publish_bytes(2, MESSAGE_SIZE)
            self.assertTrue(self.client.report('PARTIAL_PENDING').accepted)
            self.assertIsNotNone(fm.wait_line(
                r'Recording [\d.]+s more after fault confirmation', since=mark),
                                 fm.output()[-3000:])
            bags = [name for name in os.listdir(self.storage) if 'fault_PARTIAL_PENDING_' in name]
            self.assertEqual(len(bags), 1, bags)
            path = os.path.join(self.storage, bags[0])
            child = os.path.join(path, 'held')
            os.mkdir(child)
            with open(os.path.join(child, 'data'), 'wb') as stream:
                stream.write(b'keep')
            os.chmod(child, 0)
            self.addCleanup(lambda: os.chmod(child, 0o755) if os.path.isdir(child) else None)
            if read_only_root:
                os.chmod(self.storage, 0o555)
                self.addCleanup(lambda: os.chmod(self.storage, 0o755)
                                if os.path.isdir(self.storage) else None)
            self.proxy.arm(mode, PENDING_INSERT_STATEMENT)
            self.assertIsNotNone(fm.wait_line(
                'cannot be measured and is staged for removal', since=mark),
                                 fm.output()[-3000:])
            self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC), fm.output()[-3000:])
            outcome_line = ('Partial recording .* awaits durable removal' if read_only_root else
                            'pending-removal commit outcome is unknown')
            self.assertIsNotNone(fm.wait_line(outcome_line, since=mark), fm.output()[-3000:])
            if read_only_root:
                fallback = pathlib.Path('/var/tmp') / f'.ros2_medkit_unstored_{os.geteuid()}'
                markers = []
                for entry in fallback.glob('*.ros2_medkit_unstored'):
                    try:
                        contents = entry.read_text().removesuffix('E')
                        if json.loads(contents).get('file_path') == path:
                            markers.append(entry)
                    except (OSError, ValueError):
                        continue
                self.assertEqual(len(markers), 1, fm.output()[-3000:])
                os.chmod(self.storage, 0o755)
            else:
                self.assertTrue(os.path.isfile(path + '.ros2_medkit_unstored'),
                                fm.output()[-3000:])
        os.chmod(child, 0o755)
        with self.fm_run() as fm:
            self.assertTrue(
                poll(lambda: not os.path.exists(path) and not self._query(
                    'SELECT file_path FROM rosbag_files WHERE file_path = %s', path)),
                fm.output()[-3000:])
            self.assertEqual(self._query(
                'SELECT file_path FROM rosbag_files WHERE file_path = %s', path), [])
            self.assertFalse(os.path.exists(path + '.ros2_medkit_unstored'))
            if read_only_root:
                self.assertFalse(markers[0].exists())

    def test_partial_pending_commit_cut_after_commit_recovers_on_restart(self):
        self.check_uncertain_partial_recovers(PgCutProxy.COMMITTED)

    def test_partial_pending_commit_cut_before_commit_recovers_on_restart(self):
        self.check_uncertain_partial_recovers(PgCutProxy.ABORTED)

    def test_partial_pending_cut_on_read_only_volume_uses_fallback_journal(self):
        self.check_uncertain_partial_recovers(PgCutProxy.ABORTED, read_only_root=True)

    def test_commit_cut_after_the_server_committed_keeps_the_recording(self):
        with self.fm_run() as fm:
            path, mark = self.cut_store(fm, 'DOUBT_COMMITTED', PgCutProxy.COMMITTED)
            self.assertTrue(os.path.isdir(path), f'{path} was removed:\n' + fm.output()[-3000:])
            self.assertIsNone(fm.proc.poll(), 'the fault manager exited')
            self.assertIn(('DOUBT_COMMITTED', path), self.stored_rows())
            self.check_recovers(fm, 'DOUBT_COMMITTED')
            self.assertTrue(self.client.get_rosbag('DOUBT_COMMITTED').success)
            # Checked after the next store: a line for the cut store would have come before it.
            self.check_kept_once(fm, path, mark)

    def test_commit_cut_before_the_server_got_it_keeps_the_recording(self):
        with self.fm_run() as fm:
            path, mark = self.cut_store(fm, 'DOUBT_ABORTED', PgCutProxy.ABORTED)
            self.assertTrue(os.path.isdir(path), f'{path} was removed:\n' + fm.output()[-3000:])
            self.assertIsNone(fm.proc.poll(), 'the fault manager exited')
            pid = self.proxy.cut_backend_pid
            self.assertIsNotNone(pid, 'the proxy saw no backend key data')
            # The open transaction ends with its backend.
            backend = 'SELECT 1 FROM pg_stat_activity WHERE pid = %s'
            self.assertTrue(poll(lambda: not self._query(backend, pid)),
                            f'backend {pid} of the cut connection never ended')
            self.assertEqual(
                self._query('SELECT fault_code FROM rosbag_files WHERE file_path = %s', path), [])
            self.check_recovers(fm, 'DOUBT_ABORTED')
            self.check_kept_once(fm, path, mark)

    def test_statement_failure_before_commit_is_retried(self):
        with self.fm_run() as fm:
            path, mark = self.cut_store(fm, 'DOUBT_RETRIED', PgCutProxy.STATEMENT)
            self.assertTrue(os.path.isdir(path), f'{path} was removed:\n' + fm.output()[-3000:])
            retried = r'apply_rosbag_changes lost the connection .*; retrying transaction 1/'
            self.assertEqual(fm.count_lines(retried, since=mark), 1, fm.output()[-3000:])
            self.assertIn(('DOUBT_RETRIED', path), self.stored_rows())
            created = rf'Bag file created: {re.escape(path)}'
            self.assertEqual(fm.count_lines(created, since=mark), 1, fm.output()[-3000:])
            self.check_recovers(fm, 'DOUBT_RETRIED')
            self.assertEqual(fm.count_lines(r'kept: the commit outcome', since=mark), 0,
                             fm.output()[-3000:])

    def reject_rows_of(self, code):
        """Make the server reject every rosbag row of `code` with an error, until cleanup."""
        self._execute(
            'CREATE FUNCTION reject_rosbag_row() RETURNS trigger LANGUAGE plpgsql AS '
            "$$ BEGIN RAISE EXCEPTION 'rosbag row rejected by the test'; END $$")
        self._execute(
            'CREATE TRIGGER reject_rosbag_row BEFORE INSERT ON rosbag_files FOR EACH ROW '
            f"WHEN (NEW.fault_code = '{code}') EXECUTE FUNCTION reject_rosbag_row()")
        self.addCleanup(self._execute, 'DROP FUNCTION IF EXISTS reject_rosbag_row() CASCADE')

    def test_known_statement_failure_discards_the_recording(self):
        with self.fm_run() as fm:
            self.reject_rows_of('KNOWN_FAILURE')
            path, mark = self.store(fm, 'KNOWN_FAILURE')
            self.assertFalse(os.path.exists(path), f'{path} was kept:\n' + fm.output()[-3000:])
            # The server's message spans lines, so the WARN's start and end are matched apart.
            failed = (rf"Failed to store rosbag metadata for '{re.escape(path)}' "
                      r'\(.*rosbag row rejected by the test')
            self.assertEqual(fm.count_lines(failed, since=mark), 1, fm.output()[-3000:])
            discarded = r'; discarded the bag, nothing could reference it'
            self.assertEqual(fm.count_lines(discarded, since=mark), 1, fm.output()[-3000:])
            self.assertEqual(self.rows_of(path), [])
            self.assertIsNone(fm.proc.poll(), 'the fault manager exited')
            self.check_recovers(fm, 'KNOWN_FAILURE')
            # Checked after the next store: a line for the failed store would have come before it.
            self.assertEqual(fm.count_lines(r'kept: the commit outcome', since=mark), 0,
                             fm.output()[-3000:])

    def arm_forget(self, fm, code, mode):
        """Store a recording of `code`, remove its directory and arm the proxy on its forget."""
        path = self.record(fm, code, 1)
        shutil.rmtree(path)
        self.proxy.arm(mode, FORGET_STATEMENT)
        return path, fm.mark()

    def rows_of(self, path):
        return self._query('SELECT fault_code FROM rosbag_files WHERE file_path = %s', path)

    def answer(self, fm, call):
        """Return the answer of a service call, or fail with the fault manager's output."""
        try:
            return call()
        except AssertionError as error:
            self.fail(f'{error}:\n' + fm.output()[-3000:])

    def check_up_after_forget(self, fm, code, mark):
        """Check that the cut forget logged one WARN and that the fault manager still answers."""
        self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC), 'the proxy never cut the forget')
        warn = r'\[WARN\].*the commit outcome is unknown'
        self.assertIsNotNone(fm.wait_line(warn, since=mark), fm.output()[-3000:])
        self.assertTrue(poll(lambda: self.answer(fm, lambda: self.client.get_fault(code)).success),
                        'the fault manager never reached the server again')
        self.assertIsNone(fm.proc.poll(), 'the fault manager exited')
        self.assertEqual(fm.count_lines(warn, since=mark), 1, fm.output()[-3000:])

    def test_get_rosbag_forget_cut_at_commit_keeps_the_node_up(self):
        with self.fm_run() as fm:
            path, mark = self.arm_forget(fm, 'FORGET_GET', PgCutProxy.COMMITTED)
            served = self.answer(fm, lambda: self.client.get_rosbag('FORGET_GET'))
            self.assertFalse(served.success)
            self.assertEqual(served.error_message, 'Rosbag file not found on disk: ' + path)
            self.check_up_after_forget(fm, 'FORGET_GET', mark)
            self.assertEqual(self.rows_of(path), [])

    def test_list_rosbags_forget_cut_at_commit_keeps_the_node_up(self):
        with self.fm_run() as fm:
            # Listed after FORGET_LIST, which is newer: its forget comes second.
            older = self.record(fm, 'FORGET_OLDER', 1)
            shutil.rmtree(older)
            path, mark = self.arm_forget(fm, 'FORGET_LIST', PgCutProxy.ABORTED)
            listed = self.answer(fm, self.client.list_rosbags)
            # A read does not fail for its cleanup: the stale entries are left out.
            self.assertTrue(listed.success, listed.error_message)
            self.assertNotIn(path, listed.file_paths)
            self.assertEqual(list(listed.fault_codes), [])
            in_doubt = (f"Stale rows of recording '{os.path.basename(path)}' may still be "
                        'stored; the remaining stale rows wait for the next lookup: ')
            self.assertIsNotNone(fm.wait_line(re.escape(in_doubt), since=mark),
                                 fm.output()[-3000:])
            # After the removal in doubt the listing tried no other.
            self.assertIsNotNone(fm.wait_line(LISTED, since=mark), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(STALE_CLEANUP_WARN, since=mark), 1,
                             fm.output()[-3000:])
            self.assertEqual(self.rows_of(older), [('FORGET_OLDER',)])
            self.check_up_after_forget(fm, 'FORGET_LIST', mark)
            # The cut forget was never committed; the next request removes the rows.
            pid = self.proxy.cut_backend_pid
            backend = 'SELECT 1 FROM pg_stat_activity WHERE pid = %s'
            self.assertTrue(poll(lambda: not self._query(backend, pid)),
                            f'backend {pid} of the cut connection never ended')
            self.assertEqual(self.rows_of(path), [('FORGET_LIST',)])
            self.assertTrue(self.answer(fm, self.client.list_rosbags).success)
            self.assertEqual(self.rows_of(path), [])
            self.assertEqual(self.rows_of(older), [])

    def check_list_serves_healthy_after_uncertain_forget(self, mode):
        with self.fm_run() as fm:
            healthy = self.record(fm, 'HEALTHY', 1)
            stale, mark = self.arm_forget(fm, 'STALE', mode)
            listed = self.answer(fm, lambda: self.client.list_rosbags(all_recordings=True))
            self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC))
            self.assertTrue(listed.success, listed.error_message)
            self.assertEqual(list(listed.file_paths), [healthy])
            self.assertEqual(list(listed.fault_codes), ['HEALTHY'])
            self.check_up_after_forget(fm, 'STALE', mark)
            self.assertEqual(self.rows_of(healthy), [('HEALTHY',)])
            expected = [] if mode == PgCutProxy.COMMITTED else [('STALE',)]
            self.assertEqual(self.rows_of(stale), expected)

    def test_list_serves_healthy_after_committed_uncertain_forget(self):
        self.check_list_serves_healthy_after_uncertain_forget(PgCutProxy.COMMITTED)

    def test_list_serves_healthy_after_aborted_uncertain_forget(self):
        self.check_list_serves_healthy_after_uncertain_forget(PgCutProxy.ABORTED)

    def test_list_serves_healthy_after_one_cleanup_then_uncertain_forget(self):
        with self.fm_run() as fm:
            healthy = self.record(fm, 'HEALTHY_AFTER_TWO_STALE', 1)
            later = self.record(fm, 'SECOND_STALE', 1)
            first = self.record(fm, 'FIRST_STALE', 1)
            shutil.rmtree(first)
            shutil.rmtree(later)
            self.proxy.arm(PgCutProxy.ABORTED, FORGET_STATEMENT, skip_matches=1)
            mark = fm.mark()
            listed = self.answer(fm, lambda: self.client.list_rosbags(all_recordings=True))
            self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC))
            self.assertTrue(listed.success, listed.error_message + '\n' + fm.output()[-3000:])
            self.assertEqual(list(listed.file_paths), [healthy])
            self.assertEqual(list(listed.fault_codes), ['HEALTHY_AFTER_TWO_STALE'])
            self.assertEqual(self.rows_of(first), [])
            self.assertEqual(self.rows_of(later), [('SECOND_STALE',)])
            self.assertEqual(fm.count_lines(STALE_CLEANUP_WARN, since=mark), 1,
                             fm.output()[-3000:])

    def record_cleared(self, fm, code):
        """Record `code`, clear it, and return the bag path of the recording it alone links."""
        path = self.record(fm, code, 1)
        self.assertTrue(self.client.clear(code).success)
        self.assertEqual(self.client.get_fault(code).fault.status, 'CLEARED')
        self.assertEqual(self.rows_of(path), [(code,)])
        return path

    def test_delete_cut_at_commit_keeps_a_charged_retry(self):
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            path = self.record_cleared(fm, 'DOUBT_DELETE')
            other = self.record_cleared(fm, 'DOUBT_DELETE_OTHER')
            self.proxy.arm(PgCutProxy.COMMITTED, LINK_DELETE_STATEMENT)
            mark = fm.mark()
            answer = self.answer(fm, lambda: self.client.delete_rosbag(
                os.path.basename(path), ['DOUBT_DELETE']))
            self.assertTrue(self.proxy.cut.wait(EVENT_TIMEOUT_SEC),
                            'the proxy never cut the delete')
            self.assertFalse(answer.success)
            self.assertEqual(answer.error_code, 'storage_unavailable', answer.error_message)
            self.assertIn('the commit outcome is unknown', answer.error_message)
            self.assertIsNone(fm.proc.poll(), 'the fault manager exited')
            # The server committed the pending transition, but no worker job
            # was dispatched after the uncertain reply. Keep the charge and
            # hide the bag until startup retries its original directory.
            self.assertEqual(self.rows_of(path), [('DOUBT_DELETE',)])
            self.assertFalse(self.answer(
                fm, lambda: self.client.get_rosbag('DOUBT_DELETE')).success)
            self.assertTrue(poll(lambda: self.answer(
                fm, lambda: self.client.get_fault('DOUBT_DELETE')).success),
                'the fault manager never reached the server again')
            # A later removal runs on the same worker, after anything the cut delete queued.
            deleted = self.answer(fm, lambda: self.client.delete_rosbag(
                os.path.basename(other), ['DOUBT_DELETE_OTHER']))
            self.assertTrue(deleted.success, deleted.error_message)
            self.assertIsNotNone(
                fm.wait_line(DELETE_REMOVAL.format(re.escape(os.path.basename(other))),
                             since=mark), fm.output()[-3000:])
            self.assertTrue(os.path.isdir(path), f'{path} was removed:\n' + fm.output()[-3000:])
            self.assertEqual(
                fm.count_lines(DELETE_REMOVAL.format(re.escape(os.path.basename(path))),
                               since=mark), 0, fm.output()[-3000:])
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            self.assertTrue(poll(lambda: self.rows_of(path) == [] and not os.path.exists(path)),
                            fm.output()[-3000:])
