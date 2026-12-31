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
A heal whose read back loses the PostgreSQL connection, against a real fault_manager_node.

A TCP proxy owned by the test sits between the fault manager and the server. Once armed it lets
the PASSED report's transaction commit, then cuts every connection on the next statement and
refuses new ones until the test opens it again.

ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
The test runs in its own database.
"""

import os
import pathlib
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

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import HEAL_CLEANUP, HEALING, RetentionCase, rules  # noqa: E402

CODE = 'LOST_READ'
REREAD_LOST = r'get_fault lost the connection'
STORED_UNREAD = r"ReportFault of '" + CODE + r"' is stored, its read failed"
PASSED_UPDATE = b'UPDATE faults SET last_passed_ns'
COMMIT = b'COMMIT'


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class CommitCutProxy:
    """Forward to a server; once armed, cut every connection after the next PASSED commits."""

    def __init__(self, target_host, target_port):
        self._target = (target_host, target_port)
        self._lock = threading.Lock()
        self._listener = None
        self._sockets = []
        self._stage = None
        self.cut = threading.Event()
        probe = socket.socket()
        probe.bind(('127.0.0.1', 0))
        self.port = probe.getsockname()[1]
        probe.close()

    def arm(self):
        with self._lock:
            self._stage = 'update'
            self.cut.clear()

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
            threading.Thread(target=self._pipe, args=(client, upstream, True), daemon=True).start()
            threading.Thread(target=self._pipe, args=(upstream, client, False),
                             daemon=True).start()

    def _client_data(self, data):
        """Advance the armed stages on client data; True when this data must be cut."""
        with self._lock:
            if self._stage == 'update' and PASSED_UPDATE in data:
                self._stage = 'commit'
            elif self._stage == 'commit' and COMMIT in data:
                self._stage = 'next'
            elif self._stage == 'next':
                self._stage = None
                return True
        return False

    def _pipe(self, source, sink, from_client):
        try:
            while True:
                data = source.recv(65536)
                if not data:
                    break
                if from_client and self._client_data(data):
                    self.refuse_connections()
                    self.cut.set()
                    return
                sink.sendall(data)
        except OSError:
            pass
        for sock in (source, sink):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class TestHealRereadLostPostgres(RetentionCase):

    def setUp(self):
        super().setUp()
        base = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(base, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        self.database = 'heal_reread_' + uuid.uuid4().hex[:12]
        self._admin(base, 'CREATE DATABASE ' + self.database)
        self.addCleanup(self._admin, base, f'DROP DATABASE IF EXISTS {self.database} WITH (FORCE)')
        parts = urllib.parse.urlsplit(base)
        self.direct_url = urllib.parse.urlunsplit(parts._replace(path='/' + self.database))
        self.proxy = CommitCutProxy(parts.hostname, parts.port or 5432)
        self.addCleanup(self.proxy.refuse_connections)
        netloc = f'{parts.username}:{parts.password}@127.0.0.1:{self.proxy.port}'
        self.url = urllib.parse.urlunsplit(parts._replace(netloc=netloc, path='/' + self.database))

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
        conn = psycopg2.connect(self.direct_url)
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT fault_code, file_path FROM rosbag_files ORDER BY id')
                return cur.fetchall()
        finally:
            conn.close()

    def read_status(self):
        answer = self.client.get_fault(CODE)
        return answer.fault.status if answer.success else None

    def test_heal_deletes_after_the_read_back_lost_the_connection(self):
        """
        A PASSED commits HEALED, its read back fails: on_healed: delete runs when storage answers.

        The test sends no other report: the queued heal is announced without one.
        """
        self.proxy.accept_connections()
        with self.fm_run(**HEALING, **rules({'defaults.on_healed': 'delete'})) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, CODE, 0.25)
            mark = fm.mark()
            self.proxy.arm()
            self.assertTrue(self.client.report_passed(CODE).accepted)
            self.assertTrue(self.proxy.cut.is_set(), 'the proxy never cut a connection')
            self.assertIsNotNone(fm.wait_line(REREAD_LOST, since=mark), fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(STORED_UNREAD, since=mark), fm.output()[-3000:])
            self.proxy.accept_connections()
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format(CODE), since=mark),
                                 f'{CODE} keeps its row {self.stored_rows()}:\n'
                                 + fm.output()[-3000:])
            self.assertEqual(self.read_status(), 'HEALED')
            self.assertEqual(self.row_paths(CODE), [])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')
