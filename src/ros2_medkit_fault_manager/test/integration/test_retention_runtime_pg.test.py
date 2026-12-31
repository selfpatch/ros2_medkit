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
A retention change the fault manager cannot apply while its PostgreSQL server is unreachable.

A TCP proxy owned by the test sits between the fault manager and the server. One test records three
recordings of one fault, closes the proxy and, in one atomic request, lowers the fault's max_bags
and sets a max age: the change is accepted, its age sweep logs its own WARN, the change logs one
summary WARN, and nothing is removed. Once the proxy is open again, the same values set again apply
the cap. Another raises max_bags while the proxy is closed, records past the old cap and sets the
old value back: the cap applies. ROS2_MEDKIT_TEST_PG_CONN names the server, as
`postgresql://user:password@host:port/database`; each test creates its own database.
"""

import os
import pathlib
import re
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
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import poll, RetentionCase, rules  # noqa: E402

CAP_KEY = 'snapshots.rosbag.retention.fault_codes.CAPPED.max_bags'
AGE_KEY = 'snapshots.rosbag.retention.fault_codes.CAPPED.max_age_sec.cleared'
# A changed max age runs the age sweep. CAPPED is active then: its cleared max age removes nothing.
CHANGE = {CAP_KEY: 2, AGE_KEY: 86400}
NOT_APPLIED = r'\[WARN\].*Rosbag retention change not applied: (.*?) failed'
SWEEP_WARN = r'\[WARN\].*Rosbag age sweep could not read the storage'
APPLIED = r'\[INFO\].*Rosbag retention change applied'
CAP_REMOVAL = r'Recording removed: (\S+) \(its max_bags\)'


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TcpProxy:
    """Forward connections while open; while closed, refuse new ones and cut the open ones."""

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


class TestRetentionRuntimePostgres(RetentionCase):

    def setUp(self):
        super().setUp()
        base = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(base, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        self.database = 'retention_runtime_' + uuid.uuid4().hex[:12]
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

    def set_change(self, change=None):
        """Set `change`, CHANGE by default, in one request: one change job applies every value."""
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter(name=key, value=ParameterValue(type=ParameterType.PARAMETER_INTEGER,
                                                     integer_value=value))
            for key, value in (change or CHANGE).items()]
        result = self.client.call_node_service(SetParametersAtomically,
                                               'set_parameters_atomically', request).result
        self.assertTrue(result.successful, result.reason)

    def wait_storage_back(self):
        """Open the proxy; return once a listing answers, after the storage's backoff."""
        self.proxy.accept_connections()
        self.assertTrue(poll(lambda: self.client.list_rosbags(all_recordings=True).success,
                             interval=0.5), 'the storage never came back')

    def test_failed_apply_leaves_nothing_applied(self):
        """max_bags 2 -> 5 fails; 5 recordings stored under the live cap; back to 2 trims to 2."""
        self.proxy.accept_connections()
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.CAPPED.max_bags': 2})}) as fm:
            self.assert_rules_valid(fm)
            self.proxy.refuse_connections()
            mark = fm.mark()
            self.set_change({CAP_KEY: 5})
            self.assertIsNotNone(fm.wait_line(NOT_APPLIED, since=mark), fm.output()[-3000:])
            self.wait_storage_back()
            paths = self.record_cycle(fm, 'CAPPED', 5)
            self.assertEqual(sorted(self.stored_rows()),
                             sorted(('CAPPED', path) for path in paths))

            mark = fm.mark()
            self.set_change({CAP_KEY: 2})
            self.assertIsNotNone(fm.wait_line(APPLIED, since=mark), fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()),
                             sorted(('CAPPED', path) for path in paths[3:]))
            for path in paths[:3]:
                self.assertTrue(poll(lambda p=path: not os.path.exists(p)), f'{path} is on disk')

    def test_failed_apply_changes_nothing_and_the_same_value_applies(self):
        self.proxy.accept_connections()
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.CAPPED.max_bags': 4,
                                     'fault_codes.CAPPED.max_age_sec.cleared': 0})}) as fm:
            self.assert_rules_valid(fm)
            paths = self.record_cycle(fm, 'CAPPED', 3)
            stored = sorted(self.stored_rows())
            self.assertEqual(stored, sorted(('CAPPED', path) for path in paths))

            self.proxy.refuse_connections()
            mark = fm.mark()
            self.set_change()
            failed, at = fm.wait_line_at(NOT_APPLIED, since=mark)
            self.assertIsNotNone(failed, fm.output()[-3000:])
            self.assertEqual(failed.group(1), 'caps, status actions, sweep', failed.string)
            # The sweep logs its own WARN, the change one summary WARN. The storage logs its
            # reconnection WARNs under its own logger.
            warnings = [line for line in fm.lines_between(mark, at + 1)
                        if line.startswith('[WARN]') and '[fault_manager]:' in line]
            self.assertEqual(len(warnings), 2, warnings)
            self.assertTrue(re.search(SWEEP_WARN, warnings[0]), warnings)
            self.assertEqual(fm.count_lines(NOT_APPLIED, since=mark), 1, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(APPLIED, since=mark), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(CAP_REMOVAL, since=mark), 0, fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()), stored)
            for path in paths:
                self.assertTrue(os.path.isdir(path), path)

            self.proxy.accept_connections()
            # The storage connects again after its backoff; the listing answers once it has.
            self.assertTrue(poll(lambda: self.client.list_rosbags(all_recordings=True).success,
                                 interval=0.5), 'the storage never came back')
            mark = fm.mark()
            self.set_change()
            removed, at = fm.wait_line_at(CAP_REMOVAL, since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(paths[0]))
            self.assertIsNotNone(fm.wait_line(APPLIED, since=at), fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()),
                             sorted(('CAPPED', path) for path in paths[1:]))
            self.assertFalse(os.path.exists(paths[0]), paths[0])
