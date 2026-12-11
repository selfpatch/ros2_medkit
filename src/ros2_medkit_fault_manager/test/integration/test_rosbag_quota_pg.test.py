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
import shutil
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

from rosbag_fm_harness import bag_dirs, RetentionCase, rules  # noqa: E402

REFUSED_REMOVAL = r"Failed to remove the stale rows of recording '([^']+)'"
LISTED = r'ListRosbags returned \d+ rosbags for entity'
POLL_SEC = 0.05
RULE_PRIORITY = 42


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

    def test_clear_removes_the_row_and_the_directory(self):
        with self.fm_run() as fm:
            bag = self.record(fm, 'PG_A', 1)
            self.assert_recording_present('PG_A', bag)
            mark = fm.mark()
            self.assertTrue(self.client.clear('PG_A').success)
            self.assertEqual(self.stored_rows(), [])
            # The line is logged once the directory is removed.
            self.assertIsNotNone(
                fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'PG_A'", since=mark),
                fm.output()[-3000:])
            self.assert_recording_gone('PG_A', bag)
            self.assertEqual(bag_dirs(self.storage), [])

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
