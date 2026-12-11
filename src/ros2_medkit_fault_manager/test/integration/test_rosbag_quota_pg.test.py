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
    bag_dirs, EVENT_TIMEOUT_SEC, HEALING, MESSAGE_SIZE, RetentionCase, rules,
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
            self.assertEqual(self.stored_rows(), [])
            # The worker logs the line once the directory is removed.
            removed = rf'Recording removed: {re.escape(recording_id)} \(DELETE\)'
            self.assertIsNotNone(fm.wait_line(removed, since=mark), fm.output()[-3000:])
            self.assertFalse(os.path.exists(bag), f'{bag} is still on disk')
            self.assertEqual(bag_dirs(self.storage), [])
            again = self.client.delete_rosbag(recording_id, ['PG_DELETE'])
            self.assertFalse(again.success)
            self.assertEqual(again.error_code, 'not_found', again.error_message)
