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
A heal whose PostgreSQL connection is cut, against a real fault_manager_node.

A TCP proxy owned by the test sits between the fault manager and the server. Armed, it cuts every
connection at one statement and refuses new ones until the test opens it again.

ROS2_MEDKIT_TEST_PG_CONN names the server, as `postgresql://user:password@host:port/database`.
The test runs in its own database.
"""

import os
import pathlib
import sys
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
import psycopg2
import rclpy

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

# pg_cut_proxy and rosbag_fm_harness are importable only after the sys.path line above.
from pg_cut_proxy import CommitCutProxy, CUT_AT_STATEMENT, CUT_NEXT_STATEMENT  # noqa: E402, I100
from rosbag_fm_harness import (  # noqa: E402
    EVENT_TIMEOUT_SEC, HEAL_CLEANUP, HEALING, poll, RetentionCase, rules,
)

CODE = 'LOST_READ'
PASSED_UPDATE = b'UPDATE faults SET last_passed_ns'
# Only FaultStorage reads of one fault end their column list so.
FAULT_READ = b'confirmed_at_ns FROM faults WHERE fault_code'
HEAL_FAILED = r"Heal cleanup of the recordings of fault '{}' failed: (.*)"


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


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

    def stored_status(self):
        """Return the status of CODE as the server holds it, read past the proxy."""
        conn = psycopg2.connect(self.direct_url)
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status FROM faults WHERE fault_code = %s', (CODE,))
                row = cur.fetchone()
                return row[0] if row else None
        finally:
            conn.close()

    def test_heal_deletes_after_the_read_in_its_transaction_lost_the_connection(self):
        """
        A heal loses its read in the transaction: on_healed: delete runs when storage answers.

        Nothing commits while the proxy refuses connections, and the writer sends the report again.
        """
        self.proxy.accept_connections()
        with self.fm_run(**HEALING, **rules({'defaults.on_healed': 'delete'})) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, CODE, 0.25)
            mark = fm.mark()
            self.proxy.arm(PASSED_UPDATE, CUT_AT_STATEMENT, at=FAULT_READ)
            report = self.client.report_passed_async(CODE)
            self.assertTrue(poll(self.proxy.cut.is_set),
                            'the proxy never cut the read in the report transaction')
            self.assertFalse(report.done(), 'a report whose transaction was cut was answered')
            self.assertEqual(self.stored_status(), 'CONFIRMED',
                             'the heal committed before its read')
            self.assertEqual(self.row_paths(CODE), [path])
            self.proxy.accept_connections()
            rclpy.spin_until_future_complete(self.client.node, report,
                                             timeout_sec=EVENT_TIMEOUT_SEC)
            self.assertTrue(report.done(), 'the report got no answer after the server came back')
            self.assertTrue(report.result().accepted, 'the report written again was refused')
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format(CODE), since=mark),
                                 f'{CODE} keeps its row {self.stored_rows()}:\n'
                                 + fm.output()[-3000:])
            self.assertEqual(self.read_status(), 'HEALED')
            self.assertEqual(self.row_paths(CODE), [])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')

    def test_cut_after_the_heal_commit_keeps_until_the_next_heal(self):
        """
        A connection lost right after a heal commits keeps the recording until the next heal.

        The heal decides with the severity its transaction read, so the call that fails is the
        removal's read of the rows. Nothing retries the removal. A max_bags of 2 keeps the first
        recording when the second is stored.
        """
        self.proxy.accept_connections()
        heal_rules = rules({'defaults.on_healed': 'delete', f'fault_codes.{CODE}.max_bags': 2})
        with self.fm_run(**HEALING, **heal_rules) as fm:
            self.assert_rules_valid(fm)
            first = self.record(fm, CODE, 0.25)
            mark = fm.mark()
            self.proxy.arm(PASSED_UPDATE, CUT_NEXT_STATEMENT)
            self.assertTrue(self.client.report_passed(CODE).accepted)
            failed = fm.wait_line(HEAL_FAILED.format(CODE), since=mark)
            self.assertIsNotNone(failed, fm.output()[-3000:])
            self.assertIn('get_rosbag_files', failed.group(1))
            self.proxy.accept_connections()
            self.assertTrue(poll(lambda: self.read_status() == 'HEALED'), fm.output()[-3000:])
            self.assertEqual(self.row_paths(CODE), [first])
            self.assertTrue(os.path.isdir(first), f'{first} was removed')

            second = self.record(fm, CODE, 0.25)
            again = fm.mark()
            self.assertTrue(self.client.report_passed(CODE).accepted)
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format(CODE), since=again),
                                 f'{CODE} keeps its rows {self.stored_rows()}:\n'
                                 + fm.output()[-3000:])
            self.assertEqual(self.row_paths(CODE), [])
            for path in (first, second):
                self.assertFalse(os.path.exists(path), f'{path} is still on disk')
