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
DeleteRosbag while a report of the linked fault waits, against a real fault_manager_node.

The test holds the row of the linked fault in PostgreSQL, so the report's write fails on the lock
and waits in the writer for its retry while the delete runs.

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

from rosbag_fm_harness import (  # noqa: E402
    EVENT_TIMEOUT_SEC, RetentionCase, SEVERITY_CRITICAL,
)

CODE = 'LINKED'
REPORT_WAITS = r'Fault storage unavailable, \d+ report\(s\) wait and are retried'


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagDeletePostgres(RetentionCase):

    def setUp(self):
        super().setUp()
        base = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(base, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        self.admin_url = base
        self.database = 'rosbag_delete_' + uuid.uuid4().hex[:12]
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

    def stored_status(self):
        """Return the status of CODE as the server holds it."""
        conn = psycopg2.connect(self.url)
        try:
            with conn.cursor() as cur:
                cur.execute('SELECT status FROM faults WHERE fault_code = %s', (CODE,))
                row = cur.fetchone()
                return row[0] if row else None
        finally:
            conn.close()

    def answered(self, future):
        rclpy.spin_until_future_complete(self.client.node, future, timeout_sec=EVENT_TIMEOUT_SEC)
        self.assertTrue(future.done(), 'a request got no answer')
        return future.result()

    def test_delete_refused_while_a_report_of_its_fault_waits(self):
        """
        The recording of a CLEARED fault is not deleted while a report of that fault waits.

        The report confirms the fault again once the test releases the row.
        """
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            bag = self.record(fm, CODE, 0.25)
            self.assertTrue(self.client.clear(CODE).success)
            recording_id = os.path.basename(bag)
            mark = fm.mark()
            holder = psycopg2.connect(self.url)
            try:
                with holder.cursor() as cur:
                    cur.execute('SET LOCAL lock_timeout = 0')
                    cur.execute('SELECT fault_code FROM faults WHERE fault_code = %s FOR UPDATE',
                                (CODE,))
                    report = self.client.report_async(CODE, SEVERITY_CRITICAL)
                    self.assertIsNotNone(fm.wait_line(REPORT_WAITS, since=mark),
                                         fm.output()[-3000:])
                    delete = self.answered(self.client.delete_rosbag_async(recording_id, [CODE]))
                    self.assertFalse(delete.success,
                                     'the delete ran while a report of its fault waited')
                    self.assertEqual(delete.error_code, 'storage_unavailable',
                                     delete.error_message)
                    self.assertIn(
                        f"a write of its linked fault '{CODE}' (owner *) is not decided yet",
                        delete.error_message)
                    self.assertEqual(self.stored_status(), 'CLEARED')
                    self.assertEqual(self.stored_rows(), [(CODE, bag)])
                    self.assertTrue(os.path.isdir(bag), f'{bag} was removed')
            finally:
                holder.rollback()
                holder.close()
            self.assertTrue(self.answered(report).accepted)
            self.assertEqual(self.stored_status(), 'CONFIRMED')
