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
A schema setup that fails part way leaves the SQLite database as it was.

The test builds an old database: the faults table has no confirmed_at_ns column
and holds a row that the last_occurred_ns repair rewrites. A view named
snapshots makes a later setup step fail, because a view cannot be indexed. The
node must exit 1, and the database must still have the old column set and the
old row.
"""

import os
import shutil
import sqlite3
import tempfile
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers

DID_NOT_START = 'Fault manager did not start'
SETUP_ERROR = 'views may not be indexed'

FAULT_CODE = 'OLD_SCHEMA_FAULT'
LAST_FAILED_NS = 1_000
# Above LAST_FAILED_NS: the repair step sets it to LAST_FAILED_NS.
LAST_OCCURRED_NS = 5_000

# Upper bound for the exit: sanitizer builds start slowly.
WAIT_SEC = 60.0

_temp_dir = tempfile.mkdtemp(prefix='fm_schema_setup_failed_')
_db_path = os.path.join(_temp_dir, 'faults.db')


def _build_old_database(path):
    conn = sqlite3.connect(path, isolation_level=None)
    try:
        conn.execute(
            'CREATE TABLE faults ('
            ' fault_code TEXT PRIMARY KEY,'
            ' severity INTEGER NOT NULL,'
            ' description TEXT NOT NULL,'
            ' first_occurred_ns INTEGER NOT NULL,'
            ' last_occurred_ns INTEGER NOT NULL,'
            ' occurrence_count INTEGER NOT NULL,'
            ' status TEXT NOT NULL,'
            ' reporting_sources TEXT NOT NULL,'
            ' debounce_counter INTEGER NOT NULL DEFAULT 0,'
            ' last_failed_ns INTEGER NOT NULL DEFAULT 0,'
            ' last_passed_ns INTEGER NOT NULL DEFAULT 0)')
        conn.execute(
            'INSERT INTO faults (fault_code, severity, description, first_occurred_ns,'
            ' last_occurred_ns, occurrence_count, status, reporting_sources, last_failed_ns)'
            " VALUES (?, 2, 'old row', ?, ?, 1, 'CONFIRMED', '[]', ?)",
            (FAULT_CODE, LAST_FAILED_NS, LAST_OCCURRED_NS, LAST_FAILED_NS))
        conn.execute('CREATE VIEW snapshots AS SELECT fault_code FROM faults')
    finally:
        conn.close()


def _stderr_text(proc_output, process):
    return ''.join(out.text.decode() for out in proc_output[process] if out.from_stderr)


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager on an old database whose schema setup fails."""
    _build_old_database(_db_path)
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        additional_env={'RCUTILS_LOGGING_BUFFERED_STREAM': '0'},
        parameters=[{'storage_type': 'sqlite', 'database_path': _db_path}],
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestSchemaSetupFailed(unittest.TestCase):

    def test_failed_setup_changes_nothing(self, proc_info, fault_manager_node):
        proc_info.assertWaitForShutdown(process=fault_manager_node, timeout=WAIT_SEC)

        conn = sqlite3.connect(_db_path, isolation_level=None)
        try:
            columns = [row[1] for row in conn.execute('PRAGMA table_info(faults)')]
            last_occurred = conn.execute(
                'SELECT last_occurred_ns FROM faults WHERE fault_code = ?',
                (FAULT_CODE,)).fetchone()
        finally:
            conn.close()

        self.assertNotIn('confirmed_at_ns', columns,
                         'a failed schema setup added the confirmed_at_ns column')
        self.assertEqual(last_occurred, (LAST_OCCURRED_NS,),
                         'a failed schema setup rewrote last_occurred_ns')


@launch_testing.post_shutdown_test()
class TestSchemaSetupFailedShutdown(unittest.TestCase):

    def test_exits_one_with_the_setup_error(self, proc_info, proc_output, fault_manager_node):
        output = _stderr_text(proc_output, fault_manager_node)
        self.assertIn(DID_NOT_START, output)
        self.assertIn(SETUP_ERROR, output)
        launch_testing.asserts.assertExitCodes(proc_info, [1], process=fault_manager_node)

    def test_temp_dir_removed(self):
        shutil.rmtree(_temp_dir, ignore_errors=True)
        self.assertFalse(os.path.exists(_temp_dir), f'{_temp_dir} survived cleanup')
