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
A stop request while the fault manager starts ends it cleanly.

The test holds the writer lock of the node's SQLite database, so the node
constructor waits in storage init, before any service exists. SIGINT is sent
in that window. A real startup failure still exits 1 with its FATAL line.
"""

import os
import signal
import sqlite3
import tempfile
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers

# The constructor logs this line before it opens storage.
CONSTRUCTOR_STARTED = 'Capture concurrency'
# The constructor logs this line after it has created every service.
NODE_STARTED = 'FaultManager node started'
# rclcpp logs this line when it shuts the context down on SIGINT or SIGTERM.
SIGNAL_HANDLED = 'signal_handler('
DID_NOT_START = 'Fault manager did not start'

# Upper bound for each wait: sanitizer builds start slowly.
WAIT_SEC = 60.0

_temp_dir = tempfile.mkdtemp(prefix='fm_stop_during_startup_')
_writer_lock = {}


def _hold_writer_lock(db_path):
    """Create a WAL database and hold its writer lock open."""
    conn = sqlite3.connect(db_path, isolation_level=None, check_same_thread=False)
    conn.execute('PRAGMA journal_mode=WAL')
    conn.execute('BEGIN IMMEDIATE')
    return conn


def _stderr_text(proc_output, process):
    return ''.join(out.text.decode() for out in proc_output[process] if out.from_stderr)


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch one fault manager that is stopped while it starts, one with a bad database path."""
    db_path = os.path.join(_temp_dir, 'faults.db')
    _writer_lock['conn'] = _hold_writer_lock(db_path)

    # A regular file in place of the database directory: the database cannot be opened.
    not_a_directory = os.path.join(_temp_dir, 'not_a_directory')
    with open(not_a_directory, 'w'):
        pass

    # Unbuffered log lines, so each wait sees its line when the node writes it.
    env = {'RCUTILS_LOGGING_BUFFERED_STREAM': '0'}
    stopped = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        additional_env=env,
        parameters=[{'storage_type': 'sqlite', 'database_path': db_path}],
    )
    bad_config = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager_bad_config',
        output='screen',
        additional_env=env,
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': os.path.join(not_a_directory, 'faults.db'),
        }],
    )
    return (
        LaunchDescription([stopped, bad_config, launch_testing.actions.ReadyToTest()]),
        {'stopped': stopped, 'bad_config': bad_config},
    )


class TestStopDuringStartup(unittest.TestCase):

    def test_sigint_while_storage_waits_ends_cleanly(self, proc_info, proc_output, stopped):
        proc_output.assertWaitFor(CONSTRUCTOR_STARTED, process=stopped, timeout=WAIT_SEC)
        # The node waits for the writer lock, so it has no service yet when the signal arrives.
        os.kill(stopped.process_details['pid'], signal.SIGINT)
        _writer_lock.pop('conn').close()
        proc_info.assertWaitForShutdown(process=stopped, timeout=WAIT_SEC)

    def test_bad_database_path_fails_start(self, proc_info, bad_config):
        proc_info.assertWaitForShutdown(process=bad_config, timeout=WAIT_SEC)


@launch_testing.post_shutdown_test()
class TestExitCodes(unittest.TestCase):

    def test_stopped_node_exits_zero(self, proc_info, proc_output, stopped):
        output = _stderr_text(proc_output, stopped)
        self.assertNotIn(DID_NOT_START, output)
        # The stop came from the signal, after the node had finished its start.
        self.assertIn(NODE_STARTED, output)
        self.assertIn(SIGNAL_HANDLED, output.split(NODE_STARTED, 1)[1])
        launch_testing.asserts.assertExitCodes(proc_info, [0], process=stopped)

    def test_bad_config_exits_one_with_fatal_line(self, proc_info, proc_output, bad_config):
        self.assertIn(DID_NOT_START, _stderr_text(proc_output, bad_config))
        launch_testing.asserts.assertExitCodes(proc_info, [1], process=bad_config)
