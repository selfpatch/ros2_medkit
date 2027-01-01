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
A read the SQLite storage fails is a failure, not "fault not found".

The node prepares each statement against the schema it has cached. The test
renames a column a read uses from its own connection, so the node's next read
compiles against the old schema and fails at sqlite3_step when SQLite
recompiles it. GetFault must answer that failure and the node must keep
serving. Nothing else touches the storage in this launch: no time-based
confirmation, no capture, so GetFault is the read that meets the change.
"""

from contextlib import closing
import os
import shutil
import sqlite3
import tempfile
import time
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import (
    GetFault, GetFaultChecked, GetFaultManagerStatus, ListFaults, ListFaultsChecked, ReportFault,
)

FAULT_CODE = 'STORAGE_READ_FAILS'

# Read by SqliteFaultStorage::get_fault. RENAME COLUMN needs SQLite 3.25, DROP COLUMN 3.35.
RENAMED_COLUMN = 'last_passed_ns'

_temp_dirs = []


def _db_path():
    return os.path.join(_temp_dirs[0], 'faults.db')


@launch_testing.markers.keep_alive
def generate_test_description():
    """Launch the fault manager with nothing but the services touching its storage."""
    _temp_dirs.append(tempfile.mkdtemp(prefix='storage_read_failed_'))

    config = os.path.join(_temp_dirs[0], 'thresholds.yaml')
    with open(config, 'w', encoding='utf-8') as stream:
        stream.write('OWNER_TEST:\n  per_source: true\n  confirmation_threshold: -1\n')

    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'sqlite',
            'database_path': _db_path(),
            'fault_thresholds.config_file': config,
            'auto_confirm_after_sec': 0.0,
            'snapshots.enabled': False,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )

    return (
        LaunchDescription([
            fault_manager_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'fault_manager_node': fault_manager_node},
    )


class TestStorageReadFailed(unittest.TestCase):
    """GetFault reports a failed read as a storage failure."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        try:
            cls.node = Node('test_storage_read_failed_client')
            cls.report_client = cls.node.create_client(
                ReportFault, '/fault_manager/report_fault')
            cls.get_client = cls.node.create_client(GetFault, '/fault_manager/get_fault')
            cls.list_client = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
            cls.checked_list = cls.node.create_client(
                ListFaultsChecked, '/fault_manager/list_faults_checked')
            cls.checked_get = cls.node.create_client(
                GetFaultChecked, '/fault_manager/get_fault_checked')
            cls.status = cls.node.create_client(GetFaultManagerStatus, '/fault_manager/get_status')
            for client in (cls.report_client, cls.get_client, cls.list_client,
                           cls.checked_list, cls.checked_get, cls.status):
                assert client.wait_for_service(timeout_sec=30.0), \
                    f'{client.srv_name} not available'
            # Wait out late reply discovery before the first assertion.
            for client, request in ((cls.report_client, ReportFault.Request()),
                                    (cls.get_client, GetFault.Request()),
                                    (cls.checked_get, GetFaultChecked.Request()),
                                    (cls.checked_list, ListFaultsChecked.Request()),
                                    (cls.status, GetFaultManagerStatus.Request())):
                assert cls._wait_until_answered(client, request), \
                    f'{client.srv_name} never answered a call'
        except Exception:
            rclpy.shutdown()
            raise

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _wait_until_answered(cls, client, request, timeout_sec=30.0):
        """Call until one is answered: a reply sent before the reply reader matched is lost."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            future = client.call_async(request)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=2.0)
            if future.done():
                return True
        return False

    def _call(self, client, request, timeout_sec=30.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)
        return future.result() if future.done() else None

    def _get_fault(self):
        request = GetFault.Request()
        request.fault_code = FAULT_CODE
        return self._call(self.get_client, request)

    def test_01_failed_read_is_not_fault_not_found(self):
        """A read failing at sqlite3_step answers a storage failure; the node keeps serving."""
        empty = self._call(self.checked_list, ListFaultsChecked.Request())
        self.assertTrue(empty.success)
        self.assertEqual(list(empty.faults), [])
        get = GetFaultChecked.Request(fault_code=FAULT_CODE)
        missing = self._call(self.checked_get, get)
        self.assertFalse(missing.success)
        self.assertFalse(missing.storage_unavailable)
        request = ReportFault.Request()
        request.fault_code = FAULT_CODE
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'storage read failed test'
        request.source_id = '/storage_test'
        response = self._call(self.report_client, request)
        self.assertIsNotNone(response, 'ReportFault got no answer')
        self.assertTrue(response.accepted)

        before = self._get_fault()
        self.assertIsNotNone(before, 'GetFault got no answer')
        self.assertTrue(before.success, f'the stored fault was not found: {before.error_message}')

        conn = sqlite3.connect(_db_path(), isolation_level=None, timeout=30.0)
        try:
            conn.execute(f'ALTER TABLE faults RENAME COLUMN {RENAMED_COLUMN} TO renamed_by_test')
        finally:
            conn.close()

        after = self._get_fault()
        self.assertIsNotNone(
            after, 'GetFault got no answer: the failed read ended the fault manager')
        self.assertFalse(after.success, 'a read that failed answered success')
        self.assertFalse(after.error_message.startswith('Fault not found'),
                         f'a failed read was answered as a missing fault: {after.error_message}')
        self.assertIn(RENAMED_COLUMN, after.error_message,
                      'the answer does not carry the storage error')

        # The schema stays broken: each later request fails too, and each is answered.
        again = self._get_fault()
        self.assertIsNotNone(again, 'the second GetFault got no answer: the fault manager stopped')
        self.assertFalse(again.success)
        self.assertIsNotNone(self._call(self.list_client, ListFaults.Request()),
                             'ListFaults got no answer: the fault manager stopped')

        failed = self._call(self.checked_get, get)
        self.assertFalse(failed.success)
        self.assertTrue(failed.storage_unavailable)
        self.assertEqual(failed.fault, Fault())
        listing = self._call(self.checked_list, ListFaultsChecked.Request())
        self.assertFalse(listing.success)
        for reply in (failed, listing):
            self.assertEqual(reply.error_message, 'Fault storage unavailable')

        status = self._call(self.status, GetFaultManagerStatus.Request())
        self.assertEqual(status.storage_type, 'sqlite')
        self.assertFalse(status.connected)
        self.assertEqual(status.last_error, 'read_failed')
        self.assertFalse(status.near_miss_trim_skipped)
        self.assertFalse(status.healed_reclassification_skipped)
        self.assertFalse(status.identity_check_skipped)

        with closing(sqlite3.connect(_db_path(), isolation_level=None)) as conn:
            conn.execute(f'ALTER TABLE faults RENAME COLUMN renamed_by_test TO {RENAMED_COLUMN}')
        self.assertTrue(self._call(self.status, GetFaultManagerStatus.Request()).connected)
        self.assertTrue(self._call(self.checked_get, get).success)
        recovered = self._call(self.checked_list, ListFaultsChecked.Request())
        self.assertTrue(recovered.success)
        self.assertEqual([fault.fault_code for fault in recovered.faults], [FAULT_CODE])

        # The gateway checks scope through the list. Never return partial fault data.
        with closing(sqlite3.connect(_db_path(), isolation_level=None)) as conn:
            conn.execute('ALTER TABLE snapshots RENAME COLUMN message_type TO renamed_by_test')
            partial = self._call(self.checked_get, get)
            self.assertFalse(partial.success)
            self.assertTrue(partial.storage_unavailable)
            self.assertEqual(partial.error_message, 'Fault storage unavailable')
            self.assertEqual(partial.fault, Fault())
            self.assertEqual(list(partial.environment_data.snapshots), [])
            conn.execute('ALTER TABLE snapshots RENAME COLUMN renamed_by_test TO message_type')
        self.assertTrue(self._call(self.checked_get, get).success)

    def test_02_checked_get_selects_a_record_by_owner(self):
        """Keep ambiguity distinct from an unavailable store."""
        owners = ('/owner/a', '/owner/b')
        for owner in owners:
            request = ReportFault.Request(
                fault_code='OWNER_TEST', event_type=ReportFault.Request.EVENT_FAILED,
                severity=Fault.SEVERITY_ERROR, source_id=owner, description=owner)
            self.assertTrue(self._call(self.report_client, request).accepted)

        get = GetFaultChecked.Request(fault_code='OWNER_TEST')
        ambiguous = self._call(self.checked_get, get)
        self.assertFalse(ambiguous.success)
        self.assertFalse(ambiguous.storage_unavailable)
        self.assertTrue(ambiguous.error_message.startswith('ambiguous:'))
        for owner in owners:
            get.source_id = owner
            reply = self._call(self.checked_get, get)
            self.assertTrue(reply.success, reply.error_message)
            self.assertEqual(reply.fault.owner, owner)
            self.assertEqual(list(reply.fault.reporting_sources), [owner])


@launch_testing.post_shutdown_test()
class TestStorageReadFailedShutdown(unittest.TestCase):
    """The node ran to the end and exited cleanly."""

    def test_exit_code(self, proc_info, fault_manager_node):
        launch_testing.asserts.assertExitCodes(proc_info, process=fault_manager_node)

    def test_temp_dirs_removed(self):
        for path in _temp_dirs:
            shutil.rmtree(path, ignore_errors=True)
            self.assertFalse(os.path.exists(path), f'{path} survived cleanup')
