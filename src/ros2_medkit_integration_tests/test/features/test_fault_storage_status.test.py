#!/usr/bin/env python3
# Copyright 2026 g0l0va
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

"""Check HTTP responses while a live SQLite fault database cannot be read."""

from contextlib import closing
import os
import shutil
import sqlite3
import tempfile
import unittest

from ament_index_python.packages import get_package_prefix
import launch_testing
import rclpy
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch
from ros2_medkit_test_utils.ros_graph import wait_until

ROOT = tempfile.mkdtemp(prefix='fault_storage_status_')
DATABASE = os.path.join(ROOT, 'faults.db')
SCOPED = '/apps/fault_manager/faults'
FAULT_CODE = 'DB_READ'
DETAIL = f'{SCOPED}/{FAULT_CODE}'
MISSING = SCOPED + '/NOT_STORED'
OTHER = '/apps/ros2_medkit_gateway/faults'
PROJECTED = '/apps/test_plc_app/faults'


def generate_test_description():
    """Launch a real gateway and an empty fault manager without background captures."""
    return create_test_launch(
        demo_nodes=[],
        fault_manager=True,
        gateway_params={
            'plugins': ['test_data_provider'],
            'plugins.test_data_provider.path': os.path.join(
                get_package_prefix('ros2_medkit_gateway'), 'lib', 'ros2_medkit_gateway',
                'libtest_data_provider_plugin.so'),
        },
        fault_manager_params={
            'storage_type': 'sqlite',
            'database_path': DATABASE,
            'snapshots.enabled': False,
            'snapshots.rosbag.enabled': False,
            'auto_confirm_after_sec': 0.0,
        },
    )


class TestFaultStorage(GatewayTestCase):
    """Distinguish empty and missing results from a failed read."""

    REQUIRED_APPS = {'fault_manager', 'ros2_medkit_gateway', 'test_plc_app'}

    def _wait_for_status(self, expected):
        def status_if_ready():
            health = self.get_json('/health')
            self.assertEqual(health['status'], 'healthy')
            status = health.get('x-medkit-fault-manager', {})
            if status.get('status') == expected and status.get('storage_type') == 'sqlite':
                self.assertEqual(status['connected'], expected == 'healthy')
                return status
            return None

        return wait_until(status_if_ready, message=f'Expected {expected} SQLite status')

    def _report_fault(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('_storage_probe')
        self.addCleanup(node.destroy_node)
        client = node.create_client(ReportFault, '/fault_manager/report_fault')
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        request = ReportFault.Request(
            fault_code=FAULT_CODE, event_type=ReportFault.Request.EVENT_FAILED,
            severity=Fault.SEVERITY_CRITICAL, source_id='/fault_manager',
            description='storage probe',
        )
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        self.assertTrue(future.done(), 'ReportFault timed out')
        self.assertTrue(future.result().accepted)

    def _assert_listed(self):
        for route in ('/faults', SCOPED):
            items = self.get_json(route)['items']
            self.assertIn(FAULT_CODE, [item['fault_code'] for item in items])

    def _assert_stored_fault(self):
        self._assert_listed()
        detail = self.get_json(DETAIL)
        self.assertEqual(detail['item']['code'], FAULT_CODE)
        self.assertIn('environment_data', detail)

    def _assert_outside_scope(self, collection):
        self.assertEqual(self.get_json(collection)['items'], [])
        for code in (FAULT_CODE, 'NOT_STORED'):
            route = f'{collection}/{code}'
            hidden = self.get_json(route, expected_status=404)
            self.assertEqual(hidden['error_code'], 'resource-not-found')
            self.assertNotIn('reporting_sources', str(hidden))
            self.delete_request(route, expected_status=404)

    # @verifies REQ_INTEROP_012, REQ_INTEROP_013, REQ_INTEROP_015
    def test_unavailable_then_readable(self):
        """Keep empty, absent and unreadable results distinct across a live repair."""
        self._wait_for_status('healthy')
        for route in ('/faults', SCOPED):
            self.assertEqual(self.get_json(route)['items'], [])
        self.get_json(MISSING, expected_status=404)
        self._report_fault()
        self._assert_stored_fault()
        self._assert_outside_scope(PROJECTED)
        with closing(sqlite3.connect(DATABASE, isolation_level=None)) as conn:
            conn.execute('ALTER TABLE faults RENAME COLUMN last_passed_ns TO renamed_by_test')
            status = self._wait_for_status('degraded')
            self.assertEqual(status['last_error'], 'read_failed')
            for route in ('/faults', SCOPED, DETAIL, MISSING):
                error = self.get_json(route, expected_status=503)
                self.assertEqual(error['error_code'], 'service-unavailable')
                self.assertNotIn('last_passed_ns', str(error))
            # The projected provider accepts any clear it receives. Neither
            # DELETE may reach it while the manager cannot establish ownership.
            for route in (PROJECTED, f'{PROJECTED}/{FAULT_CODE}'):
                self.get_json(route, expected_status=503)
                self.delete_request(route, expected_status=503)
            conn.execute('ALTER TABLE faults RENAME COLUMN renamed_by_test TO last_passed_ns')
            self._wait_for_status('healthy')
            self._assert_stored_fault()

            # An unreadable snapshot must not turn a stored fault into a partial 200.
            conn.execute('ALTER TABLE snapshots RENAME COLUMN message_type TO renamed_by_test')
            self._assert_listed()
            error = self.get_json(DETAIL, expected_status=503)
            self.assertEqual(error['error_code'], 'service-unavailable')
            self.assertNotIn('message_type', str(error))
            self._assert_outside_scope(OTHER)
            self._assert_outside_scope(PROJECTED)
            self.delete_request(DETAIL, expected_status=503)
            conn.execute('ALTER TABLE snapshots RENAME COLUMN renamed_by_test TO message_type')
        self._assert_stored_fault()
        self.get_json(MISSING, expected_status=404)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Check that the node stayed up throughout the outage."""

    def test_exit_codes(self, proc_info):
        """Check clean exits and remove the test database."""
        shutil.rmtree(ROOT)
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES)
