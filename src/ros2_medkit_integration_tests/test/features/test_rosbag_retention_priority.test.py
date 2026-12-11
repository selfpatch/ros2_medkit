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

"""Rosbag retention by priority, seen through the gateway's bulk-data list.

The fault manager runs with severity rules and a quota of a few recordings. An ERROR and a WARN
recording fill it, a CRITICAL fault arrives and the WARN recording is evicted, not the older ERROR
one. A fault whose rule says ``over_quota: drop`` is refused when it cannot fit and is not listed.
The result is read from ``GET /apps/<app>/bulk-data/rosbags``.
"""

import os
import re
import shutil
import tempfile
import time
import unittest

import launch_testing
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

from std_msgs.msg import UInt8MultiArray

PAYLOAD_TOPIC = '/e2e/retention_payload'
APP_ENDPOINT = '/apps/lidar_sensor'
SOURCE_FQN = '/perception/lidar/lidar_sensor'
LIDAR_OWN_FAULT = 'LIDAR_CALIBRATION_REQUIRED'
MESSAGE_BYTES = 128 * 1024
MIB = 1024 * 1024
QUOTA_MB = 3

ROSBAG_STORAGE_PATH = tempfile.mkdtemp(prefix='rosbag_e2e_retention_')


def generate_test_description():
    return create_test_launch(
        demo_nodes=['lidar_sensor'],
        # Healthy lidar: the test reports every fault itself.
        lidar_faulty=False,
        fault_manager=True,
        fault_manager_params={
            'confirmation_threshold': -1,
            'snapshots.rosbag.duration_sec': 60.0,
            'snapshots.rosbag.duration_after_sec': 2.0,
            'snapshots.rosbag.include_topics': [PAYLOAD_TOPIC],
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': ROSBAG_STORAGE_PATH,
            'snapshots.rosbag.max_bags_per_fault': 0,
            'snapshots.rosbag.max_total_storage_mb': QUOTA_MB,
            'snapshots.rosbag.retention.severity.WARN.priority': 10,
            'snapshots.rosbag.retention.severity.ERROR.priority': 50,
            'snapshots.rosbag.retention.severity.CRITICAL.priority': 100,
            'snapshots.rosbag.retention.fault_codes.E2E_DROP.over_quota': 'drop',
            'snapshots.rosbag.retention.fault_codes.E2E_GROWS.over_quota': 'drop',
        },
    )


class TestRosbagRetentionPriority(GatewayTestCase):
    """A CRITICAL recording evicts WARN ones; a refused recording is not listed."""

    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {'lidar_sensor'}

    @classmethod
    def setUpClass(cls):
        # The publisher exists before the gateway wait: the explicit-topic capture only retries
        # type discovery for a short time after startup.
        rclpy.init()
        cls.driver = Node('retention_priority_driver')
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=500)
        cls.payload_pub = cls.driver.create_publisher(UInt8MultiArray, PAYLOAD_TOPIC, qos)
        cls.report_client = cls.driver.create_client(
            ReportFault, '/fault_manager/report_fault')
        super().setUpClass()
        assert cls.report_client.wait_for_service(timeout_sec=20.0), \
            'report_fault service not available'
        deadline = time.time() + 15.0
        while (not cls.driver.get_subscriptions_info_by_topic(PAYLOAD_TOPIC)
               and time.time() < deadline):
            rclpy.spin_once(cls.driver, timeout_sec=0.2)
        assert cls.driver.get_subscriptions_info_by_topic(PAYLOAD_TOPIC), \
            'fault_manager never subscribed to the payload topic'

    @classmethod
    def tearDownClass(cls):
        cls.driver.destroy_node()
        rclpy.shutdown()
        super().tearDownClass()

    def _publish(self, mib):
        for _ in range(int(mib * MIB) // MESSAGE_BYTES):
            msg = UInt8MultiArray()
            msg.data = list(os.urandom(MESSAGE_BYTES))
            self.payload_pub.publish(msg)
        self.assertTrue(self.payload_pub.wait_for_all_acked(Duration(seconds=30)),
                        'the payload was not acknowledged by the fault manager')

    def _report(self, fault_code, severity):
        request = ReportFault.Request()
        request.fault_code = fault_code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = severity
        request.description = 'retention e2e'
        request.source_id = SOURCE_FQN
        future = self.report_client.call_async(request)
        rclpy.spin_until_future_complete(self.driver, future, timeout_sec=10.0)
        self.assertIsNotNone(future.result(), 'report_fault call timed out')
        self.assertTrue(future.result().accepted)

    def _listed_faults(self):
        listing = self.get_json(f'{APP_ENDPOINT}/bulk-data/rosbags')
        return {code for item in listing.get('items', [])
                for code in item.get('x-medkit', {}).get('fault_codes', [])}

    def _wait_listed(self, predicate, what):
        self.poll_endpoint_until(
            f'{APP_ENDPOINT}/bulk-data/rosbags',
            lambda listing: predicate({
                code for item in listing.get('items', [])
                for code in item.get('x-medkit', {}).get('fault_codes', [])}),
            timeout=30.0)
        self.assertTrue(predicate(self._listed_faults()), what)

    def test_01_critical_evicts_the_lowest_priority_recording(self):
        """A CRITICAL recording evicts the WARN one, not the older ERROR one.

        @verifies REQ_INTEROP_072
        """
        # The demo node reports a fault of its own at startup. Its listing means the faults
        # below meet an idle capture.
        self._wait_listed(lambda faults: LIDAR_OWN_FAULT in faults,
                          'the demo node recording never finished')
        self._publish(1)
        self._report('E2E_ERROR', Fault.SEVERITY_ERROR)
        self._wait_listed(lambda faults: 'E2E_ERROR' in faults, 'ERROR was not recorded')
        self._publish(1)
        self._report('E2E_WARN', Fault.SEVERITY_WARN)
        self._wait_listed(lambda faults: {'E2E_ERROR', 'E2E_WARN'} <= faults,
                          'WARN was not recorded')

        self._publish(1.5)
        self._report('E2E_CRITICAL', Fault.SEVERITY_CRITICAL)
        self._wait_listed(lambda faults: 'E2E_CRITICAL' in faults and 'E2E_WARN' not in faults,
                          'the WARN recording was not evicted for the CRITICAL one')
        listed = self._listed_faults()
        self.assertIn('E2E_ERROR', listed, 'the older, more important recording was evicted')
        self.assertNotIn('E2E_WARN', listed)

    def test_02_a_recording_that_outgrows_the_quota_is_dropped_at_the_store(self, proc_output):
        """A drop recording that passed the open-time check is dropped when it is stored.

        @verifies REQ_INTEROP_072
        """
        self._publish(0.125)
        self._report('E2E_GROWS', Fault.SEVERITY_WARN)
        proc_output.assertWaitFor(
            "fault 'E2E_GROWS' confirmed, flushing buffer to bag", timeout=30)
        self._publish(2)
        proc_output.assertWaitFor(
            re.compile(r"fault_E2E_GROWS_\d+' \(\d+ bytes\) dropped"), timeout=30)
        listed = self._listed_faults()
        self.assertNotIn('E2E_GROWS', listed)
        self.assertIn('E2E_CRITICAL', listed)
        self.assertIn('E2E_ERROR', listed)

    def test_03_a_refused_recording_is_not_listed(self, proc_output):
        """A recording that cannot fit under over_quota drop is refused and not listed.

        @verifies REQ_INTEROP_072
        """
        self._publish(3.5)
        self._report('E2E_DROP', Fault.SEVERITY_WARN)
        proc_output.assertWaitFor("Not recording fault 'E2E_DROP'", timeout=30)
        listed = self._listed_faults()
        self.assertNotIn('E2E_DROP', listed)
        self.assertIn('E2E_CRITICAL', listed)
        self.assertIn('E2E_ERROR', listed)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Post-shutdown checks."""

    def test_exit_codes(self, proc_info):
        """Gateway and fault manager exit cleanly."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)

    def test_cleanup_temp_directory(self):
        """Remove this run's bag storage."""
        shutil.rmtree(ROSBAG_STORAGE_PATH, ignore_errors=True)
