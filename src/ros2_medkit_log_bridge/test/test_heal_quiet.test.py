#!/usr/bin/env python3
# Copyright 2026 mfaferek93, bburda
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

"""End-to-end: a log fault that stops repeating heals (heal_after_sec)."""

import time
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.markers
from rcl_interfaces.msg import Log
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ListFaults

LOG_ERROR = 40
HEAL_AFTER_SEC = 2.0
ALL_STATUSES = [
    Fault.STATUS_PREFAILED, Fault.STATUS_PREPASSED, Fault.STATUS_CONFIRMED,
    Fault.STATUS_HEALED, Fault.STATUS_CLEARED,
]


def generate_test_description():
    """Fault manager set up like bringup, one healing bridge, one default bridge."""
    # The bringup preset's healing: one PASSED heals a fault that confirmed on
    # one FAILED. A log line has no "back to normal" message, so the bridge is
    # a one-event reporter in both directions.
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'memory',
            'confirmation_threshold': -1,
            'healing_enabled': True,
            'healing_threshold': 0,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )

    healing_bridge_node = launch_ros.actions.Node(
        package='ros2_medkit_log_bridge',
        executable='log_bridge_node',
        name='log_bridge_healing',
        output='screen',
        parameters=[{
            # Longer than the heal window: the repeats it holds back must still
            # keep the fault open, so counting only forwarded lines would heal it
            # between two forwards.
            'report_cooldown_sec': HEAL_AFTER_SEC + 1.0,
            'heal_after_sec': HEAL_AFTER_SEC,
            # Only lines that repeat while the problem lasts may heal.
            'heal_codes': ['LOG_HEAL_CTRL_*', 'LOG_HEAL_NAV_*'],
            'include_only_nodes': ['/heal_'],
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )

    # Default parameters (heal_after_sec 0): its faults must never heal.
    default_bridge_node = launch_ros.actions.Node(
        package='ros2_medkit_log_bridge',
        executable='log_bridge_node',
        name='log_bridge_default',
        output='screen',
        parameters=[{
            'report_cooldown_sec': 0.0,
            'include_only_nodes': ['/noheal_'],
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )

    return (
        LaunchDescription([
            fault_manager_node,
            healing_bridge_node,
            default_bridge_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {},
    )


class TestLogBridgeHealQuiet(unittest.TestCase):
    """A log fault heals once its line stays away for heal_after_sec."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('test_log_bridge_heal_client')
        cls.rosout_pub = cls.node.create_publisher(Log, '/rosout', 10)
        cls.list_faults_client = cls.node.create_client(
            ListFaults, '/fault_manager/list_faults'
        )
        assert cls.list_faults_client.wait_for_service(timeout_sec=10.0), \
            'ListFaults service not available'
        deadline = time.time() + 15.0
        while cls.rosout_pub.get_subscription_count() < 2 and time.time() < deadline:
            rclpy.spin_once(cls.node, timeout_sec=0.1)
        assert cls.rosout_pub.get_subscription_count() >= 2, \
            'the log bridges did not subscribe to /rosout within the timeout'

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def list_faults(self):
        request = ListFaults.Request()
        request.filter_by_severity = False
        request.statuses = ALL_STATUSES
        future = self.list_faults_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        return future.result().faults

    def find_fault(self, code_prefix):
        return next(
            (f for f in self.list_faults() if f.fault_code.startswith(code_prefix)),
            None)

    def publish_log(self, node_name, message):
        msg = Log()
        msg.stamp = self.node.get_clock().now().to_msg()
        msg.level = LOG_ERROR
        msg.name = node_name
        msg.msg = message
        self.rosout_pub.publish(msg)

    def publish_until_status(self, node_name, code_prefix, status, *, message,
                             timeout=25.0):
        """Republish the line until its fault has the status (see test_integration)."""
        deadline = time.time() + timeout
        fault = None
        while time.time() < deadline:
            self.publish_log(node_name, message)
            time.sleep(0.4)
            fault = self.find_fault(code_prefix)
            if fault is not None and fault.status == status:
                return fault
        return fault

    def wait_for_status(self, code_prefix, status, timeout):
        deadline = time.time() + timeout
        fault = None
        while time.time() < deadline:
            fault = self.find_fault(code_prefix)
            if fault is not None and fault.status == status:
                return fault
            time.sleep(0.2)
        return fault

    def test_01_quiet_line_heals_and_a_return_confirms_again(self):
        prefix = 'LOG_HEAL_CTRL_'
        line = 'failed to make progress'
        fault = self.publish_until_status(
            'heal_ctrl', prefix, Fault.STATUS_CONFIRMED, message=line)
        self.assertIsNotNone(fault, 'expected a LOG_HEAL_CTRL_* fault')
        self.assertEqual(fault.status, Fault.STATUS_CONFIRMED)

        # While the line keeps coming, faster than the heal window, it stays open.
        end = time.time() + 2.5 * HEAL_AFTER_SEC
        while time.time() < end:
            self.publish_log('heal_ctrl', line)
            # Taken right after the publish: the bridge counts from here.
            last_line = time.time()
            time.sleep(0.4)
            fault = self.find_fault(prefix)
            self.assertEqual(fault.status, Fault.STATUS_CONFIRMED,
                             'healed while the line was still repeating')

        # Silence: it heals, and not before the window has passed.
        fault = self.wait_for_status(prefix, Fault.STATUS_HEALED, timeout=15.0)
        self.assertIsNotNone(fault)
        self.assertEqual(fault.status, Fault.STATUS_HEALED,
                         'a quiet log fault should heal')
        self.assertGreaterEqual(time.time() - last_line, HEAL_AFTER_SEC)

        # The problem comes back: the fault confirms again.
        fault = self.publish_until_status(
            'heal_ctrl', prefix, Fault.STATUS_CONFIRMED, message=line)
        self.assertEqual(fault.status, Fault.STATUS_CONFIRMED,
                         'a returning line should confirm the fault again')

    def test_02_only_listed_codes_heal(self):
        """
        An unlisted code, and a bridge without heal_after_sec, never heal.

        All three lines stop together, the listed one last. Once the listed
        one has healed, the other two would have healed too if they could.
        """
        listed = ('heal_nav', 'LOG_HEAL_NAV_')
        unlisted = ('heal_driver', 'LOG_HEAL_DRIVER_')
        default = ('noheal_ctrl', 'LOG_NOHEAL_CTRL_')
        line = 'failed to make progress'
        deadline = time.time() + 25.0
        confirmed = set()
        while time.time() < deadline and len(confirmed) < 3:
            for name, _ in (unlisted, default, listed):
                self.publish_log(name, line)
            time.sleep(0.4)
            faults = {f.fault_code: f for f in self.list_faults()}
            confirmed = {
                prefix for _, prefix in (listed, unlisted, default)
                if any(c.startswith(prefix) and f.status == Fault.STATUS_CONFIRMED
                       for c, f in faults.items())}
        self.assertEqual(len(confirmed), 3, f'confirmed only {confirmed}')

        fault = self.wait_for_status(listed[1], Fault.STATUS_HEALED, timeout=15.0)
        self.assertEqual(fault.status, Fault.STATUS_HEALED,
                         'the listed code should heal once quiet')
        self.assertEqual(self.find_fault(unlisted[1]).status, Fault.STATUS_CONFIRMED,
                         'a code not in heal_codes healed')
        self.assertEqual(self.find_fault(default[1]).status, Fault.STATUS_CONFIRMED,
                         'a fault from a bridge without heal_after_sec healed')


@launch_testing.post_shutdown_test()
class TestLogBridgeHealQuietShutdown(unittest.TestCase):
    """Test clean shutdown."""

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
