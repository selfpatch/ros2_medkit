#!/usr/bin/env python3
# Copyright 2026 mfaferek93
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

"""Integration test for entity-scoped rosbag capture (Issue #426)."""

# The default "entity" topic mode subscribes broadly for pre-roll but, when a fault
# is confirmed, writes only the topics of the faulting source node. This test runs
# two publisher nodes and verifies a fault sourced at one node yields a bag holding
# that node's topics and NOT the other node's topic.

import os
import pathlib
import sys
import tempfile
import time
import unittest

from launch import LaunchDescription
import launch.actions
import launch_ros.actions
import launch_testing.actions
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import GetRosbag, ReportFault

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import poll, SCALE  # noqa: E402

ROSBAG_STORAGE_PATH = tempfile.mkdtemp(prefix='rosbag_entity_test_')
PUBLISHER_SCRIPT_PATH = None
# The probe waits on discovery, which slows down most under sanitizers.
PROBE_TIMEOUT_SEC = 20.0 * SCALE

# Two publisher nodes with distinct names so the gateway can resolve each entity's
# topics via the ROS graph. "robot_planner" owns /plan + /cmd_vel; "robot_camera"
# owns /telemetry. Default QoS (reliable) also exercises the qos_match path.
PUBLISHER_SCRIPT = """
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String


class Planner(Node):
    def __init__(self):
        super().__init__('robot_planner')
        self.plan_pub = self.create_publisher(String, '/plan', 10)
        self.cmd_pub = self.create_publisher(String, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.publish)
        self.counter = 0

    def publish(self):
        msg = String()
        msg.data = f'plan_{self.counter}'
        self.plan_pub.publish(msg)
        self.cmd_pub.publish(msg)
        self.counter += 1


class Camera(Node):
    def __init__(self):
        super().__init__('robot_camera')
        self.tele_pub = self.create_publisher(String, '/telemetry', 10)
        self.timer = self.create_timer(0.05, self.publish)
        self.counter = 0

    def publish(self):
        msg = String()
        msg.data = f'telemetry_{self.counter}'
        self.tele_pub.publish(msg)
        self.counter += 1


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    planner = Planner()
    camera = Camera()
    executor.add_node(planner)
    executor.add_node(camera)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        planner.destroy_node()
        camera.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
"""


def generate_test_description():
    global PUBLISHER_SCRIPT_PATH
    script_file = tempfile.NamedTemporaryFile(mode='w', suffix='.py', delete=False)
    script_file.write(PUBLISHER_SCRIPT)
    script_file.close()
    PUBLISHER_SCRIPT_PATH = script_file.name

    # Inherit the CMake-injected per-test ROS_DOMAIN_ID; ROS_LOCALHOST_ONLY
    # keeps discovery on loopback.
    env = os.environ.copy()
    env['ROS_LOCALHOST_ONLY'] = '1'

    publishers = launch.actions.ExecuteProcess(
        cmd=['python3', script_file.name],
        output='screen',
        name='entity_publishers',
        env=env,
    )

    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        additional_env={'ROS_LOCALHOST_ONLY': '1'},
        parameters=[{
            'storage_type': 'memory',
            'confirmation_threshold': -1,
            'snapshots.rosbag.enabled': True,
            'snapshots.rosbag.duration_sec': 2.0,
            'snapshots.rosbag.duration_after_sec': 0.5,
            # "entity" is the default; set explicitly to document the intent.
            'snapshots.rosbag.topics': 'entity',
            'snapshots.rosbag.format': 'sqlite3',
            'snapshots.rosbag.storage_path': ROSBAG_STORAGE_PATH,
            'snapshots.rosbag.lazy_start': False,
        }],
        # Give the node room to flush coverage data at shutdown before SIGKILL.
        sigterm_timeout='30',
        sigkill_timeout='15',
    )

    return (
        LaunchDescription([
            publishers,
            # Starts with the publishers: in 'entity' mode the fault manager
            # looks for new topics every 500 ms for as long as it runs.
            fault_manager_node,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'fault_manager_node': fault_manager_node, 'publishers': publishers},
    )


class TestRosbagEntityScope(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # Inherit the CMake-injected per-test ROS_DOMAIN_ID; keep discovery
        # on loopback.
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init()
        cls.node = Node('test_entity_scope_client')
        cls.report_fault_client = cls.node.create_client(
            ReportFault, '/fault_manager/report_fault')
        cls.get_rosbag_client = cls.node.create_client(GetRosbag, '/fault_manager/get_rosbag')
        assert cls.report_fault_client.wait_for_service(timeout_sec=20.0), \
            'report_fault unavailable'
        assert cls.get_rosbag_client.wait_for_service(timeout_sec=20.0), 'get_rosbag unavailable'
        # Wait for dynamic discovery to subscribe the fault manager to every
        # publisher topic. The post-fault window (duration_after_sec) records
        # the topics too, so a bag holds them even with a short pre-fault buffer.
        topics = ('/plan', '/cmd_vel', '/telemetry')
        deadline = time.monotonic() + 20.0
        unsubscribed = list(topics)
        while unsubscribed and time.monotonic() < deadline:
            rclpy.spin_once(cls.node, timeout_sec=0.2)
            unsubscribed = [
                topic for topic in topics
                if not any(info.node_name == 'fault_manager'
                           for info in cls.node.get_subscriptions_info_by_topic(topic))]
        assert not unsubscribed, f'fault_manager never subscribed to {unsubscribed}'
        cls._wait_for_endpoint_owners()

    @classmethod
    def _wait_for_endpoint_owners(cls):
        """
        Wait until the fault manager knows which node publishes each topic.

        Discovery reports a topic before it reports the node that owns the
        topic's publisher (two separate DDS messages). In between, a fault
        cannot be scoped to its source node and the whole buffer is written
        on purpose. A subscription to the topic does not prove the owner is
        known yet. Only a bag that comes out scoped does, so probe faults
        from /robot_camera until one gives /telemetry without /plan. Both
        test nodes share one participant, so this also covers
        /robot_planner.
        """
        deadline = time.monotonic() + PROBE_TIMEOUT_SEC
        attempt = 0
        topics = set()
        while time.monotonic() < deadline:
            attempt += 1
            code = f'ENTITY_SCOPE_PROBE_{attempt}'
            report = ReportFault.Request()
            report.fault_code = code
            report.event_type = ReportFault.Request.EVENT_FAILED
            report.severity = Fault.SEVERITY_ERROR
            report.description = 'discovery probe'
            report.source_id = '/robot_camera'
            assert cls._call_cls(cls.report_fault_client, report).accepted
            bag = GetRosbag.Request()
            bag.fault_code = code
            # The bag is written after the report and nothing signals it, so ask again.
            response = None

            def bag_ready():
                nonlocal response
                response = cls._call_cls(cls.get_rosbag_client, bag)
                return response.success

            poll(bag_ready, timeout=12.0 * SCALE, interval=0.2)
            assert response.success, f'probe {code} bag: {response.error_message}'
            topics = cls._bag_topics(response.file_path)
            if '/telemetry' in topics and '/plan' not in topics:
                print(f'Endpoint owners known after {attempt} probe(s)')
                return
        raise AssertionError(
            f'no scoped probe bag in {PROBE_TIMEOUT_SEC:.0f} s, '
            f'last topics {sorted(topics)}')

    @classmethod
    def _call_cls(cls, client, request, timeout_sec=10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(cls.node, future, timeout_sec=timeout_sec)
        assert future.result() is not None, 'service call timed out'
        return future.result()

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _call(self, client, request, timeout_sec=10.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_sec)
        self.assertIsNotNone(future.result(), 'Service call timed out')
        return future.result()

    @staticmethod
    def _bag_topics(bag_path):
        import rosbag2_py
        reader = rosbag2_py.SequentialReader()
        reader.open(
            rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3'),
            rosbag2_py.ConverterOptions('', ''),
        )
        return {t.name for t in reader.get_all_topics_and_types()}

    def test_bag_scoped_to_faulting_entity(self):
        """A fault sourced at /robot_planner yields a bag with the planner's topics only."""
        request = ReportFault.Request()
        request.fault_code = 'ENTITY_SCOPE_TEST'
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = 'entity scope test'
        request.source_id = '/robot_planner'
        response = self._call(self.report_fault_client, request)
        self.assertTrue(response.accepted)

        # Poll for the finished bag (post-fault recording + flush is asynchronous).
        rosbag_request = GetRosbag.Request()
        rosbag_request.fault_code = 'ENTITY_SCOPE_TEST'
        rosbag_response = None
        deadline = time.time() + 12.0
        while time.time() < deadline:
            rosbag_response = self._call(self.get_rosbag_client, rosbag_request)
            if rosbag_response.success:
                break
            time.sleep(0.5)
        self.assertTrue(rosbag_response.success,
                        f'GetRosbag failed: {rosbag_response.error_message}')
        self.assertTrue(os.path.exists(rosbag_response.file_path))

        topics = self._bag_topics(rosbag_response.file_path)
        print(f'Bag topics: {sorted(topics)}')

        # Planner's own topics are captured.
        self.assertIn('/plan', topics)
        self.assertIn('/cmd_vel', topics)
        # The other entity's topic is excluded even though it was buffered.
        self.assertNotIn('/telemetry', topics)


@launch_testing.post_shutdown_test()
class TestRosbagEntityScopeShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, process='fault_manager_node')

    def test_cleanup(self):
        import shutil
        if os.path.exists(ROSBAG_STORAGE_PATH):
            shutil.rmtree(ROSBAG_STORAGE_PATH, ignore_errors=True)
        if PUBLISHER_SCRIPT_PATH and os.path.exists(PUBLISHER_SCRIPT_PATH):
            os.unlink(PUBLISHER_SCRIPT_PATH)
