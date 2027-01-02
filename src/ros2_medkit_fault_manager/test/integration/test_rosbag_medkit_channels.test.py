#!/usr/bin/env python3
# Copyright 2026 selfpatch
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
The /medkit/* channels in a real recording, end to end.

A fault manager process gets ReportFault calls over its service, confirms, and
writes the bag. The test reads that bag with rosbag2_py, the way an offline
tool would, and checks that it explains itself without the fault store: how it
was recorded (/medkit/config), the raw reports (/medkit/fault_events), the
fault's state at confirmation (/medkit/freeze_frame) and the ROS graph at
confirmation and at window end (/medkit/topology).
"""

import json
import os
import tempfile
import time
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import GetRosbag, ReportFault
from std_msgs.msg import Float32, String


DURATION_SEC = 3.0
DURATION_AFTER_SEC = 1.0
# The snapshot waits this long for the silent topic, so it always outlasts the window.
SNAPSHOT_TIMEOUT_SEC = 3.0
PROBE_TOPIC = '/channels/telemetry'
SILENT_TOPIC = '/channels/silent'
DRIVER_NODE = 'channels_test_driver'
SNAPSHOT_VALUE = 42.0


def wait_until(condition, timeout):
    """
    Poll ``condition`` until it is truthy or ``timeout`` seconds pass; return its last value.

    ros2_medkit_test_utils.ros_graph.wait_until is not reachable here: it lives in
    ros2_medkit_integration_tests, which test-depends on this package.
    """
    deadline = time.monotonic() + timeout
    while True:
        value = condition()
        if value or time.monotonic() >= deadline:
            return value
        # nosemgrep: medkit-test-sleep -- the interval of the poll above
        time.sleep(0.1)


def generate_test_description():
    """Launch the fault manager with rosbag capture on the test's own topic."""
    storage_path = tempfile.mkdtemp(prefix='rosbag_medkit_channels_')
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        additional_env={'ROS_LOCALHOST_ONLY': '1'},
        parameters=[{
            'storage_type': 'memory',
            'confirmation_threshold': -2,  # the second FAILED confirms
            'snapshots.default_topics': [PROBE_TOPIC, SILENT_TOPIC],
            'snapshots.timeout_sec': SNAPSHOT_TIMEOUT_SEC,
            'snapshots.rosbag.enabled': True,
            'snapshots.rosbag.duration_sec': DURATION_SEC,
            'snapshots.rosbag.duration_after_sec': DURATION_AFTER_SEC,
            'snapshots.rosbag.topics': PROBE_TOPIC,
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': storage_path,
            'snapshots.rosbag.lazy_start': False,
            'snapshots.rosbag.wait_for_snapshot': True,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


class TestRosbagMedkitChannels(unittest.TestCase):
    """Read the /medkit/* channels out of a recording the node wrote."""

    @classmethod
    def setUpClass(cls):
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init()
        cls.node = Node(DRIVER_NODE)
        cls.probe_pub = cls.node.create_publisher(Float32, PROBE_TOPIC, 10)
        cls.silent_pub = cls.node.create_publisher(Float32, SILENT_TOPIC, 10)
        cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
        cls.rosbag_client = cls.node.create_client(GetRosbag, '/fault_manager/get_rosbag')
        assert cls.report_client.wait_for_service(timeout_sec=15.0)
        assert cls.rosbag_client.wait_for_service(timeout_sec=15.0)
        assert wait_until(lambda: cls.node.get_subscriptions_info_by_topic(PROBE_TOPIC), 15.0), \
            'fault_manager never subscribed to the probe topic'

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertIsNotNone(future.result(), 'service call timed out')
        return future.result()

    def _report(self, code, description):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_ERROR
        request.description = description
        request.source_id = '/' + DRIVER_NODE
        return self._call(self.report_client, request)

    def _wait_for_rosbag(self, code, timeout=15.0):
        request = GetRosbag.Request()
        request.fault_code = code

        def recording():
            # The snapshot samples the probe topic after the confirmation.
            self.probe_pub.publish(Float32(data=SNAPSHOT_VALUE))
            response = self._call(self.rosbag_client, request)
            return response if response.success else None

        response = wait_until(recording, timeout)
        if not response:
            self.fail(f'no recording for {code}')
        return response

    def _read_channels(self, bag_path):
        """Return ``{topic: [json, ...]}`` for the /medkit/ topics, in bag order."""
        import rosbag2_py
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        channels = {}
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic.startswith('/medkit/'):
                self.assertEqual(types[topic], 'std_msgs/msg/String')
                text = deserialize_message(data, String).data
                channels.setdefault(topic, []).append(json.loads(text))
        return channels

    def test_a_recording_explains_itself_offline(self):
        code = 'CHANNELS_OFFLINE'
        for i in range(10):
            self.probe_pub.publish(Float32(data=float(i)))
            # nosemgrep: medkit-test-sleep -- paces the probe publisher, not a wait
            time.sleep(0.05)
        # Rejected by the core (unknown event type, reserved source): not in the bag either.
        for event_type, source_id in ((7, '/' + DRIVER_NODE),
                                      (ReportFault.Request.EVENT_FAILED, '*')):
            bad = ReportFault.Request()
            bad.fault_code = code
            bad.event_type = event_type
            bad.severity = Fault.SEVERITY_ERROR
            bad.description = 'rejected report'
            bad.source_id = source_id
            self.assertFalse(self._call(self.report_client, bad).accepted)
        self.assertTrue(self._report(code, 'first failure').accepted)
        self.assertTrue(self._report(code, 'confirming failure').accepted)
        rosbag = self._wait_for_rosbag(code)

        channels = self._read_channels(rosbag.file_path)

        configs = channels.get('/medkit/config', [])
        self.assertEqual(len(configs), 1)
        config = configs[0]
        self.assertEqual(config['fault_code'], code)
        self.assertEqual(config['node'], '/fault_manager')
        self.assertTrue(config['versions']['ros2_medkit_fault_manager'])
        self.assertEqual(config['rosbag']['format'], 'mcap')
        self.assertEqual(config['parameters']['snapshots.rosbag.duration_sec'], DURATION_SEC)
        self.assertEqual(config['parameters']['snapshots.rosbag.topics'], PROBE_TOPIC)

        # Both raw reports, the one that only pre-failed included, in order.
        events = [e for e in channels.get('/medkit/fault_events', []) if e['fault_code'] == code]
        self.assertEqual([e['description'] for e in events],
                         ['first failure', 'confirming failure'])
        self.assertTrue(all(e['event'] == 'FAILED' for e in events))
        self.assertEqual(events[0]['source_id'], '/' + DRIVER_NODE)

        # The snapshot outlasts the window: the bag waits for it and gets the record again.
        frames = channels.get('/medkit/freeze_frame', [])
        self.assertEqual(len(frames), 2)
        self.assertIsNone(frames[0]['freeze_frame'])
        self.assertIn(PROBE_TOPIC, frames[1]['freeze_frame'])
        self.assertEqual({f['fault_code'] for f in frames}, {code})
        self.assertEqual(frames[0]['fault']['severity'], Fault.SEVERITY_ERROR)
        self.assertIn('/' + DRIVER_NODE, frames[0]['fault']['reporting_sources'])

        topology = channels.get('/medkit/topology', [])
        self.assertEqual([t['phase'] for t in topology], ['confirm', 'window_end'])
        self.assertGreater(frames[1]['stamp_ns'], topology[1]['stamp_ns'])
        names = {n['name'] for n in topology[0]['nodes']}
        self.assertIn('/fault_manager', names)
        self.assertIn('/' + DRIVER_NODE, names)
        driver = next(n for n in topology[0]['nodes'] if n['name'] == '/' + DRIVER_NODE)
        self.assertIn(PROBE_TOPIC, driver['publishers'])
        self.assertEqual(topology[0]['topics'][PROBE_TOPIC], ['std_msgs/msg/Float32'])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, process='fault_manager_node')
