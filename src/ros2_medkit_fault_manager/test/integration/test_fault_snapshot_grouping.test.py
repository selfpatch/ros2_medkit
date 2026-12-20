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
Snapshot capture of per-source records, through a real fault manager.

Per-source records of one code that confirm inside the recapture cooldown share ONE capture of
the code's topics, and every record lists those snapshots under its own owner. The rows of one
capture all carry the same captured_at, so two captures of one code cannot be mistaken for one.
A record that confirms again after it was acknowledged gets a capture of its own.
"""

import json
import os
import sys
import tempfile
import threading
import time
import unittest

from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rclpy.node import Node
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ClearFault, GetSnapshots, ReportFault
from std_msgs.msg import Int32

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rosbag_fm_harness import time_scale  # noqa: E402, I100
from service_round_trip import answer_once_each  # noqa: E402

# Each wait's limit. Worst case 11 waits (5 in setUpClass, 6 in the tests) = 165 s at scale 1;
# CMake's TIMEOUT 200 covers it plus launch and shutdown.
TIMEOUT_SEC = 15.0 * time_scale()
SOURCES = ['/grp/a', '/grp/b', '/grp/c']


def _temp_file(prefix, content):
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', prefix=prefix, delete=False)
    handle.write(content)
    handle.close()
    return handle.name


THRESHOLDS_FILE = _temp_file(
    'snapshot_grouping_codes_',
    'XG.GROUP:\n  per_source: true\nXG.AGAIN:\n  per_source: true\n')
SNAPSHOTS_FILE = _temp_file(
    'snapshot_grouping_topics_',
    'fault_specific:\n'
    '  XG.GROUP:\n    - /grouping/counter\n'
    '  XG.AGAIN:\n    - /grouping/counter\n'
    '  XG.SHARED:\n    - /grouping/counter\n'
    'patterns:\n'
    '  "XG_PROBE_.*":\n    - /grouping/counter\n')


def make_test_description(rosbag_dir=None):
    """Launch the fault manager; with @p rosbag_dir rosbag capture is on (see the _rosbag twin)."""
    rosbag = {'snapshots.rosbag.enabled': False}
    if rosbag_dir:
        # One worker: the jobs of the joined records start only after the shared capture wrote
        # them and closed, which is where a job that samples again would show a second capture.
        rosbag = {
            'snapshots.capture_pool_size': 1,
            'snapshots.rosbag.enabled': True,
            'snapshots.rosbag.topics': '/grouping/counter',
            'snapshots.rosbag.format': 'mcap',
            'snapshots.rosbag.storage_path': rosbag_dir,
            'snapshots.rosbag.duration_sec': 5.0,
            'snapshots.rosbag.duration_after_sec': 0.0,
            'snapshots.rosbag.lazy_start': False,
        }
    fault_manager_node = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[{
            'storage_type': 'memory',
            'confirmation_threshold': -1,
            'fault_thresholds.config_file': THRESHOLDS_FILE,
            'snapshots.enabled': True,
            'snapshots.config_file': SNAPSHOTS_FILE,
            # On demand, so a capture waits for the next message: the test holds the topic silent
            # while the records confirm, which keeps the capture running until all have joined.
            'snapshots.background_capture': False,
            'snapshots.timeout_sec': 5.0,
            'snapshots.capture_pool_size': 3,
            **rosbag,
        }],
        sigterm_timeout='30',
        sigkill_timeout='15',
    )
    return (
        LaunchDescription([fault_manager_node, launch_testing.actions.ReadyToTest()]),
        {'fault_manager_node': fault_manager_node},
    )


def generate_test_description():
    return make_test_description()


class TestSnapshotGrouping(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('test_snapshot_grouping_client')
        cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
        cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
        cls.snapshots_client = cls.node.create_client(
            GetSnapshots, '/fault_manager/get_snapshots')
        clients = (cls.report_client, cls.clear_client, cls.snapshots_client)
        for client in clients:
            assert client.wait_for_service(timeout_sec=TIMEOUT_SEC)
        answer_once_each(cls.node, clients, TIMEOUT_SEC)
        cls.publisher = cls.node.create_publisher(Int32, '/grouping/counter', 10)
        cls.stop = threading.Event()
        cls.publishing = threading.Event()
        cls.publishing.set()
        cls.publisher_thread = threading.Thread(target=cls._publish)
        cls.publisher_thread.start()
        cls._wait_for_discovery('XG_PROBE_')

    @classmethod
    def _wait_for_discovery(cls, topic_probe_prefix):
        """Report fresh probe codes until the fault manager has discovered the probed topic."""
        deadline = time.monotonic() + TIMEOUT_SEC
        index = 0
        while time.monotonic() < deadline:
            index += 1
            code = f'{topic_probe_prefix}{index}'
            report = ReportFault.Request()
            report.fault_code = code
            report.event_type = ReportFault.Request.EVENT_FAILED
            report.severity = Fault.SEVERITY_CRITICAL
            report.description = 'discovery probe'
            report.source_id = '/probe'
            future = cls.report_client.call_async(report)
            rclpy.spin_until_future_complete(cls.node, future, timeout_sec=10.0)
            request = GetSnapshots.Request()
            request.fault_code = code
            attempt_end = time.monotonic() + 1.5
            while time.monotonic() < attempt_end:
                future = cls.snapshots_client.call_async(request)
                rclpy.spin_until_future_complete(cls.node, future, timeout_sec=10.0)
                response = future.result()
                if response is not None and response.success and response.data:
                    if json.loads(response.data).get('topics'):
                        return
                rclpy.spin_once(cls.node, timeout_sec=0.1)
        raise AssertionError('the fault manager never discovered the published topic')

    @classmethod
    def _publish(cls):
        value = 0
        while not cls.stop.wait(0.2):
            if cls.publishing.is_set():
                value += 1
                cls.publisher.publish(Int32(data=value))

    @classmethod
    def tearDownClass(cls):
        cls.stop.set()
        cls.publisher_thread.join()
        cls.node.destroy_node()
        rclpy.shutdown()

    def _call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.done(), 'service call timed out')
        return future.result()

    def _report(self, code, source):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = Fault.SEVERITY_CRITICAL
        request.description = f'{code} from {source}'
        request.source_id = source
        self.assertTrue(self._call(self.report_client, request).accepted)

    def _snapshot(self, code, source):
        request = GetSnapshots.Request()
        request.fault_code = code
        request.source_id = source
        return self._call(self.snapshots_client, request)

    def _wait_snapshot(self, code, source, newer_than=0.0):
        """Poll GetSnapshots until the record lists a capture newer than @p newer_than."""
        deadline = time.monotonic() + TIMEOUT_SEC
        while time.monotonic() < deadline:
            response = self._snapshot(code, source)
            if response.success and response.data:
                data = json.loads(response.data)
                if data.get('topics') and data['captured_at'] > newer_than:
                    return data
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.fail(f'{code}/{source} never listed a snapshot')

    def test_per_source_records_share_one_capture(self):
        # A capture is shared while it runs. Silence the topic so the first record's capture is
        # still waiting for a message when the other two confirm.
        self.publishing.clear()
        try:
            for source in SOURCES:
                self._report('XG.GROUP', source)
        finally:
            self.publishing.set()

        captures = [self._wait_snapshot('XG.GROUP', source) for source in SOURCES]
        for data in captures:
            self.assertIn('/grouping/counter', data['topics'])
        # One capture: every owner lists the very same sampled values and the same moment.
        self.assertEqual({d['captured_at'] for d in captures}, {captures[0]['captured_at']})
        self.assertEqual(
            {json.dumps(d['topics'], sort_keys=True) for d in captures},
            {json.dumps(captures[0]['topics'], sort_keys=True)})

        # Each joined record still has a pool job when rosbag is on (the _rosbag twin, one worker).
        # A probe queued after them has its snapshot only once those jobs ran; none of them may
        # have sampled again.
        self._report('XG_PROBE_DRAIN', '/grp/probe')
        self._wait_snapshot('XG_PROBE_DRAIN', '')
        for source in SOURCES:
            self.assertEqual(self._wait_snapshot('XG.GROUP', source)['captured_at'],
                             captures[0]['captured_at'], f'{source} was sampled again')

        # Three records carry the code, so an unscoped call is refused and returns no evidence.
        unscoped = self._snapshot('XG.GROUP', '')
        self.assertFalse(unscoped.success)
        self.assertTrue(unscoped.error_message.startswith('ambiguous:'), unscoped.error_message)
        self.assertEqual(unscoped.data, '')

    def test_a_record_that_confirms_again_gets_a_capture_of_its_own(self):
        code = 'XG.AGAIN'
        source = '/grp/again'
        self._report(code, source)
        first = self._wait_snapshot(code, source)

        request = ClearFault.Request()
        request.fault_code = code
        request.source_id = source
        self.assertTrue(self._call(self.clear_client, request).success)

        self._report(code, source)
        second = self._wait_snapshot(code, source, newer_than=first['captured_at'])
        self.assertGreater(second['captured_at'], first['captured_at'])

    def test_a_shared_record_is_captured_once(self):
        for source in SOURCES:
            self._report('XG.SHARED', source)
        data = self._wait_snapshot('XG.SHARED', '')
        self.assertIn('/grouping/counter', data['topics'])


@launch_testing.post_shutdown_test()
class TestSnapshotGroupingShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
        os.unlink(THRESHOLDS_FILE)
        os.unlink(SNAPSHOTS_FILE)
