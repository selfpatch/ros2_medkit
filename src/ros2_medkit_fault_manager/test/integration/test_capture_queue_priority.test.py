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
The capture queue by retention priority, against a real fault_manager_node on a SQLite file.

One capture worker and two queue slots. A blocker capture holds the worker: its snapshot waits for
a message on a topic the test publishes. The test queues captures behind it, releases it, and reads
the capture order and the drops from the log lines.
"""

import os
import pathlib
import re
import sys

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    EVENT_TIMEOUT_SEC, poll, RetentionCase, rules, SEVERITY_CRITICAL, SEVERITY_ERROR,
    SEVERITY_INFO, SEVERITY_WARN,
)
from std_msgs.msg import UInt8MultiArray  # noqa: E402
import yaml  # noqa: E402

# Only the blocker's snapshot samples this topic; the other captures have no snapshot topic.
GATE_TOPIC = '/pin/gate'
BLOCKER = 'BLOCKER'
# Reported once the first queued capture runs. It has the lowest priority, so it runs last.
SENTINEL = 'SENTINEL'
# The rosbag leg of every capture logs this line when it starts.
CAPTURE = "RosbagCapture: fault '{}' confirmed, flushing buffer to bag"
CAPTURE_RE = re.compile(CAPTURE.format(r'(\w+)'))
QUEUED_CAPTURE = CAPTURE.format(rf'(?!{BLOCKER}\b)\w+')
DROP_RE = re.compile(r'\[WARN\].*Capture queue full \((?:reject_newest|drop_oldest)\): '
                     r"dropped the (?:pending )?capture of '(\w+)' \(priority (-?\d+)\)")
POLICIES = ('reject_newest', 'drop_oldest')
SEVERITY_PRIORITIES = {
    'severity.CRITICAL.priority': 900, 'severity.ERROR.priority': 600,
    'severity.WARN.priority': 300, 'severity.INFO.priority': 5,
    f'fault_codes.{SENTINEL}.priority': 0,
}


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestCaptureQueuePriority(RetentionCase):

    def setUp(self):
        super().setUp()
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=10)
        self.gate = self.client.node.create_publisher(UInt8MultiArray, GATE_TOPIC, qos)
        self.addCleanup(self.client.node.destroy_publisher, self.gate)

    def write_yaml(self, name, tree):
        path = os.path.join(os.path.dirname(self.db), name)
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def queue_run(self, policy, retention=None, params_file=None):
        """Start a fault manager with one capture worker and two queue slots."""
        snapshots = self.write_yaml('snapshots.yaml', {'fault_specific': {BLOCKER: [GATE_TOPIC]}})
        return self.fm_run(params_file=params_file, **{
            'snapshots.capture_pool_size': 1,
            'snapshots.capture_queue_depth': 2,
            'snapshots.capture_queue_full_policy': policy,
            'snapshots.background_capture': False,
            'snapshots.entity_default': False,
            'snapshots.timeout_sec': EVENT_TIMEOUT_SEC,
            'snapshots.config_file': snapshots,
            **(retention or {})})

    def hold_worker(self, fm):
        """Start the blocker capture; return the log index once it waits on the gate topic."""
        self.assertTrue(poll(lambda: self.gate.get_subscription_count() == 0),
                        'a subscriber stayed on ' + GATE_TOPIC)
        mark = fm.mark()
        self.assertTrue(self.client.report(BLOCKER).accepted)
        self.assertIsNotNone(
            fm.wait_line(f"Capturing snapshots for fault '{BLOCKER}'", since=mark),
            fm.output()[-3000:])
        self.assertTrue(poll(lambda: self.gate.get_subscription_count() > 0),
                        'the blocker capture never subscribed to ' + GATE_TOPIC)
        return mark

    def report(self, code, severity):
        self.assertTrue(self.client.report(code, severity).accepted)

    def assert_released_order(self, fm, mark, expected):
        """Release the blocker; check that the queued captures run as `expected`, then nothing."""
        self.gate.publish(UInt8MultiArray(data=[1]))
        self.assertIsNotNone(fm.wait_line(QUEUED_CAPTURE, since=mark), fm.output()[-3000:])
        # A slot is free now. A dropped capture still queued would run before the sentinel.
        self.report(SENTINEL, SEVERITY_INFO)
        self.assertIsNotNone(fm.wait_line(re.escape(CAPTURE.format(SENTINEL)), since=mark),
                             fm.output()[-3000:])
        order = [match.group(1) for match in map(CAPTURE_RE.search,
                                                 fm.lines_between(mark, fm.mark())) if match]
        self.assertEqual(order, [BLOCKER, *expected, SENTINEL], fm.output()[-3000:])

    def assert_drops(self, fm, mark, expected):
        """
        Check one WARN per dropped capture: `expected` lists (code, priority) in order.

        Call after assert_released_order(): a drop is logged before its report returns, so before
        the sentinel's capture.
        """
        drops = [(match.group(1), int(match.group(2)))
                 for match in map(DROP_RE.search, fm.lines_between(mark, fm.mark())) if match]
        self.assertEqual(drops, list(expected), fm.output()[-3000:])

    def test_escalation_moves_a_waiting_capture_up(self):
        """A WARN capture queued behind an ERROR one runs first once its fault is CRITICAL."""
        with self.queue_run('reject_newest', rules(SEVERITY_PRIORITIES)) as fm:
            self.assert_rules_valid(fm)
            mark = self.hold_worker(fm)
            self.report('B', SEVERITY_ERROR)
            self.report('A', SEVERITY_WARN)
            self.report('A', SEVERITY_CRITICAL)
            self.assertEqual(self.client.get_fault('A').fault.severity, SEVERITY_CRITICAL)
            self.assert_released_order(fm, mark, ['A', 'B'])
            self.assert_drops(fm, mark, [])

    def test_full_queue_drops_the_lowest(self):
        """WARN A and INFO C wait, ERROR B arrives: C is dropped under either policy."""
        for policy in POLICIES:
            with self.subTest(policy):
                self.new_scratch()
                with self.queue_run(policy, rules(SEVERITY_PRIORITIES)) as fm:
                    self.assert_rules_valid(fm)
                    mark = self.hold_worker(fm)
                    self.report('A', SEVERITY_WARN)
                    self.report('C', SEVERITY_INFO)
                    self.report('B', SEVERITY_ERROR)
                    self.assert_released_order(fm, mark, ['B', 'A'])
                    self.assert_drops(fm, mark, [('C', 5)])

    def test_the_incoming_one_is_the_lowest(self):
        """WARN A and ERROR B wait, INFO C arrives: C is dropped under either policy."""
        for policy in POLICIES:
            with self.subTest(policy):
                self.new_scratch()
                with self.queue_run(policy, rules(SEVERITY_PRIORITIES)) as fm:
                    self.assert_rules_valid(fm)
                    mark = self.hold_worker(fm)
                    self.report('A', SEVERITY_WARN)
                    self.report('B', SEVERITY_ERROR)
                    self.report('C', SEVERITY_INFO)
                    self.assert_released_order(fm, mark, ['B', 'A'])
                    self.assert_drops(fm, mark, [('C', 5)])

    def test_ties_follow_the_policy(self):
        """Three WARN captures and a full queue: the policy picks among the equal priorities."""
        for policy, dropped, kept in (('reject_newest', 'W3', ['W1', 'W2']),
                                      ('drop_oldest', 'W1', ['W2', 'W3'])):
            with self.subTest(policy):
                self.new_scratch()
                with self.queue_run(policy, rules(SEVERITY_PRIORITIES)) as fm:
                    self.assert_rules_valid(fm)
                    mark = self.hold_worker(fm)
                    for code in ('W1', 'W2', 'W3'):
                        self.report(code, SEVERITY_WARN)
                    self.assert_released_order(fm, mark, kept)
                    self.assert_drops(fm, mark, [(dropped, 300)])

    def check_fifo(self, fm, policy):
        """INFO A and CRITICAL B wait, ERROR C arrives: FIFO and `policy`, every priority 0."""
        mark = self.hold_worker(fm)
        self.report('A', SEVERITY_INFO)
        self.report('B', SEVERITY_CRITICAL)
        self.report('C', SEVERITY_ERROR)
        dropped, kept = ('A', ['B', 'C']) if policy == 'drop_oldest' else ('C', ['A', 'B'])
        self.assert_released_order(fm, mark, kept)
        self.assert_drops(fm, mark, [(dropped, 0)])

    def test_without_rules(self):
        """No retention parameter: the queue is FIFO with today's full-queue policy."""
        for policy in POLICIES:
            with self.subTest(policy):
                self.new_scratch()
                with self.queue_run(policy) as fm:
                    self.assertNotIn('Rosbag retention rules: ', fm.output())
                    self.assertNotIn('Invalid rosbag retention configuration', fm.output())
                    self.check_fifo(fm, policy)

    def test_invalid_configuration(self):
        """Severity priorities beside an invalid value: FIFO with today's full-queue policy."""
        retention = {'severity': {'CRITICAL': {'priority': 900}, 'ERROR': {'priority': 600},
                                  'WARN': {'priority': 300}, 'INFO': {'priority': 5}},
                     'defaults': {'on_healed': 'remove'}}
        for policy in POLICIES:
            with self.subTest(policy):
                self.new_scratch()
                params = self.write_yaml('retention.yaml', {'fault_manager': {'ros__parameters': {
                    'snapshots': {'rosbag': {'retention': retention}}}}})
                with self.queue_run(policy, params_file=params) as fm:
                    self.assertIsNotNone(fm.wait_line(r'Invalid rosbag retention configuration'),
                                         fm.output()[-3000:])
                    self.check_fifo(fm, policy)

    def test_back_to_back_drops_are_each_logged(self):
        """Drops one right after the other: one WARN per dropped capture, with its priority."""
        with self.subTest('the incoming capture is dropped'):
            with self.queue_run('reject_newest', rules(SEVERITY_PRIORITIES)) as fm:
                self.assert_rules_valid(fm)
                mark = self.hold_worker(fm)
                self.report('A', SEVERITY_WARN)
                self.report('B', SEVERITY_WARN)
                for code in ('C1', 'C2', 'C3'):
                    self.report(code, SEVERITY_INFO)
                expected = [('C1', 5), ('C2', 5), ('C3', 5)]
                self.assert_released_order(fm, mark, ['A', 'B'])
                self.assert_drops(fm, mark, expected)

        with self.subTest('a pending capture is dropped'):
            self.new_scratch()
            with self.queue_run('drop_oldest', rules(SEVERITY_PRIORITIES)) as fm:
                self.assert_rules_valid(fm)
                mark = self.hold_worker(fm)
                self.report('L1', SEVERITY_INFO)
                self.report('L2', SEVERITY_INFO)
                self.report('H1', SEVERITY_ERROR)
                self.report('H2', SEVERITY_ERROR)
                expected = [('L1', 5), ('L2', 5)]
                self.assert_released_order(fm, mark, ['H1', 'H2'])
                self.assert_drops(fm, mark, expected)

    def test_escalation_at_victim_time(self):
        """INFO A escalated to CRITICAL while it waits: a full queue drops WARN B instead."""
        for policy in POLICIES:
            with self.subTest(policy):
                self.new_scratch()
                with self.queue_run(policy, rules(SEVERITY_PRIORITIES)) as fm:
                    self.assert_rules_valid(fm)
                    mark = self.hold_worker(fm)
                    self.report('A', SEVERITY_INFO)
                    self.report('B', SEVERITY_WARN)
                    self.report('A', SEVERITY_CRITICAL)
                    self.report('C', SEVERITY_ERROR)
                    self.assert_released_order(fm, mark, ['A', 'C'])
                    self.assert_drops(fm, mark, [('B', 300)])
