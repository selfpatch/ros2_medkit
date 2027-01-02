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
The retention fields on_healed and on_cleared against a real fault_manager_node on a SQLite file.

Each test starts the fault manager as its own process, drives faults over the ROS services and
reads the outcome from the services, the database file, the bag directory and the log lines.
"""

import os
import pathlib
import re
import sqlite3
import sys

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    bag_dirs, EVENT_TIMEOUT_SEC, HEAL_CLEANUP, HEALED_REMOVAL, HEALING, MESSAGE_SIZE, poll,
    RetentionCase, rules, SEVERITY_CRITICAL, SEVERITY_WARN, sqlite_exec,
)
from std_msgs.msg import UInt8MultiArray  # noqa: E402
import yaml  # noqa: E402

CLEAR_CLEANUP = "Auto-cleanup: deleted bag file for fault '{}'"
CLEARED_REMOVAL = r'Recording removed: (\S+) \(fault cleared\)'
CLEAR_KEEPS = "Fault '{}' cleared; keeping its recordings"
HEAL_KEEPS = "Fault '{}' healed; keeping its recordings"
WINDOW_OPEN = r'Recording [\d.]+s more after fault confirmation'
WINDOW_CLOSED = "Post-fault window of '{}' closed"
DISCARDED = r'Bag file discarded \(all its faults cleared before it was stored\): '
RECLASSIFIED = r'Reclassified 1 stale HEALED fault\(s\) as CLEARED'
RECLASSIFIED_KEEPS = "Fault '{}' reclassified as CLEARED at startup; keeping its recordings"
FLUSHING = "RosbagCapture: fault '{}' confirmed, flushing buffer to bag"
SNAPSHOT_TAKEN = r"Captured \d+/1 snapshots for fault '{}'"
COOLDOWN_SKIP = "Skipping capture for '{}' (source *) - cooldown active"
# The default of snapshots.recapture_cooldown_sec. A test finishes its episodes well inside it.
COOLDOWN_SEC = 60.0
# The snapshot leg of a capture waits for a message here; the rosbag leg runs after it.
GATE_TOPIC = '/pin/gate'
# A post-fault window that outlasts the few service calls a test makes inside it.
WINDOW_SEC = 5.0
HEAL_ACTION_APPLIED = (r'\[INFO\].*Rosbag retention change applied: .*'
                       r'status actions for 1 fault\(s\), 1 recording\(s\) removed')

# Each invalid value, the texts the own fault's description must hold.
INVALID_CASES = {
    'on_healed remove': ({'defaults': {'on_healed': 'remove'}}, ['defaults.on_healed', 'remove']),
    'on_cleared as an integer': ({'fault_codes': {'DEGRADED': {'on_cleared': 1}}},
                                 ['fault_codes.DEGRADED.on_cleared', 'integer']),
}


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


def drain_pipe(fifo):
    """Read a pipe without blocking. True once its writer has sent data and closed."""
    descriptor = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)
    received = []

    def finished():
        while True:
            try:
                chunk = os.read(descriptor, 65536)
            except BlockingIOError:
                return False
            if not chunk:
                return bool(received)
            received.append(chunk)

    try:
        return poll(finished)
    finally:
        os.close(descriptor)


class TestRosbagStatusActions(RetentionCase):

    def assert_no_rules(self, fm):
        """Fail unless the fault manager runs without retention rules and without an own fault."""
        self.assertNotIn('Rosbag retention rules: ', fm.output())
        self.assertNotIn('Invalid rosbag retention configuration', fm.output())
        self.assertEqual(self.own_faults(), [])

    def write_params(self, retention):
        """Write a parameters file holding `retention` under snapshots.rosbag.retention."""
        path = os.path.join(os.path.dirname(self.db), 'retention.yaml')
        tree = {'fault_manager': {'ros__parameters': {'snapshots': {'rosbag': {
            'retention': retention}}}}}
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def poll_own_fault(self, found):
        """Poll until the own fault is CONFIRMED; put it in `found`."""

        def confirmed():
            found[:] = [fault for fault in self.own_faults() if fault.status == 'CONFIRMED']
            return bool(found)

        return poll(confirmed)

    def open_window(self, fm, code):
        """Confirm `code` and return its bag directory once its post-fault window is open."""
        known = set(bag_dirs(self.storage))
        mark = fm.mark()
        self.client.publish_bytes(2, MESSAGE_SIZE)
        self.assertTrue(self.client.report(code).accepted)
        self.assertIsNotNone(fm.wait_line(WINDOW_OPEN, since=mark),
                             'the post-fault window never opened:\n' + fm.output()[-3000:])
        fresh = [name for name in bag_dirs(self.storage)
                 if name not in known and f'fault_{code}_' in name]
        self.assertEqual(len(fresh), 1, fresh)
        return os.path.join(self.storage, fresh[0])

    def assert_window_open(self, fm, code, mark):
        self.assertEqual(fm.count_lines(WINDOW_CLOSED.format(code), since=mark), 0,
                         'the post-fault window closed too early:\n' + fm.output()[-3000:])

    def test_heal_deletes(self):
        self.check_heal_deletes()

    def test_heal_from_prefailed(self):
        """A fault that heals from PREFAILED loses the recordings of its earlier episode."""
        with self.fm_run(**HEALING, confirmation_threshold=-3,
                         **{'snapshots.rosbag.auto_cleanup': False,
                            **rules({'defaults.on_healed': 'delete'})}) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'PRE', 0.25, reports=3)
            mark = fm.mark()
            self.assertTrue(self.client.clear('PRE').success)
            self.assertIsNotNone(fm.wait_line(CLEAR_KEEPS.format('PRE'), since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(self.row_paths('PRE'), [path])
            self.assertTrue(self.client.report('PRE').accepted)
            self.assertEqual(self.client.get_fault('PRE').fault.status, 'PREFAILED')

            mark = fm.mark()
            self.heal('PRE')
            self.assertEqual(self.row_paths('PRE'), [])
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format('PRE'), since=mark),
                                 fm.output()[-3000:])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')

    def test_heal_keeps_by_default(self):
        """Without on_healed the recording stays after the heal, with rules or without."""
        for name, retention in (('rules without on_healed', rules({'defaults.priority': 10})),
                                ('no rules', {})):
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**HEALING, **retention) as fm:
                    if retention:
                        self.assert_rules_valid(fm)
                    else:
                        self.assert_no_rules(fm)
                    path = self.record(fm, 'KEEPS', 0.25)
                    mark = fm.mark()
                    self.heal('KEEPS')
                    self.assertEqual(self.row_paths('KEEPS'), [path])
                    self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format('KEEPS'), since=mark),
                                         fm.output()[-3000:])
                    self.assertTrue(os.path.isdir(path), f'{path} is gone')
                    self.assertTrue(self.client.get_rosbag('KEEPS').success)

    def test_explicit_clear_delete(self):
        """on_cleared: delete wins over auto_cleanup false and a cap above 1."""
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False,
                            'snapshots.rosbag.max_bags_per_fault': 3,
                            **rules({'defaults.on_cleared': 'delete'})}) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'CLR_DEL', 0.25)
            mark = fm.mark()
            self.assertTrue(self.client.clear('CLR_DEL').success)
            self.assertEqual(self.row_paths('CLR_DEL'), [])
            self.assertIsNotNone(fm.wait_line(CLEAR_CLEANUP.format('CLR_DEL'), since=mark),
                                 fm.output()[-3000:])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')
            self.assertEqual(fm.count_lines(CLEARED_REMOVAL, since=mark), 1)

    def test_explicit_clear_keep(self):
        """on_cleared: keep wins over auto_cleanup with a cap of 1."""
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': True,
                            'snapshots.rosbag.max_bags_per_fault': 1,
                            **rules({'defaults.on_cleared': 'keep'})}) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'CLR_KEEP', 0.25)
            mark = fm.mark()
            self.assertTrue(self.client.clear('CLR_KEEP').success)
            self.assertEqual(self.row_paths('CLR_KEEP'), [path])
            self.assertIsNotNone(fm.wait_line(CLEAR_KEEPS.format('CLR_KEEP'), since=mark),
                                 fm.output()[-3000:])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def test_default_clear_unchanged(self):
        """Rules without on_cleared: a clear deletes with a cap of 1 and keeps with a cap of 3."""
        with self.subTest('cap 1 deletes'):
            with self.fm_run(**{'snapshots.rosbag.auto_cleanup': True,
                                'snapshots.rosbag.max_bags_per_fault': 1,
                                **rules({'defaults.priority': 10})}) as fm:
                self.assert_rules_valid(fm)
                path = self.record(fm, 'DEF_ONE', 0.25)
                mark = fm.mark()
                self.assertTrue(self.client.clear('DEF_ONE').success)
                self.assertEqual(self.row_paths('DEF_ONE'), [])
                self.assertIsNotNone(fm.wait_line(CLEAR_CLEANUP.format('DEF_ONE'), since=mark),
                                     fm.output()[-3000:])
                self.assertFalse(os.path.exists(path), f'{path} is still on disk')

        with self.subTest('cap 3 keeps'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.auto_cleanup': True,
                                'snapshots.rosbag.max_bags_per_fault': 1,
                                **rules({'defaults.priority': 10,
                                         'defaults.max_bags': 3})}) as fm:
                self.assert_rules_valid(fm)
                path = self.record(fm, 'DEF_THREE', 0.25)
                mark = fm.mark()
                self.assertTrue(self.client.clear('DEF_THREE').success)
                self.assertEqual(self.row_paths('DEF_THREE'), [path])
                self.assertIsNotNone(fm.wait_line(CLEAR_KEEPS.format('DEF_THREE'), since=mark),
                                     fm.output()[-3000:])
                self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def test_levels(self):
        """severity.WARN.on_healed: delete applies to a WARN fault and not to an ERROR fault."""
        with self.fm_run(**HEALING, **rules({'severity.WARN.on_healed': 'delete'})) as fm:
            self.assert_rules_valid(fm)
            warn = self.record(fm, 'LVL_WARN', 0.25, severities={'LVL_WARN': SEVERITY_WARN})
            error = self.record(fm, 'LVL_ERR', 0.25)
            mark = fm.mark()
            self.heal('LVL_WARN')
            self.heal('LVL_ERR')
            self.assertEqual(self.row_paths('LVL_WARN'), [])
            self.assertEqual(self.row_paths('LVL_ERR'), [error])
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format('LVL_WARN'), since=mark),
                                 fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format('LVL_ERR'), since=mark),
                                 fm.output()[-3000:])
            self.assertFalse(os.path.exists(warn), f'{warn} is still on disk')
            self.assertTrue(os.path.isdir(error), f'{error} is gone')

    def test_levels_per_source(self):
        """severity.WARN.on_healed: delete per record: the WARN record loses its rows."""
        code = 'LVL_PS'
        warn_source = '/lvl_warn'
        error_source = '/lvl_error'
        with self.fm_run(**HEALING, **{'fault_thresholds.config_file': self.per_source(code)},
                         **rules({'severity.WARN.on_healed': 'delete'})) as fm:
            self.assert_rules_valid(fm)
            warn = self.record(fm, code, 0.25, severities={code: SEVERITY_WARN},
                               source_id=warn_source)
            error = self.record(fm, code, 0.25, source_id=error_source)
            self.assertNotEqual(warn, error)
            self.assertEqual(sorted(self.record_rows(code)),
                             sorted([(warn_source, warn), (error_source, error)]))
            mark = fm.mark()
            self.heal(code, error_source)
            self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format(code), since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(sorted(self.record_rows(code)),
                             sorted([(warn_source, warn), (error_source, error)]))
            mark = fm.mark()
            self.heal(code, warn_source)
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format(code), since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(self.record_rows(code), [(error_source, error)])
            self.assertFalse(os.path.exists(warn), f'{warn} is still on disk')
            self.assertTrue(os.path.isdir(error), f'{error} is gone')

    def test_shared_recording_stored(self):
        """A heal with delete removes only its own link to a stored burst recording."""
        with self.fm_run(**HEALING, **{
                'snapshots.rosbag.duration_after_sec': 3.0,
                **rules({'fault_codes.SHARE_A.on_healed': 'delete'})}) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'SHARE_A', 0.25, burst=('SHARE_B',))
            self.assertEqual(sorted(self.stored_rows()), [('SHARE_A', path), ('SHARE_B', path)])
            mark = fm.mark()
            self.heal('SHARE_A')
            self.assertEqual(self.stored_rows(), [('SHARE_B', path)])
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format('SHARE_A'), since=mark),
                                 fm.output()[-3000:])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')
            self.assertEqual(fm.count_lines(HEALED_REMOVAL, since=mark), 0)
            served = self.client.get_rosbag(recording_id=os.path.basename(path))
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(list(served.fault_codes), ['SHARE_B'])
            self.assertTrue(self.client.get_rosbag('SHARE_B').success)
            self.assertFalse(self.client.get_rosbag('SHARE_A').success)

    def test_shared_recording_in_flight(self):
        """A heal with delete inside the window: the stored recording is the other code's alone."""
        with self.fm_run(**HEALING, **{'snapshots.rosbag.duration_after_sec': WINDOW_SEC,
                                       **rules({'fault_codes.FLY_A.on_healed': 'delete'})}) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            path = self.open_window(fm, 'FLY_A')
            self.assertTrue(self.client.report('FLY_B').accepted)
            self.assertIsNotNone(
                fm.wait_line("Fault 'FLY_B' confirmed during post-fault recording", since=mark),
                fm.output()[-3000:])
            self.heal('FLY_A')
            self.assert_window_open(fm, 'FLY_A', mark)
            done = fm.wait_line(r'Bag file completed: (\S*fault_FLY_A_\d+)', since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            self.assertEqual(done.group(1), path)
            self.assertEqual(self.stored_rows(), [('FLY_B', path)])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')
            self.assertTrue(self.client.get_rosbag('FLY_B').success)
            self.assertFalse(self.client.get_rosbag('FLY_A').success)

    def test_single_code_in_flight(self):
        """A heal or an explicit clear with delete inside the window discards the recording."""
        cases = {
            'heal with delete': ({**HEALING, **rules({'defaults.on_healed': 'delete'})},
                                 lambda: self.heal('ALONE')),
            'clear with on_cleared delete': (
                {'snapshots.rosbag.auto_cleanup': False,
                 **rules({'defaults.on_cleared': 'delete'})},
                lambda: self.assertTrue(self.client.clear('ALONE').success)),
        }
        for name, (params, end) in cases.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**{'snapshots.rosbag.duration_after_sec': WINDOW_SEC,
                                    **params}) as fm:
                    self.assert_rules_valid(fm)
                    mark = fm.mark()
                    path = self.open_window(fm, 'ALONE')
                    end()
                    self.assert_window_open(fm, 'ALONE', mark)
                    self.assertIsNotNone(fm.wait_line(DISCARDED + re.escape(path), since=mark),
                                         fm.output()[-3000:])
                    self.assertEqual(self.stored_rows(), [])
                    self.assertFalse(os.path.exists(path), f'{path} is still on disk')

    def test_flapping_before_the_store(self):
        """
        A delete action between the close and the store, then a new FAILED: not stored, removed.

        The store worker blocks on a pipe in place of the manifest file until the test reads it.
        """
        cases = {
            'heal, then FAILED': ({**HEALING, **rules({'defaults.on_healed': 'delete'})},
                                  lambda: self.heal('FLAP')),
            'clear, then FAILED': (
                {'snapshots.rosbag.auto_cleanup': False,
                 **rules({'defaults.on_cleared': 'delete'})},
                lambda: self.assertTrue(self.client.clear('FLAP').success)),
        }
        for name, (params, end) in cases.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                                    'snapshots.rosbag.duration_after_sec': 3.0, **params}) as fm:
                    self.assert_rules_valid(fm)
                    mark = fm.mark()
                    old = self.open_window(fm, 'FLAP')
                    fifo = os.path.join(old, '.manifest.json.tmp')
                    os.mkfifo(fifo)
                    try:
                        self.assert_window_open(fm, 'FLAP', mark)
                        self.assertIsNotNone(
                            fm.wait_line(WINDOW_CLOSED.format('FLAP'), since=mark),
                            fm.output()[-3000:])
                        end()
                        self.assertTrue(self.client.report('FLAP').accepted)
                        self.assertEqual(self.client.get_fault('FLAP').fault.status, 'CONFIRMED')
                    finally:
                        released = drain_pipe(fifo)
                    self.assertTrue(released, 'the store worker never wrote the manifest')
                    self.assertIsNotNone(fm.wait_line(DISCARDED + re.escape(old), since=mark),
                                         fm.output()[-3000:])
                    self.assertFalse(os.path.exists(old), f'{old} is still on disk')
                    fresh = fm.wait_line(r'Bag file completed: (\S*fault_FLAP_\d+)', since=mark)
                    self.assertIsNotNone(fresh, fm.output()[-3000:])
                    self.assertNotEqual(fresh.group(1), old)
                    self.assertEqual(self.row_paths('FLAP'), [fresh.group(1)])

    def test_capture_after_the_heal(self):
        """
        A confirmation whose capture runs after a heal with delete stores no row.

        The snapshot of another fault holds the only capture worker until the test releases it.
        """
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=10)
        gate = self.client.node.create_publisher(UInt8MultiArray, GATE_TOPIC, qos)
        self.addCleanup(self.client.node.destroy_publisher, gate)
        with self.fm_run(**HEALING, **{'snapshots.background_capture': False,
                                       'snapshots.capture_pool_size': 1,
                                       'snapshots.timeout_sec': EVENT_TIMEOUT_SEC,
                                       'snapshots.default_topics': [GATE_TOPIC],
                                       **rules({'defaults.on_healed': 'delete'})}) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            self.client.publish_bytes(2, MESSAGE_SIZE)
            self.assertTrue(self.client.report('HOLDS').accepted)
            self.assertTrue(poll(lambda: gate.get_subscription_count() > 0),
                            'the snapshot capture never subscribed to ' + GATE_TOPIC)
            self.assertTrue(poll(lambda: self.row_paths('HOLDS')), fm.output()[-3000:])
            known = bag_dirs(self.storage)

            self.client.publish_bytes(2, MESSAGE_SIZE)
            self.assertTrue(self.client.report('GATED').accepted)
            self.heal('GATED')
            self.assertEqual(fm.count_lines(FLUSHING.format('GATED'), since=mark), 0,
                             'the rosbag capture ran before the heal:\n' + fm.output()[-3000:])

            def released():
                # The second snapshot waits for the topic too.
                gate.publish(UInt8MultiArray(data=[1]))
                return fm.count_lines(SNAPSHOT_TAKEN.format('GATED'), since=mark) > 0

            self.assertTrue(poll(released), fm.output()[-3000:])
            discarded = fm.wait_line(DISCARDED + r'(\S*fault_GATED_\d+)', since=mark)
            self.assertIsNotNone(discarded, fm.output()[-3000:])
            self.assertEqual(self.row_paths('GATED'), [])
            self.assertFalse(os.path.exists(discarded.group(1)), discarded.group(1))
            self.assertEqual(bag_dirs(self.storage), known)

    def reconfirm(self, fm, code):
        """Confirm `code` again; return its new recording's path, None when the cooldown skips."""
        mark = fm.mark()
        self.client.publish_bytes(2, MESSAGE_SIZE)
        self.assertTrue(self.client.report(code).accepted)
        self.assertEqual(self.client.get_fault(code).fault.status, 'CONFIRMED')
        outcome = fm.wait_line(rf'Bag file (?:created|completed): (\S*fault_{code}_\d+)|'
                               + re.escape(COOLDOWN_SKIP.format(code)), since=mark)
        self.assertIsNotNone(outcome, fm.output()[-3000:])
        return outcome.group(1)

    def test_reconfirm_inside_cooldown(self):
        """
        A heal with delete lifts the recapture cooldown: each episode of a flapping fault records.

        A heal that keeps leaves the cooldown: the fault keeps the recording of its first episode.
        """
        with self.subTest('heal with delete'):
            with self.fm_run(**HEALING, **{'snapshots.recapture_cooldown_sec': COOLDOWN_SEC,
                                           **rules({'defaults.on_healed': 'delete'})}) as fm:
                self.assert_rules_valid(fm)
                path = self.record(fm, 'FLAPS', 0.25)
                for episode in range(2, 5):
                    mark = fm.mark()
                    self.heal('FLAPS')
                    self.assertEqual(self.row_paths('FLAPS'), [])
                    self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format('FLAPS'), since=mark),
                                         fm.output()[-3000:])
                    self.assertFalse(os.path.exists(path), f'{path} is still on disk')
                    fresh = self.reconfirm(fm, 'FLAPS')
                    self.assertIsNotNone(fresh, f'episode {episode} has no recording:\n'
                                         + fm.output()[-3000:])
                    self.assertEqual(self.row_paths('FLAPS'), [fresh])
                    self.assertTrue(self.client.get_rosbag('FLAPS').success)
                    path = fresh

        with self.subTest('heal that keeps'):
            self.new_scratch()
            with self.fm_run(**HEALING, **{'snapshots.recapture_cooldown_sec': COOLDOWN_SEC,
                                           **rules({'defaults.on_healed': 'keep'})}) as fm:
                self.assert_rules_valid(fm)
                path = self.record(fm, 'FLAPS', 0.25)
                mark = fm.mark()
                self.heal('FLAPS')
                self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format('FLAPS'), since=mark),
                                     fm.output()[-3000:])
                self.assertIsNone(self.reconfirm(fm, 'FLAPS'), fm.output()[-3000:])
                self.assertEqual(self.row_paths('FLAPS'), [path])
                self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def test_runtime_heal_delete_lifts_the_cooldown(self):
        """on_healed set to delete removes a healed fault's recording and lifts its cooldown."""
        with self.fm_run(**HEALING, **{'snapshots.recapture_cooldown_sec': COOLDOWN_SEC,
                                       **rules({'defaults.on_healed': 'keep'})}) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'FLAPS', 0.25)
            mark = fm.mark()
            self.heal('FLAPS')
            self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format('FLAPS'), since=mark),
                                 fm.output()[-3000:])
            request = SetParameters.Request()
            request.parameters = [Parameter(
                name='snapshots.rosbag.retention.defaults.on_healed',
                value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value='delete'))]
            result = self.client.call_node_service(SetParameters, 'set_parameters',
                                                   request).results[0]
            self.assertTrue(result.successful, result.reason)
            self.assertIsNotNone(fm.wait_line(HEAL_ACTION_APPLIED, since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(self.row_paths('FLAPS'), [])
            self.assertTrue(poll(lambda: not os.path.exists(path)), f'{path} is still on disk')
            fresh = self.reconfirm(fm, 'FLAPS')
            self.assertIsNotNone(fresh,
                                 'the next episode has no recording:\n' + fm.output()[-3000:])
            self.assertEqual(self.row_paths('FLAPS'), [fresh])

    def restart_after_heal(self, run2):
        """
        Heal a fault with healing on and keep its recording, then restart with healing off.

        Yields the second fault manager and the recording's path.
        """
        with self.fm_run(**HEALING, **rules({'defaults.on_healed': 'keep'})) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'STALE', 0.25)
            mark = fm.mark()
            self.heal('STALE')
            self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format('STALE'), since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(self.row_paths('STALE'), [path])
        return self.fm_run(**{'healing_enabled': False, **run2}), path

    def test_startup_reclassification(self):
        """Only an explicit on_cleared: delete removes a fault reclassified as CLEARED at start."""
        with self.subTest('explicit on_cleared delete removes it'):
            run, path = self.restart_after_heal(rules({'defaults.on_cleared': 'delete'}))
            with run as fm:
                self.assert_rules_valid(fm)
                self.assertIsNotNone(fm.wait_line(RECLASSIFIED), fm.output()[-3000:])
                self.assertEqual(self.client.get_fault('STALE').fault.status, 'CLEARED')
                self.assertEqual(self.row_paths('STALE'), [])
                removed = f'Recording removed: {os.path.basename(path)} (fault cleared)'
                self.assertIsNotNone(fm.wait_line(re.escape(removed)), fm.output()[-3000:])
                self.assertFalse(os.path.exists(path), f'{path} is still on disk')

        for name, run2 in (('rules without on_cleared keep it', rules({'defaults.priority': 10})),
                           ('no rules keep it', {})):
            with self.subTest(name):
                self.new_scratch()
                run, path = self.restart_after_heal({'snapshots.rosbag.auto_cleanup': True,
                                                     'snapshots.rosbag.max_bags_per_fault': 1,
                                                     **run2})
                with run as fm:
                    if run2:
                        self.assert_rules_valid(fm)
                    else:
                        self.assert_no_rules(fm)
                    self.assertIsNotNone(fm.wait_line(RECLASSIFIED), fm.output()[-3000:])
                    self.assertIsNotNone(fm.wait_line(RECLASSIFIED_KEEPS.format('STALE')),
                                         fm.output()[-3000:])
                    self.assertEqual(self.client.get_fault('STALE').fault.status, 'CLEARED')
                    self.assertEqual(self.row_paths('STALE'), [path])
                    self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def test_invalid_values_degrade(self):
        """Each invalid value degrades with the own fault; a heal and a clear keep recordings."""
        for name, (retention, expected) in INVALID_CASES.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(params_file=self.write_params(retention), **HEALING) as fm:
                    self.assertIsNotNone(fm.wait_line(r'Invalid rosbag retention configuration'),
                                         fm.output()[-3000:])
                    found = []
                    self.assertTrue(self.poll_own_fault(found), fm.output()[-3000:])
                    for text in expected:
                        self.assertIn(text, found[0].description)
                    self.assertIsNone(re.search(r'Rosbag retention rules: ', fm.output()))

                    path = self.record(fm, 'DEGRADED', 0.25)
                    mark = fm.mark()
                    self.heal('DEGRADED')
                    self.assertEqual(self.row_paths('DEGRADED'), [path])
                    self.assertIsNotNone(fm.wait_line(HEAL_KEEPS.format('DEGRADED'), since=mark),
                                         fm.output()[-3000:])
                    mark = fm.mark()
                    self.assertTrue(self.client.clear('DEGRADED').success)
                    self.assertIsNotNone(fm.wait_line(CLEAR_KEEPS.format('DEGRADED'), since=mark),
                                         fm.output()[-3000:])
                    self.assertEqual(self.row_paths('DEGRADED'), [path])
                    self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def per_source(self, *codes):
        """Write a fault thresholds file that makes each of `codes` per_source; return its path."""
        path = os.path.join(os.path.dirname(self.db), 'thresholds.yaml')
        with open(path, 'w') as handle:
            yaml.safe_dump({code: {'per_source': True} for code in codes}, handle)
        return path

    def record_rows(self, code):
        """Return (owner, file_path) of every stored rosbag row of `code`."""
        conn = sqlite3.connect(self.db, timeout=30)
        try:
            return conn.execute('SELECT owner, file_path FROM rosbag_files WHERE fault_code = ? '
                                'ORDER BY id', (code,)).fetchall()
        finally:
            conn.close()

    def answered(self, future):
        rclpy.spin_until_future_complete(self.client.node, future, timeout_sec=EVENT_TIMEOUT_SEC)
        self.assertTrue(future.done(), 'a request got no answer')
        return future.result()

    def fault_status(self, code):
        """Read the stored status of `code` from the fault database itself."""
        conn = sqlite3.connect(self.db, timeout=30)
        try:
            rows = conn.execute('SELECT status FROM faults WHERE fault_code = ?',
                                (code,)).fetchall()
        finally:
            conn.close()
        return rows[0][0] if rows else None

    def test_delete_refused_while_a_linked_report_waits(self):
        """
        A delete is refused while a report of a linked fault waits in the writer.

        The test holds the write lock of the audit database, so the writer stops in the audit
        append of a clear of another fault, inside the core. A report of the linked fault queues
        behind it, and the delete waits for the core mutex. Whichever of the two runs first after
        the release, the delete is refused and the rows stay.
        """
        audit_db = os.path.join(os.path.dirname(self.db), 'audit.db')
        params = {'snapshots.rosbag.auto_cleanup': False, 'audit_log.enabled': True,
                  'audit_log.database_path': audit_db}
        with self.fm_run(**params) as fm:
            path = self.record(fm, 'LINKED', 0.25)
            recording_id = os.path.basename(path)
            self.assertTrue(self.client.clear('LINKED').success)
            self.assertTrue(self.client.report('OTHER').accepted)
            self.assertEqual(self.row_paths('LINKED'), [path])
            lock = sqlite3.connect(audit_db, isolation_level=None, timeout=30.0)
            lock.execute('BEGIN EXCLUSIVE')
            try:
                clear = self.client.clear_async('OTHER')
                # Committed in the fault database: the writer now waits in the audit append.
                self.assertTrue(poll(lambda: self.fault_status('OTHER') == 'CLEARED'),
                                fm.output()[-3000:])
                mark = fm.mark()
                report = self.client.report_async('LINKED', SEVERITY_CRITICAL)
                self.assertIsNotNone(fm.wait_line(r'Report LINKED queued behind \d+ job\(s\)',
                                                  since=mark), fm.output()[-3000:])
                delete = self.client.delete_rosbag_async(recording_id, ['LINKED'])
                self.assertIsNotNone(fm.wait_line(f"DeleteRosbag of '{recording_id}' requested",
                                                  since=mark), fm.output()[-3000:])
            finally:
                lock.execute('ROLLBACK')
                lock.close()
            refused = self.answered(delete)
            self.assertFalse(refused.success, 'the delete ran while a report of its fault waited')
            # fault_active when the writer took the core mutex first and confirmed LINKED.
            self.assertIn(refused.error_code, ('storage_unavailable', 'fault_active'),
                          refused.error_message)
            # A confirmation of LINKED may add a recording of its own.
            self.assertIn(path, self.row_paths('LINKED'))
            self.assertTrue(os.path.isdir(path), f'{path} is gone')
            self.assertTrue(self.answered(clear).success)
            self.assertTrue(self.answered(report).accepted)
            # The writer waited in the audit append until the release: the clear is audited.
            conn = sqlite3.connect(audit_db, timeout=30)
            try:
                audited = conn.execute('SELECT status FROM audit_log WHERE fault_code = ? '
                                       'AND status = ?', ('OTHER', 'CLEARED')).fetchall()
            finally:
                conn.close()
            self.assertEqual(audited, [('CLEARED',)])

    def test_delete_waits_only_for_reports_of_its_linked_record(self):
        """
        A per_source code: the delete waits for a report of its linked record, not of another.

        The recording is linked to the record of source A, CLEARED. As in the test above, a
        report of the code queues in the writer while the delete waits for the core mutex. A
        report of source B does not hold the delete back: it deletes, with one audit record of
        the record of A. A report of A holds it back, whichever runs first after the release.
        """
        code = 'LINKED_PS'
        linked = '/linked_a'
        for reporter, deletes in (('/linked_b', True), (linked, False)):
            with self.subTest(reporter=reporter):
                self.new_scratch()
                audit_db = os.path.join(os.path.dirname(self.db), 'audit.db')
                params = {'snapshots.rosbag.auto_cleanup': False, 'audit_log.enabled': True,
                          'audit_log.database_path': audit_db,
                          'fault_thresholds.config_file': self.per_source(code)}
                with self.fm_run(**params) as fm:
                    path = self.record(fm, code, 0.25, source_id=linked)
                    recording_id = os.path.basename(path)
                    self.assertTrue(self.client.clear(code, linked).success)
                    self.assertTrue(self.client.report('OTHER').accepted)
                    self.assertEqual(self.record_rows(code), [(linked, path)])
                    lock = sqlite3.connect(audit_db, isolation_level=None, timeout=30.0)
                    lock.execute('BEGIN EXCLUSIVE')
                    try:
                        clear = self.client.clear_async('OTHER')
                        # Committed in the fault database: the writer waits in the audit append.
                        self.assertTrue(poll(lambda: self.fault_status('OTHER') == 'CLEARED'),
                                        fm.output()[-3000:])
                        mark = fm.mark()
                        report = self.client.report_async(code, SEVERITY_CRITICAL, reporter)
                        self.assertIsNotNone(
                            fm.wait_line(rf'Report {code} queued behind \d+ job\(s\)',
                                         since=mark), fm.output()[-3000:])
                        delete = self.client.delete_rosbag_async(recording_id, [code])
                        self.assertIsNotNone(
                            fm.wait_line(f"DeleteRosbag of '{recording_id}' requested",
                                         since=mark), fm.output()[-3000:])
                    finally:
                        lock.execute('ROLLBACK')
                        lock.close()
                    answer = self.answered(delete)
                    self.assertTrue(self.answered(clear).success)
                    self.assertTrue(self.answered(report).accepted)
                    conn = sqlite3.connect(audit_db, timeout=30)
                    try:
                        # The writer waited in the audit append until the release.
                        self.assertEqual(conn.execute(
                            'SELECT status FROM audit_log WHERE fault_code = ? AND status = ?',
                            ('OTHER', 'CLEARED')).fetchall(), [('CLEARED',)])
                        deleted = conn.execute(
                            'SELECT owner, status FROM audit_log WHERE fault_code = ? '
                            "AND transition = 'rosbag_deleted'", (code,)).fetchall()
                    finally:
                        conn.close()
                    if deletes:
                        self.assertTrue(answer.success, answer.error_message)
                        self.assertEqual(deleted, [(linked, 'CLEARED')])
                        self.assertNotIn((linked, path), self.record_rows(code))
                    else:
                        self.assertFalse(answer.success,
                                         'the delete ran while a report of its record waited')
                        # fault_active when the writer took the core mutex first.
                        self.assertIn(answer.error_code, ('storage_unavailable', 'fault_active'),
                                      answer.error_message)
                        self.assertEqual(deleted, [])
                        self.assertIn((linked, path), self.record_rows(code))
                        self.assertTrue(os.path.isdir(path), f'{path} is gone')

    def test_delete_needs_cleared_or_healed(self):
        """A linked fault stored with a status other than CLEARED or HEALED blocks DeleteRosbag."""
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            path = self.record(fm, 'ODD', 0.25)
            recording_id = os.path.basename(path)
            self.assertTrue(self.client.clear('ODD').success)
            self.assertEqual(self.row_paths('ODD'), [path])
            # A status the fault manager never writes.
            sqlite_exec(self.db, 'UPDATE faults SET status = ? WHERE fault_code = ?',
                        'SUSPENDED', 'ODD')
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listing.success, listing.error_message)
            self.assertEqual(list(listing.recording_ids), [recording_id])
            self.assertEqual(list(listing.deletable), [False])
            refused = self.client.delete_rosbag(recording_id, ['ODD'])
            self.assertFalse(refused.success)
            self.assertEqual(refused.error_code, 'fault_active', refused.error_message)
            self.assertEqual(list(refused.active_fault_codes), ['ODD'])
            self.assertEqual(self.row_paths('ODD'), [path])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')

            sqlite_exec(self.db, 'UPDATE faults SET status = ? WHERE fault_code = ?',
                        'CLEARED', 'ODD')
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertEqual(list(listing.deletable), [True])
            deleted = self.client.delete_rosbag(recording_id, ['ODD'])
            self.assertTrue(deleted.success, deleted.error_message)
            self.assertEqual(self.row_paths('ODD'), [])
