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
The retention fields max_bags and keep_first against a real fault_manager_node on a SQLite file.

Each test starts the fault manager as its own process, confirms faults over the ROS services and
reads the outcome from the services, the database file and the bag directory. A new recording of
a fault code needs a new confirmation, so a fault is cleared before it is recorded again.
"""

import os
import pathlib
import re
import sys

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    bag_dirs, MESSAGE_SIZE, MIB, poll, RetentionCase, rules, SEVERITY_CRITICAL, SEVERITY_WARN,
    sqlite_exec, sqlite_rows, storage_bytes,
)
import yaml  # noqa: E402

IGNORED_KEEP_FIRST = r"keep_first of fault '{}' is ignored"
UNREADABLE = r"Could not read fault '{}'"
QUOTA_FAILED = r'Failed to enforce the rosbag storage limit'

NOT_RECORDING = (r"Not recording fault '{}': .* \(stored (\d+) bytes, freed by the cap (\d+), "
                 r'evictable (\d+)\)')

# Each invalid value, the texts the own fault's description must hold.
INVALID_CASES = {
    'max_bags below 0': ({'defaults': {'max_bags': -1}}, ['defaults.max_bags', '-1']),
    'max_bags as a string': ({'severity': {'ERROR': {'max_bags': '3'}}},
                             ['severity.ERROR.max_bags', 'string']),
    'max_bags as a double': ({'fault_codes': {'INVALID': {'max_bags': 2.5}}},
                             ['fault_codes.INVALID.max_bags', 'double']),
    'keep_first as a string': ({'patterns': {'any': {'match': 'X.*', 'keep_first': 'yes'}},
                                'pattern_order': ['any']}, ['patterns.any.keep_first', 'string']),
}


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagMaxBags(RetentionCase):

    def test_keep_first_plus_newest(self):
        self.check_keep_first_plus_newest()

    def test_cap_per_rule(self):
        """max_bags 3 without keep_first: of five recordings the three newest stay."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.CAPPED.max_bags': 3})}) as fm:
            self.assert_rules_valid(fm)
            paths = self.record_cycle(fm, 'CAPPED', 5)
            self.assert_kept('CAPPED', paths[2:], paths)

    def test_endpoints(self):
        """max_bags 0 is no cap; keep_first needs a cap of 2 or more and warns once per store."""
        cases = {
            'max_bags 0 with keep_first: every recording stays': (0, 1, 3, lambda p: p, True),
            'max_bags 1 with keep_first: the newest stays': (1, 3, 3, lambda p: p[-1:], True),
            'max_bags 2 with keep_first: the first and the newest stay':
                (2, 1, 4, lambda p: [p[0], p[-1]], False),
        }
        for name, (max_bags, global_cap, count, kept, warns) in cases.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': global_cap,
                                    'snapshots.rosbag.auto_cleanup': False,
                                    **rules({'fault_codes.EDGE.max_bags': max_bags,
                                             'fault_codes.EDGE.keep_first': True})}) as fm:
                    self.assert_rules_valid(fm)
                    mark = fm.mark()
                    paths = self.record_cycle(fm, 'EDGE', count)
                    self.assert_kept('EDGE', kept(paths), paths)
                    self.assertEqual(
                        fm.count_lines(IGNORED_KEEP_FIRST.format('EDGE'), since=mark),
                        count if warns else 0, fm.output()[-3000:])

    def test_no_rule_for_the_code(self):
        """A code no level gives max_bags keeps max_bags_per_fault; a ruled code keeps its own."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 2,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.RULED.max_bags': 3})}) as fm:
            self.assert_rules_valid(fm)
            other = self.record_cycle(fm, 'UNRULED', 3)
            ruled = self.record_cycle(fm, 'RULED', 4)
            self.assert_kept('UNRULED', other[1:], other)
            self.assert_kept('RULED', ruled[1:], ruled)

    def test_levels_resolve_field_by_field(self):
        """max_bags from the severity and keep_first from the fault code make one rule."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'severity.WARN.max_bags': 2,
                                     'fault_codes.MIXED.keep_first': True})}) as fm:
            self.assert_rules_valid(fm)
            paths = self.record_cycle(fm, 'MIXED', 4, severity=SEVERITY_WARN)
            self.assert_kept('MIXED', [paths[0], paths[-1]], paths)

    def test_severity_change_moves_the_cap(self):
        """A fault that becomes CRITICAL takes the CRITICAL cap for every recording of it."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'severity.WARN.max_bags': 2,
                                     'severity.CRITICAL.max_bags': 4})}) as fm:
            self.assert_rules_valid(fm)
            warn = self.record_cycle(fm, 'RISING', 3, severity=SEVERITY_WARN)
            self.assert_kept('RISING', warn[1:], warn)
            self.assertTrue(self.client.clear('RISING').success)
            critical = self.record_cycle(fm, 'RISING', 3, severity=SEVERITY_CRITICAL)
            self.assertEqual(self.client.get_fault('RISING').fault.severity, SEVERITY_CRITICAL)
            paths = warn + critical
            self.assert_kept('RISING', paths[2:], paths)

    def test_clear_follows_the_rule(self):
        """The clear deletes the recordings only when the fault's own max_bags is 1."""
        with self.subTest('global 1, rule 3: the clear keeps the recordings'):
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                                'snapshots.rosbag.auto_cleanup': True,
                                **rules({'fault_codes.KEPT.max_bags': 3})}) as fm:
                self.assert_rules_valid(fm)
                paths = []
                for _ in range(2):
                    paths.append(self.record(fm, 'KEPT', 0.25))
                    mark = fm.mark()
                    self.assertTrue(self.client.clear('KEPT').success)
                    self.assertIsNotNone(
                        fm.wait_line(r"Fault 'KEPT' cleared; keeping its recordings", since=mark),
                        fm.output()[-3000:])
                    self.assert_kept('KEPT', paths, paths)

        with self.subTest('global 3, rule 1: the clear deletes the recording'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 3,
                                'snapshots.rosbag.auto_cleanup': True,
                                **rules({'fault_codes.DELETED.max_bags': 1})}) as fm:
                self.assert_rules_valid(fm)
                path = self.record(fm, 'DELETED', 0.25)
                mark = fm.mark()
                self.assertTrue(self.client.clear('DELETED').success)
                self.assertIsNotNone(
                    fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'DELETED'",
                                 since=mark), fm.output()[-3000:])
                self.assert_recording_gone('DELETED', path)

    def test_keep_first_evicted_last_within_its_status(self):
        """One priority: the unprotected cleared, then the protected cleared, then the active."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.PROTECTED.max_bags': 3,
                                     'fault_codes.PROTECTED.keep_first': True})}) as fm:
            self.assert_rules_valid(fm)
            first, second = self.record_cycle(fm, 'PROTECTED', 2, mib=2)
            active = self.record(fm, 'ACTIVE', 2)
            self.assertTrue(self.client.clear('PROTECTED').success)

            self.record(fm, 'NEW_1', 2)
            self.assert_recording_gone('PROTECTED', second)
            self.assert_recording_present('PROTECTED', first)
            self.assert_recording_present('ACTIVE', active)

            self.record(fm, 'NEW_2', 2)
            self.assert_recording_gone('PROTECTED', first)
            self.assert_recording_present('ACTIVE', active)

            self.record(fm, 'NEW_3', 2)
            self.assert_recording_gone('ACTIVE', active)

    def test_shared_recording_protected_by_one_code(self):
        """A burst first for its keep_first code is protected, though not first for the other."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.auto_cleanup': False,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'fault_codes.GUARDED.max_bags': 3,
                                     'fault_codes.GUARDED.keep_first': True})}) as fm:
            self.assert_rules_valid(fm)
            older = self.record(fm, 'SHARING', 2)
            self.assertTrue(self.client.clear('SHARING').success)
            burst = self.record(fm, 'GUARDED', 2, burst=('SHARING',))
            plain = self.record(fm, 'PLAIN', 2)

            self.record(fm, 'FILL_1', 2)
            self.assert_recording_gone('SHARING', older)
            self.assert_recording_present('GUARDED', burst)
            self.assert_recording_present('SHARING', burst)

            self.record(fm, 'FILL_2', 2)
            self.assert_recording_gone('PLAIN', plain)
            self.assert_recording_present('GUARDED', burst)

    def test_burst_caps_each_code_by_its_rule(self):
        """Two codes that share every recording: each keeps the newest links its rule allows."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'fault_codes.BURST_TWO.max_bags': 2,
                                     'fault_codes.BURST_THREE.max_bags': 3})}) as fm:
            self.assert_rules_valid(fm)
            paths = []
            for index in range(4):
                if index:
                    self.assertTrue(self.client.clear('BURST_TWO').success)
                    self.assertTrue(self.client.clear('BURST_THREE').success)
                paths.append(self.record(fm, 'BURST_TWO', 0.25, burst=('BURST_THREE',)))
            self.assertEqual(sorted(self.row_paths('BURST_TWO')), sorted(paths[2:]))
            self.assertEqual(sorted(self.row_paths('BURST_THREE')), sorted(paths[1:]))
            self.assertEqual(bag_dirs(self.storage),
                             sorted(os.path.basename(path) for path in paths[1:]))

    def test_unreadable_fault_warns_once(self):
        """
        A fault the store cannot read keeps all its recordings, and the store names it once.

        With auto_cleanup the store reads the fault for its clear default and for its cap. Over the
        quota the store needs its rank too, evicts nothing and logs no second line. The store's
        read is the first statement after the column rename, so it fails in sqlite3_step.
        """
        hidden = 'ALTER TABLE faults RENAME COLUMN reporting_sources TO hidden_sources'
        restored = 'ALTER TABLE faults RENAME COLUMN hidden_sources TO reporting_sources'
        # The rule, the quota in MiB, the post-roll in MiB, whether the storage ends over quota.
        code_rule = {'fault_codes.UNREAD.max_bags': 2}
        cases = {
            'fault code rule, under the quota': (code_rule, 500, 0.25, False),
            'fault code rule, over the quota': (code_rule, 1, 0.75, True),
            'severity rule': ({'severity.ERROR.max_bags': 2}, 500, 0.25, False),
        }
        for name, (rule, quota_mb, post_mib, over) in cases.items():
            with self.subTest(name):
                self.new_scratch()
                db = self.db

                def break_fault_reads(_path, db=db):
                    sqlite_exec(db, hidden)

                with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                                    'snapshots.rosbag.auto_cleanup': True,
                                    'snapshots.rosbag.duration_after_sec': 3.0,
                                    'snapshots.rosbag.max_total_storage_mb': quota_mb,
                                    **rules(rule)}) as fm:
                    self.assert_rules_valid(fm)
                    older = self.record_cycle(fm, 'UNREAD', 2)
                    self.assertTrue(self.client.clear('UNREAD').success)
                    mark = fm.mark()
                    # The fault read fails from inside the post-fault window until the column
                    # returns.
                    try:
                        path, stored = self.record_growing(fm, 'UNREAD', post_mib,
                                                           during_window=break_fault_reads)
                    finally:
                        sqlite_exec(db, restored)
                    self.assertTrue(stored, fm.output()[-3000:])
                    self.assertEqual(fm.count_lines(UNREADABLE.format('UNREAD'), since=mark), 1,
                                     fm.output()[-3000:])
                    self.assertEqual(fm.count_lines(QUOTA_FAILED, since=mark), 0,
                                     fm.output()[-3000:])
                    # Any cap would remove the oldest; an unreadable fault is not capped.
                    self.assertEqual(sorted(self.row_paths('UNREAD')), sorted(older + [path]))
                    self.assertEqual(storage_bytes(self.storage) > quota_mb * MIB, over)

    def test_open_check_frees_the_keep_first_cap_loser(self):
        """
        The open-time check of a drop fault counts its second recording as freed by the cap.

        With keep_first the cap loser is the second recording, not the larger first one.
        """
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.max_total_storage_mb': 6,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.OPEN.max_bags': 2,
                                     'fault_codes.OPEN.keep_first': True,
                                     'fault_codes.OPEN.over_quota': 'drop',
                                     'fault_codes.HELD.priority': 100})}) as fm:
            self.assert_rules_valid(fm)
            first = self.record(fm, 'OPEN', 2)
            self.assertTrue(self.client.clear('OPEN').success)
            second = self.record(fm, 'OPEN', 1)
            self.assertTrue(self.client.clear('OPEN').success)
            held = self.record(fm, 'HELD', 2)
            sizes = {path: size for _, path, size, _ in sqlite_rows(self.db)}

            mark = fm.mark()
            self.client.publish_bytes(5 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('OPEN').accepted)
            refused = fm.wait_line(NOT_RECORDING.format('OPEN'), since=mark)
            self.assertIsNotNone(refused, fm.output()[-3000:])
            self.assertEqual(int(refused.group(1)), sum(sizes.values()))
            self.assertEqual(int(refused.group(2)), sizes[second])
            self.assertEqual(int(refused.group(3)), sizes[first])
            self.assertEqual(sorted(self.row_paths('OPEN')), sorted([first, second]))
            self.assert_recording_present('HELD', held)

    def write_params(self, retention):
        """Write a parameters file holding `retention` under snapshots.rosbag.retention."""
        path = os.path.join(os.path.dirname(self.db), 'retention.yaml')
        tree = {'fault_manager': {'ros__parameters': {'snapshots': {'rosbag': {
            'retention': retention}}}}}
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def test_invalid_values_degrade(self):
        """Each invalid value degrades the node with its own fault; the cap is the global one."""
        for name, (retention, expected) in INVALID_CASES.items():
            with self.subTest(name):
                self.new_scratch()
                retention = {**retention, 'fault_codes': {**retention.get('fault_codes', {}),
                                                          'DEGRADED': {'max_bags': 3}}}
                with self.fm_run(params_file=self.write_params(retention),
                                 **{'snapshots.rosbag.max_bags_per_fault': 1,
                                    'snapshots.rosbag.auto_cleanup': False}) as fm:
                    self.assertIsNotNone(fm.wait_line(r'Invalid rosbag retention configuration'),
                                         fm.output()[-3000:])
                    found = []
                    self.assertTrue(self.poll_own_fault(found), fm.output()[-3000:])
                    for text in expected:
                        self.assertIn(text, found[0].description)
                    self.assertIsNone(re.search(r'Rosbag retention rules: ', fm.output()))
                    paths = self.record_cycle(fm, 'DEGRADED', 2)
                    self.assert_kept('DEGRADED', paths[-1:], paths)

    def poll_own_fault(self, found):
        """Poll until the own fault is CONFIRMED; put it in `found`."""

        def confirmed():
            found[:] = [fault for fault in self.own_faults() if fault.status == 'CONFIRMED']
            return bool(found)

        return poll(confirmed)
