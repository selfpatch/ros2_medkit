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
The retention field min_free_disk_mb against a real fault_manager_node on SQLite.

Other writers move the free space of a shared filesystem. The cases that need the floor met or
broken by a known amount therefore start the fault manager with a test capacity file
(ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE): its free space is the capacity less the regular files
under the storage path. The test computes the same sum with its own walk, sets the capacity so that
the floor is met after an exact number of removals, and asserts its precondition from its own
computation. One case keeps the real measurement, with a floor far above the free space.
"""

import math
import os
import pathlib
import re
import stat
import sys
import time

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    bag_dirs, FLOOR_PASS, HEALING, MESSAGE_SIZE, MIB, NS_PER_SEC, poll, RetentionCase, rules,
    SEVERITY_CRITICAL, SEVERITY_ERROR, SEVERITY_WARN, SIZE_SLACK, sqlite_exec, SWEEP_EVERY_SECOND,
    SWEEP_LINE,
)
import yaml  # noqa: E402

POLICY_LINE = r'Rosbag retention rules: (.*)'
FREE_REMOVAL = r'Recording removed: (\S+) \(min_free_disk_mb\)'
BELOW_FLOOR = r'free-space pass stopped below snapshots\.rosbag\.retention\.min_free_disk_mb'
CAPACITY_ENV = 'ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE'
CAPACITY_WARN = (r'Free space is computed from (\S+) \(ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE\), '
                 r'not measured\. This is a test setting; never set it on a robot\.')
# No cap, a quota far above what the cases write, and a clear that keeps.
COMMON = {'snapshots.rosbag.max_bags_per_fault': 0,
          'snapshots.rosbag.max_total_storage_mb': 4000,
          'snapshots.rosbag.auto_cleanup': False}
PRIORITIES = {'severity.WARN.priority': 10, 'severity.ERROR.priority': 50,
              'severity.CRITICAL.priority': 100}
# The periodic pass stays out of the store-time cases.
NO_PERIODIC_PASS = {'sweep_interval_sec': 86400}
RECORD_MIB = 8
FLOOR_MB = 64
FLOOR = FLOOR_MB * MIB
# The real filesystem case puts the floor this far above the measured free space.
REAL_MARGIN = 20 * 1024 * MIB

INVALID_CASES = {
    'negative': ({'min_free_disk_mb': -1}, ['min_free_disk_mb', 'got -1']),
    'string': ({'min_free_disk_mb': '10'}, ['min_free_disk_mb', 'string']),
}


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


def free_bytes(path):
    """Return the bytes available on the filesystem of `path` or of its nearest existing parent."""
    while not os.path.exists(path):
        path = os.path.dirname(path)
    stats = os.statvfs(path)
    return stats.f_bavail * stats.f_frsize


def regular_bytes(path):
    """Return the sizes of the regular files under `path`, symlinks not followed; 0 when absent."""
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            info = os.lstat(os.path.join(root, name))
            if stat.S_ISREG(info.st_mode):
                total += info.st_size
    return total


class TestRosbagFreeSpace(RetentionCase):

    def capacity_file(self):
        return os.path.join(os.path.dirname(self.db), 'capacity')

    def set_capacity(self, capacity):
        """Replace the capacity file in one step, so the fault manager never reads half of it."""
        self.assertIsInstance(capacity, int)
        staged = self.capacity_file() + '.new'
        with open(staged, 'w') as handle:
            handle.write(f'{capacity}\n')
        os.replace(staged, self.capacity_file())
        return capacity

    def used(self):
        return regular_bytes(self.storage)

    def write_params(self, retention):
        """Write a parameters file holding `retention` under snapshots.rosbag.retention."""
        path = os.path.join(os.path.dirname(self.db), 'retention.yaml')
        tree = {'fault_manager': {'ros__parameters': {'snapshots': {'rosbag': {
            'retention': retention}}}}}
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def policy(self, fm):
        policy = fm.wait_line(POLICY_LINE)
        self.assertIsNotNone(policy, fm.output()[-3000:])
        return policy.group(1)

    def capacity_run(self, retention, **overrides):
        """Start a fault manager with the floor, `retention` and the test capacity file."""
        return self.fm_run(env_extra={CAPACITY_ENV: self.capacity_file()}, **COMMON, **overrides,
                           **rules({**retention, 'min_free_disk_mb': FLOOR_MB}))

    def assert_test_capacity(self, fm):
        """Fail unless the startup WARN names the capacity file and the rules hold the floor."""
        self.assert_rules_valid(fm)
        self.assertIn(f'floor: {FLOOR_MB} MB', self.policy(fm))
        warned = fm.wait_line(CAPACITY_WARN)
        self.assertIsNotNone(warned, fm.output()[-3000:])
        self.assertEqual(warned.group(1), self.capacity_file())
        self.assertEqual(fm.count_lines(CAPACITY_WARN), 1)

    def assert_pass(self, end, removed, met, free):
        """Check the end line of a test-capacity pass: removals, met, the free bytes it saw."""
        self.assertEqual((end.group(1), end.group(4), end.group(5)),
                         (str(removed), met, 'test-capacity'), end.string)
        self.assertEqual(int(end.group(2)), free, end.string)
        self.assertEqual(int(end.group(3)), FLOOR, end.string)

    def free_removals(self, fm, since, until):
        """Return the recording ids the floor removed between two line indexes, in order."""
        found = (re.search(FREE_REMOVAL, line) for line in fm.lines_between(since, until))
        return [match.group(1) for match in found if match]

    def check_store_drops_new(self, code, retention, higher=()):
        """
        Check that a new recording of `code` below the floor is dropped when nothing else can go.

        The floor is met when `code` confirms, so the open-time check lets it start; the stored
        recording breaks it, and the pass drops it. `higher` holds (code, path) of recordings it
        may not delete.
        """
        used = self.used()
        capacity = self.set_capacity(used + FLOOR + RECORD_MIB * MIB // 2)
        # The open-time check passes, and the payload alone breaks the floor at the store.
        self.assertGreaterEqual(capacity - used, FLOOR)
        self.assertLess(capacity - used - RECORD_MIB * MIB, FLOOR)
        with self.capacity_run({**retention, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            mark = fm.mark()
            self.client.publish_bytes(RECORD_MIB * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report(code, SEVERITY_WARN).accepted)
            end, index = self.wait_floor_pass(fm, since=mark)
            created = fm.wait_line(rf'Bag file created: (\S*fault_{code}_\d+)', since=mark)
            self.assertIsNotNone(created, fm.output()[-3000:])
            path = created.group(1)
            dropped = fm.wait_line(
                rf"Recording '{re.escape(path)}' \((\d+) bytes\) dropped.*min_free_disk_mb",
                since=mark)
            self.assertIsNotNone(dropped, fm.output()[-3000:])
            self.assertGreaterEqual(int(dropped.group(1)), RECORD_MIB * MIB)
            self.assert_pass(end, 1, 'true', capacity - self.used())
            self.assertEqual(self.free_removals(fm, mark, index), [])
            self.assertEqual(fm.count_lines(BELOW_FLOOR, since=mark), 0, fm.output()[-3000:])
            self.assert_recording_gone(code, path)
            for other, kept in higher:
                self.assert_recording_present(other, kept)

    def test_store_deletes_lower_priorities_first(self):
        """After a store the floor deletes WARN recordings oldest first until it is met."""
        with self.fm_run(**COMMON, **rules(PRIORITIES)) as fm:
            self.assert_rules_valid(fm)
            warns = [self.record(fm, code, RECORD_MIB, severities={code: SEVERITY_WARN})
                     for code in ('WARN_1', 'WARN_2', 'WARN_3')]
        sizes = [regular_bytes(path) for path in warns]
        used = self.used()
        # The floor is met after two removals; the new recording is its payload plus some slack.
        estimate = RECORD_MIB * MIB + int(SIZE_SLACK) // 2
        capacity = self.set_capacity(used + FLOOR + estimate - sizes[0] - sizes[1] // 2)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            mark = fm.mark()
            critical = self.record(fm, 'CRIT', RECORD_MIB, severities={'CRIT': SEVERITY_CRITICAL})
            end, index = self.wait_floor_pass(fm, since=mark)
            # The state the pass started from: one removal is not enough, two are.
            at_store = capacity - used - regular_bytes(critical)
            self.assertLess(at_store, FLOOR)
            self.assertLess(at_store + sizes[0], FLOOR)
            self.assertGreaterEqual(at_store + sizes[0] + sizes[1], FLOOR)
            self.assert_pass(end, 2, 'true', capacity - self.used())
            self.assertEqual(self.free_removals(fm, mark, index),
                             [os.path.basename(path) for path in warns[:2]])
            self.assertEqual(fm.count_lines(BELOW_FLOOR, since=mark), 0, fm.output()[-3000:])
            self.assert_recording_gone('WARN_1', warns[0])
            self.assert_recording_gone('WARN_2', warns[1])
            self.assert_recording_present('WARN_3', warns[2])
            self.assert_recording_present('CRIT', critical)

    def test_store_that_kept_nothing_posts_no_pass(self):
        """A recording the cap discards at its store posts no floor pass."""
        capped = {'fault_codes.CAPPED.max_bags': 1, 'fault_codes.CAPPED.priority': 50,
                  'fault_codes.LATER.priority': 10, 'fault_codes.LATER.on_cleared': 'delete'}
        with self.fm_run(**COMMON, **rules(capped)) as fm:
            self.assert_rules_valid(fm)
            stored = self.record(fm, 'CAPPED', RECORD_MIB)
            # The clear keeps the recording; the next FAILED report confirms again and records.
            self.assertTrue(self.client.clear('CAPPED').success)
            self.assertEqual(self.row_paths('CAPPED'), [stored])
        # The stored row is newer than any recording to come: max_bags 1 keeps it, drops the next.
        future_ns = time.time_ns() + 365 * 86400 * NS_PER_SEC
        sqlite_exec(self.db, 'UPDATE rosbag_files SET created_at_ns = ? WHERE fault_code = ?',
                    future_ns, 'CAPPED')
        capacity = self.set_capacity(self.used() + FLOOR - MIB)
        with self.capacity_run({**capped, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            mark = fm.mark()
            self.client.publish_bytes(RECORD_MIB * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('CAPPED').accepted)
            created = fm.wait_line(r'Bag file created: (\S*fault_CAPPED_\d+)', since=mark)
            self.assertIsNotNone(created, fm.output()[-3000:])
            discarded = fm.wait_line(r'Recording removed: (\S+) \(its max_bags\)', since=mark)
            self.assertIsNotNone(discarded, fm.output()[-3000:])
            self.assertEqual(discarded.group(1), os.path.basename(created.group(1)))
            # A pass after this store would act: the floor is broken.
            self.assertLess(capacity - self.used(), FLOOR)

            # The worker runs its jobs in order. A later store posts its pass, and a clear posts
            # its removal after it: once the clear's job ran, every pass posted before it ran.
            self.set_capacity(self.used() + FLOOR + 8 * RECORD_MIB * MIB)
            self.record(fm, 'LATER', RECORD_MIB)
            self.assertTrue(self.client.clear('LATER').success)
            cleaned = fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'LATER'", since=mark)
            self.assertIsNotNone(cleaned, fm.output()[-3000:])
            passes = [re.search(FLOOR_PASS, line) for line in fm.lines_between(mark, fm.mark())]
            passes = [match for match in passes if match]
            self.assertEqual([(match.group(1), match.group(4)) for match in passes],
                             [('0', 'true')], fm.output()[-3000:])
            self.assertEqual(fm.count_lines(BELOW_FLOOR, since=mark), 0, fm.output()[-3000:])
            self.assertFalse(os.path.exists(created.group(1)))
            self.assert_recording_present('CAPPED', stored)

    def test_store_never_deletes_higher(self):
        """Only CRITICAL recordings exist: a WARN recording below the floor is dropped instead."""
        with self.fm_run(**COMMON, **rules(PRIORITIES)) as fm:
            critical = [(code, self.record(fm, code, RECORD_MIB,
                                           severities={code: SEVERITY_CRITICAL}))
                        for code in ('CRIT_1', 'CRIT_2')]
        self.check_store_drops_new('WARN_NEW', PRIORITIES, higher=critical)

    def test_keep_does_not_break_the_floor(self):
        """over_quota: keep does not keep a recording that leaves free space below the floor."""
        self.check_store_drops_new('KEEPER', {'fault_codes.KEEPER.over_quota': 'keep',
                                              'fault_codes.KEEPER.priority': 1000})

    def test_open_refused_below_the_floor(self):
        """
        Below the floor with nothing at the fault's priority to delete, no recording starts.

        The ring buffer stays: the next recording holds what was buffered before the refusal.
        """
        self.set_capacity(self.used() + FLOOR + 8 * RECORD_MIB * MIB)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            mark = fm.mark()
            held = self.record(fm, 'CRIT_HELD', RECORD_MIB,
                               severities={'CRIT_HELD': SEVERITY_CRITICAL})
            end, _ = self.wait_floor_pass(fm, since=mark)
            self.assertEqual((end.group(1), end.group(4)), ('0', 'true'), end.string)

            self.client.publish_bytes(RECORD_MIB * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            capacity = self.set_capacity(self.used() + FLOOR - MIB)
            self.assertLess(capacity - self.used(), FLOOR)
            known = bag_dirs(self.storage)
            mark = fm.mark()
            self.assertTrue(self.client.report('WARN_OPEN', SEVERITY_WARN).accepted)
            refused = fm.wait_line(r"Not recording fault 'WARN_OPEN': .*min_free_disk_mb",
                                   since=mark)
            self.assertIsNotNone(refused, fm.output()[-3000:])
            self.assertEqual(bag_dirs(self.storage), known)
            self.assertEqual(self.row_paths('WARN_OPEN'), [])

            self.set_capacity(self.used() + FLOOR + 8 * RECORD_MIB * MIB)
            self.assertTrue(self.client.clear('WARN_OPEN').success)
            mark = fm.mark()
            self.assertTrue(self.client.report('WARN_OPEN', SEVERITY_WARN).accepted)
            done = fm.wait_line(r'Bag file created: (\S*fault_WARN_OPEN_\d+)', since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            self.check_size(done.group(1), RECORD_MIB)
            self.assert_recording_present('CRIT_HELD', held)

    def test_missing_nested_path_is_measured_on_its_ancestor(self):
        """A storage path not created yet is measured on the filesystem of its nearest parent."""
        root = os.path.dirname(self.db)
        self.storage = os.path.join(root, 'not', 'yet')
        self.assertFalse(os.path.exists(os.path.join(root, 'not')))
        floor_mb = math.ceil((free_bytes(root) + REAL_MARGIN) / MIB)
        with self.fm_run(**COMMON, **rules({**PRIORITIES, **SWEEP_EVERY_SECOND,
                                            'min_free_disk_mb': floor_mb})) as fm:
            self.assert_rules_valid(fm)
            self.assertEqual(fm.count_lines(CAPACITY_WARN), 0, fm.output()[-3000:])
            self.assertLess(free_bytes(root), floor_mb * MIB)
            self.client.publish_bytes(RECORD_MIB * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            mark = fm.mark()
            self.assertTrue(self.client.report('NESTED', SEVERITY_WARN).accepted)
            refused = fm.wait_line(r"Not recording fault 'NESTED': .*min_free_disk_mb",
                                   since=mark)
            self.assertIsNotNone(refused, fm.output()[-3000:])
            self.assertFalse(os.path.exists(os.path.join(root, 'not')))
            end, _ = self.wait_floor_pass(fm)
            self.assertEqual((end.group(1), end.group(4), end.group(5)),
                             ('0', 'false', 'filesystem'), end.string)

    def test_periodic_pass_has_no_priority_limit(self):
        """With no recording being made the pass deletes in eviction order, the highest last."""
        recorded = [('ERR_ACTIVE', SEVERITY_ERROR), ('WARN_ACTIVE', SEVERITY_WARN),
                    ('WARN_CLEARED', SEVERITY_WARN), ('CRIT_ACTIVE', SEVERITY_CRITICAL),
                    ('WARN_HEALED', SEVERITY_WARN), ('ERR_CLEARED', SEVERITY_ERROR)]
        severities = dict(recorded)
        paths = {}
        with self.fm_run(**COMMON, **HEALING, **rules(PRIORITIES)) as fm:
            self.assert_rules_valid(fm)
            for code, _ in recorded:
                paths[code] = self.record(fm, code, RECORD_MIB, severities=severities)
            self.assertTrue(self.client.clear('WARN_CLEARED').success)
            self.assertTrue(self.client.clear('ERR_CLEARED').success)
            self.heal('WARN_HEALED')
        # Lowest priority first; inside one priority cleared, healed, active; then oldest first.
        expected = ['WARN_CLEARED', 'WARN_HEALED', 'WARN_ACTIVE', 'ERR_CLEARED', 'ERR_ACTIVE',
                    'CRIT_ACTIVE']
        # Free space is 0 now, and deleting every recording still leaves it below the floor.
        capacity = self.set_capacity(self.used())
        self.assertLess(capacity, FLOOR)
        with self.capacity_run({**PRIORITIES, **SWEEP_EVERY_SECOND}, **HEALING) as fm:
            self.assert_test_capacity(fm)
            self.assertEqual(self.client.get_fault('WARN_HEALED').fault.status, 'HEALED')
            self.assertEqual(self.client.get_fault('ERR_CLEARED').fault.status, 'CLEARED')
            end, index = self.wait_floor_pass(fm)
            self.assert_pass(end, 6, 'false', capacity)
            self.assertEqual(self.free_removals(fm, 0, index),
                             [os.path.basename(paths[code]) for code in expected])
            below = [line for line in fm.lines_between(0, index) if re.search(BELOW_FLOOR, line)]
            self.assertEqual(len(below), 1, below)
            self.assertEqual(bag_dirs(self.storage), [])
            self.assertEqual(self.stored_rows(), [])

    def test_floor_off(self):
        """min_free_disk_mb: 0 is a configured retention with no floor: no pass, no removal."""
        with self.fm_run(**COMMON, **rules({'min_free_disk_mb': 0,
                                            'defaults.max_age_sec.cleared': 3600,
                                            **SWEEP_EVERY_SECOND})) as fm:
            self.assert_rules_valid(fm)
            policy = self.policy(fm)
            self.assertIn('floor: off', policy)
            self.assertIn('sweep: every 1 s', policy)
            mark = fm.mark()
            path = self.record(fm, 'FLOOR_OFF', RECORD_MIB,
                               severities={'FLOOR_OFF': SEVERITY_ERROR})
            _, stored = fm.wait_line_at(r'Bag file created: ', since=mark)
            # The worker runs posted jobs before its periodic job: a pass posted by the store has
            # run once a periodic pass that started after the store ended.
            _, first = fm.wait_line_at(SWEEP_LINE, since=stored + 1)
            self.assertIsNotNone(first, fm.output()[-3000:])
            second, _ = fm.wait_line_at(SWEEP_LINE, since=first + 1)
            self.assertIsNotNone(second, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FLOOR_PASS), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FREE_REMOVAL), 0, fm.output()[-3000:])
            self.assert_recording_present('FLOOR_OFF', path)

    def test_invalid_values_degrade(self):
        """Each invalid value degrades with the own fault naming the key; no floor pass runs."""
        for name, (retention, expected) in INVALID_CASES.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(params_file=self.write_params(retention)) as fm:
                    self.assertIsNotNone(fm.wait_line(r'Invalid rosbag retention configuration'),
                                         fm.output()[-3000:])
                    found = []

                    def confirmed():
                        found[:] = [fault for fault in self.own_faults()
                                    if fault.status == 'CONFIRMED']
                        return bool(found)

                    self.assertTrue(poll(confirmed), fm.output()[-3000:])
                    for text in expected:
                        self.assertIn(text, found[0].description)
                    self.assertIsNone(re.search(POLICY_LINE, fm.output()))
                    self.assertEqual(fm.count_lines(FLOOR_PASS), 0, fm.output()[-3000:])
