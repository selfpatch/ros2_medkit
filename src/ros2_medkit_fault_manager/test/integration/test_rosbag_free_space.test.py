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
import shutil
import sqlite3
import stat
import sys
import tempfile
import time

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    bag_dirs, FLOOR_PASS, has_permission_override, HEALING, MESSAGE_SIZE, MIB, NS_PER_SEC, poll,
    RetentionCase, rules, SEVERITY_CRITICAL, SEVERITY_ERROR, SEVERITY_WARN, SIZE_SLACK,
    sqlite_exec, SWEEP_EVERY_SECOND, SWEEP_LINE,
)
import yaml  # noqa: E402

POLICY_LINE = r'Rosbag retention rules: (.*)'
FREE_REMOVAL = r'Recording removed: (\S+) \(min_free_disk_mb\)'
FAILED_REMOVAL = r"Failed to remove recording '(\S+)' \(min_free_disk_mb\)"
BELOW_FLOOR = r'free-space pass stopped below snapshots\.rosbag\.retention\.min_free_disk_mb'
NO_RISE = (r'free-space pass ended below snapshots\.rosbag\.retention\.min_free_disk_mb .*: the '
           r'measured free space did not go up after removing a recording')
EXHAUSTED = r'no recording that this pass may delete is left'
DROPPED = r"Recording '(\S+)' \(\d+ bytes\) dropped, it does not fit .*min_free_disk_mb"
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
# A tmpfs: another filesystem than the scratch directory.
OTHER_FILESYSTEM = '/dev/shm'
WINDOW_OPEN = r'Recording [\d.]+s more after fault confirmation'
WINDOW_CLOSED = "Post-fault window of '{}' closed"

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


class CapacityGate:
    """
    Holds each read of the test capacity file while closed.

    Closed, the file is a pipe this side holds open for reading and writing: a read opens it at
    once and waits for data. open_with() puts a regular file back for later reads, then gives the
    waiting read its capacity and its end of file.
    """

    def __init__(self, path):
        self.path = path
        self.pipe = path + '.pipe'
        self.descriptor = None

    def close(self):
        os.mkfifo(self.pipe)
        self.descriptor = os.open(self.pipe, os.O_RDWR)
        staged = self.path + '.link'
        os.link(self.pipe, staged)
        os.replace(staged, self.path)

    def waiting_in(self, pid):
        """Return True while process `pid` has the pipe open: one of its reads waits."""
        pipe = os.stat(self.pipe)
        fds = f'/proc/{pid}/fd'
        for name in os.listdir(fds):
            try:
                info = os.stat(os.path.join(fds, name))
            except OSError:
                continue
            if (info.st_dev, info.st_ino) == (pipe.st_dev, pipe.st_ino):
                return True
        return False

    def open_with(self, capacity):
        text = f'{capacity}\n'
        staged = self.path + '.new'
        with open(staged, 'w') as handle:
            handle.write(text)
        os.replace(staged, self.path)
        os.write(self.descriptor, text.encode())
        self.release()

    def release(self):
        if self.descriptor is not None:
            os.close(self.descriptor)
            self.descriptor = None
        if os.path.lexists(self.pipe):
            os.unlink(self.pipe)


class CapacityRelay:
    """
    Holds every read of the test capacity file until the test answers it.

    Each read waits on a pipe of its own, which this side holds open for reading and writing.
    answer() puts the next pipe in place first, so the read after it waits too. finish() puts a
    regular file back for later reads.
    """

    def __init__(self, path):
        self.path = path
        self.count = 0
        self.pipe = None
        self.descriptor = None

    def _arm(self):
        self.count += 1
        pipe = f'{self.path}.pipe{self.count}'
        os.mkfifo(pipe)
        descriptor = os.open(pipe, os.O_RDWR)
        staged = self.path + '.link'
        os.link(pipe, staged)
        os.replace(staged, self.path)
        return pipe, descriptor

    def start(self):
        self.pipe, self.descriptor = self._arm()

    def waiting_in(self, pid):
        """Return True while process `pid` has the current pipe open: one of its reads waits."""
        pipe = os.stat(self.pipe)
        fds = f'/proc/{pid}/fd'
        for name in os.listdir(fds):
            try:
                info = os.stat(os.path.join(fds, name))
            except OSError:
                continue
            if (info.st_dev, info.st_ino) == (pipe.st_dev, pipe.st_ino):
                return True
        return False

    def _send(self, descriptor, pipe, capacity):
        os.write(descriptor, f'{capacity}\n'.encode())
        os.close(descriptor)
        os.unlink(pipe)

    def answer(self, capacity):
        pipe, descriptor = self.pipe, self.descriptor
        self.pipe, self.descriptor = self._arm()
        self._send(descriptor, pipe, capacity)

    def finish(self, capacity):
        """Answer a waiting read, if any, and every later read with `capacity`."""
        staged = self.path + '.new'
        with open(staged, 'w') as handle:
            handle.write(f'{capacity}\n')
        os.replace(staged, self.path)
        pipe, descriptor = self.pipe, self.descriptor
        self.pipe, self.descriptor = None, None
        self._send(descriptor, pipe, capacity)

    def release(self):
        if self.descriptor is not None:
            os.close(self.descriptor)
            self.descriptor = None
        if self.pipe is not None and os.path.lexists(self.pipe):
            os.unlink(self.pipe)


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

    def capacity_run(self, retention, without_permission_override=False, **overrides):
        """Start a fault manager with the floor, `retention` and the test capacity file."""
        return self.fm_run(env_extra={CAPACITY_ENV: self.capacity_file()},
                           without_permission_override=without_permission_override, **COMMON,
                           **overrides, **rules({**retention, 'min_free_disk_mb': FLOOR_MB}))

    def record_warns(self, count):
        """Record WARN_1 to WARN_`count`, 1 MiB each, oldest first, with no floor; return paths."""
        with self.fm_run(**COMMON, **rules(PRIORITIES)) as fm:
            self.assert_rules_valid(fm)
            return [self.record(fm, f'WARN_{index}', 1,
                                severities={f'WARN_{index}': SEVERITY_WARN})
                    for index in range(1, count + 1)]

    def block_removal(self, path):
        """Take the write permission of directory `path` until the test ends."""
        def restore():
            if os.path.isdir(path):
                os.chmod(path, 0o755)
        self.addCleanup(restore)
        os.chmod(path, 0o555)

    def block_search(self, path):
        """Take the search permission of directory `path` until the test ends."""
        def restore():
            if os.path.isdir(path):
                os.chmod(path, 0o755)
        self.addCleanup(restore)
        os.chmod(path, 0o600)

    def answer_reads(self, fm, relay, since, free_at):
        """
        Answer each capacity read until a pass line from index `since` on; return what was sent.

        Read n sees the free space `free_at(n)`: the capacity sent is that plus the regular files
        under the storage path at that read.
        """
        sent = []
        while True:
            self.assertTrue(
                poll(lambda: relay.waiting_in(fm.proc.pid)
                     or fm.count_lines(FLOOR_PASS, since=since) > 0),
                'no read and no pass line:\n' + fm.output()[-3000:])
            if fm.count_lines(FLOOR_PASS, since=since):
                return sent
            sent.append(free_at(len(sent)))
            relay.answer(self.used() + sent[-1])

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

    def check_periodic_pass_deletes_all(self, short_by):
        """
        Check that the periodic pass deletes every recording in eviction order, the highest last.

        The capacity is the used bytes less the first `short_by` recordings in that order, so the
        free space reads 0 until they are deleted.
        """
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
        short = sum(regular_bytes(paths[code]) for code in expected[:short_by])
        # Deleting every recording still leaves the free space below the floor.
        capacity = self.set_capacity(self.used() - short)
        self.assertLess(capacity, FLOOR)
        with self.capacity_run({**PRIORITIES, **SWEEP_EVERY_SECOND}, **HEALING) as fm:
            self.assert_test_capacity(fm)
            self.assertEqual(self.client.get_fault('WARN_HEALED').fault.status, 'HEALED')
            self.assertEqual(self.client.get_fault('ERR_CLEARED').fault.status, 'CLEARED')
            end, index = self.wait_floor_pass(fm)
            self.assert_pass(end, 6, 'false', capacity)
            self.assertEqual(self.free_removals(fm, 0, index),
                             [os.path.basename(paths[code]) for code in expected])
            self.assertEqual(fm.count_lines(NO_RISE), 0, fm.output()[-3000:])
            below = [line for line in fm.lines_between(0, index) if re.search(BELOW_FLOOR, line)]
            self.assertEqual(len(below), 1, below)
            self.assertEqual(bag_dirs(self.storage), [])
            self.assertEqual(self.stored_rows(), [])

    def wait_passes(self, fm, count, since=0, until_met=False):
        """
        Wait for `count` floor pass lines from index `since` on; return the index after the last.

        With `until_met` the passes go on until one reports the floor met.
        """
        index = since
        for _ in range(count):
            end, at = self.wait_floor_pass(fm, since=index)
            index = at + 1
        while until_met and end.group(4) != 'true':
            end, at = self.wait_floor_pass(fm, since=index)
            index = at + 1
        return index

    def test_exhausted_pass_warns_once_until_the_floor_is_met(self):
        """With nothing left to delete and a full disk, the WARN comes once per shortfall."""
        passes = 4
        self.set_capacity(FLOOR // 2)
        with self.capacity_run(SWEEP_EVERY_SECOND) as fm:
            self.assert_test_capacity(fm)
            index = self.wait_passes(fm, passes)
            self.assertEqual(fm.count_lines(EXHAUSTED), 1, fm.output()[-3000:])

            self.set_capacity(2 * FLOOR)
            index = self.wait_passes(fm, 1, since=index, until_met=True)
            self.assertEqual(fm.count_lines(EXHAUSTED), 1)

            self.set_capacity(FLOOR // 2)
            self.wait_passes(fm, passes, since=index)
            self.assertEqual(fm.count_lines(EXHAUSTED), 2, fm.output()[-3000:])

    def test_periodic_pass_has_no_priority_limit(self):
        """With no recording being made the pass deletes in eviction order, the highest last."""
        self.check_periodic_pass_deletes_all(0)

    def test_pass_below_the_reserve_goes_on(self):
        """
        A removal that frees bytes while the free space still reads 0 does not end the pass.

        As on ext4 below the root reserve, where f_bavail stays 0: the first two removals leave
        the free space at 0. The pass measures its progress on the bytes the removals free.
        """
        self.check_periodic_pass_deletes_all(2)

    def test_recordings_on_another_filesystem_stay(self):
        """
        storage_path moved to another filesystem: the floor keeps the recordings it cannot reclaim.

        The database is kept. The free space is 0 and stays below the floor after each removal, so
        a pass deletes every recording it may delete. The test capacity keeps each removal's effect
        on the measurement apart from other writers on the disk.
        """
        moved = self.storage
        earlier = tempfile.mkdtemp(prefix='rosbag_pin_', dir=OTHER_FILESYSTEM)
        self.addCleanup(shutil.rmtree, earlier, True)
        root = os.path.dirname(self.db)
        self.assertNotEqual(os.stat(earlier).st_dev, os.stat(root).st_dev,
                            f'{OTHER_FILESYSTEM} and {root} are one filesystem')
        self.storage = os.path.join(earlier, 'bags')
        with self.fm_run(**COMMON) as fm:
            olds = {code: self.record(fm, code, 1) for code in ('OLD_1', 'OLD_2')}
        self.storage = moved
        with self.fm_run(**COMMON) as fm:
            new = self.record(fm, 'NEW', 1)
        capacity = self.set_capacity(self.used())
        with self.capacity_run(SWEEP_EVERY_SECOND) as fm:
            self.assert_test_capacity(fm)
            end, index = self.wait_floor_pass(fm)
            self.assert_pass(end, 1, 'false', capacity - self.used())
            self.assertEqual(self.free_removals(fm, 0, index), [os.path.basename(new)])
            below = [line for line in fm.lines_between(0, index) if re.search(BELOW_FLOOR, line)]
            self.assertEqual(len(below), 1, below)
            self.assert_recording_gone('NEW', new)
            for code, path in olds.items():
                self.assert_recording_present(code, path)

    def open_window(self, fm, code, severity=SEVERITY_ERROR):
        """Confirm `code` on 1 MiB of history; once its window is open, return (path, mark)."""
        known = set(bag_dirs(self.storage))
        mark = fm.mark()
        self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
        self.assertTrue(self.client.report(code, severity).accepted)
        self.assertIsNotNone(fm.wait_line(WINDOW_OPEN, since=mark),
                             'the post-fault window never opened:\n' + fm.output()[-3000:])
        fresh = [name for name in bag_dirs(self.storage)
                 if name not in known and f'fault_{code}_' in name]
        self.assertEqual(len(fresh), 1, fresh)
        return os.path.join(self.storage, fresh[0]), mark

    def store_during_pass(self, fm, gate, first, second, severities=None):
        """
        Store `second` while the pass of `first` waits in its first measurement.

        The store of `first` waits on a pipe in place of its manifest until `second` has
        confirmed. Then the capacity file is a pipe too, and the pass waits until `second` is
        stored. Return the two paths and the mark before `first` confirmed.
        """
        severities = severities or {}
        first_path, mark = self.open_window(fm, first, severities.get(first, SEVERITY_ERROR))
        manifest = os.path.join(first_path, '.manifest.json.tmp')
        os.mkfifo(manifest)
        try:
            self.assertEqual(fm.count_lines(WINDOW_CLOSED.format(first), since=mark), 0,
                             'the window closed before the pipe was in place')
            self.assertIsNotNone(fm.wait_line(WINDOW_CLOSED.format(first), since=mark),
                                 fm.output()[-3000:])
            second_path, second_mark = self.open_window(fm, second,
                                                        severities.get(second, SEVERITY_ERROR))
            self.assertIsNotNone(
                fm.wait_line(WINDOW_CLOSED.format(second), since=second_mark),
                fm.output()[-3000:])
            gate.close()
        finally:
            released = drain_pipe(manifest)
        self.assertTrue(released, 'the store worker never wrote the manifest')
        for code in (first, second):
            self.assertIsNotNone(
                fm.wait_line(rf'Bag file completed: \S*fault_{code}_\d+', since=mark),
                fm.output()[-3000:])
        self.assertTrue(poll(lambda: gate.waiting_in(fm.proc.pid)),
                        f"{first}'s pass never measured:\n" + fm.output()[-3000:])
        self.assertEqual(fm.count_lines(FLOOR_PASS, since=mark), 0, fm.output()[-3000:])
        return first_path, second_path, mark

    def test_pass_leaves_later_recordings_to_their_own_pass(self):
        """
        The pass of FIRST deletes the older recording, then FIRST, never SECOND stored after it.

        A floor-only rule set, every priority 0: SECOND has the priority of FIRST.
        """
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        gate = CapacityGate(self.capacity_file())
        self.addCleanup(gate.release)
        with self.capacity_run(NO_PERIODIC_PASS,
                               **{'snapshots.rosbag.duration_after_sec': 3.0}) as fm:
            self.assert_test_capacity(fm)
            older_mark = fm.mark()
            older = self.record(fm, 'OLDER', 1)
            end, _ = self.wait_floor_pass(fm, since=older_mark)
            self.assertEqual((end.group(1), end.group(4)), ('0', 'true'), end.string)
            first, second, mark = self.store_during_pass(fm, gate, 'FIRST', 'SECOND')

            # Two removals meet the floor: the older recording, then FIRST or SECOND.
            used = self.used()
            smaller = min(regular_bytes(first), regular_bytes(second))
            capacity = used + FLOOR - regular_bytes(older) - smaller // 2
            released_at = fm.mark()
            gate.open_with(capacity)
            end, index = self.wait_floor_pass(fm, since=released_at)
            self.assert_pass(end, 2, 'true', capacity - self.used())
            self.assertEqual(self.free_removals(fm, released_at, index),
                             [os.path.basename(older)])
            dropped = fm.wait_line(
                rf"Recording '{re.escape(first)}' \(\d+ bytes\) dropped.*min_free_disk_mb",
                since=released_at)
            self.assertIsNotNone(dropped, fm.output()[-3000:])
            later, _ = self.wait_floor_pass(fm, since=index + 1)
            self.assert_pass(later, 0, 'true', capacity - self.used())
            self.assertEqual(fm.count_lines(BELOW_FLOOR, since=mark), 0, fm.output()[-3000:])
            self.assert_recording_gone('OLDER', older)
            self.assert_recording_gone('FIRST', first)
            self.assert_recording_present('SECOND', second)

    def test_pass_deletes_a_later_recording_of_a_lower_priority(self):
        """The pass of a CRITICAL recording deletes a later WARN one and keeps its own."""
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        gate = CapacityGate(self.capacity_file())
        self.addCleanup(gate.release)
        severities = {'CRIT': SEVERITY_CRITICAL, 'WARN': SEVERITY_WARN}
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS},
                               **{'snapshots.rosbag.duration_after_sec': 3.0}) as fm:
            self.assert_test_capacity(fm)
            critical, warn, mark = self.store_during_pass(fm, gate, 'CRIT', 'WARN', severities)

            # Deleting WARN alone meets the floor.
            capacity = self.used() + FLOOR - regular_bytes(warn) // 2
            released_at = fm.mark()
            gate.open_with(capacity)
            end, index = self.wait_floor_pass(fm, since=released_at)
            self.assertEqual(self.free_removals(fm, released_at, index),
                             [os.path.basename(warn)], fm.output()[-3000:])
            self.assert_pass(end, 1, 'true', capacity - self.used())
            later, _ = self.wait_floor_pass(fm, since=index + 1)
            self.assert_pass(later, 0, 'true', capacity - self.used())
            self.assertEqual(fm.count_lines(r'dropped, it does not fit .*min_free_disk_mb',
                                            since=mark), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(BELOW_FLOOR, since=mark), 0, fm.output()[-3000:])
            self.assert_recording_present('CRIT', critical)
            self.assert_recording_gone('WARN', warn)

    def test_removal_that_frees_nothing_measured_ends_the_pass(self):
        """
        A removal after which the measured free space did not go up ends the pass.

        Every read of a pass sees the same free space below the floor, as on a filesystem that
        frees space late or with a file held open. Each CRITICAL store's pass then removes the
        oldest WARN recording and stops; the new recording stays.
        """
        warns = self.record_warns(3)
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        relay = CapacityRelay(self.capacity_file())
        self.addCleanup(relay.release)
        stuck = FLOOR - MIB
        stored = []
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            relay.start()
            for index, code in enumerate(('CRIT_1', 'CRIT_2')):
                mark = fm.mark()
                self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                self.assertTrue(self.client.report(code, SEVERITY_CRITICAL).accepted)
                # The open-time check reads first and finds the floor met.
                sent = self.answer_reads(fm, relay, mark,
                                         lambda n: FLOOR + 64 * MIB if n == 0 else stuck)
                end, at = self.wait_floor_pass(fm, since=mark)
                self.assertEqual(self.free_removals(fm, mark, at),
                                 [os.path.basename(warns[index])], fm.output()[-3000:])
                self.assert_pass(end, 1, 'false', stuck)
                # The open-time read, the pass's first read and the one after its removal.
                self.assertEqual(len(sent), 3, sent)
                self.assertEqual(fm.count_lines(NO_RISE, since=mark), 1, fm.output()[-3000:])
                created = fm.wait_line(rf'Bag file created: (\S*fault_{code}_\d+)', since=mark)
                self.assertIsNotNone(created, fm.output()[-3000:])
                stored.append((code, created.group(1)))
            self.assertEqual(fm.count_lines(DROPPED), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(BELOW_FLOOR), 0, fm.output()[-3000:])
            self.assert_recording_gone('WARN_1', warns[0])
            self.assert_recording_gone('WARN_2', warns[1])
            self.assert_recording_present('WARN_3', warns[2])
            for code, path in stored:
                self.assert_recording_present(code, path)
            relay.finish(self.used() + FLOOR + 64 * MIB)

    def test_unremovable_recording_is_skipped(self):
        """
        A recording whose directory the fault manager cannot write keeps its rows; the next goes.

        The oldest WARN directory has no write permission, and the fault manager runs without the
        capabilities that would bypass it. Deleting the second WARN recording meets the floor.
        """
        warns = self.record_warns(2)
        self.block_removal(warns[0])
        capacity = self.set_capacity(self.used() + FLOOR - regular_bytes(warns[1]) // 2)
        with self.capacity_run({**PRIORITIES, **SWEEP_EVERY_SECOND},
                               without_permission_override=True) as fm:
            self.assert_test_capacity(fm)
            self.assertFalse(has_permission_override(fm.proc.pid))
            end, index = self.wait_floor_pass(fm)
            self.assertEqual(self.free_removals(fm, 0, index), [os.path.basename(warns[1])],
                             fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FAILED_REMOVAL), 0, fm.output()[-3000:])
            self.assert_pass(end, 1, 'true', capacity - self.used())
            self.assert_recording_present('WARN_1', warns[0])
            self.assert_recording_gone('WARN_2', warns[1])

    def test_missing_directory_does_not_end_the_pass(self):
        """
        A row whose directory does not exist is dropped without a measurement; the pass goes on.

        WARN_1's directory is removed by hand while the fault manager runs. The pass of a CRITICAL
        store drops WARN_1's rows, then deletes WARN_2, which meets the floor.
        """
        warns = self.record_warns(3)
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            shutil.rmtree(warns[0])
            # An earlier storage location can be gone in its entirety, including the parent.
            absent = os.path.join(self.storage, 'absent', os.path.basename(warns[0]))
            sqlite_exec(self.db, 'UPDATE rosbag_files SET file_path = ? WHERE fault_code = ?',
                        absent, 'WARN_1')
            used = self.used()
            second = regular_bytes(warns[1])
            # The new recording is its payload plus some slack; deleting WARN_2 meets the floor.
            estimate = MIB + int(SIZE_SLACK) // 2
            capacity = self.set_capacity(used + FLOOR + estimate - second // 2)
            mark = fm.mark()
            critical = self.record(fm, 'CRIT', 1, severities={'CRIT': SEVERITY_CRITICAL})
            end, index = self.wait_floor_pass(fm, since=mark)
            at_store = capacity - used - regular_bytes(critical)
            self.assertLess(at_store, FLOOR)
            self.assertGreaterEqual(at_store + second, FLOOR)
            self.assert_pass(end, 2, 'true', capacity - self.used())
            self.assertEqual(self.free_removals(fm, mark, index), [os.path.basename(warns[1])],
                             fm.output()[-3000:])
            self.assertEqual(fm.count_lines(NO_RISE, since=mark), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(BELOW_FLOOR, since=mark), 0, fm.output()[-3000:])
            self.assertEqual(self.row_paths('WARN_1'), [])
            self.assert_recording_gone('WARN_2', warns[1])
            self.assert_recording_present('WARN_3', warns[2])
            self.assert_recording_present('CRIT', critical)

    def test_unsearchable_parent_keeps_the_recording(self):
        """
        A recording whose parent directory cannot be searched keeps its row; the pass goes on.

        WARN_1 is stored under an earlier storage path, whose parent loses its search permission
        while the fault manager runs without the capabilities that would bypass it. The pass of a
        CRITICAL store skips WARN_1 and deletes WARN_2, which meets the floor.
        """
        current = self.storage
        earlier = tempfile.mkdtemp(prefix='rosbag_unsearchable_', dir=os.path.dirname(self.db))
        self.addCleanup(shutil.rmtree, earlier, True)
        self.storage = os.path.join(earlier, 'bags')
        with self.fm_run(**COMMON, **rules(PRIORITIES)) as fm:
            held = self.record(fm, 'WARN_1', 1, severities={'WARN_1': SEVERITY_WARN})
        self.storage = current
        with self.fm_run(**COMMON, **rules(PRIORITIES)) as fm:
            warns = [self.record(fm, code, 1, severities={code: SEVERITY_WARN})
                     for code in ('WARN_2', 'WARN_3')]
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS},
                               without_permission_override=True) as fm:
            self.assert_test_capacity(fm)
            self.assertFalse(has_permission_override(fm.proc.pid))
            self.block_search(earlier)
            used = self.used()
            second = regular_bytes(warns[0])
            # The new recording is its payload plus some slack; deleting WARN_2 meets the floor.
            estimate = MIB + int(SIZE_SLACK) // 2
            capacity = self.set_capacity(used + FLOOR + estimate - second // 2)
            mark = fm.mark()
            critical = self.record(fm, 'CRIT', 1, severities={'CRIT': SEVERITY_CRITICAL})
            end, index = self.wait_floor_pass(fm, since=mark)
            at_store = capacity - used - regular_bytes(critical)
            self.assertLess(at_store, FLOOR)
            self.assertGreaterEqual(at_store + second, FLOOR)
            self.assert_pass(end, 1, 'true', capacity - self.used())
            self.assertEqual(self.free_removals(fm, mark, index), [os.path.basename(warns[0])],
                             fm.output()[-3000:])
            self.assertEqual(fm.count_lines(FAILED_REMOVAL, since=mark), 0, fm.output()[-3000:])
            self.assertEqual(self.row_paths('WARN_1'), [held])
            self.assert_recording_gone('WARN_2', warns[0])
            self.assert_recording_present('WARN_3', warns[1])
            self.assert_recording_present('CRIT', critical)
            os.chmod(earlier, 0o755)
            self.assert_recording_present('WARN_1', held)

    def test_missing_directory_admits_no_recording(self):
        """Below the floor, a row whose directory does not exist lets no new recording start."""
        warns = self.record_warns(1)
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            shutil.rmtree(warns[0])
            capacity = self.set_capacity(self.used() + FLOOR - MIB)
            self.assertLess(capacity - self.used(), FLOOR)
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            known = bag_dirs(self.storage)
            mark = fm.mark()
            self.assertTrue(self.client.report('WARN_NEW', SEVERITY_WARN).accepted)
            outcome = fm.wait_line(r"Not recording fault 'WARN_NEW': .*min_free_disk_mb|"
                                   r'Bag file created: \S*fault_WARN_NEW_\d+', since=mark)
            self.assertIsNotNone(outcome, fm.output()[-3000:])
            self.assertTrue(outcome.group(0).startswith("Not recording fault 'WARN_NEW'"),
                            fm.output()[-3000:])
            self.assertEqual(bag_dirs(self.storage), known)
            self.assertEqual(self.row_paths('WARN_NEW'), [])
            self.assertEqual(self.row_paths('WARN_1'), [warns[0]])

    def test_finalization_failure_stops_on_no_rise_and_preserves_replacement(self):
        """A database-only retry must not remove another recording or a reused directory."""
        first, second = self.record_warns(2)
        sqlite_exec(self.db, 'CREATE TRIGGER fail_finish BEFORE DELETE ON rosbag_files '
                             "BEGIN SELECT RAISE(ABORT, 'finish blocked'); END")
        relay = CapacityRelay(self.capacity_file())
        self.addCleanup(relay.release)
        relay.start()
        stuck = FLOOR - MIB
        with self.capacity_run({**PRIORITIES, **SWEEP_EVERY_SECOND}) as fm:
            self.assert_test_capacity(fm)
            sent = self.answer_reads(fm, relay, 0, lambda n: stuck)
            end, _ = self.wait_floor_pass(fm)
            relay.finish(self.used() + FLOOR + MIB)
            self.assertEqual(sent, [stuck, stuck])
            self.assert_pass(end, 1, 'false', stuck)
            self.assertEqual(fm.count_lines(NO_RISE), 1)
            self.assertIn('Failed to finalize removal', fm.output())
            self.assertFalse(os.path.exists(first))
            self.assertEqual(self.row_paths('WARN_1'), [first])
            self.assert_recording_present('WARN_2', second)

        sqlite_exec(self.db, 'DROP TRIGGER fail_finish')
        os.mkdir(first)
        replacement = os.path.join(first, 'new-data')
        with open(replacement, 'wb') as handle:
            handle.write(b'keep')
        with self.fm_run(**COMMON) as fm:
            self.assertEqual(self.row_paths('WARN_1'), [first], fm.output()[-3000:])
            self.assert_recording_present('WARN_2', second)
            with open(replacement, 'rb') as handle:
                self.assertEqual(handle.read(), b'keep')
            # The old empty phase cannot claim that this new directory was removed.
            self.assertFalse(poll(lambda: not self.row_paths('WARN_1'), timeout=2),
                             fm.output()[-3000:])
            moved = first + '.replacement'
            os.rename(first, moved)
            self.assertTrue(poll(lambda: not self.row_paths('WARN_1'), timeout=70),
                            fm.output()[-3000:])
            with open(os.path.join(moved, 'new-data'), 'rb') as handle:
                self.assertEqual(handle.read(), b'keep')

    def test_failed_removal_keeps_its_rows_and_continues(self):
        """A blocked child keeps the row but never exposes a partial bag or stalls the pass."""
        warns = self.record_warns(3)
        held = os.path.join(warns[0], 'held')
        os.mkdir(held)
        with open(os.path.join(held, 'data'), 'wb') as handle:
            handle.write(b'x')
        self.block_removal(held)
        relay = CapacityRelay(self.capacity_file())
        self.addCleanup(relay.release)
        relay.start()
        low = FLOOR - MIB
        with self.capacity_run({**PRIORITIES, **SWEEP_EVERY_SECOND},
                               without_permission_override=True) as fm:
            self.assert_test_capacity(fm)
            self.assertFalse(has_permission_override(fm.proc.pid))
            # The first unlink may free some files. The floor is met after the second.
            sent = self.answer_reads(fm, relay, 0, lambda n: low if n < 2 else FLOOR)
            end, index = self.wait_floor_pass(fm)
            relay.finish(self.used() + FLOOR + MIB)
            failed = [re.search(FAILED_REMOVAL, line).group(1)
                      for line in fm.lines_between(0, index) if re.search(FAILED_REMOVAL, line)]
            self.assertEqual(failed, [warns[0]], fm.output()[-3000:])
            self.assertEqual(self.row_paths('WARN_1'), [warns[0]])
            self.assertTrue(os.path.isdir(warns[0]))
            self.assertFalse(self.client.get_rosbag('WARN_1').success)
            rid = os.path.basename(warns[0])
            self.assertFalse(self.client.get_rosbag(recording_id=rid).success)
            for all_recordings in (False, True):
                listed = self.client.list_rosbags(all_recordings=all_recordings)
                self.assertTrue(listed.success, listed.error_message)
                self.assertNotIn(rid, listed.recording_ids)
            self.assertEqual(sent, [low, low, FLOOR])
            self.assert_pass(end, 1, 'true', FLOOR)
            self.assert_recording_gone('WARN_2', warns[1])
            self.assert_recording_present('WARN_3', warns[2])
            # The pending retry still tries this path after the floor is met.
            self.wait_floor_pass(fm, since=index + 1)
            retried_failure = (rf"Failed to remove recording '{re.escape(warns[0])}' "
                               r'\((?:min_free_disk_mb|retry)\)')
            self.assertGreaterEqual(fm.count_lines(retried_failure), 2, fm.output()[-3000:])
            self.assertEqual(self.row_paths('WARN_1'), [warns[0]])

        # A replacement at the same path must survive retries after a partial unlink.
        original = warns[0] + '.original'
        os.rename(warns[0], original)
        os.mkdir(warns[0])
        replacement = os.path.join(warns[0], 'new-data')
        with open(replacement, 'wb') as handle:
            handle.write(b'keep')
        with self.fm_run(**COMMON) as fm:
            self.assertIsNotNone(fm.wait_line('recording directory changed'), fm.output()[-3000:])
            self.assertEqual(self.row_paths('WARN_1'), [warns[0]])
            with open(replacement, 'rb') as handle:
                self.assertEqual(handle.read(), b'keep')

        os.rename(warns[0], warns[0] + '.replacement')
        os.rename(original, warns[0])
        os.chmod(held, 0o755)
        with self.fm_run(**COMMON) as fm:
            # No floor or sweep now. The database remembers the unfinished removal.
            self.assertTrue(poll(lambda: not self.row_paths('WARN_1')), fm.output()[-3000:])
            self.assert_recording_gone('WARN_1', warns[0])
            self.assert_recording_present('WARN_3', warns[2])

    def test_database_failure_stops_floor_before_hiding_other_recordings(self):
        warns = self.record_warns(3)
        sqlite_exec(self.db, 'CREATE TRIGGER refuse_pending_progress '
                    'BEFORE UPDATE OF removal_pending ON rosbag_files '
                    "WHEN OLD.removal_pending <> '' AND OLD.removal_pending <> 'pending' "
                    "AND NEW.removal_pending <> '' "
                    "BEGIN SELECT RAISE(FAIL, 'pending progress unavailable'); END")
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            self.set_capacity(self.used() + FLOOR - MIB)
            self.record(fm, 'CRIT', 1, severities={'CRIT': SEVERITY_CRITICAL})
            self.wait_floor_pass(fm)
            with sqlite3.connect(self.db) as conn:
                pending = [row[0] for row in conn.execute(
                    "SELECT DISTINCT file_path FROM rosbag_files WHERE removal_pending <> ''")]
            self.assertEqual(pending, [warns[0]], fm.output()[-3000:])
            self.assertFalse(self.client.get_rosbag('WARN_1').success)
            self.assert_recording_present('WARN_2', warns[1])
            self.assert_recording_present('WARN_3', warns[2])

    def test_failed_pending_finalization_stops_floor_after_first_unlink(self):
        warns = self.record_warns(3)
        sqlite_exec(self.db, 'CREATE TRIGGER refuse_finish_pending '
                    'BEFORE DELETE ON rosbag_files '
                    "WHEN OLD.removal_pending <> '' "
                    "BEGIN SELECT RAISE(FAIL, 'finish unavailable'); END")
        self.set_capacity(self.used() + FLOOR + 64 * MIB)
        with self.capacity_run({**PRIORITIES, **NO_PERIODIC_PASS}) as fm:
            self.assert_test_capacity(fm)
            capacity = self.set_capacity(self.used() + FLOOR - 2 * MIB)
            self.record(fm, 'CRIT', 1, severities={'CRIT': SEVERITY_CRITICAL})
            end, _ = self.wait_floor_pass(fm)
            with sqlite3.connect(self.db) as conn:
                pending = [row[0] for row in conn.execute(
                    "SELECT DISTINCT file_path FROM rosbag_files WHERE removal_pending <> ''")]
            self.assertFalse(os.path.exists(warns[0]))
            self.assertEqual(pending, [warns[0]], fm.output()[-3000:])
            self.assert_recording_present('WARN_2', warns[1])
            self.assert_recording_present('WARN_3', warns[2])
            self.assert_pass(end, 1, 'false', capacity - self.used())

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
