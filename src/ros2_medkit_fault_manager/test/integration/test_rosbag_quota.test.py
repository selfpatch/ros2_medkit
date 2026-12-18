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
Rosbag retention against a real fault_manager_node on a SQLite file.

Each test starts the fault manager as its own process, feeds it sized payloads, confirms faults
over the ROS services and reads the outcome from the services, the database file and the bag
directory. A run ends with SIGTERM and an exit code of 0.
"""

import contextlib
import os
import pathlib
import re
import shutil
import signal
import sqlite3
import sys
import time

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros2_medkit_msgs.srv import ReportFault

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    bag_dirs, dir_size, FM_NODE, isolated_children, KIB, MESSAGE_SIZE, MIB, poll,
    RetentionCase, rules,
    SERVICE_TIMEOUT_SEC, SEVERITY_CRITICAL, SEVERITY_ERROR, SEVERITY_WARN, SIZE_SLACK,
    sqlite_exec, storage_bytes, Ticker,
)
from std_msgs.msg import UInt8MultiArray  # noqa: E402

ENTITY_SOURCE = 'quota_entity_source'
ENTITY_TOPIC = '/quota_entity/state'
RACE_REPETITIONS = 50
DISCARDED_BEFORE_STORE = 'Bag file discarded (all its faults cleared before it was stored)'
FUTURE_NS = 4_000_000_000 * 1_000_000_000
SLOW_REMOVAL_FILES = 20000
VICTIM_FILES = 60000
CLEARED_REMOVAL = r'Recording removed: (\S+) \(fault cleared\)'
REFUSED_REMOVAL = r"Failed to remove the stale rows of recording '([^']+)'"
LISTED = r'ListRosbags returned \d+ rosbags for entity'
# sqlite3_busy_timeout(db_, 5000) in sqlite_fault_storage.cpp: a refused write waits this long.
SQLITE_BUSY_TIMEOUT_SEC = 5.0


@contextlib.contextmanager
def write_locked(db_path):
    """
    Hold the write lock of a SQLite file from another connection until the block ends.

    The file is in WAL mode, so reads go on. A write waits for the fault manager's busy timeout,
    then fails.
    """
    conn = sqlite3.connect(db_path, isolation_level=None)
    try:
        conn.execute('BEGIN EXCLUSIVE')
        yield conn
    finally:
        conn.close()


def make_slow_to_remove(path, files=SLOW_REMOVAL_FILES):
    """Fill `path` with empty files, so its removal outlasts the reading of one log line."""
    for index in range(files):
        with open(os.path.join(path, f'pad_{index}'), 'w'):
            pass


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagQuota(RetentionCase):

    def test_quota_evicts_oldest_first(self):
        self.check_quota_evicts_oldest_first()

    def test_database_failure_stops_quota_before_hiding_other_recordings(self):
        for configured in (False, True):
            with self.subTest(configured=configured):
                if configured:
                    self.new_scratch()
                base = {'snapshots.rosbag.max_bags_per_fault': 0,
                        'snapshots.rosbag.auto_cleanup': False}
                with self.fm_run(**base) as fm:
                    old = [self.record(fm, f'OLD_{index}', 1) for index in range(3)]
                sqlite_exec(self.db, 'CREATE TRIGGER refuse_quota_pending_progress '
                            'BEFORE UPDATE OF removal_pending ON rosbag_files '
                            "WHEN OLD.removal_pending <> '' AND OLD.removal_pending <> 'pending' "
                            "AND NEW.removal_pending <> '' "
                            "BEGIN SELECT RAISE(FAIL, 'pending progress unavailable'); END")
                quota = {**base, 'snapshots.rosbag.max_total_storage_mb': 3}
                if configured:
                    quota.update(rules({'defaults.priority': 10,
                                        'fault_codes.NEW.priority': 100,
                                        'fault_codes.NEW.over_quota': 'keep'}))
                with self.fm_run(**quota) as fm:
                    mark = fm.mark()
                    self.record(fm, 'NEW', 1)
                    self.assertIsNotNone(fm.wait_line('Failed to remove recording', since=mark),
                                         fm.output()[-3000:])
                    with sqlite3.connect(self.db) as db:
                        pending = [row[0] for row in db.execute(
                            'SELECT DISTINCT file_path FROM rosbag_files '
                            "WHERE removal_pending <> ''")]
                    self.assertEqual(pending, [old[0]], fm.output()[-3000:])
                    for index in (1, 2):
                        self.assert_recording_present(f'OLD_{index}', old[index])

    def test_failed_pending_finalization_stops_quota_after_first_unlink(self):
        for configured in (False, True):
            with self.subTest(configured=configured):
                if configured:
                    self.new_scratch()
                base = {'snapshots.rosbag.max_bags_per_fault': 0,
                        'snapshots.rosbag.auto_cleanup': False}
                with self.fm_run(**base) as fm:
                    old = [self.record(fm, f'OLD_{index}', 1) for index in range(3)]
                sqlite_exec(self.db, 'CREATE TRIGGER refuse_finish_pending '
                            'BEFORE DELETE ON rosbag_files '
                            "WHEN OLD.removal_pending <> '' "
                            "BEGIN SELECT RAISE(FAIL, 'finish unavailable'); END")
                quota = {**base, 'snapshots.rosbag.max_total_storage_mb': 3}
                if configured:
                    quota.update(rules({'defaults.priority': 10,
                                        'fault_codes.NEW.priority': 100,
                                        'fault_codes.NEW.over_quota': 'keep'}))
                with self.fm_run(**quota) as fm:
                    mark = fm.mark()
                    self.record(fm, 'NEW', 1)
                    self.assertIsNotNone(fm.wait_line('Failed to finalize removal', since=mark),
                                         fm.output()[-3000:])
                    with sqlite3.connect(self.db) as db:
                        pending = [row[0] for row in db.execute(
                            'SELECT DISTINCT file_path FROM rosbag_files '
                            "WHERE removal_pending <> ''")]
                    self.assertFalse(os.path.exists(old[0]))
                    self.assertEqual(pending, [old[0]], fm.output()[-3000:])
                    for index in (1, 2):
                        self.assert_recording_present(f'OLD_{index}', old[index])

    def test_burst_shared_recording(self):
        """A recording shared by two faults counts once towards the quota and is evicted whole."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.duration_after_sec': 5.0}) as fm:
            burst = self.record(fm, 'BURST_A', 2, burst=('BURST_B',))
            self.assertEqual(bag_dirs(self.storage), [os.path.basename(burst)])
            self.assertEqual(sorted(self.stored_rows()),
                             [('BURST_A', burst), ('BURST_B', burst)])

            # Counted twice the burst plus two more recordings would be 8 MiB and over the quota.
            self.record(fm, 'FILL_1', 2)
            self.record(fm, 'FILL_2', 2)
            self.assert_recording_present('BURST_A', burst)
            self.assert_recording_present('BURST_B', burst)

            self.record(fm, 'FILL_3', 2)
            self.assert_recording_gone('BURST_A', burst)
            self.assert_recording_gone('BURST_B', burst)
            self.assertEqual([code for code, _ in self.stored_rows()],
                             ['FILL_1', 'FILL_2', 'FILL_3'])

    def test_oversized_recording_kept(self):
        """A recording larger than the quota evicts everything older and is kept itself."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
            older = {code: self.record(fm, code, 1) for code in ('OLD_A', 'OLD_B')}
            mark = fm.mark()
            big = self.record(fm, 'BIG', 4)
            self.assertIsNotNone(
                fm.wait_line(r'alone exceeds snapshots\.rosbag\.max_total_storage_mb \(3 MB\)',
                             since=mark),
                'no warning for the oversized recording:\n' + fm.output()[-3000:])
            for code, path in older.items():
                self.assert_recording_gone(code, path)
            self.assert_recording_present('BIG', big)

    def test_cap_and_quota_together(self):
        """The cap runs with the insert; the quota then sweeps what is left, oldest first."""
        params = {'snapshots.rosbag.max_bags_per_fault': 1,
                  'snapshots.rosbag.max_total_storage_mb': 5,
                  'snapshots.rosbag.auto_cleanup': False}

        with self.subTest('a: the cap frees the old recording before the quota counts'):
            self.new_scratch()
            with self.fm_run(**params) as fm:
                b = self.record(fm, 'CQ_B', 1)
                a_old = self.record(fm, 'CQ_A', 1.5)
                c = self.record(fm, 'CQ_C', 1.5)
                self.client.clear('CQ_A')
                a_new = self.record(fm, 'CQ_A', 1.5)
                self.assert_recording_gone('CQ_A', a_old)
                self.assert_recording_present('CQ_A', a_new)
                self.assert_recording_present('CQ_B', b)
                self.assert_recording_present('CQ_C', c)

        with self.subTest('b: a bigger replacement pushes the oldest other recording out'):
            self.new_scratch()
            with self.fm_run(**params) as fm:
                a_old = self.record(fm, 'CQ_A', 1.5)
                b = self.record(fm, 'CQ_B', 1.5)
                c = self.record(fm, 'CQ_C', 1.5)
                self.client.clear('CQ_A')
                a_new = self.record(fm, 'CQ_A', 3)
                self.assert_recording_gone('CQ_A', a_old)
                self.assert_recording_present('CQ_A', a_new)
                self.assert_recording_gone('CQ_B', b)
                self.assert_recording_present('CQ_C', c)

        with self.subTest('c: the cap leaves a burst a sibling holds, the quota evicts it whole'):
            self.new_scratch()
            with self.fm_run(**{**params, 'snapshots.rosbag.duration_after_sec': 3.0}) as fm:
                burst = self.record(fm, 'CQ_A', 1.5, burst=('CQ_X',))
                b = self.record(fm, 'CQ_B', 1.5)
                c = self.record(fm, 'CQ_C', 1.5)
                self.client.clear('CQ_A')
                a_new = self.record(fm, 'CQ_A', 1.5)
                self.assert_recording_gone('CQ_A', burst)
                self.assert_recording_gone('CQ_X', burst)
                self.assert_recording_present('CQ_A', a_new)
                self.assert_recording_present('CQ_B', b)
                self.assert_recording_present('CQ_C', c)

    def _seed_future_row(self, code):
        sqlite_exec(self.db, 'UPDATE rosbag_files SET created_at_ns = ? WHERE fault_code = ?',
                    FUTURE_NS, code)

    def test_new_recording_loses_the_cap(self):
        """The cap keeps the newest row by timestamp, so a new recording can lose to an old one."""
        params = {'snapshots.rosbag.max_bags_per_fault': 1, 'snapshots.rosbag.auto_cleanup': False}

        with self.subTest('plain'):
            self.new_scratch()
            with self.fm_run(**params) as fm:
                seeded = self.record(fm, 'LOSE_A', 1)
            self._seed_future_row('LOSE_A')
            with self.fm_run(**params) as fm:
                self.client.clear('LOSE_A')
                mark = fm.mark()
                self.client.publish_bytes(8, 128 * 1024)
                self.assertTrue(self.client.report('LOSE_A').accepted)
                done = fm.wait_line(r'Bag file (?:created|completed): (\S*fault_LOSE_A_\d+)',
                                    since=mark)
                self.assertIsNotNone(done, fm.output()[-3000:])
                fresh = done.group(1)
                self.assertNotEqual(fresh, seeded)
                self.assertTrue(poll(lambda: not os.path.exists(fresh)), f'{fresh} was kept')
                self.assertEqual(self.stored_rows(), [('LOSE_A', seeded)])
                self.assertEqual(bag_dirs(self.storage), [os.path.basename(seeded)])

        with self.subTest('burst'):
            self.new_scratch()
            with self.fm_run(**params) as fm:
                seeded = self.record(fm, 'LOSE_A', 1)
            self._seed_future_row('LOSE_A')
            with self.fm_run(**{**params, 'snapshots.rosbag.duration_after_sec': 3.0}) as fm:
                self.client.clear('LOSE_A')
                fresh = self.record(fm, 'LOSE_A', 1, burst=('LOSE_X',))
                self.assertNotEqual(fresh, seeded)
                self.assertEqual(sorted(self.stored_rows()),
                                 [('LOSE_A', seeded), ('LOSE_X', fresh)])
                self.assertEqual(sorted(bag_dirs(self.storage)),
                                 sorted([os.path.basename(seeded), os.path.basename(fresh)]))

    def _trigger(self, name, event, code=None):
        row = 'NEW' if event == 'INSERT' else 'OLD'
        condition = f" WHEN {row}.fault_code = '{code}'" if code else ''
        sqlite_exec(self.db,
                    f'CREATE TRIGGER {name} BEFORE {event} ON rosbag_files{condition} '
                    f"BEGIN SELECT RAISE(ABORT, 'pinned failure'); END")

    def _pending_state(self, path):
        with sqlite3.connect(self.db, timeout=30) as conn:
            return conn.execute(
                'SELECT removal_pending, size_bytes FROM rosbag_files WHERE file_path = ?',
                (path,)).fetchone()

    def _confirm_expecting_failure(self, fm, code, mib, post_roll=False):
        mark = fm.mark()
        self.client.publish_bytes(int(mib * MIB) // (128 * 1024), 128 * 1024)
        self.assertTrue(self.client.report(code).accepted)
        if post_roll:
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                'the post-fault window never opened:\n' + fm.output()[-3000:])
        failed = fm.wait_line(rf"Failed to store rosbag metadata for '(\S*fault_{code}_\d+)'",
                              since=mark)
        self.assertIsNotNone(failed, fm.output()[-3000:])
        stored = rf'Bag file (?:created|completed): \S*fault_{code}_\d+'
        self.assertEqual(fm.count_lines(stored, since=mark), 0)
        return failed.group(1)

    def test_store_failures(self):
        """A failed store discards safely or keeps a charged bag pending for retry."""
        with self.subTest('i: insert fails, bag discarded, no post-roll'):
            self.new_scratch()
            with self.fm_run() as fm:
                self._trigger('fail_insert', 'INSERT')
                bag = self._confirm_expecting_failure(fm, 'STORE_A', 1)
                self.assertFalse(os.path.exists(bag))
                self.assertEqual(self.stored_rows(), [])
                self.assertEqual(bag_dirs(self.storage), [])

        with self.subTest('i: insert fails, bag discarded, post-roll'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.duration_after_sec': 1.0}) as fm:
                self._trigger('fail_insert', 'INSERT')
                bag = self._confirm_expecting_failure(fm, 'STORE_A', 1, post_roll=True)
                self.assertFalse(os.path.exists(bag))
                self.assertEqual(self.stored_rows(), [])
                self.assertEqual(bag_dirs(self.storage), [])

        with self.subTest('ii: the cap cannot delete, the failed bag remains pending until retry'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
                kept = self.record(fm, 'STORE_A', 1)
                self.client.clear('STORE_A')
                self._trigger('fail_removal', 'UPDATE OF removal_pending')
                bag = self._confirm_expecting_failure(fm, 'STORE_A', 1)
                self.assertNotEqual(bag, kept)
                self.assertTrue(os.path.exists(bag))
                self.assertEqual(self.stored_rows(), [('STORE_A', kept), ('STORE_A', bag)])
                pending = self._pending_state(bag)
                self.assertIsNotNone(pending)
                self.assertNotIn(pending[0], ('', 'pending'))
                self.assertGreaterEqual(pending[1], MIB)
                listed = self.client.list_rosbags('', all_recordings=True)
                self.assertTrue(listed.success, listed.error_message)
                self.assertNotIn(os.path.basename(bag), listed.recording_ids)
                sqlite_exec(self.db, 'DROP TRIGGER fail_removal')
                self.assertTrue(
                    poll(lambda: not os.path.exists(bag) and self._pending_state(bag) is None,
                         timeout=90),
                    fm.output()[-3000:])
                self.assertEqual(self.stored_rows(), [('STORE_A', kept)])
                self.assertEqual(bag_dirs(self.storage), [os.path.basename(kept)])

        with self.subTest('iii: the quota sweep cannot delete, the new bag and its row are kept'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                                'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
                first = self.record(fm, 'STORE_A', 2)
                self._trigger('fail_removal', 'UPDATE OF removal_pending')
                mark = fm.mark()
                second = self.record(fm, 'STORE_B', 2)
                self.assertIsNotNone(
                    fm.wait_line(r'Failed to enforce the rosbag storage limit after storing '
                                 r"'\S*fault_STORE_B_\d+'", since=mark),
                    fm.output()[-3000:])
                self.assert_recording_present('STORE_B', second)
                self.assert_recording_present('STORE_A', first)

        with self.subTest('iv: with rules, an eviction fails on the second chosen recording'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                                'snapshots.rosbag.max_total_storage_mb': 4,
                                **rules({'defaults.priority': 10})}) as fm:
                paths = {code: self.record(fm, code, 1)
                         for code in ('STORE_A', 'STORE_B', 'STORE_C')}
                self._trigger('fail_removal', 'UPDATE OF removal_pending', 'STORE_B')
                mark = fm.mark()
                big = self.record(fm, 'STORE_D', 3)
                self.assertIsNotNone(
                    fm.wait_line(r'Failed to enforce the rosbag storage limit after storing '
                                 r"'\S*fault_STORE_D_\d+'", since=mark),
                    fm.output()[-3000:])
                self.assert_recording_gone('STORE_A', paths['STORE_A'])
                self.assert_recording_present('STORE_B', paths['STORE_B'])
                self.assert_recording_present('STORE_C', paths['STORE_C'])
                self.assert_recording_present('STORE_D', big)

    def _race(self, **overrides):
        """Confirm and clear fault after fault; none may keep a row or a directory."""
        discarded = 0
        no_data = 0
        with self.fm_run(**overrides) as fm, Ticker(self.client):
            for i in range(RACE_REPETITIONS):
                code = f'RACE_{i}'
                mark = fm.mark()
                self.assertTrue(self.client.report(code).accepted)
                self.assertTrue(self.client.clear(code).success)
                outcome = fm.wait_line(
                    rf'Bag file (?:created|completed|discarded)[^\n]*?(\S*fault_{code}_\d+)'
                    rf"|No data buffered for fault '{code}'", since=mark)
                self.assertIsNotNone(outcome, f'no outcome for {code}:\n' + fm.output()[-3000:])
                if outcome.group(1) is None:
                    no_data += 1  # the ring buffer was empty at the confirm
                    continue
                bag = outcome.group(1)
                if DISCARDED_BEFORE_STORE in outcome.group(0):
                    discarded += 1
                self.assertFalse(self.client.get_rosbag(code).success)
                self.assertTrue(poll(lambda: not self.row_paths(code)))
                self.assertTrue(poll(lambda: not os.path.exists(bag)),
                                f'{bag} was kept for {code}')
        return discarded, no_data

    def test_clear_racing_store(self):
        """A fault cleared right after it confirms leaves neither a row nor a directory."""
        with self.subTest('inline store'):
            self.new_scratch()
            discarded, _ = self._race(**{'snapshots.rosbag.duration_after_sec': 0.0})
            self.assertGreater(discarded, 0,
                               'no clear landed before the store, so the discard path never ran')
        with self.subTest('post-roll store'):
            self.new_scratch()
            _, no_data = self._race(**{'snapshots.rosbag.duration_after_sec': 0.3})
            self.assertEqual(no_data, 0, 'a post-roll confirm always opens a recording')

    def test_shutdown_during_post_roll(self):
        """SIGTERM inside the post-fault window keeps the recording, with its row."""
        with self.fm_run(**{'snapshots.rosbag.duration_after_sec': 30.0}) as fm:
            mark = fm.mark()
            self.client.publish_bytes(8, 128 * 1024)
            self.assertTrue(self.client.report('SHUT_A').accepted)
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark))
            self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
        self.assertEqual(len(bag_dirs(self.storage)), 1)
        with self.fm_run(**{'snapshots.rosbag.duration_after_sec': 30.0}):
            served = self.client.get_rosbag('SHUT_A')
            self.assertTrue(served.success, served.error_message)
            self.assertTrue(os.path.isdir(served.file_path))
            self.assertEqual([code for code, _ in self.stored_rows()], ['SHUT_A'])

    def test_shutdown_finalizes_a_cap_victim(self):
        """SIGTERM inside a post-roll stores the recording and removes the one its cap replaced."""
        params = {'snapshots.rosbag.max_bags_per_fault': 1, 'snapshots.rosbag.auto_cleanup': False}
        with self.fm_run(**params) as fm:
            first = self.record(fm, 'SHUT_CAP', 1)
        with self.fm_run(**{**params, 'snapshots.rosbag.duration_after_sec': 30.0}) as fm:
            self.assertTrue(self.client.clear('SHUT_CAP').success)
            mark = fm.mark()
            self.client.publish_bytes(8, 128 * 1024)
            self.assertTrue(self.client.report('SHUT_CAP').accepted)
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                'the post-fault window never opened:\n' + fm.output()[-3000:])
            self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
        self.assertFalse(os.path.exists(first), f'{first} outlived the row the cap removed')
        dirs = bag_dirs(self.storage)
        self.assertEqual(len(dirs), 1, f'expected only the replacement, found {dirs}')
        replacement = os.path.join(self.storage, dirs[0])
        with self.fm_run(**params):
            served = self.client.get_rosbag('SHUT_CAP')
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(served.file_path, replacement)
            self.assertTrue(os.path.isdir(replacement))
            self.assertEqual(self.stored_rows(), [('SHUT_CAP', replacement)])
            self.assertFalse(os.path.exists(first))

    def test_shutdown_right_after_clear(self):
        """SIGTERM as soon as ClearFault returns leaves no directory and a clean exit."""
        with self.fm_run() as fm:
            bag = self.record(fm, 'SHUT_B', 4)
            self.assertTrue(self.client.clear('SHUT_B').success)
            self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
        self.assertFalse(os.path.exists(bag))
        self.assertEqual(bag_dirs(self.storage), [])

    def test_shutdown_drains_queued_removals(self):
        """SIGTERM with clear removals still queued runs them all before the exit."""
        with self.fm_run() as fm:
            bags = [self.record(fm, 'DRAIN_A', 1), self.record(fm, 'DRAIN_B', 1)]
            for bag in bags:
                make_slow_to_remove(bag)
            self.assertTrue(self.client.clear('DRAIN_A').success)
            self.assertTrue(self.client.clear('DRAIN_B').success)
            self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
            output = fm.output()
        for bag in bags:
            self.assertFalse(os.path.exists(bag),
                             f'{bag} outlived the shutdown:\n{output[-4000:]}')
        self.assertEqual(bag_dirs(self.storage), [])

    def test_no_removal_line_for_a_missing_directory(self):
        """A vanished directory remains pending without a false removal log."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': True}) as fm:
            bag = self.record(fm, 'GONE_DIR', 1)
            shutil.rmtree(bag)
            mark = fm.mark()
            self.assertTrue(self.client.clear('GONE_DIR').success)
            self.assertIsNotNone(
                fm.wait_line(r'retention job done: clear', since=mark),
                fm.output()[-3000:])
            self.assertFalse(self.client.get_rosbag('GONE_DIR').success)
            self.assertEqual(self.stored_rows(), [('GONE_DIR', bag)])
            pending = self._pending_state(bag)
            self.assertIsNotNone(pending)
            self.assertNotIn(pending[0], ('', 'pending'))
            self.assertGreaterEqual(pending[1], MIB)
            self.assertIsNotNone(fm.wait_line(
                r"Recording '.*' remains charged: directory is missing and "
                r'removal cannot be confirmed',
                since=mark), fm.output()[-3000:])
            self.assertEqual(fm.count_lines(
                r"Auto-cleanup: deleted bag file for fault 'GONE_DIR'", since=mark), 0)
            removed = f'Recording removed: {os.path.basename(bag)} '
            self.assertEqual(fm.count_lines(re.escape(removed), since=mark), 0,
                             fm.output()[-3000:])

    def test_removals_are_logged(self):
        """Each removal of a recording is logged after its directory is gone."""
        with self.subTest('a: a cap victim, before the recording that replaced it'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
                first = self.record(fm, 'LOG_CAP', 1)
                self.assertTrue(self.client.clear('LOG_CAP').success)
                make_slow_to_remove(first)
                mark = self.start_store(fm, 'LOG_CAP', 1)
                removed = f'Recording removed: {os.path.basename(first)} (its max_bags)'
                self.assertIsNotNone(fm.wait_line(re.escape(removed), since=mark),
                                     fm.output()[-3000:])
                self.assertFalse(os.path.exists(first), f'{first} is still on disk')
                self.assert_logged_before(fm, removed, 'LOG_CAP', mark)

        with self.subTest('b: a quota eviction, before the recording that caused it'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                                'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
                evicted = self.record(fm, 'LOG_QUOTA_A', 2)
                make_slow_to_remove(evicted)
                mark = self.start_store(fm, 'LOG_QUOTA_B', 2)
                line = f"[{FM_NODE}]: Deleted old bag '{evicted}' to enforce storage limit"
                self.assertIsNotNone(fm.wait_line(re.escape(line), since=mark),
                                     fm.output()[-3000:])
                self.assertFalse(os.path.exists(evicted), f'{evicted} is still on disk')
                self.assert_logged_before(fm, line, 'LOG_QUOTA_B', mark)

        with self.subTest('c: a clear'):
            self.new_scratch()
            with self.fm_run() as fm:
                bag = self.record(fm, 'LOG_CLEAR', 1)
                mark = fm.mark()
                self.assertTrue(self.client.clear('LOG_CLEAR').success)
                self.assertIsNotNone(
                    fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'LOG_CLEAR'",
                                 since=mark),
                    fm.output()[-3000:])
                self.assertFalse(os.path.exists(bag), f'{bag} is still on disk')

        with self.subTest('d: a clear of a fault with two recordings'):
            self.new_scratch()
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                                'snapshots.rosbag.auto_cleanup': False}) as fm:
                bags = [self.record(fm, 'LOG_TWO', 1)]
                self.assertTrue(self.client.clear('LOG_TWO').success)
                bags.append(self.record(fm, 'LOG_TWO', 1))
            self.assertEqual(sorted(self.row_paths('LOG_TWO')), sorted(bags))
            by_id = {os.path.basename(bag): bag for bag in bags}
            for bag in bags:
                make_slow_to_remove(bag)
            with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                                'snapshots.rosbag.auto_cleanup': True}) as fm:
                mark = fm.mark()
                self.assertTrue(self.client.clear('LOG_TWO').success)
                seen = []
                for _ in bags:
                    others = ''.join(f'(?!{re.escape(done)} )' for done in seen)
                    match = fm.wait_line(r'Recording removed: ' + others +
                                         r'(\S+) \(fault cleared\)', since=mark)
                    self.assertIsNotNone(match, fm.output()[-3000:])
                    self.assertIn(match.group(1), by_id)
                    self.assertFalse(os.path.exists(by_id[match.group(1)]),
                                     f'{by_id[match.group(1)]} is still on disk')
                    seen.append(match.group(1))
                auto = r"Auto-cleanup: deleted bag file for fault 'LOG_TWO'"
                self.assertIsNotNone(fm.wait_line(auto, since=mark), fm.output()[-3000:])
                self.assertEqual(fm.count_lines(CLEARED_REMOVAL, since=mark), 2)
                self.assertEqual(fm.count_lines(auto, since=mark), 1)
                output = fm.output()
                for recording_id in seen:
                    self.assertLess(
                        output.index(f'Recording removed: {recording_id} (fault cleared)'),
                        output.index("Auto-cleanup: deleted bag file for fault 'LOG_TWO'"),
                        'the fault was logged before the removal of its recording')

        with self.subTest('e: a clear removes on the worker, after its reply'):
            self.new_scratch()
            with self.fm_run() as fm:
                bag = self.record(fm, 'LOG_WORKER', 1)
                make_slow_to_remove(bag)
                mark = fm.mark()
                self.assertTrue(self.client.clear('LOG_WORKER').success)
                self.assertTrue(os.path.isdir(bag),
                                'the clear removed the directory before its reply')
                removed = f'Recording removed: {os.path.basename(bag)} (fault cleared)'
                self.assertIsNotNone(fm.wait_line(re.escape(removed), since=mark),
                                     fm.output()[-3000:])
                self.assertFalse(os.path.exists(bag), f'{bag} is still on disk')

    def start_store(self, fm, code, mib):
        """Publish `mib` MiB and confirm `code` without waiting for the bag; return a mark."""
        mark = fm.mark()
        self.client.publish_bytes(int(mib * MIB) // MESSAGE_SIZE, MESSAGE_SIZE)
        self.assertTrue(self.client.report(code).accepted)
        return mark

    def assert_logged_before(self, fm, removal, code, mark):
        """Wait for the bag of `code` and check `removal` was logged before it."""
        done = fm.wait_line(rf'Bag file (?:created|completed): \S*fault_{code}_\d+', since=mark)
        self.assertIsNotNone(done, f'no recording for {code}:\n' + fm.output()[-3000:])
        output = fm.output()
        self.assertLess(output.index(removal), output.index(done.group(0)),
                        'the recording was logged before the removal it caused')

    def test_stale_rows(self):
        """A row whose directory is gone is reaped on the next listing, with rosbag on or off."""
        with self.subTest('rosbag off on the next run'):
            self.new_scratch()
            with self.fm_run() as fm:
                kept = self.record(fm, 'KEPT', 1)
                bag = self.record(fm, 'STALE_A', 1)
            with self.fm_run(**{'snapshots.rosbag.enabled': False}):
                # Removed after the startup check, which found both directories.
                shutil.rmtree(bag)
                self.assertEqual(self.row_paths('STALE_A'), [bag])
                listed = self.client.list_rosbags()
                self.assertTrue(listed.success, listed.error_message)
                self.assertEqual(list(listed.fault_codes), ['KEPT'])
                self.assertEqual(self.stored_rows(), [('KEPT', kept)])

        with self.subTest('rosbag on, directory removed while running'):
            self.new_scratch()
            with self.fm_run() as fm:
                bag = self.record(fm, 'STALE_A', 1)
                shutil.rmtree(bag)
                served = self.client.get_rosbag('STALE_A')
                self.assertFalse(served.success)
                self.assertIn('not found on disk', served.error_message)
                self.assertEqual(self.stored_rows(), [])

    def lookup_while_locked(self, fm, lookup):
        """
        Call `lookup` while the database is write-locked.

        Return the answer, its time in seconds, the recording id of the first refused removal, the
        rows stored meanwhile and the output mark taken before the call.
        """
        mark = fm.mark()
        with write_locked(self.db) as conn:
            started = time.monotonic()
            answer = lookup()
            elapsed = time.monotonic() - started
            refused = fm.wait_line(REFUSED_REMOVAL, since=mark)
            self.assertIsNotNone(refused, fm.output()[-3000:])
            kept = conn.execute(
                'SELECT fault_code, file_path FROM rosbag_files ORDER BY id').fetchall()
        return answer, elapsed, refused.group(1), kept, mark

    def test_stale_row_removal_fails(self):
        """A stale-row removal the storage refuses keeps the rows; the next lookup removes them."""
        with self.subTest('GetRosbag'):
            self.new_scratch()
            with self.fm_run() as fm:
                stale = self.record(fm, 'LOCKED_A', 1)
                shutil.rmtree(stale)
                answer, _, refused, kept, _ = self.lookup_while_locked(
                    fm, lambda: self.client.get_rosbag('LOCKED_A'))
                self.assertFalse(answer.success)
                self.assertIn('not found on disk', answer.error_message)
                self.assertEqual(refused, os.path.basename(stale))
                self.assertEqual(kept, [('LOCKED_A', stale)])
                self.assertFalse(self.client.get_rosbag('LOCKED_A').success)
                self.assertEqual(self.stored_rows(), [])

        with self.subTest('ListRosbags'):
            self.new_scratch()
            with self.fm_run() as fm:
                stale = [self.record(fm, code, 1) for code in ('LOCKED_A', 'LOCKED_B')]
                healthy = self.record(fm, 'HEALTHY_A', 1)
                for path in stale:
                    shutil.rmtree(path)
                answer, elapsed, _, kept, mark = self.lookup_while_locked(
                    fm, self.client.list_rosbags)
                # A read does not fail because its cleanup was refused.
                self.assertTrue(answer.success, answer.error_message)
                self.assertEqual(list(zip(answer.fault_codes, answer.file_paths)),
                                 [('HEALTHY_A', healthy)])
                # One refused removal waits one busy timeout. A second one would add another.
                self.assertLess(elapsed, 2 * SQLITE_BUSY_TIMEOUT_SEC)
                self.assertIsNotNone(fm.wait_line(LISTED, since=mark), fm.output()[-3000:])
                self.assertEqual(fm.count_lines(REFUSED_REMOVAL, since=mark), 1,
                                 fm.output()[-3000:])
                self.assertEqual(kept, [('LOCKED_A', stale[0]), ('LOCKED_B', stale[1]),
                                        ('HEALTHY_A', healthy)])
                answer = self.client.list_rosbags()
                self.assertTrue(answer.success, answer.error_message)
                self.assertEqual(list(zip(answer.fault_codes, answer.file_paths)),
                                 [('HEALTHY_A', healthy)])
                self.assertEqual(self.stored_rows(), [('HEALTHY_A', healthy)])

    def test_critical_evicts_lower_priority(self):
        self.check_critical_evicts_lower_priority()

    def test_new_never_evicts_higher(self):
        """A new recording evicts equal or lower priority only, the older one first."""
        quota = {'snapshots.rosbag.max_bags_per_fault': 0,
                 'snapshots.rosbag.max_total_storage_mb': 7,
                 'snapshots.rosbag.duration_after_sec': 3.0}
        severities = {code: SEVERITY_CRITICAL for code in ('CRIT_A', 'CRIT_B', 'CRIT_C')}
        severities.update({code: SEVERITY_WARN for code in ('WARN_A', 'WARN_B', 'WARN_C')})
        priorities = rules({'severity.WARN.priority': 10, 'severity.CRITICAL.priority': 100})

        with self.subTest('equal priority goes, higher stays'):
            with self.fm_run(**quota, **priorities) as fm:
                crit_a = self.record(fm, 'CRIT_A', 2, severities=severities)
                warn_a = self.record(fm, 'WARN_A', 2, severities=severities)
                crit_b = self.record(fm, 'CRIT_B', 2, severities=severities)
                warn_b = self.record(fm, 'WARN_B', 2, severities=severities)
                self.assert_recording_gone('WARN_A', warn_a)
                self.assert_recording_present('CRIT_A', crit_a)
                self.assert_recording_present('CRIT_B', crit_b)
                self.assert_recording_present('WARN_B', warn_b)

        for over_quota in ('keep', 'drop'):
            with self.subTest(f'only higher left, new does not fit: {over_quota}'):
                self.new_scratch()
                params = {**quota, **priorities,
                          **rules({'severity.WARN.over_quota': over_quota})}
                with self.fm_run(**params) as fm:
                    crit = {code: self.record(fm, code, 2, severities=severities)
                            for code in ('CRIT_A', 'CRIT_B', 'CRIT_C')}
                    mark = fm.mark()
                    path, stored = self.record_growing(fm, 'WARN_A', 2, severities=severities)
                    for code, bag in crit.items():
                        self.assert_recording_present(code, bag)
                    if over_quota == 'keep':
                        self.assertTrue(stored)
                        self.assert_recording_present('WARN_A', path)
                        self.assertIsNotNone(
                            fm.wait_line(r'still exceeds snapshots\.rosbag\.max_total_storage_mb '
                                         r'\(7 MB\)', since=mark), fm.output()[-3000:])
                    else:
                        self.assertFalse(stored)
                        self.assertFalse(os.path.exists(path))
                        self.assertEqual(self.row_paths('WARN_A'), [])

    def test_status_order_when_configured(self):
        """Same priority: cleared, then healed, then active. Priority outranks status."""
        quota = {'snapshots.rosbag.max_bags_per_fault': 0,
                 'snapshots.rosbag.max_total_storage_mb': 7,
                 'snapshots.rosbag.auto_cleanup': False,
                 'healing_enabled': True,
                 'healing_threshold': 0}

        def fill(fm):
            paths = {'ACTIVE': self.record(fm, 'ACTIVE', 2),
                     'HEALED': self.record(fm, 'HEALED', 2),
                     'CLEARED': self.record(fm, 'CLEARED', 2)}
            self.assertTrue(self.client.report_passed('HEALED').accepted)
            self.assertTrue(self.client.clear('CLEARED').success)
            self.assertEqual(self.client.get_fault('HEALED').fault.status, 'HEALED')
            return paths

        with self.subTest('with rules'):
            with self.fm_run(**quota, **rules({'defaults.priority': 10})) as fm:
                paths = fill(fm)
                self.record(fm, 'NEW_1', 2)
                self.assert_recording_gone('CLEARED', paths['CLEARED'])
                self.assert_recording_present('HEALED', paths['HEALED'])
                self.record(fm, 'NEW_2', 2)
                self.assert_recording_gone('HEALED', paths['HEALED'])
                self.assert_recording_present('ACTIVE', paths['ACTIVE'])
                self.record(fm, 'NEW_3', 2)
                self.assert_recording_gone('ACTIVE', paths['ACTIVE'])

        with self.subTest('lower priority goes before a higher priority one that is cleared'):
            self.new_scratch()
            severities = {'HIGH_CLEARED': SEVERITY_ERROR, 'LOW_ACTIVE': SEVERITY_WARN,
                          'MID_ACTIVE': SEVERITY_ERROR, 'NEW': SEVERITY_CRITICAL}
            with self.fm_run(**quota, **rules({'severity.WARN.priority': 10,
                                               'severity.ERROR.priority': 50,
                                               'severity.CRITICAL.priority': 100})) as fm:
                high = self.record(fm, 'HIGH_CLEARED', 2, severities=severities)
                low = self.record(fm, 'LOW_ACTIVE', 2, severities=severities)
                mid = self.record(fm, 'MID_ACTIVE', 2, severities=severities)
                self.assertTrue(self.client.clear('HIGH_CLEARED').success)
                self.record(fm, 'NEW', 2, severities=severities)
                self.assert_recording_gone('LOW_ACTIVE', low)
                self.assert_recording_present('HIGH_CLEARED', high)
                self.assert_recording_present('MID_ACTIVE', mid)

        with self.subTest('without rules: oldest first'):
            self.new_scratch()
            with self.fm_run(**quota) as fm:
                paths = fill(fm)
                self.record(fm, 'NEW_1', 2)
                self.assert_recording_gone('ACTIVE', paths['ACTIVE'])
                self.assert_recording_present('CLEARED', paths['CLEARED'])
                self.assert_recording_present('HEALED', paths['HEALED'])

    def test_prefailed_counts_as_active(self):
        """A recording whose fault is PREFAILED outlasts a newer cleared one."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.auto_cleanup': False,
                            'confirmation_threshold': -3,
                            **rules({'defaults.priority': 10})}) as fm:
            pending = self.record(fm, 'PENDING', 2, reports=3)
            cleared = self.record(fm, 'CLEARED_NEWER', 2, reports=3)
            self.record(fm, 'ACTIVE_FILL', 2, reports=3)
            # A cleared fault that fails once again starts over at PREFAILED.
            self.assertTrue(self.client.clear('PENDING').success)
            self.assertTrue(self.client.report('PENDING').accepted)
            self.assertEqual(self.client.get_fault('PENDING').fault.status, 'PREFAILED')
            self.assertTrue(self.client.clear('CLEARED_NEWER').success)
            self.record(fm, 'NEW', 2, reports=3)
            self.assert_recording_gone('CLEARED_NEWER', cleared)
            self.assert_recording_present('PENDING', pending)

    def test_escalation_moves_recordings(self):
        """A fault reported again at a higher severity ranks by the severity it has now."""
        severities = {'RISEN': SEVERITY_WARN, 'OTHER_A': SEVERITY_WARN, 'OTHER_B': SEVERITY_WARN,
                      'NEW': SEVERITY_ERROR}
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            **rules({'severity.WARN.priority': 10, 'severity.ERROR.priority': 50,
                                     'severity.CRITICAL.priority': 100})}) as fm:
            risen = self.record(fm, 'RISEN', 2, severities=severities)
            other_a = self.record(fm, 'OTHER_A', 2, severities=severities)
            other_b = self.record(fm, 'OTHER_B', 2, severities=severities)
            self.assertTrue(self.client.report('RISEN', SEVERITY_CRITICAL).accepted)
            self.assertEqual(self.client.get_fault('RISEN').fault.severity, SEVERITY_CRITICAL)
            self.record(fm, 'NEW', 2, severities=severities)
            self.assert_recording_present('RISEN', risen)
            self.assert_recording_gone('OTHER_A', other_a)
            self.assert_recording_present('OTHER_B', other_b)

    def test_shared_recording_takes_max_priority(self):
        """A burst recording ranks as its most important fault, by the links left after the cap."""
        severities = {'WARN_X': SEVERITY_WARN, 'CRIT_X': SEVERITY_CRITICAL,
                      'FILL_A': SEVERITY_WARN, 'FILL_B': SEVERITY_WARN, 'ERR_NEW': SEVERITY_ERROR,
                      'ERR_LATE': SEVERITY_ERROR}
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'severity.WARN.priority': 10, 'severity.ERROR.priority': 50,
                                     'severity.CRITICAL.priority': 100})}) as fm:
            burst = self.record(fm, 'WARN_X', 2, burst=('CRIT_X',), severities=severities)
            fill_a = self.record(fm, 'FILL_A', 2, severities=severities)
            fill_b = self.record(fm, 'FILL_B', 2, severities=severities)

            self.record(fm, 'ERR_NEW', 2, severities=severities)
            self.assert_recording_present('WARN_X', burst)
            self.assert_recording_gone('FILL_A', fill_a)

            # The cap removes the CRITICAL fault's link to the burst; the WARN fault's stays.
            self.assertTrue(self.client.clear('CRIT_X').success)
            crit_new = self.record(fm, 'CRIT_X', 0.5, severities=severities)
            self.assertNotIn(('CRIT_X', burst), self.stored_rows())
            self.assertIn(('WARN_X', burst), self.stored_rows())
            self.assert_recording_present('CRIT_X', crit_new)

            self.record(fm, 'ERR_LATE', 2, severities=severities)
            self.assert_recording_gone('WARN_X', burst)
            self.assert_recording_present('FILL_B', fill_b)
            self.assert_recording_present('CRIT_X', crit_new)

    def test_shared_recording_ranks_after_the_cap_of_the_same_store(self):
        """The cap of the store that needs the eviction already counts: the burst ranks as WARN."""
        severities = {'WARN_X': SEVERITY_WARN, 'CRIT_X': SEVERITY_CRITICAL,
                      'ERR_FILL': SEVERITY_ERROR}
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'severity.WARN.priority': 10, 'severity.ERROR.priority': 50,
                                     'severity.CRITICAL.priority': 100})}) as fm:
            burst = self.record(fm, 'WARN_X', 2, burst=('CRIT_X',), severities=severities)
            fill = self.record(fm, 'ERR_FILL', 2, severities=severities)
            self.assertTrue(self.client.clear('CRIT_X').success)
            # The cap removes CRIT_X's link to the burst in this store, and 7.5 MiB needs room.
            fresh = self.record(fm, 'CRIT_X', 3.5, severities=severities)
            self.assert_recording_gone('WARN_X', burst)
            self.assert_recording_present('ERR_FILL', fill)
            self.assert_recording_present('CRIT_X', fresh)

    def test_shared_recording_mixed_status_counts_active(self):
        """A burst recording with one cleared and one active fault ranks as active."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.auto_cleanup': False,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'defaults.priority': 10})}) as fm:
            burst = self.record(fm, 'MIX_A', 2, burst=('MIX_B',))
            plain = self.record(fm, 'MIX_PLAIN', 2)
            active = self.record(fm, 'MIX_ACTIVE', 2)
            self.assertTrue(self.client.clear('MIX_A').success)
            self.assertTrue(self.client.clear('MIX_PLAIN').success)
            self.record(fm, 'MIX_NEW', 2)
            self.assert_recording_gone('MIX_PLAIN', plain)
            self.assert_recording_present('MIX_A', burst)
            self.assert_recording_present('MIX_B', burst)
            self.assert_recording_present('MIX_ACTIVE', active)

    def test_burst_over_quota_from_highest_priority(self):
        """The fault with the highest priority decides whether a burst that cannot fit is kept."""
        base = {'snapshots.rosbag.max_bags_per_fault': 0,
                'snapshots.rosbag.max_total_storage_mb': 3,
                'snapshots.rosbag.duration_after_sec': 5.0}
        cases = {
            'a: WARN drop, CRITICAL keep: kept': (
                {'severity.WARN.priority': 10, 'severity.WARN.over_quota': 'drop',
                 'severity.CRITICAL.priority': 100, 'severity.CRITICAL.over_quota': 'keep'},
                {'BURST_P': SEVERITY_WARN, 'BURST_Q': SEVERITY_CRITICAL}, True),
            'b: WARN keep, CRITICAL drop: dropped': (
                {'severity.WARN.priority': 10, 'severity.WARN.over_quota': 'keep',
                 'severity.CRITICAL.priority': 100, 'severity.CRITICAL.over_quota': 'drop'},
                {'BURST_P': SEVERITY_WARN, 'BURST_Q': SEVERITY_CRITICAL}, False),
            'c: same priority, one keep: kept': (
                {'fault_codes.BURST_P.priority': 50, 'fault_codes.BURST_P.over_quota': 'drop',
                 'fault_codes.BURST_Q.priority': 50, 'fault_codes.BURST_Q.over_quota': 'keep'},
                {}, True),
        }
        for name, (flat, severities, kept) in cases.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**base, **rules(flat)) as fm:
                    path, stored = self.record_growing(fm, 'BURST_P', 4, others=('BURST_Q',),
                                                       severities=severities)
                    self.assertEqual(stored, kept, fm.output()[-3000:])
                    if kept:
                        self.assert_recording_present('BURST_P', path)
                        self.assert_recording_present('BURST_Q', path)
                    else:
                        self.assertFalse(os.path.exists(path))
                        self.assertEqual(self.stored_rows(), [])

    def test_over_quota_from_most_specific_level(self):
        """A fault code's own over_quota beats the severity's."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 3,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'severity.ERROR.over_quota': 'keep',
                                     'fault_codes.LEVEL_DROP.over_quota': 'drop'})}) as fm:
            kept, kept_stored = self.record_growing(fm, 'LEVEL_KEEP', 4)
            self.assertTrue(kept_stored)
            dropped, dropped_stored = self.record_growing(fm, 'LEVEL_DROP', 4)
            self.assertFalse(dropped_stored)
            self.assertFalse(os.path.exists(dropped))
            self.assert_recording_present('LEVEL_KEEP', kept)
            self.assertEqual(self.row_paths('LEVEL_DROP'), [])

    def test_oversized_kept_over_quota(self):
        """With keep, lower recordings go, a higher one stays and the new one exceeds the quota."""
        severities = {'LOW_A': SEVERITY_WARN, 'LOW_B': SEVERITY_WARN, 'BIG': SEVERITY_CRITICAL}
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 5,
                            **rules({'fault_codes.HIGH.priority': 500,
                                     'severity.WARN.priority': 10,
                                     'severity.CRITICAL.priority': 100,
                                     'severity.CRITICAL.over_quota': 'keep'})}) as fm:
            high = self.record(fm, 'HIGH', 1)
            lows = {code: self.record(fm, code, 1, severities=severities)
                    for code in ('LOW_A', 'LOW_B')}
            mark = fm.mark()
            big = self.record(fm, 'BIG', 5, severities=severities)
            self.assertIsNotNone(
                fm.wait_line(r'Recording .* \(priority 100\) still exceeds '
                             r'snapshots\.rosbag\.max_total_storage_mb \(5 MB\)', since=mark),
                'no warning for the oversized recording:\n' + fm.output()[-3000:])
            for code, path in lows.items():
                self.assert_recording_gone(code, path)
            self.assert_recording_present('HIGH', high)
            self.assert_recording_present('BIG', big)
            self.assertGreater(storage_bytes(self.storage), 5 * MIB)

    def test_oversized_drops_only_itself(self):
        """With drop, a recording that outgrows the quota in its post-roll is dropped alone."""
        severities = {'OLD_A': SEVERITY_WARN, 'OLD_B': SEVERITY_WARN, 'GROWS': SEVERITY_CRITICAL}
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  'snapshots.rosbag.max_total_storage_mb': 5,
                  **rules({'severity.WARN.priority': 10, 'severity.CRITICAL.priority': 100,
                           'severity.CRITICAL.over_quota': 'drop'})}
        with self.fm_run(**params) as fm:
            olds = {code: self.record(fm, code, 1, severities=severities)
                    for code in ('OLD_A', 'OLD_B')}

        # The window outlasts the test: it ends when the test stops the process.
        with self.fm_run(**params, **{'snapshots.rosbag.duration_after_sec': 600.0}) as fm:
            known = set(bag_dirs(self.storage))
            mark = fm.mark()
            self.client.publish_bytes(1, MESSAGE_SIZE)
            self.assertTrue(self.client.report('GROWS', SEVERITY_CRITICAL).accepted)
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                fm.output()[-3000:])
            fresh = [name for name in bag_dirs(self.storage) if name not in known]
            self.assertEqual(len(fresh), 1, fresh)
            path = os.path.join(self.storage, fresh[0])
            make_slow_to_remove(path)
            self.client.publish_bytes(7 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(poll(lambda: dir_size(path) >= 5 * MIB), 'the recording did not grow')
            fm.proc.send_signal(signal.SIGTERM)
            dropped = r"Recording '\S+' \(\d+ bytes\) dropped"
            self.assertIsNotNone(fm.wait_line(dropped, since=mark), fm.output()[-3000:])
            self.assertFalse(os.path.exists(path), f'{path} was still on disk at its log line')
            self.assertEqual(fm.wait_exit(), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(dropped, since=mark), 1)
            self.assertEqual(fm.count_lines(r'Not recording fault', since=mark), 0)
        self.assertEqual(self.row_paths('GROWS'), [])
        for code, old in olds.items():
            self.assertTrue(os.path.isdir(old), f'{old} is gone')
            self.assertEqual(self.row_paths(code), [old])

    @staticmethod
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

    def test_refused_open_counts_pending_recordings(self):
        """A recording closed but not stored yet still takes room from the next one."""
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  'snapshots.rosbag.max_total_storage_mb': 5,
                  'snapshots.rosbag.duration_after_sec': 3.0,
                  **rules({'fault_codes.PEND.priority': 100,
                           'fault_codes.PEND_DROP.over_quota': 'drop'})}

        with self.subTest('the store has not started'):
            with self.fm_run(**params) as fm:
                mark = fm.mark()
                self.client.publish_bytes(3 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                self.assertTrue(self.client.report('PEND').accepted)
                self.assertIsNotNone(
                    fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                    fm.output()[-3000:])
                # The store worker blocks when it writes the manifest, until a reader opens it.
                fifo = os.path.join(self.storage, bag_dirs(self.storage)[0],
                                    '.manifest.json.tmp')
                os.mkfifo(fifo)
                try:
                    self.assertIsNotNone(
                        fm.wait_line(r"Post-fault window of 'PEND' closed", since=mark),
                        fm.output()[-3000:])
                    mark = fm.mark()
                    self.client.publish_bytes(3 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                    self.assertTrue(self.client.report('PEND_DROP').accepted)
                    self.assertIsNotNone(
                        fm.wait_line(r"Not recording fault 'PEND_DROP'", since=mark),
                        fm.output()[-3000:])
                    self.assertEqual(len(bag_dirs(self.storage)), 1)
                finally:
                    released = self.drain_pipe(fifo)
                self.assertTrue(released, 'the store worker never wrote the manifest')
                self.assertIsNotNone(fm.wait_line(r'Bag file completed: \S*fault_PEND_\d+'),
                                     fm.output()[-3000:])

        with self.subTest('the store has written its rows and still removes its victim'):
            self.new_scratch()
            # Force a cap eviction. The pending victim still counts, so the 5 MiB quota
            # fits the victim (1), PEND (2) and the next window (about 1), but not PEND twice.
            capped = {**params, 'snapshots.rosbag.max_bags_per_fault': 1,
                      'snapshots.rosbag.auto_cleanup': False}
            with self.fm_run(without_permission_override=True, **capped) as fm:
                victim = self.record(fm, 'PEND', 1)
                self.assertTrue(self.client.clear('PEND').success)
                held = pathlib.Path(victim, 'held')
                held.mkdir()
                (held / 'data').write_bytes(b'x')
                held.chmod(0o555)
                mark = fm.mark()
                self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                self.assertTrue(self.client.report('PEND').accepted)
                self.assertTrue(
                    poll(lambda: any(path != victim for path in self.row_paths('PEND'))),
                    fm.output()[-3000:])
                # The victim is isolated but its pending row still costs quota.
                self.assertIn(victim, self.row_paths('PEND'))
                self.assertTrue(poll(lambda: len(isolated_children(victim, 'held')) == 1),
                                fm.output()[-3000:])
                mark = fm.mark()
                self.client.publish_bytes(1 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                self.assertTrue(self.client.report('PEND_DROP').accepted)
                done = fm.wait_line(r'Bag file completed: (\S*fault_PEND_DROP_\d+)', since=mark)
                self.assertIsNotNone(done, fm.output()[-3000:])
                self.assertEqual(fm.count_lines(r"Not recording fault 'PEND_DROP'", since=mark), 0)
            isolated_children(victim, 'held')[0].chmod(0o755)

    def test_oversized_postroll_failed_discard_remains_pending(self):
        held = []

        def block(path):
            child = os.path.join(path, 'held')
            os.mkdir(child)
            with open(os.path.join(child, 'data'), 'wb') as handle:
                handle.write(b'x')
            os.chmod(child, 0o555)
            held.append(child)
            self.addCleanup(lambda: os.chmod(child, 0o755) if os.path.isdir(child) else None)

        with self.fm_run(without_permission_override=True,
                         **{'snapshots.rosbag.max_total_storage_mb': 3,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'fault_codes.OVERSIZED.over_quota': 'drop'})}) as fm:
            path, stored = self.record_growing(fm, 'OVERSIZED', 4, during_window=block)
            self.assertFalse(stored)
            self.assertIn(path, self.row_paths('OVERSIZED'))
            self.assertFalse(self.client.get_rosbag('OVERSIZED').success)
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listing.success, listing.error_message)
            self.assertNotIn(os.path.basename(path), listing.recording_ids)
        isolated = isolated_children(path, 'held')
        self.assertEqual(len(isolated), 1)
        isolated[0].chmod(0o755)
        with self.fm_run() as fm:
            self.assertTrue(poll(lambda: not self.row_paths('OVERSIZED')),
                            fm.output()[-3000:])
            self.assertFalse(os.path.exists(path))

    def test_replaced_charged_partial_does_not_block_unrelated_capture(self):
        held = []

        def block(path):
            child = os.path.join(path, 'held')
            os.mkdir(child)
            with open(os.path.join(child, 'data'), 'wb') as handle:
                handle.write(b'x')
            os.chmod(child, 0o555)
            held.append(child)
            self.addCleanup(lambda: os.chmod(child, 0o755) if os.path.isdir(child) else None)

        with self.fm_run(without_permission_override=True,
                         **{'snapshots.rosbag.max_total_storage_mb': 3,
                            'snapshots.rosbag.duration_after_sec': 3.0,
                            **rules({'fault_codes.OVERSIZED.over_quota': 'drop'})}) as fm:
            path, stored = self.record_growing(fm, 'OVERSIZED', 4, during_window=block)
            self.assertFalse(stored)
            self.assertEqual(self.row_paths('OVERSIZED'), [path])

        isolated = isolated_children(path, 'held')
        self.assertEqual(len(isolated), 1)
        os.mkdir(path)
        pathlib.Path(path, 'sentinel').write_bytes(b'replacement')
        try:
            with self.fm_run(without_permission_override=True,
                             **{'snapshots.rosbag.max_total_storage_mb': 10}) as fm:
                fresh = self.record(fm, 'FRESH', 0.25)
                self.assertEqual(self.row_paths('OVERSIZED'), [path])
                self.assertEqual(self.row_paths('FRESH'), [fresh])
                self.assertEqual(pathlib.Path(path, 'sentinel').read_bytes(), b'replacement')
            isolated[0].chmod(0o755)
            with self.fm_run() as fm:
                self.assertTrue(poll(lambda: not self.row_paths('OVERSIZED'), timeout=70),
                                fm.output()[-3000:])
                self.assertEqual(pathlib.Path(path, 'sentinel').read_bytes(), b'replacement')
        finally:
            if isolated[0].exists():
                isolated[0].chmod(0o755)
            shutil.rmtree(path)

    def test_open_check_counts_the_post_roll(self):
        """The estimate adds the post-fault window: a buffer that fits alone is refused."""
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 5,
                            'snapshots.rosbag.duration_sec': 10.0,
                            'snapshots.rosbag.duration_after_sec': 10.0,
                            **rules({'fault_codes.WINDOWED.over_quota': 'drop'})}) as fm:
            mark = fm.mark()
            self.client.publish_bytes(3 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('WINDOWED').accepted)
            self.assertIsNotNone(fm.wait_line(r"Not recording fault 'WINDOWED'", since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(bag_dirs(self.storage), [])

    def report_from(self, code, source):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = SEVERITY_ERROR
        request.description = 'pin'
        request.source_id = source
        return self.client.call_node_service(ReportFault, 'report_fault', request)

    @contextlib.contextmanager
    def entity_source(self, fm):
        """Yield a publisher of a second node, matched by the fault manager's capture."""
        node = Node(ENTITY_SOURCE)
        try:
            qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
            publisher = node.create_publisher(UInt8MultiArray, ENTITY_TOPIC, qos)
            self.assertIsNotNone(fm.wait_line(f"Subscribed to '{ENTITY_TOPIC}'"),
                                 fm.output()[-3000:])
            self.assertTrue(poll(lambda: publisher.get_subscription_count() > 0),
                            'the fault manager never matched ' + ENTITY_TOPIC)
            yield publisher
        finally:
            node.destroy_node()

    def publish_acked(self, publisher, count, size):
        """Publish `count` messages; return once the fault manager took each, as publish_bytes."""
        wait = getattr(publisher, 'wait_for_all_acked', None)
        for _ in range(count):
            msg = UInt8MultiArray()
            msg.data = list(os.urandom(size))
            publisher.publish(msg)
            if wait is not None:
                self.assertTrue(wait(Duration(seconds=SERVICE_TIMEOUT_SEC)))
            self.client.sync_with_fault_manager()

    @staticmethod
    def message_topics(bag_path):
        import rosbag2_py
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        topics = set()
        while reader.has_next():
            topics.add(reader.read_next()[0])
        return topics

    def test_open_check_counts_only_the_entity_topics(self):
        """
        With topics: entity the estimate counts the faulting node's buffered topics only.

        One buffer holds 6 MiB of another node's topic and a few KiB of the source's own. The
        payload publisher's fault needs its 6 MiB and is refused; the source's fault fits.
        """
        entity = {'snapshots.rosbag.topics': 'entity',
                  'snapshots.rosbag.max_total_storage_mb': 5}
        cases = (
            ('over_quota drop, no post-fault window',
             rules({'fault_codes.OWN_BIG.over_quota': 'drop',
                    'fault_codes.ENTITY_FITS.over_quota': 'drop'})),
            # duration_after_sec equal to duration_sec doubles the estimate.
            ('invalid configuration, post-fault window',
             {**rules({'defaults.priority': -5}),
              'snapshots.rosbag.duration_after_sec': 60.0}),
        )
        own_source = self.client.node.get_fully_qualified_name()
        for name, params in cases:
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**entity, **params) as fm, self.entity_source(fm) as source:
                    self.client.publish_bytes(6 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                    self.publish_acked(source, 4, KIB)
                    mark = fm.mark()
                    self.assertTrue(self.report_from('OWN_BIG', own_source).accepted)
                    self.assertIsNotNone(
                        fm.wait_line(r"Not recording fault 'OWN_BIG'", since=mark),
                        fm.output()[-3000:])
                    mark = fm.mark()
                    self.assertTrue(self.report_from('ENTITY_FITS', '/' + ENTITY_SOURCE).accepted)
                    outcome = fm.wait_line(
                        r'Bag file created: \S*fault_ENTITY_FITS_\d+'
                        r'|Recording [\d.]+s more after fault confirmation'
                        r"|Not recording fault 'ENTITY_FITS'", since=mark)
                    self.assertIsNotNone(outcome, fm.output()[-3000:])
                    self.assertNotIn('Not recording', outcome.group(0), fm.output()[-3000:])
                    # Ends the post-fault window, if one is open; the recording is kept.
                    self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
                done = re.search(r'Bag file (?:created|completed): (\S*fault_ENTITY_FITS_\d+)',
                                 fm.output())
                self.assertIsNotNone(done, fm.output()[-3000:])
                self.assertEqual(self.message_topics(done.group(1)), {ENTITY_TOPIC})
                self.assertEqual(self.row_paths('ENTITY_FITS'), [done.group(1)])
                self.assertEqual(self.row_paths('OWN_BIG'), [])

    def test_refused_open_keeps_history(self):
        """A recording the quota cannot take is not started and its history serves the next."""
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 5,
                            **rules({'fault_codes.HELD.priority': 50,
                                     'fault_codes.REFUSED.over_quota': 'drop',
                                     'fault_codes.ADMITTED.over_quota': 'drop'})}) as fm:
            held = self.record(fm, 'HELD', 2)
            mark = fm.mark()
            self.client.publish_bytes(4 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('REFUSED').accepted)
            self.assertIsNotNone(fm.wait_line(r"Not recording fault 'REFUSED'", since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(bag_dirs(self.storage), [os.path.basename(held)])
            self.assertEqual(self.row_paths('REFUSED'), [])

            mark = fm.mark()
            self.assertTrue(self.client.clear('HELD').success)
            self.assertIsNotNone(
                fm.wait_line(r"Auto-cleanup: deleted bag file for fault 'HELD'", since=mark),
                fm.output()[-3000:])
            mark = fm.mark()
            self.assertTrue(self.client.report('ADMITTED').accepted)
            done = fm.wait_line(r'Bag file created: (\S*fault_ADMITTED_\d+)', since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            self.check_size(done.group(1), 4)

    def test_degraded_quota_is_a_hard_stop(self):
        """An invalid retention configuration: nothing is evicted for the quota."""
        invalid = rules({'defaults.priority': -5})
        base = {'snapshots.rosbag.max_bags_per_fault': 1,
                'snapshots.rosbag.max_total_storage_mb': 7,
                'snapshots.rosbag.duration_after_sec': 3.0, **invalid}

        with self.subTest('the quota drops a new recording, the cap frees nothing'):
            with self.fm_run(**base, **{'snapshots.rosbag.auto_cleanup': False}) as fm:
                self.assertIsNotNone(fm.wait_line(r'Invalid rosbag retention configuration'))
                stored = {code: self.record(fm, code, 2) for code in ('DEG_A', 'DEG_B', 'DEG_C')}
                listed = self.client.list_rosbags('', all_recordings=True)
                self.assertTrue(listed.success, listed.error_message)
                self.assertEqual(sorted(listed.fault_codes), ['DEG_A', 'DEG_B', 'DEG_C'])
                self.assertEqual(list(listed.priorities), [0] * len(listed.fault_codes))
                path, kept = self.record_growing(fm, 'DEG_NEW', 2)
                self.assertFalse(kept)
                self.assertFalse(os.path.exists(path))
                for code, bag in stored.items():
                    self.assert_recording_present(code, bag)
                self.assertEqual(fm.count_lines(r'Deleted old bag'), 0)

                # max_bags_per_fault is 1, yet the cap does not free the old recording of DEG_A.
                self.assertTrue(self.client.clear('DEG_A').success)
                mark = fm.mark()
                self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                self.assertTrue(self.client.report('DEG_A').accepted)
                self.assertIsNotNone(fm.wait_line(r"Not recording fault 'DEG_A'", since=mark),
                                     fm.output()[-3000:])
                for code, bag in stored.items():
                    self.assert_recording_present(code, bag)
                self.assertEqual(fm.count_lines(r'Deleted old bag'), 0)

        with self.subTest('a clear removes nothing, the open-time check refuses'):
            self.new_scratch()
            with self.fm_run(**base, **{'snapshots.rosbag.auto_cleanup': True}) as fm:
                stored = {code: self.record(fm, code, 2) for code in ('DEG_A', 'DEG_B', 'DEG_C')}
                mark = fm.mark()
                self.client.publish_bytes(4 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                self.assertTrue(self.client.report('DEG_REFUSED').accepted)
                self.assertIsNotNone(
                    fm.wait_line(r"Not recording fault 'DEG_REFUSED'", since=mark),
                    fm.output()[-3000:])
                self.assertEqual(sorted(bag_dirs(self.storage)),
                                 sorted(os.path.basename(p) for p in stored.values()))

                mark = fm.mark()
                self.assertTrue(self.client.clear('DEG_B').success)
                self.assertIsNotNone(
                    fm.wait_line(r"Fault 'DEG_B' cleared; keeping its recordings", since=mark),
                    fm.output()[-3000:])
                self.assertEqual(fm.count_lines(r'Auto-cleanup: deleted bag file', since=mark), 0)
                for code, bag in stored.items():
                    self.assert_recording_present(code, bag)

    @staticmethod
    def message_times_ns(bag_path):
        import rosbag2_py
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id='mcap'),
                    rosbag2_py.ConverterOptions('', ''))
        times = []
        while reader.has_next():
            times.append(reader.read_next()[2])
        return times

    def make_open_fail(self, code):
        """Make an open of a bag for `code` try every name and fail, without growing setup."""
        os.makedirs(self.storage, exist_ok=True)
        self.addCleanup(os.chmod, self.storage, 0o755)
        os.chmod(self.storage, 0o555)
        probe = os.path.join(self.storage, 'probe')
        try:
            os.mkdir(probe)
        except PermissionError:
            return
        # A process that ignores permissions: claim every name the open can reach instead,
        # always keeping a few seconds of names ahead of the clock.
        os.rmdir(probe)
        os.chmod(self.storage, 0o755)
        stamp = int(time.time() * 1000) - 5

        def claim_ahead():
            nonlocal stamp
            if stamp >= int(time.time() * 1000) + 3000:
                return True
            for _ in range(500):
                os.mkdir(os.path.join(self.storage, f'fault_{code}_{stamp}.claim'))
                stamp += 1
            return False

        self.assertTrue(poll(claim_ahead), 'the names were claimed slower than time passes')

    def test_failed_open_keeps_history(self):
        """A bag that cannot be opened keeps the ring buffer for the next fault."""
        # Restored messages are pruned by age: the window must outlast a slow ticker.
        duration_sec = 10.0
        period_sec = 0.0005
        slack_ns = int(0.5e9)
        with self.fm_run(**{'snapshots.rosbag.duration_sec': duration_sec}) as fm, \
                Ticker(self.client, period_sec) as ticker:
            self.assertTrue(poll(lambda: ticker.published >= int(duration_sec / period_sec)),
                            'the ticker did not fill the ring buffer')

            # The open of the first bag tries every name and fails, with messages arriving.
            self.make_open_fail('OPEN_A')
            failed_at = time.time_ns()
            published = ticker.published
            mark = fm.mark()
            self.assertTrue(self.client.report('OPEN_A').accepted)
            self.assertIsNotNone(
                fm.wait_line(r"Failed to create bag file for fault 'OPEN_A'", since=mark),
                fm.output()[-3000:])
            os.chmod(self.storage, 0o755)
            self.assertGreater(ticker.published, published, 'nothing arrived during the open')
            # Counting messages gives a lower bound on the time that passes, at any pace.
            later = ticker.published + int((slack_ns / 1e9 + 0.5) / period_sec)
            self.assertTrue(poll(lambda: ticker.published >= later))

            requested_ns = time.time_ns()
            mark = fm.mark()
            self.assertTrue(self.client.report('OPEN_B').accepted)
            done = fm.wait_line(r'Bag file created: (\S*fault_OPEN_B_\d+)', since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            oldest = min(self.message_times_ns(done.group(1)))
            # Only a restore puts a message from before the failed open into this bag, and the
            # restored ones are pruned by age like the rest.
            self.assertLess(oldest, failed_at,
                            f'no restored message left: {(requested_ns - failed_at) / 1e9:.2f} s '
                            f'passed since the failed open, the window is {duration_sec} s')
            self.assertGreaterEqual(oldest, requested_ns - int(duration_sec * 1e9) - slack_ns)

    def test_failed_open_restores_within_the_buffer_limit(self):
        """The restored buffer obeys max_buffer_mb together with what arrived meanwhile."""
        with self.fm_run(**{'snapshots.rosbag.max_buffer_mb': 2}) as fm:
            ticker = Ticker(self.client, 0.001, MESSAGE_SIZE)
            with ticker:
                self.assertTrue(poll(lambda: ticker.published >= 100))
                self.make_open_fail('LIMIT_A')
                published = ticker.published
                mark = fm.mark()
                self.assertTrue(self.client.report('LIMIT_A').accepted)
                self.assertIsNotNone(
                    fm.wait_line(r"Failed to create bag file for fault 'LIMIT_A'", since=mark),
                    fm.output()[-3000:])
                os.chmod(self.storage, 0o755)
                self.assertGreater(ticker.published, published, 'nothing arrived during the open')

            mark = fm.mark()
            self.assertTrue(self.client.report('LIMIT_B').accepted)
            done = fm.wait_line(r'Bag file created: (\S*fault_LIMIT_B_\d+)', since=mark)
            self.assertIsNotNone(done, fm.output()[-3000:])
            size = dir_size(done.group(1))
            self.assertLessEqual(size, 2 * MIB + SIZE_SLACK,
                                 'the restored buffer outgrew its limit')
            self.assertGreaterEqual(size, 1.8 * MIB, 'the buffer was not restored')
