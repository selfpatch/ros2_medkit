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
The startup check of the recorded directories against a real fault_manager_node on SQLite.

A case starts the fault manager twice on one SQLite file and one storage directory. Between the
runs it removes a recording's directory, or renames the storage directory away as a disk that is
not mounted.
"""

import errno
import json
import os
import pathlib
import re
import shutil
import sqlite3
import sys
import tempfile
import time

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from ros2_medkit_msgs.srv import GetSnapshots

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    AGE_REMOVAL, AGE_SEC, base_params, create_store_marker, FaultManager, FLOOR_PASS, HEALING,
    isolated_children, MESSAGE_SIZE, MIB, NS_PER_SEC, poll, RetentionCase, rules, SCALE,
    sqlite_exec,
    sqlite_store_ids,
    STORAGE_CODE,
    STORAGE_UNAVAILABLE, STORE_MARKER_PREFIX, store_markers, SWEEP_EVERY_SECOND, SWEEP_LINE,
    UNUSED_OVERRIDES,
)

NOT_ON_DISK = 'Rosbag file not found on disk'
CAPACITY_ENV = 'ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE'
FLOOR_MB = 64
# How far back the age case moves the last FAILED report of its fault.
LONG_AGO_NS = 3600 * NS_PER_SEC
CAP_REMOVAL = r'Recording removed: (\S+) \(its max_bags\)'
APPLIED = (r'\[INFO\].*Rosbag retention change applied: caps lowered for (\d+) fault code\(s\), '
           r'(\d+) recording')
QUOTA_OVER_PROTECTED = (r"Recording '(\S+)' is kept over snapshots\.rosbag\.max_total_storage_mb "
                        r'\((\d+) MB\): (\d+) bytes of the total are')
QUOTA_LINE = r'max_total_storage_mb'
# What became of the recording of FRESH: stored, refused before recording, or dropped at the store.
FRESH_OUTCOME = (r'Bag file (?:created|completed): (\S*fault_FRESH_\d+)'
                 r"|Not recording fault 'FRESH'"
                 r"|Recording '\S*fault_FRESH_\d+' .*(?:dropped|does not fit)")
QUOTA_ALONE = r'alone exceeds snapshots\.rosbag\.max_total_storage_mb'
FREE_REMOVAL = r'Recording removed: (\S+) \(min_free_disk_mb\)'
# The store id in the reason of an unavailable storage whose marker is missing.
MISSING_MARKER = r'its store marker \.ros2_medkit_rosbag_store\.(\w+) is missing'
AVAILABLE_AGAIN = r"Rosbag storage path '[^']*' is available again"
MARKER_NOT_CREATED = r'Rosbag store marker \S+ not created in'
PATH_MOVED = (r"Rosbag storage path '([^']*)' holds no recording, and (\d+) recorded directories "
              r'are found elsewhere')
# The period of the node's retention_config timer and its SQLite busy timeout.
RETENTION_TIMER_SEC = 1.0
BUSY_TIMEOUT_SEC = 5.0


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagStorageAvailability(RetentionCase):

    def wait_retention_passes(self, fm, count):
        """Observe completed retention timer passes before asserting stable state."""
        since = fm.mark()
        for _ in range(count):
            seen, index = fm.wait_line_at(r'Retention config fault pass: ', since=since,
                                          timeout=30 * SCALE)
            self.assertIsNotNone(seen, fm.output()[-3000:])
            since = index + 1

    def assert_hidden_from_fault_and_snapshots(self, code):
        detail = self.client.get_fault(code)
        self.assertTrue(detail.success, detail.error_message)
        self.assertFalse(any(snapshot.type == 'rosbag'
                             for snapshot in detail.environment_data.snapshots))
        request = GetSnapshots.Request()
        request.fault_code = code
        snapshots = self.client.call_node_service(GetSnapshots, 'get_snapshots', request)
        self.assertTrue(snapshots.success, snapshots.error_message)
        self.assertFalse(json.loads(snapshots.data)['rosbag']['available'])

    def recording_ids(self, listing):
        self.assertTrue(listing.success, listing.error_message)
        return list(listing.recording_ids)

    def test_failed_publication_verification_hides_bag_until_retry(self):
        def publication_row():
            with sqlite3.connect(self.db) as conn:
                return conn.execute(
                    'SELECT file_path, directory_identity, publication_verified '
                    "FROM rosbag_files WHERE fault_code = 'UNVERIFIED' AND removal_pending = ''"
                ).fetchone()

        with self.fm_run() as fm:
            sqlite_exec(
                self.db,
                'CREATE TRIGGER refuse_publication BEFORE UPDATE OF publication_verified '
                'ON rosbag_files WHEN NEW.publication_verified = 1 '
                "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
            self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('UNVERIFIED').accepted)
            publication_warning = (r'awaits metadata publication retry:.*'
                                   r'publication temporarily unavailable')
            self.assertIsNotNone(fm.wait_line(publication_warning), fm.output()[-3000:])
            row = publication_row()
            self.assertIsNotNone(row)
            path, identity, verified = row
            self.assertTrue(os.path.isdir(path))
            self.assertTrue(identity)
            self.assertEqual(verified, 0)
            self.assertFalse(self.client.get_rosbag('UNVERIFIED').success)
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listing.success, listing.error_message)
            self.assertEqual(list(listing.file_paths), [])
            self.assertEqual(self.recording_ids(listing), [])
            self.assert_hidden_from_fault_and_snapshots('UNVERIFIED')
            self.assertEqual(publication_row(), row)

            sqlite_exec(self.db, 'DROP TRIGGER refuse_publication')
            self.assertTrue(poll(lambda: publication_row()[-1] == 1,
                                 timeout=(RETENTION_TIMER_SEC + BUSY_TIMEOUT_SEC) * SCALE),
                            fm.output()[-3000:])
            served = self.client.get_rosbag('UNVERIFIED')
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(served.file_path, path)

    def test_visible_unverified_bag_still_obeys_clear_delete(self):
        with self.fm_run(**rules({'defaults.on_cleared': 'delete'})) as fm:
            sqlite_exec(self.db, 'CREATE TRIGGER refuse_clear_publication '
                        'BEFORE UPDATE OF publication_verified ON rosbag_files '
                        "WHEN NEW.publication_verified = 1 AND NEW.fault_code = 'TO_CLEAR' "
                        "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('TO_CLEAR').accepted)
            self.assertIsNotNone(fm.wait_line('awaits metadata publication retry'),
                                 fm.output()[-3000:])
            path = self.row_paths('TO_CLEAR')[0]
            self.assertTrue(os.path.isdir(path))
            retry_mark = fm.mark()
            self.assertIsNotNone(fm.wait_line('publication recovery will retry', since=retry_mark),
                                 fm.output()[-3000:])
            self.assertTrue(self.client.clear('TO_CLEAR').success)
            sqlite_exec(self.db, 'DROP TRIGGER refuse_clear_publication')

            def resolved():
                with sqlite3.connect(self.db) as conn:
                    result = conn.execute('SELECT publication_verified FROM rosbag_files '
                                          "WHERE fault_code = 'TO_CLEAR'").fetchone()
                return result is None or result == (1,)

            self.assertTrue(poll(resolved, timeout=30), fm.output()[-3000:])
            self.assertEqual(self.row_paths('TO_CLEAR'), [], fm.output()[-3000:])
            self.assertFalse(self.client.get_rosbag('TO_CLEAR').success)

    def test_visible_unverified_bag_counts_toward_one_recording_cap(self):
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False}) as fm:
            sqlite_exec(self.db, 'CREATE TRIGGER refuse_cap_publication '
                        'BEFORE UPDATE OF publication_verified ON rosbag_files '
                        "WHEN NEW.publication_verified = 1 AND NEW.fault_code = 'CAPPED' "
                        "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            retry_mark = fm.mark()
            self.assertTrue(self.client.report('CAPPED').accepted)
            self.assertIsNotNone(fm.wait_line('awaits metadata publication retry'),
                                 fm.output()[-3000:])
            first = self.row_paths('CAPPED')[0]
            self.assertIsNotNone(fm.wait_line('publication recovery will retry', since=retry_mark),
                                 fm.output()[-3000:])
            self.assertTrue(self.client.clear('CAPPED').success)
            self.assertEqual(self.row_paths('CAPPED'), [first])
            self.assertTrue(os.path.isdir(first))
            self.assertFalse(self.client.get_rosbag('CAPPED').success)
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('CAPPED').accepted)
            self.assertTrue(poll(lambda: len(self.row_paths('CAPPED')) == 1 and
                                 self.row_paths('CAPPED')[0] != first, timeout=30),
                            fm.output()[-3000:])
            second = self.row_paths('CAPPED')[0]
            self.assertNotEqual(first, second)
            self.assertTrue(poll(lambda: self.row_paths('CAPPED') == [second] and
                                 not os.path.exists(first),
                                 timeout=30), fm.output()[-3000:])
            sqlite_exec(self.db, 'DROP TRIGGER refuse_cap_publication')
            self.assertTrue(poll(lambda: self.client.get_rosbag('CAPPED').success,
                                 timeout=30), fm.output()[-3000:])
            self.assertEqual(self.row_paths('CAPPED'), [second])

    def test_missing_unverified_bag_does_not_block_other_quota_cleanup(self):
        with self.fm_run() as fm:
            missing = self.record(fm, 'UNVERIFIED', 2)
            eligible = self.record(fm, 'ELIGIBLE', 2)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code = 'UNVERIFIED'")
        hidden = missing + '.hidden'
        os.rename(missing, hidden)
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
            self.assertFalse(self.client.get_rosbag('UNVERIFIED').success)
            fresh = self.record(fm, 'FRESH', 2)
            self.assertTrue(poll(lambda: not self.row_paths('ELIGIBLE')),
                            fm.output()[-3000:])
            self.assertEqual(self.row_paths('UNVERIFIED'), [missing])
            self.assertEqual(self.row_paths('FRESH'), [fresh])
            self.assertTrue(os.path.isdir(hidden))
            self.assertFalse(os.path.exists(eligible))
        os.rename(hidden, missing)
        with self.fm_run() as fm:
            self.assertTrue(poll(lambda: self.client.get_rosbag('UNVERIFIED').success),
                            fm.output()[-3000:])
            self.assertEqual(self.row_paths('UNVERIFIED'), [missing])

    def test_one_recovered_unverified_bag_can_clear_while_another_remains_missing(self):
        with self.fm_run() as fm:
            recovered = self.record(fm, 'RECOVERED', 0.5)
            missing = self.record(fm, 'STILL_MISSING', 0.5)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code IN ('RECOVERED', 'STILL_MISSING')")
        recovered_hidden = recovered + '.hidden'
        missing_hidden = missing + '.hidden'
        os.rename(recovered, recovered_hidden)
        os.rename(missing, missing_hidden)
        try:
            with self.fm_run() as fm:
                os.rename(recovered_hidden, recovered)

                def recovered_verified():
                    with sqlite3.connect(self.db) as conn:
                        row = conn.execute('SELECT publication_verified FROM rosbag_files '
                                           "WHERE fault_code = 'RECOVERED'").fetchone()
                    return row is not None and row[0] == 1

                verified = poll(recovered_verified,
                                timeout=(RETENTION_TIMER_SEC + BUSY_TIMEOUT_SEC) * SCALE)
                self.assertTrue(verified,
                                fm.output()[-3000:])
                self.assertEqual(self.row_paths('STILL_MISSING'), [missing])
                self.assertTrue(self.client.clear('RECOVERED').success)
                self.assertTrue(poll(lambda: not self.row_paths('RECOVERED'),
                                     timeout=(RETENTION_TIMER_SEC + BUSY_TIMEOUT_SEC) * SCALE),
                                fm.output()[-3000:])
                self.assertFalse(os.path.exists(recovered))
                self.assertTrue(os.path.isdir(missing_hidden))
        finally:
            if os.path.isdir(missing_hidden):
                os.rename(missing_hidden, missing)

    def test_unverified_bag_on_marked_volume_counts_against_drop_quota(self):
        with self.fm_run() as fm:
            path = self.record(fm, 'UNVERIFIED', 2)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code = 'UNVERIFIED'")
        hidden = path + '.hidden'
        os.rename(path, hidden)
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3,
                            **rules({'defaults.over_quota': 'drop'})}) as fm:
            self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('FRESH').accepted)
            self.assertIsNotNone(fm.wait_line("Not recording fault 'FRESH'"), fm.output()[-3000:])
            self.assertEqual(self.row_paths('FRESH'), [])
            self.assertEqual(self.row_paths('UNVERIFIED'), [path])
            self.assertTrue(os.path.isdir(hidden))
        os.rename(hidden, path)

    def test_legacy_recording_replaced_after_start_is_never_served(self):
        with self.fm_run() as fm:
            path = self.record(fm, 'LEGACY', 0.5)
        sqlite_exec(self.db, "UPDATE rosbag_files SET directory_identity = '' "
                    "WHERE fault_code = 'LEGACY'")
        original = path + '.original'
        with self.fm_run() as fm:
            self.assertTrue(self.client.get_rosbag('LEGACY').success)
            os.rename(path, original)
            os.mkdir(path)
            pathlib.Path(path, 'replacement').write_bytes(b'x' * (2 * MIB))
            self.assertFalse(self.client.get_rosbag('LEGACY').success)
            self.assertEqual(list(self.client.list_rosbags(all_recordings=True).file_paths), [])
            self.assert_hidden_from_fault_and_snapshots('LEGACY')
        shutil.rmtree(path)
        os.rename(original, path)

    def test_refused_publication_does_not_block_unrelated_clear(self):
        with self.fm_run() as fm:
            held = self.record(fm, 'UNVERIFIED', 0.5)
            eligible = self.record(fm, 'ELIGIBLE', 0.5)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code = 'UNVERIFIED'")
        sqlite_exec(self.db, 'CREATE TRIGGER refuse_publication '
                    'BEFORE UPDATE OF publication_verified '
                    'ON rosbag_files WHEN NEW.publication_verified = 1 '
                    "AND NEW.fault_code = 'UNVERIFIED' "
                    "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
        with self.fm_run() as fm:
            self.assertFalse(self.client.get_rosbag('UNVERIFIED').success)
            self.assertTrue(self.client.get_rosbag('ELIGIBLE').success)
            self.assertTrue(self.client.clear('ELIGIBLE').success)
            self.assertTrue(poll(lambda: not self.row_paths('ELIGIBLE')), fm.output()[-3000:])
            self.assertEqual(self.row_paths('UNVERIFIED'), [held])
            self.assertFalse(os.path.exists(eligible))
        sqlite_exec(self.db, 'DROP TRIGGER refuse_publication')

    def test_unreadable_quarantine_does_not_displace_live_unverified_bag(self):
        with self.fm_run() as fm:
            path = self.record(fm, 'UNVERIFIED', 0.5)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code = 'UNVERIFIED'")
        quarantine = os.path.join(self.storage, f'.ros2_medkit_removing_{os.geteuid()}')
        os.symlink(os.path.basename(quarantine), quarantine)
        try:
            with self.fm_run() as fm:
                self.assertTrue(poll(lambda: self.client.get_rosbag('UNVERIFIED').success),
                                fm.output()[-3000:])
                self.assertEqual(self.row_paths('UNVERIFIED'), [path])
                self.assertTrue(os.path.isdir(path))
        finally:
            os.unlink(quarantine)

    def test_missing_unverified_bag_keeps_recovery_row_after_remount(self):
        with self.fm_run() as fm:
            path = self.record(fm, 'UNVERIFIED', 0.5)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code = 'UNVERIFIED'")
        self.unmount()
        saved = self.unmounted + '.saved-bag'
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, [('UNVERIFIED', path)])
            os.rename(os.path.join(self.unmounted, os.path.basename(path)), saved)
            self.mount()
            self.client.list_rosbags(all_recordings=True)
            self.assertEqual(self.row_paths('UNVERIFIED'), [path])
            self.assertFalse(self.client.get_rosbag('UNVERIFIED').success)
        os.rename(saved, path)
        with self.fm_run() as fm:
            self.assertTrue(poll(lambda: self.client.get_rosbag('UNVERIFIED').success),
                            fm.output()[-3000:])

    def test_restart_quarantines_replaced_unverified_bag_with_saved_identity(self):
        with self.fm_run() as fm:
            path = self.record(fm, 'UNVERIFIED', 0.5)
        with sqlite3.connect(self.db) as conn:
            identity, size = conn.execute(
                'SELECT directory_identity, size_bytes FROM rosbag_files '
                "WHERE fault_code = 'UNVERIFIED'").fetchone()
        self.assertTrue(identity)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET publication_verified = 0 '
                    "WHERE fault_code = 'UNVERIFIED'")
        original = path + '.original'
        os.rename(path, original)
        os.mkdir(path)
        sentinel = os.path.join(path, 'replacement')
        pathlib.Path(sentinel).write_text('keep')

        def pending_progress():
            with sqlite3.connect(self.db) as conn:
                row = conn.execute(
                    'SELECT removal_pending FROM rosbag_files WHERE file_path = ?', (path,)
                ).fetchone()
            return row[0] if row else None

        with self.fm_run() as fm:
            self.assertTrue(poll(lambda: pending_progress() == identity), fm.output()[-3000:])
            self.assertFalse(self.client.get_rosbag('UNVERIFIED').success)
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listing.success, listing.error_message)
            self.assertEqual(list(listing.file_paths), [])
            self.assertTrue(os.path.isfile(sentinel))
            with sqlite3.connect(self.db) as conn:
                charged = conn.execute(
                    'SELECT size_bytes FROM rosbag_files WHERE file_path = ?', (path,)
                ).fetchone()
            self.assertEqual(charged, (size,))
        os.remove(sentinel)
        os.rmdir(path)
        os.rename(original, path)
        with self.fm_run() as fm:
            self.assertTrue(poll(lambda: pending_progress() is None and not os.path.exists(path),
                                 timeout=70), fm.output()[-3000:])

    def start_unavailable(self, codes):
        """Record `codes`, unmount, and start a fault manager that finds no directory."""
        paths = self.record_then_unmount(codes)
        rows = self.stored_rows()
        self.assertEqual(sorted(path for _, path in rows), sorted(paths))
        return paths, rows

    def test_startup_removes_rows_of_missing_bags(self):
        with self.fm_run() as fm:
            kept_a = self.record(fm, 'KEPT_A', 0.25)
            gone = self.record(fm, 'GONE', 0.25)
            kept_b = self.record(fm, 'KEPT_B', 0.25)
        shutil.rmtree(gone)
        # Rosbag capture off: the check still runs.
        with self.fm_run(**{'snapshots.rosbag.enabled': False}) as fm:
            self.assertEqual(sorted(self.stored_rows()),
                             [('KEPT_A', kept_a), ('KEPT_B', kept_b)])
            self.assertTrue(os.path.isdir(kept_a))
            self.assertTrue(os.path.isdir(kept_b))
            check = self.startup_check(fm)
            self.assertEqual(check.groups(), ('3', '3', '1', 'true'), check.string)
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 0, fm.output()[-3000:])
            self.assertEqual(self.storage_fault_statuses(), [])

    def test_temp_dir_emptied_by_a_reboot_is_available(self):
        # storage_path empty: the recordings go to the system temp directory, here TMPDIR.
        temp = os.path.join(os.path.dirname(self.db), 'tmp')
        os.mkdir(temp)
        temp_dir = {'snapshots.rosbag.storage_path': "''"}
        with self.fm_run(env_extra={'TMPDIR': temp}, **temp_dir) as fm:
            old = self.record(fm, 'OLD', 2)
        self.assertEqual(os.path.dirname(old), temp)
        self.assertEqual(self.stored_rows(), [('OLD', old)])
        # A reboot empties the temp directory.
        shutil.rmtree(temp)
        os.mkdir(temp)
        # The new recording fits the quota alone; with the old row it does not.
        with self.fm_run(env_extra={'TMPDIR': temp},
                         **{**temp_dir, 'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
            self.assertEqual(self.stored_rows(), [])
            self.assertEqual(self.storage_fault_statuses(), [])
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 0, fm.output()[-3000:])
            check = self.startup_check(fm)
            self.assertEqual(check.groups(), ('1', '1', '1', 'true'), check.string)
            fresh = self.record(fm, 'FRESH', 2)
            self.assertEqual(self.stored_rows(), [('FRESH', fresh)])
            self.assertEqual(fm.count_lines(QUOTA_OVER_PROTECTED), 0, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(QUOTA_ALONE), 0, fm.output()[-3000:])
            self.assertEqual(self.storage_fault_statuses(), [])
        # The temp directory gets no store marker.
        self.assertEqual(store_markers(temp), [])

    def test_capture_off_keeps_rows_of_an_unmounted_disk(self):
        _, rows = self.start_unavailable(('FIRST', 'SECOND'))
        # Rosbag capture off: storage_path is not declared, and the check reads its override.
        with self.fm_run(**{'snapshots.rosbag.enabled': False}) as fm:
            self.assert_started_unavailable(fm, rows)
            # Logged before the node logs that it started; the other rosbag overrides are unused.
            unused = fm.wait_line(UNUSED_OVERRIDES, timeout=0)
            self.assertIsNotNone(unused, fm.output()[-3000:])
            self.assertIn('snapshots.rosbag.topics', unused.group(1))
            self.assertNotIn('snapshots.rosbag.storage_path', unused.group(1))

    def test_storage_path_of_another_type_stops_the_node(self):
        with self.fm_run() as fm:
            first = self.record(fm, 'FIRST', 0.25)
        # A missing directory: the rule of an empty storage_path would remove its rows.
        os.rename(first, first + '.away')
        rows = self.stored_rows()
        for enabled in (True, False):
            with self.subTest(capture=enabled):
                params = base_params(self.db, self.storage, **self.storage_params())
                params.update({'snapshots.rosbag.enabled': enabled,
                               'snapshots.rosbag.storage_path': 5})
                fm = FaultManager(params)
                try:
                    outcome = fm.wait_line(
                        r'FaultManager node started|Fault manager did not start: (.*)')
                    self.assertIsNotNone(outcome, fm.output()[-3000:])
                    self.assertIsNotNone(outcome.group(1), fm.output()[-3000:])
                    self.assertIn('snapshots.rosbag.storage_path', outcome.group(1))
                    self.assertEqual(fm.wait_exit(), 1)
                finally:
                    fm.kill()
                self.assertEqual(self.stored_rows(), rows)

    def test_bare_mount_point_recording_is_not_the_disk(self):
        self.check_bare_mount_point_is_not_the_disk()

    def test_store_from_before_the_marker_gets_one(self):
        with self.fm_run() as fm:
            first = self.record(fm, 'FIRST', 0.25)
        # The first start of an empty store created the marker and saved its id.
        (store_id,) = store_markers(self.storage)
        self.assertEqual(sqlite_store_ids(self.db), [store_id])
        # A store from before the marker: no marker and no saved id.
        os.remove(os.path.join(self.storage, STORE_MARKER_PREFIX + store_id))
        sqlite_exec(self.db, 'DELETE FROM rosbag_store')
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(check.groups(), ('1', '1', '0', 'true'), check.string)
            self.assertEqual(self.marker_state(fm), 'unchecked')
            self.assertEqual(self.stored_rows(), [('FIRST', first)])
            self.assertEqual(self.storage_fault_statuses(), [])
            (upgraded,) = store_markers(self.storage)
            self.assertEqual(sqlite_store_ids(self.db), [upgraded])
        with self.fm_run() as fm:
            self.assertEqual(self.marker_state(fm), 'match')
            self.assertEqual(self.stored_rows(), [('FIRST', first)])
            self.assertEqual(self.storage_fault_statuses(), [])

    def test_marker_of_another_store_keeps_rows(self):
        (first,), rows = self.start_unavailable(('FIRST',))
        (store_id,) = store_markers(self.unmounted)
        # Another disk at the path, holding the marker of another store.
        other = 'f' * 32
        os.mkdir(self.storage)
        create_store_marker(self.storage, other)
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.assertEqual(self.marker_state(fm), 'other')
            reason = fm.wait_line(STORAGE_UNAVAILABLE, timeout=0).group(2)
            named = re.search(MISSING_MARKER, reason)
            self.assertIsNotNone(named, reason)
            self.assertEqual(named.group(1), store_id)
            self.assertIn(other, reason)
            self.assertIn(STORE_MARKER_PREFIX + store_id,
                          self.client.get_fault(STORAGE_CODE).fault.description)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)), [])
            self.assertEqual(store_markers(self.storage), [other])
            self.assertEqual(self.stored_rows(), rows)
            # The operator takes the replaced disk: creates the marker the ERROR names.
            create_store_marker(self.storage, named.group(1))
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)), [])
            self.wait_storage_fault('CLEARED')
            # The call that found the marker removed the rows of the recordings not on the disk.
            self.assertEqual(self.stored_rows(), [])
        self.assertTrue(os.path.isdir(os.path.join(self.unmounted, os.path.basename(first))))

    def test_unavailable_at_startup(self):
        self.check_unavailable_at_startup()

    def test_available_again_after_a_listing(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)), [])
            self.mount()
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(second), os.path.basename(first)])
            self.wait_storage_fault('CLEARED')
            shutil.rmtree(second)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(first)])
            self.assertEqual(self.stored_rows(), [('FIRST', first)])
            self.assertEqual(fm.count_lines(STORAGE_UNAVAILABLE), 1)

    def test_get_rosbag_keeps_rows_while_unavailable(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            missing = self.client.get_rosbag('FIRST')
            self.assertFalse(missing.success)
            self.assertIn(NOT_ON_DISK, missing.error_message)
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            self.wait_storage_fault('CONFIRMED')
            self.mount()
            found = self.client.get_rosbag('FIRST')
            self.assertTrue(found.success, found.error_message)
            self.assertEqual(found.file_path, first)
            self.wait_storage_fault('CLEARED')
            shutil.rmtree(second)
            self.assertFalse(self.client.get_rosbag('SECOND').success)
            self.assertEqual(self.stored_rows(), [('FIRST', first)])

    def test_clear_refused_by_a_locked_database_is_retried(self):
        (first,), rows = self.start_unavailable(('FIRST',))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.mount()
            # WAL mode: the node keeps reading, and its clear of the own fault waits, then fails.
            lock = sqlite3.connect(self.db, isolation_level=None, timeout=30.0)
            lock.execute('BEGIN EXCLUSIVE')
            try:
                self.assertFalse(self.client.list_rosbags(all_recordings=True).success)
                self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
                self.assertIsNotNone(fm.wait_line(AVAILABLE_AGAIN), fm.output()[-3000:])
                self.assertIsNotNone(fm.wait_line(r'ListRosbags failed: .*database is locked'),
                                     fm.output()[-3000:])
            finally:
                lock.execute('ROLLBACK')
                lock.close()
            # No further lookup: the retention timer retries the clear.
            statuses = []

            def cleared():
                statuses[:] = self.storage_fault_statuses()
                return statuses == ['CLEARED']
            deadline = (RETENTION_TIMER_SEC + BUSY_TIMEOUT_SEC) * SCALE
            self.assertTrue(poll(cleared, timeout=deadline),
                            f'{STORAGE_CODE} is {statuses}\n' + fm.output()[-3000:])
            self.assertEqual(self.stored_rows(), [('FIRST', first)])

    def test_recovery_call_removes_rows_it_finds_missing(self):
        # Found by its marker before the listing, or by the directory of NEW during it.
        for name in ('marker', 'store from before the marker'):
            with self.subTest(name):
                self.new_scratch()
                # The listing serves the newest first: it meets NEW, then the missing OLD.
                (old, new), rows = self.start_unavailable(('OLD', 'NEW'))
                if name != 'marker':
                    self.make_legacy(self.unmounted)
                with self.fm_run() as fm:
                    self.assert_started_unavailable(fm, rows)
                    self.mount()
                    shutil.rmtree(old)
                    self.assertEqual(
                        self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                        [os.path.basename(new)])
                    self.assertEqual(self.stored_rows(), [('NEW', new)])
                    self.wait_storage_fault('CLEARED')

    def test_new_recording_does_not_end_unavailable(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            # Written under the storage path while the disk is not mounted.
            fresh = self.record(fm, 'FRESH', 0.25)
            all_rows = sorted(rows + [('FRESH', fresh)])
            for _ in range(2):
                listing = self.client.list_rosbags(all_recordings=True)
                self.assertEqual(self.recording_ids(listing), [os.path.basename(fresh)])
                self.assertEqual(sorted(listing.unavailable_recording_ids),
                                 sorted(os.path.basename(path) for path in (first, second)))
                self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
                self.assertEqual(sorted(self.stored_rows()), all_rows)
            served = self.client.get_rosbag('FRESH')
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
            self.assertEqual(sorted(self.stored_rows()), all_rows)
            # The disk mounts over the path and hides the fresh recording.
            hidden = self.storage + '.hidden'
            os.rename(self.storage, hidden)
            self.mount()
            self.assertEqual(
                self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                [os.path.basename(path) for path in (second, first)])
            self.wait_storage_fault('CLEARED')
            # Its row goes; its directory stays under the mount point.
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            self.assertTrue(os.path.isdir(os.path.join(hidden, os.path.basename(fresh))))

    def test_reclassification_keeps_rows_while_unavailable(self):
        with self.fm_run(**HEALING) as fm:
            healed = self.record(fm, 'HEALS', 0.25)
            self.heal('HEALS')
        rows = self.stored_rows()
        self.assertEqual(rows, [('HEALS', healed)])
        self.unmount()
        # Healing off: the start reclassifies HEALS as CLEARED, and its rule deletes on a clear.
        with self.fm_run(**rules({'defaults.on_cleared': 'delete'})) as fm:
            self.assert_started_unavailable(fm, rows)
            self.assertEqual(self.client.get_fault('HEALS').fault.status, 'CLEARED')

    def test_age_keeps_rows_while_unavailable(self):
        (aged,) = self.record_then_unmount(('AGED',))
        rows = self.stored_rows()
        past = time.time_ns() - LONG_AGO_NS
        sqlite_exec(self.db, 'UPDATE faults SET last_occurred_ns = ?, last_failed_ns = ? '
                    'WHERE fault_code = ?', past, past, 'AGED')
        with self.fm_run(**rules({'defaults.max_age_sec.active': AGE_SEC,
                                  **SWEEP_EVERY_SECOND})) as fm:
            self.assert_started_unavailable(fm, rows)
            since = 0
            for _ in range(2):
                swept, index = fm.wait_line_at(SWEEP_LINE, since=since)
                self.assertIsNotNone(swept, fm.output()[-3000:])
                self.assertEqual(swept.group(2), '0', swept.string)
                since = index + 1
            self.assertEqual(self.stored_rows(), rows)
            self.mount()
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(aged)])
            self.wait_storage_fault('CLEARED')
            removed = fm.wait_line(AGE_REMOVAL.format('active'), since=since)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(aged))
            self.assert_recording_gone('AGED', aged)

    def test_floor_keeps_rows_while_unavailable(self):
        self.record_then_unmount(('FLOORED',))
        rows = self.stored_rows()
        # Free space is the capacity less the files under the storage path, so far below the floor.
        capacity = os.path.join(os.path.dirname(self.db), 'capacity')
        with open(capacity, 'w') as handle:
            handle.write(f'{MIB}\n')
        with self.fm_run(env_extra={CAPACITY_ENV: capacity},
                         **rules({'min_free_disk_mb': FLOOR_MB, **SWEEP_EVERY_SECOND})) as fm:
            self.assert_started_unavailable(fm, rows)
            floor_pass = fm.wait_line(FLOOR_PASS)
            self.assertIsNotNone(floor_pass, fm.output()[-3000:])
            self.assertEqual(floor_pass.group(1), '0', floor_pass.string)
            self.assertEqual(floor_pass.group(4), 'false', floor_pass.string)
            self.assertEqual(floor_pass.group(5), 'test-capacity', floor_pass.string)
            self.assertEqual(self.stored_rows(), rows)

    def test_new_recordings_follow_the_rules_while_unavailable(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        # max_bags_per_fault 1, and a clear keeps.
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            self.assert_started_unavailable(fm, rows)
            # Still CONFIRMED from the first run: a new recording needs a new confirmation.
            self.assertTrue(self.client.clear('FIRST').success)
            fresh = self.record(fm, 'FIRST', 0.25)
            self.assertEqual(sorted(self.row_paths('FIRST')), sorted([first, fresh]))
            mark = fm.mark()
            self.assertTrue(self.client.clear('FIRST').success)
            newer = self.record(fm, 'FIRST', 0.25)
            removed = fm.wait_line(CAP_REMOVAL, since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(fresh))
            self.assertFalse(os.path.exists(fresh))
            self.assertEqual(sorted(self.row_paths('FIRST')), sorted([first, newer]))
            self.assertEqual(self.row_paths('SECOND'), [second])
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])

    def test_failed_lookup_is_not_a_found_directory(self):
        # The storage path in a directory of its own: a loop there leaves the database reachable.
        disk = os.path.join(os.path.dirname(self.db), 'disk')
        self.storage = os.path.join(disk, 'bags')
        with self.fm_run(**HEALING) as fm:
            healed = self.record(fm, 'HEALS', 0.25)
            self.heal('HEALS')
        rows = self.stored_rows()
        self.assertEqual(rows, [('HEALS', healed)])
        # A symlink to itself: every lookup under it fails with ELOOP, also for root.
        os.rename(disk, disk + '.real')
        os.symlink('disk', disk)
        with self.assertRaises(OSError) as lookup:
            os.stat(healed)
        self.assertEqual(lookup.exception.errno, errno.ELOOP)
        # Healing off: the start reclassifies HEALS as CLEARED, and its rule deletes on a clear.
        with self.fm_run(**rules({'defaults.on_cleared': 'delete'})) as fm:
            self.assert_started_unavailable(fm, rows)
            self.assertEqual(self.startup_check(fm, allow_retry=True).group(3), '0')
            self.assertEqual(self.client.get_fault('HEALS').fault.status, 'CLEARED')
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertEqual(self.recording_ids(listing), [])
            self.assertEqual(list(listing.unavailable_recording_ids), [os.path.basename(healed)])
            served = self.client.get_rosbag('HEALS')
            self.assertFalse(served.success)
            self.assertIn('cannot be looked up', served.error_message)
            self.assertEqual(self.stored_rows(), rows)
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
            os.remove(disk)
            os.rename(disk + '.real', disk)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(healed)])
            self.wait_storage_fault('CLEARED')
            self.assertEqual(self.stored_rows(), rows)

    def test_keep_first_counts_only_unprotected_recordings(self):
        (old,), rows = self.start_unavailable(('KEEPER',))
        keeper = rules({'fault_codes.KEEPER.max_bags': 2, 'fault_codes.KEEPER.keep_first': True,
                        'fault_codes.KEEPER.on_cleared': 'keep'})
        with self.fm_run(**keeper) as fm:
            self.assert_started_unavailable(fm, rows)
            fresh = []
            for _ in range(3):
                # A new recording needs a new confirmation.
                self.assertTrue(self.client.clear('KEEPER').success)
                fresh.append(self.record(fm, 'KEEPER', 0.25))
            self.assertEqual(sorted(self.row_paths('KEEPER')), sorted([old, fresh[0], fresh[2]]))
            self.assertFalse(os.path.exists(fresh[1]))

    def test_cap_change_trims_only_unprotected(self):
        (old,), rows = self.start_unavailable(('TRIMMED',))
        with self.fm_run(**rules({'fault_codes.TRIMMED.max_bags': 2,
                                  'fault_codes.TRIMMED.on_cleared': 'keep'})) as fm:
            self.assert_started_unavailable(fm, rows)
            fresh = []
            for _ in range(2):
                # A new recording needs a new confirmation.
                self.assertTrue(self.client.clear('TRIMMED').success)
                fresh.append(self.record(fm, 'TRIMMED', 0.25))
            self.assertEqual(sorted(self.row_paths('TRIMMED')), sorted([old] + fresh))
            mark = fm.mark()
            request = SetParameters.Request()
            request.parameters = [Parameter(
                name='snapshots.rosbag.retention.fault_codes.TRIMMED.max_bags',
                value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=1))]
            result = self.client.call_node_service(SetParameters, 'set_parameters',
                                                   request).results[0]
            self.assertTrue(result.successful, result.reason)
            applied = fm.wait_line(APPLIED, since=mark)
            self.assertIsNotNone(applied, fm.output()[-3000:])
            self.assertEqual(applied.groups(), ('1', '1'), applied.string)
            removed = fm.wait_line(CAP_REMOVAL, since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(fresh[0]))
            self.assertEqual(sorted(self.row_paths('TRIMMED')), sorted([old, fresh[1]]))
            self.assertFalse(os.path.exists(fresh[0]))
            self.assertTrue(os.path.isdir(fresh[1]))
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])

    def test_cap_change_applies_to_the_recordings_found_again(self):
        """A cap change that skipped the unavailable recordings applies to them once found."""
        kept = rules({'fault_codes.TRIMMED.max_bags': 3, 'fault_codes.TRIMMED.on_cleared': 'keep'})
        with self.fm_run(**kept) as fm:
            self.assert_rules_valid(fm)
            paths = self.record_cycle(fm, 'TRIMMED', 3)
        self.unmount()
        rows = self.stored_rows()
        with self.fm_run(**kept) as fm:
            self.assert_started_unavailable(fm, rows)
            mark = fm.mark()
            request = SetParameters.Request()
            request.parameters = [Parameter(
                name='snapshots.rosbag.retention.fault_codes.TRIMMED.max_bags',
                value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=1))]
            result = self.client.call_node_service(SetParameters, 'set_parameters',
                                                   request).results[0]
            self.assertTrue(result.successful, result.reason)
            # Every recording of the code is protected: nothing goes.
            applied = fm.wait_line(APPLIED, since=mark)
            self.assertIsNotNone(applied, fm.output()[-3000:])
            self.assertEqual(applied.groups(), ('1', '0'), applied.string)
            self.assertEqual(sorted(self.row_paths('TRIMMED')), sorted(paths))

            mark = fm.mark()
            self.mount()
            self.assertTrue(self.client.list_rosbags(all_recordings=True).success)
            self.assertIsNotNone(fm.wait_line(AVAILABLE_AGAIN, since=mark), fm.output()[-3000:])
            applied = fm.wait_line(APPLIED, since=mark)
            self.assertIsNotNone(applied, fm.output()[-3000:])
            self.assertEqual(applied.groups(), ('1', '2'), applied.string)
            removed = [match.group(1) for match in map(re.compile(CAP_REMOVAL).search,
                                                       fm.lines_between(mark, fm.mark())) if match]
            self.assertEqual(sorted(removed), sorted(os.path.basename(path) for path in paths[:2]))
            self.assertEqual(self.row_paths('TRIMMED'), [paths[2]])
            for path in paths[:2]:
                self.assertFalse(os.path.exists(path), path)

    def test_floor_ranks_keep_first_among_unprotected(self):
        (old,), rows = self.start_unavailable(('KEEPER',))
        # Free space is the capacity less the files under the storage path: two 1 MiB recordings
        # stay above the floor, a third breaks it by about half a recording.
        capacity = os.path.join(os.path.dirname(self.db), 'capacity')
        with open(capacity, 'w') as handle:
            handle.write(f'{FLOOR_MB * MIB + 5 * MIB // 2}\n')
        # One priority for every code; no cap but KEEPER's; no periodic pass.
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  **rules({'fault_codes.KEEPER.max_bags': 3, 'fault_codes.KEEPER.keep_first': True,
                           'fault_codes.KEEPER.on_cleared': 'keep', 'min_free_disk_mb': FLOOR_MB,
                           'sweep_interval_sec': 86400})}
        with self.fm_run(env_extra={CAPACITY_ENV: capacity}, **params) as fm:
            self.assert_started_unavailable(fm, rows)
            # A new recording needs a new confirmation.
            self.assertTrue(self.client.clear('KEEPER').success)
            first = self.record(fm, 'KEEPER', 1)
            other = self.record(fm, 'OTHER_A', 1)
            mark = fm.mark()
            newest = self.record(fm, 'OTHER_B', 1)
            removed, index = fm.wait_line_at(FREE_REMOVAL, since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(other))
            floor_pass = fm.wait_line(FLOOR_PASS, since=index)
            self.assertIsNotNone(floor_pass, fm.output()[-3000:])
            self.assertEqual((floor_pass.group(1), floor_pass.group(4)), ('1', 'true'),
                             floor_pass.string)
            self.assertEqual(sorted(self.row_paths('KEEPER')), sorted([old, first]))
            self.assertTrue(os.path.isdir(first))
            self.assertEqual(self.row_paths('OTHER_A'), [])
            self.assertEqual(self.row_paths('OTHER_B'), [newest])

    def start_with_protected(self, mib):
        """Record OLD of `mib` MiB and unmount: the next start protects its rows."""
        with self.fm_run() as fm:
            self.record(fm, 'OLD', mib)
        self.unmount()
        return self.stored_rows()

    def test_quota_leaves_out_the_unavailable_recordings(self):
        rows = self.start_with_protected(2)
        # The two new recordings fit the quota together; with the protected one they do not.
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
            self.assert_started_unavailable(fm, rows)
            mark = fm.mark()
            first = self.record(fm, 'NEW_A', 0.75)
            second = self.record(fm, 'NEW_B', 0.75)
            self.assertEqual(sorted(self.stored_rows()),
                             sorted(rows + [('NEW_A', first), ('NEW_B', second)]))
            self.assertEqual(fm.count_lines(QUOTA_LINE, since=mark), 0, fm.output()[-3000:])

    def test_retry_after_storage_directory_loses_search_permission(self):
        """A store retry can still identify a live bag after a temporary parent access failure."""
        with self.fm_run(without_permission_override=True) as fm:
            path = self.record(fm, 'FIRST', 0.25)
            os.chmod(self.storage, 0o600)
            try:
                self.assertTrue(self.client.clear('FIRST').success)
                failed = fm.wait_line('Failed to remove recording')
                self.assertIsNotNone(failed, fm.output()[-3000:])
                self.assertEqual(self.row_paths('FIRST'), [path])
            finally:
                os.chmod(self.storage, 0o755)
            self.record(fm, 'SECOND', 0.25)
            self.assert_recording_gone('FIRST', path)

    def test_restart_after_storage_directory_loses_search_permission(self):
        """A restart retains the bound pending identity until parent search access returns."""
        try:
            with self.fm_run(without_permission_override=True) as fm:
                path = self.record(fm, 'FIRST', 0.25)
                os.chmod(self.storage, 0o600)
                self.assertTrue(self.client.clear('FIRST').success)
                self.assertIsNotNone(
                    fm.wait_line('Failed to remove recording'), fm.output()[-3000:])
                self.assertEqual(self.row_paths('FIRST'), [path])
            with self.fm_run(without_permission_override=True) as fm:
                self.assertEqual(self.row_paths('FIRST'), [path])
                os.chmod(self.storage, 0o755)
                self.assertTrue(
                    poll(lambda: not self.row_paths('FIRST'), timeout=70), fm.output()[-3000:])
                self.assertFalse(os.path.exists(path))
        finally:
            os.chmod(self.storage, 0o755)

    def test_pending_only_store_recovers_on_a_hidden_lookup(self):
        """A lookup miss still detects the return of a disk with only a pending removal."""
        for legacy in (False, True):
            with self.subTest(legacy=legacy):
                self.new_scratch()
                with self.fm_run(without_permission_override=True) as fm:
                    path = self.record(fm, 'ONLY', 0.25)
                    os.chmod(path, 0)
                    try:
                        self.assertTrue(self.client.clear('ONLY').success)
                        failed = fm.wait_line('Failed to remove recording')
                        self.assertIsNotNone(failed, fm.output()[-3000:])
                    finally:
                        os.chmod(path, 0o755)
                if legacy:
                    self.make_legacy(self.storage)
                self.unmount()
                with self.fm_run() as first_restart:
                    self.assert_started_unavailable(first_restart, [('ONLY', path)])
                    self.assertEqual(self.row_paths('ONLY'), [path])
                with self.fm_run() as fm:
                    self.assert_started_unavailable(fm, [('ONLY', path)])
                    self.mount()
                    if legacy:
                        self.assertFalse(self.client.list_rosbags(all_recordings=True).file_paths)
                        self.assertEqual(self.row_paths('ONLY'), [path])
                        self.assertTrue(os.path.isdir(path))
                        self.wait_storage_fault('CONFIRMED')
                    else:
                        rid = os.path.basename(path)
                        self.assertFalse(self.client.get_rosbag(recording_id=rid).success)
                        self.assertTrue(
                            poll(lambda: not self.row_paths('ONLY')), fm.output()[-3000:])
                        self.assert_recording_gone('ONLY', path)
                        self.wait_storage_fault('CLEARED')

    def test_legacy_pending_returned_before_second_restart_stays_charged_without_journal(self):
        """A legacy progress without a traversal journal stays charged after return."""
        with self.fm_run(without_permission_override=True) as fm:
            path = self.record(fm, 'ONLY', 0.25)
            os.chmod(path, 0)
            try:
                self.assertTrue(self.client.clear('ONLY').success)
                self.assertIsNotNone(
                    fm.wait_line('Failed to remove recording'), fm.output()[-3000:])
            finally:
                os.chmod(path, 0o755)
        self.make_legacy(self.storage)
        self.unmount()
        with self.fm_run() as first_restart:
            self.assert_started_unavailable(first_restart, [('ONLY', path)])
        self.mount()
        with self.fm_run() as second_restart:
            self.assert_started_unavailable(second_restart, [('ONLY', path)])
            self.assertEqual(self.row_paths('ONLY'), [path])
            self.assertTrue(os.path.isdir(path))

    def test_pending_bare_mount_bag_does_not_authorize_old_store(self):
        """A pending bag written on the bare mount cannot prove the old disk returned."""
        rows = self.start_with_protected(2)
        ((_, old),) = rows
        (old_store_id,) = sqlite_store_ids(self.db)
        with self.fm_run(without_permission_override=True) as fm:
            self.assert_started_unavailable(fm, rows)
            path = self.record(fm, 'NEW_A', 0.75)
            os.chmod(path, 0)
            self.addCleanup(lambda: os.chmod(path, 0o755) if os.path.isdir(path) else None)
            self.assertTrue(self.client.clear('NEW_A').success)
            self.assertIsNotNone(fm.wait_line('Failed to remove recording'), fm.output()[-3000:])
        bare = self.storage + '.bare'
        os.rename(self.storage, bare)
        with self.fm_run(without_permission_override=True) as restarted:
            self.assert_started_unavailable(restarted, rows + [('NEW_A', path)])
            os.rename(bare, self.storage)
            for _ in range(3):
                listing = self.client.list_rosbags(all_recordings=True)
                self.assertTrue(listing.success, listing.error_message)
            self.assertFalse(poll(lambda: not self.row_paths('OLD'), timeout=2),
                             restarted.output()[-3000:])
            self.assertEqual(self.row_paths('OLD'), [old])
            self.assertFalse(self.client.get_rosbag('OLD').success)
            self.assertNotIn(old_store_id, store_markers(self.storage))
            self.wait_storage_fault('CONFIRMED')

    def test_legacy_pending_replacement_does_not_prove_disk_returned(self):
        """A replacement at a pending path cannot release the missing old store."""
        with self.fm_run(without_permission_override=True) as fm:
            path = self.record(fm, 'ONLY', 0.25)
            os.chmod(path, 0)
            try:
                self.assertTrue(self.client.clear('ONLY').success)
                self.assertIsNotNone(fm.wait_line('Failed to remove recording'),
                                     fm.output()[-3000:])
            finally:
                os.chmod(path, 0o755)
        self.make_legacy(self.storage)
        self.unmount()
        os.mkdir(self.storage)
        os.mkdir(path)
        replacement = os.path.join(path, 'replacement')
        with open(replacement, 'wb') as handle:
            handle.write(b'keep')
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, [('ONLY', path)])
            self.assertTrue(os.path.isfile(replacement))
            shutil.rmtree(self.storage)
            self.mount()
            self.assertFalse(self.client.list_rosbags(all_recordings=True).file_paths)
            self.assertEqual(self.row_paths('ONLY'), [path])
            self.assertTrue(os.path.isdir(path))
            self.wait_storage_fault('CLEARED')

    def test_legacy_pending_replacement_cannot_release_another_live_bag(self):
        with self.fm_run(without_permission_override=True) as fm:
            live = self.record(fm, 'STILL_MISSING', 0.25)
            pending = self.record(fm, 'PENDING_REPLACED', 0.25)
            os.chmod(pending, 0)
            try:
                self.assertTrue(self.client.clear('PENDING_REPLACED').success)
                self.assertIsNotNone(fm.wait_line('Failed to remove recording'),
                                     fm.output()[-3000:])
            finally:
                os.chmod(pending, 0o755)
        self.make_legacy(self.storage)
        self.unmount()
        os.mkdir(self.storage)
        os.mkdir(pending)
        pathlib.Path(pending, 'replacement').write_bytes(b'keep')
        try:
            with self.fm_run() as fm:
                self.wait_storage_fault('CONFIRMED')
                before = sorted(self.stored_rows())
                listed = self.client.list_rosbags(all_recordings=True)
                self.assertTrue(listed.success, listed.error_message)
                self.assertEqual(list(listed.file_paths), [])
                self.assertEqual(sorted(self.stored_rows()), before)
                self.assertEqual(self.row_paths('STILL_MISSING'), [live])
                self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
                self.assertEqual(store_markers(self.storage), [])
        finally:
            shutil.rmtree(self.storage)
            self.mount()

    def test_visible_unbound_pending_still_costs_quota_when_store_unavailable(self):
        """A missing marker does not exempt a visible pending bag from the quota."""
        with self.fm_run() as fm:
            path = self.record(fm, 'PENDING', 2)
        with sqlite3.connect(self.db) as db:
            db.execute("UPDATE rosbag_files SET removal_pending = 'pending' WHERE file_path = ?",
                       (path,))
        markers = store_markers(self.storage)
        self.assertEqual(len(markers), 1)
        os.remove(os.path.join(self.storage, STORE_MARKER_PREFIX + markers[0]))
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3,
                            **rules({'fault_codes.NEW.over_quota': 'drop'})}) as fm:
            self.assert_started_unavailable(fm, [('PENDING', path)])
            mark = fm.mark()
            self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('NEW').accepted)
            self.assertIsNotNone(fm.wait_line("Not recording fault 'NEW'", since=mark),
                                 fm.output()[-3000:])
            self.assertFalse(self.row_paths('NEW'))
            self.assertTrue(os.path.isdir(path))

    def test_pending_removal_under_mount_does_not_evict_on_returned_disk(self):
        """A blocked bare-mount recording belongs to the hidden filesystem after recovery."""
        rows = self.start_with_protected(2)
        ((_, old),) = rows
        with self.fm_run(without_permission_override=True,
                         **{'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
            self.assert_started_unavailable(fm, rows)
            path = self.record(fm, 'NEW_A', 0.75)
            os.chmod(path, 0)
            try:
                self.assertTrue(self.client.clear('NEW_A').success)
                self.assertIsNotNone(fm.wait_line('Failed to remove recording'),
                                     fm.output()[-3000:])
            finally:
                os.chmod(path, 0o755)
            os.rename(path, path + '.original')
            os.mkdir(path)
            sentinel = os.path.join(path, 'keep')
            with open(sentinel, 'wb') as handle:
                handle.write(b'keep')
            self.record(fm, 'NEW_B', 0.75)
            self.assertTrue(os.path.isfile(sentinel))
            os.rename(self.storage, self.storage + '.hidden')
            self.mount()
            self.assertTrue(self.client.get_rosbag('OLD').success)
            self.wait_storage_fault('CLEARED')
            self.record(fm, 'NEW_C', 0.75)
            self.assert_recording_present('OLD', old)
            self.assertEqual(self.row_paths('NEW_A'), [path])

    def test_visible_pending_removal_counts_after_second_unmount(self):
        """A pending bag on the bare mount point costs quota when exposed again."""
        rows = self.start_with_protected(2)
        ((_, old),) = rows
        params = {'snapshots.rosbag.max_total_storage_mb': 3,
                  **rules({'fault_codes.OLD.priority': 100,
                           'fault_codes.NEW_C.priority': 100,
                           'fault_codes.NEW_D.priority': 10,
                           'fault_codes.NEW_D.over_quota': 'drop'})}
        with self.fm_run(without_permission_override=True, **params) as fm:
            self.assert_started_unavailable(fm, rows)
            pending_path = self.record(fm, 'NEW_A', 0.75)
            held = os.path.join(pending_path, 'held')
            os.mkdir(held)
            with open(os.path.join(held, 'data'), 'wb') as stream:
                stream.write(b'x')
            os.chmod(held, 0o555)

            def release_held():
                for root in (self.storage, self.storage + '.hidden'):
                    pending = os.path.join(root, os.path.basename(pending_path))
                    for child in isolated_children(pending, 'held'):
                        child.chmod(0o755)
            self.addCleanup(release_held)
            self.assertTrue(self.client.clear('NEW_A').success)
            self.assertIsNotNone(fm.wait_line('Failed to remove recording'), fm.output()[-3000:])
            isolated = isolated_children(pending_path, 'held')
            self.assertEqual(len(isolated), 1)
            os.rename(self.storage, self.storage + '.hidden')
            self.mount()
            self.assertTrue(self.client.get_rosbag('OLD').success)
            self.wait_storage_fault('CLEARED')
            current = self.record(fm, 'NEW_C', 0.75)
            self.assert_recording_present('OLD', old)

            self.unmount()
            os.rename(self.storage + '.hidden', self.storage)
            with sqlite3.connect(self.db) as db:
                pending = db.execute(
                    'SELECT removal_pending FROM rosbag_files WHERE file_path = ?',
                    (pending_path,)).fetchall()
            self.assertEqual(len(pending), 1)
            self.assertNotEqual(pending[0][0], '')
            self.assertEqual(len(isolated_children(pending_path, 'held')), 1)
            self.assertFalse(os.path.exists(current))

            mark = fm.mark()
            self.client.publish_bytes(1, MESSAGE_SIZE)
            self.assertTrue(self.client.report('NEW_D').accepted)
            refused = fm.wait_line("Not recording fault 'NEW_D'", since=mark)
            self.assertIsNotNone(refused, fm.output()[-3000:])
            self.assertEqual(self.row_paths('NEW_D'), [])
            isolated_children(pending_path, 'held')[0].chmod(0o755)

    def test_quota_counts_every_recording_once_the_disk_is_back(self):
        # The call that finds the storage again: a listing of every recording, or a GetRosbag
        # that meets only OLD.
        for name in ('ListRosbags', 'GetRosbag'):
            with self.subTest(name):
                self.new_scratch()
                rows = self.start_with_protected(2)
                ((_, old),) = rows
                with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
                    self.assert_started_unavailable(fm, rows)
                    self.record(fm, 'NEW_A', 0.75)
                    self.record(fm, 'NEW_B', 0.75)
                    # The disk mounts over the path and hides the new recordings.
                    os.rename(self.storage, self.storage + '.hidden')
                    self.mount()
                    if name == 'ListRosbags':
                        self.assertEqual(
                            self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                            [os.path.basename(old)])
                    else:
                        served = self.client.get_rosbag('OLD')
                        self.assertTrue(served.success, served.error_message)
                    self.wait_storage_fault('CLEARED')
                    # The hidden recordings cost no quota: the next store keeps OLD.
                    third = self.record(fm, 'NEW_C', 0.75)
                    self.assertIn(('OLD', old), self.stored_rows())
                    self.assertTrue(os.path.isdir(old), f'{old} was removed')
                    self.assertEqual(sorted(self.stored_rows()),
                                     sorted([('OLD', old), ('NEW_C', third)]))
                    # OLD counts again: the next store over the quota removes it, the oldest.
                    fourth = self.record(fm, 'NEW_D', 0.75)
                    self.assertEqual(sorted(self.stored_rows()),
                                     sorted([('NEW_C', third), ('NEW_D', fourth)]))
                    self.assertTrue(poll(lambda: not os.path.exists(old)),
                                    f'{old} is still on disk')

    def test_drop_rules_leave_out_the_unavailable_recordings(self):
        for name, config in (('over_quota drop', rules({'fault_codes.FRESH.over_quota': 'drop'})),
                             ('degraded', rules({'defaults.over_quota': 'maybe'}))):
            with self.subTest(name):
                self.new_scratch()
                rows = self.start_with_protected(2)
                # The new recording fits the quota alone; with the protected one it does not.
                with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3}, **config) as fm:
                    check = self.startup_check(fm)
                    self.assertEqual(check.group(4), 'false', check.string)
                    mark = fm.mark()
                    self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
                    self.assertTrue(self.client.report('FRESH').accepted)
                    outcome = fm.wait_line(FRESH_OUTCOME, since=mark)
                    self.assertIsNotNone(outcome, fm.output()[-3000:])
                    self.assertIsNotNone(outcome.group(1), outcome.group(0))
                    self.assertEqual(sorted(self.stored_rows()),
                                     sorted(rows + [('FRESH', outcome.group(1))]))

    def test_bare_mount_point_at_an_empty_start_gets_no_marker(self):
        disk = self.storage + '.disk'
        os.mkdir(disk)
        # The bare mount point of a disk not mounted yet.
        os.mkdir(self.storage)
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(check.groups(), ('0', '0', '0', 'true'), check.string)
            self.assertEqual(store_markers(self.storage), [])
            # The disk mounts over the mount point while the fault manager runs.
            os.rename(self.storage, self.storage + '.bare')
            os.rename(disk, self.storage)
            first = self.record(fm, 'FIRST', 0.25)
        # The first recording wrote the marker next to it and saved its id.
        (store_id,) = store_markers(self.storage)
        self.assertEqual(sqlite_store_ids(self.db), [store_id])
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(check.groups(), ('1', '1', '0', 'true'), check.string)
            self.assertEqual(self.marker_state(fm), 'match')
            self.assertEqual(self.stored_rows(), [('FIRST', first)])
            self.assertEqual(self.storage_fault_statuses(), [])

    def test_first_partial_postroll_on_hidden_volume_does_not_mark_bare_mount(self):
        """A first writer on the disk must not mark its bare mount point after it disappears."""
        os.mkdir(self.storage)
        original_bag = None
        with self.fm_run(**{'snapshots.rosbag.duration_after_sec': 3.0}) as fm:
            self.assertEqual(store_markers(self.storage), [])
            mark = fm.mark()
            self.client.publish_bytes(2, MESSAGE_SIZE)
            self.assertTrue(self.client.report('FIRST_PARTIAL').accepted)
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                fm.output()[-3000:])
            bags = [name for name in os.listdir(self.storage) if 'fault_FIRST_PARTIAL_' in name]
            self.assertEqual(len(bags), 1, bags)
            original_bag = os.path.join(self.storage, bags[0])
            self.unmount()
            os.mkdir(self.storage)
            self.assertIsNotNone(
                fm.wait_line('cannot be measured and is staged for removal', since=mark),
                fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line('awaits durable removal', since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(store_markers(self.storage), [], fm.output()[-3000:])
        self.assertTrue(os.path.isdir(os.path.join(
            self.unmounted, os.path.basename(original_bag))))
        shutil.rmtree(self.storage)
        self.mount()
        with self.fm_run() as fm:
            self.assertIsNone(fm.proc.poll(), fm.output()[-3000:])
            self.assertTrue(
                poll(lambda: not os.path.exists(original_bag) and not self.stored_rows()),
                fm.output()[-3000:])
            self.assertEqual(self.stored_rows(), [])

    def test_first_partial_postroll_with_inaccessible_ancestor_keeps_charge(self):
        """The store hook must not throw before a partial writer is journaled."""
        parent = os.path.join(os.path.dirname(self.db), 'blocked_parent')
        self.storage = os.path.join(parent, 'bags')
        os.makedirs(self.storage)
        self.addCleanup(os.chmod, parent, 0o755)
        with self.fm_run(without_permission_override=True,
                         **{'snapshots.rosbag.duration_after_sec': 3.0}) as fm:
            mark = fm.mark()
            self.client.publish_bytes(2, MESSAGE_SIZE)
            self.assertTrue(self.client.report('FIRST_PARTIAL').accepted)
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                fm.output()[-3000:])
            bags = [name for name in os.listdir(self.storage) if 'fault_FIRST_PARTIAL_' in name]
            self.assertEqual(len(bags), 1, bags)
            path = os.path.join(self.storage, bags[0])
            os.chmod(parent, 0)
            self.assertIsNotNone(
                fm.wait_line('cannot be measured and is staged for removal', since=mark),
                fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line('awaits durable removal', since=mark),
                                 fm.output()[-3000:])
            self.assertIsNone(fm.proc.poll(), fm.output()[-3000:])
            os.chmod(parent, 0o755)
            self.assertTrue(
                poll(lambda: not os.path.exists(path) and not self.row_paths('FIRST_PARTIAL'),
                     timeout=70), fm.output()[-3000:])

    def new_scratch_in(self, parent):
        """Start a fresh database file and bag directory under `parent`."""
        tmp = tempfile.mkdtemp(prefix='rosbag_pin_', dir=parent)
        self.addCleanup(shutil.rmtree, tmp, True)
        self.storage = os.path.join(tmp, 'bags')
        self.db = os.path.join(tmp, 'faults.db')

    def make_legacy(self, path):
        """Turn the store into one from before the marker: no marker in `path`, no saved id."""
        for store_id in store_markers(path):
            os.remove(os.path.join(path, STORE_MARKER_PREFIX + store_id))
        sqlite_exec(self.db, 'DELETE FROM rosbag_store')

    def legacy_with_directories_removed(self, codes):
        """Record `codes` into a store from before the marker, then remove their directories."""
        with self.fm_run() as fm:
            paths = [self.record(fm, code, 0.25) for code in codes]
        self.make_legacy(self.storage)
        for path in paths:
            shutil.rmtree(path)
        return self.stored_rows()

    def named_marker(self, fm):
        """Return the store id of the marker the ERROR of an unavailable start names."""
        unavailable = fm.wait_line(STORAGE_UNAVAILABLE, timeout=0)
        self.assertIsNotNone(unavailable, fm.output()[-3000:])
        named = re.search(MISSING_MARKER, unavailable.group(2))
        self.assertIsNotNone(named, unavailable.string)
        return named.group(1)

    def test_store_from_before_the_marker_stays_unavailable_after_a_recording(self):
        _, rows = self.start_unavailable(('FIRST', 'SECOND'))
        self.make_legacy(self.unmounted)
        # The disk is not mounted: the storage path does not exist.
        self.assertFalse(os.path.exists(self.storage))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            # Written onto the bare mount point while the disk is not mounted.
            fresh = self.record(fm, 'FRESH', 0.25)
        all_rows = sorted(rows + [('FRESH', fresh)])
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(check.group(4), 'false', check.string)
            self.assertEqual(self.marker_state(fm), 'missing')
            self.assertEqual(sorted(self.stored_rows()), all_rows)
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
            self.assertEqual(sqlite_store_ids(self.db), [self.named_marker(fm)])
        self.assertEqual(store_markers(self.storage), [])

    def test_publication_retry_on_bare_mount_does_not_claim_legacy_store(self):
        _, old_rows = self.start_unavailable(('FIRST', 'SECOND'))
        self.make_legacy(self.unmounted)
        self.assertFalse(os.path.exists(self.storage))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, old_rows)
            sqlite_exec(
                self.db,
                'CREATE TRIGGER refuse_publication BEFORE UPDATE OF publication_verified '
                'ON rosbag_files WHEN NEW.publication_verified = 1 '
                "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
            mark = fm.mark()
            self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('FRESH').accepted)
            self.assertIsNotNone(fm.wait_line('awaits metadata publication retry', since=mark),
                                 fm.output()[-3000:])
            with sqlite3.connect(self.db) as conn:
                fresh = conn.execute(
                    "SELECT file_path FROM rosbag_files WHERE fault_code = 'FRESH'").fetchone()
            self.assertIsNotNone(fresh)
            self.assertTrue(os.path.isdir(fresh[0]))
            recovery_mark = fm.mark()
            sqlite_exec(self.db, 'DROP TRIGGER refuse_publication')

            def publication_verified():
                with sqlite3.connect(self.db) as conn:
                    row = conn.execute(
                        "SELECT publication_verified FROM rosbag_files WHERE fault_code = 'FRESH'")
                    return row.fetchone() == (1,)

            verification_timeout = (RETENTION_TIMER_SEC + BUSY_TIMEOUT_SEC) * SCALE
            verified = poll(publication_verified, timeout=verification_timeout)
            self.assertTrue(verified, fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line('Retention config fault timer cancelled',
                                              since=recovery_mark), fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()), sorted(old_rows + [('FRESH', fresh[0])]))
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
            self.assertEqual(store_markers(self.storage), [])

    def test_visible_unverified_bag_on_bare_mount_counts_against_drop_quota(self):
        _, old_rows = self.start_unavailable(('OLD',))
        self.make_legacy(self.unmounted)
        params = {'snapshots.rosbag.max_total_storage_mb': 3,
                  **rules({'defaults.over_quota': 'drop'})}
        with self.fm_run(**params) as fm:
            self.assert_started_unavailable(fm, old_rows)
            sqlite_exec(self.db, 'CREATE TRIGGER refuse_fresh_publication '
                        'BEFORE UPDATE OF publication_verified ON rosbag_files '
                        "WHEN NEW.publication_verified = 1 AND NEW.fault_code = 'FRESH' "
                        "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
            mark = fm.mark()
            self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('FRESH').accepted)
            self.assertIsNotNone(fm.wait_line('awaits metadata publication retry', since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(len(self.row_paths('FRESH')), 1)
            self.wait_retention_passes(fm, 2)
            mark = fm.mark()
            self.client.publish_bytes(2 * MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('NEXT').accepted)
            self.assertIsNotNone(fm.wait_line("Not recording fault 'NEXT'", since=mark),
                                 fm.output()[-3000:])
            self.assertEqual(self.row_paths('NEXT'), [])
            expected_rows = old_rows + [('FRESH', self.row_paths('FRESH')[0])]
            self.assertEqual(sorted(self.stored_rows()), sorted(expected_rows))
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])

    def test_publication_recovery_runs_recording_priority_floor_pass(self):
        with self.fm_run() as fm:
            older = self.record(fm, 'OLDER', 1)
        capacity = os.path.join(os.path.dirname(self.db), 'capacity')
        with open(capacity, 'w') as handle:
            handle.write(f'{FLOOR_MB * MIB + 7 * MIB // 4}\n')
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  **rules({'min_free_disk_mb': FLOOR_MB, 'sweep_interval_sec': 86400})}
        with self.fm_run(env_extra={CAPACITY_ENV: capacity}, **params) as fm:
            sqlite_exec(self.db, 'CREATE TRIGGER refuse_new_publication '
                        'BEFORE UPDATE OF publication_verified ON rosbag_files '
                        "WHEN NEW.publication_verified = 1 AND NEW.fault_code = 'NEW' "
                        "BEGIN SELECT RAISE(FAIL, 'publication temporarily unavailable'); END")
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('NEW').accepted)
            self.assertIsNotNone(fm.wait_line('awaits metadata publication retry'),
                                 fm.output()[-3000:])
            self.assertEqual(len(self.row_paths('NEW')), 1)
            self.assertEqual(self.row_paths('OLDER'), [older])
            mark = fm.mark()
            sqlite_exec(self.db, 'DROP TRIGGER refuse_new_publication')

            def verified():
                with sqlite3.connect(self.db) as conn:
                    return conn.execute('SELECT publication_verified FROM rosbag_files '
                                        "WHERE fault_code = 'NEW'").fetchone() == (1,)

            self.assertTrue(poll(verified, timeout=30), fm.output()[-3000:])
            self.assertTrue(poll(lambda: not self.row_paths('OLDER') and not os.path.exists(older),
                                 timeout=30), fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(FREE_REMOVAL, since=mark), fm.output()[-3000:])

    def test_recovered_floor_uses_path_when_two_roots_share_basename(self):
        with self.fm_run() as fm:
            old_high = self.record(fm, 'HIGH', 1)
        self.storage = os.path.join(os.path.dirname(self.db), 'new_bags')
        with self.fm_run() as fm:
            mid = self.record(fm, 'MID', 1)
            low = self.record(fm, 'LOW', 1)
        namesake = os.path.join(self.storage, os.path.basename(old_high))
        os.rename(low, namesake)
        sqlite_exec(self.db, 'UPDATE rosbag_files SET file_path = ?, recording_id = ?, '
                    'publication_verified = 0 WHERE file_path = ?',
                    namesake, os.path.basename(old_high), low)
        capacity = os.path.join(os.path.dirname(self.db), 'capacity_namesake')
        with open(capacity, 'w') as handle:
            handle.write(f'{FLOOR_MB * MIB + 3 * MIB // 2}\n')
        params = {'snapshots.rosbag.max_bags_per_fault': 0,
                  **rules({'min_free_disk_mb': FLOOR_MB, 'sweep_interval_sec': 86400,
                           'fault_codes.HIGH.priority': 100,
                           'fault_codes.MID.priority': 50,
                           'fault_codes.LOW.priority': 5})}
        with self.fm_run(env_extra={CAPACITY_ENV: capacity}, **params) as fm:
            self.assertTrue(poll(lambda: not self.row_paths('LOW') and
                                 not os.path.exists(namesake),
                                 timeout=30), fm.output()[-3000:])
            self.assertEqual(self.row_paths('MID'), [mid])
            self.assertEqual(self.row_paths('HIGH'), [old_high])
            self.assertTrue(os.path.isdir(mid))
            self.assertTrue(os.path.isdir(old_high))

    def test_replaced_verified_bag_does_not_flip_a_marked_store_fault(self):
        with self.fm_run() as fm:
            displaced = self.record(fm, 'DISPLACED', 0.25)
            healthy = self.record(fm, 'HEALTHY', 0.25)
        original = displaced + '.original'
        os.rename(displaced, original)
        os.mkdir(displaced)
        pathlib.Path(displaced, 'sentinel').write_bytes(b'replacement')
        restored = False
        try:
            with self.fm_run(**{**SWEEP_EVERY_SECOND,
                                **rules({'fault_codes.DISPLACED.max_age_sec.active': 1})}) as fm:
                self.assertFalse(self.client.get_rosbag('DISPLACED').success)
                served = self.client.get_rosbag('HEALTHY')
                self.assertTrue(served.success, served.error_message)
                self.assertEqual(served.file_path, healthy)
                self.wait_retention_passes(fm, 3)
                self.assertEqual(self.storage_fault_statuses(), [])
                self.assertEqual(self.row_paths('DISPLACED'), [displaced])
                self.assertEqual(pathlib.Path(displaced, 'sentinel').read_bytes(), b'replacement')
                self.assertEqual(fm.count_lines(STORAGE_UNAVAILABLE), 0, fm.output()[-3000:])
                shutil.rmtree(displaced)
                os.rename(original, displaced)
                restored = True

                def cleared():
                    return not self.row_paths('DISPLACED') and not os.path.exists(displaced)
                self.assertTrue(poll(cleared, timeout=30), fm.output()[-3000:])
        finally:
            if not restored:
                shutil.rmtree(displaced)
                os.rename(original, displaced)

    def test_returned_marked_volume_rechecks_displaced_bag_after_other_lookup(self):
        with self.fm_run() as fm:
            displaced = self.record(fm, 'DISPLACED', 0.25)
            healthy = self.record(fm, 'HEALTHY', 0.25)
        self.unmount()
        original = os.path.join(self.unmounted, os.path.basename(displaced) + '.original')
        moved = os.path.join(self.unmounted, os.path.basename(displaced))
        os.rename(moved, original)
        os.mkdir(moved)
        pathlib.Path(moved, 'sentinel').write_bytes(b'replacement')
        restored = False
        params = {'snapshots.rosbag.auto_cleanup': False,
                  **rules({'sweep_interval_sec': 86400,
                           'fault_codes.DISPLACED.max_age_sec.active': 1})}
        try:
            with self.fm_run(**params) as fm:
                self.assert_started_unavailable(fm, self.stored_rows())
                self.mount()
                original = displaced + '.original'
                served = self.client.get_rosbag('HEALTHY')
                self.assertTrue(served.success, served.error_message)
                self.assertEqual(served.file_path, healthy)
                self.wait_storage_fault('CLEARED')
                self.wait_retention_passes(fm, 3)
                self.assertEqual(self.row_paths('DISPLACED'), [displaced])
                shutil.rmtree(displaced)
                os.rename(original, displaced)
                restored = True
                self.assertTrue(poll(lambda: not self.row_paths('DISPLACED'), timeout=30),
                                fm.output()[-3000:])
        finally:
            if not restored:
                shutil.rmtree(displaced, ignore_errors=True)
                if os.path.exists(original):
                    os.rename(original, displaced)

    def test_unresolved_unstored_journal_does_not_block_independent_pending_retry(self):
        params = {'snapshots.rosbag.duration_after_sec': 1.0,
                  **rules({'defaults.on_cleared': 'delete'})}
        with self.fm_run(without_permission_override=True, **params) as fm:
            recoverable = self.record(fm, 'RECOVERABLE', 0.25)
            held = pathlib.Path(recoverable, 'held')
            held.mkdir()
            (held / 'old').write_bytes(b'old')
            held.chmod(0)
            self.assertTrue(self.client.clear('RECOVERABLE').success)
            self.assertIsNotNone(fm.wait_line('Failed to remove recording'), fm.output()[-3000:])
            with sqlite3.connect(self.db) as db:
                pending = db.execute('SELECT DISTINCT file_path FROM rosbag_files '
                                     "WHERE removal_pending <> ''").fetchall()
            self.assertEqual(pending, [(recoverable,)])

            sqlite_exec(self.db, 'CREATE TRIGGER refuse_unstored_b '
                        'BEFORE INSERT ON rosbag_files '
                        "WHEN NEW.fault_code = 'BLOCKED_B' "
                        "BEGIN SELECT RAISE(FAIL, 'B metadata unavailable'); END")
            mark = fm.mark()
            self.client.publish_bytes(MIB // MESSAGE_SIZE, MESSAGE_SIZE)
            self.assertTrue(self.client.report('BLOCKED_B').accepted)
            self.assertIsNotNone(fm.wait_line(r'Recording [\d.]+s more after fault confirmation',
                                              since=mark),
                                 fm.output()[-3000:])
            names = [name for name in os.listdir(self.storage) if 'fault_BLOCKED_B_' in name]
            self.assertEqual(len(names), 1)
            blocked = os.path.join(self.storage, names[0])
            blocked_child = pathlib.Path(blocked, 'held')
            blocked_child.mkdir()
            (blocked_child / 'old').write_bytes(b'old')
            blocked_child.chmod(0)
            self.assertIsNotNone(fm.wait_line('awaits journal recovery after a failed discard',
                                              since=mark),
                                 fm.output()[-3000:])
        isolated = isolated_children(recoverable, 'held')
        self.assertEqual(len(isolated), 1)
        isolated[0].chmod(0o700)
        self.assertTrue(os.path.isfile(blocked + '.ros2_medkit_unstored'))
        blocked_isolated = isolated_children(blocked, 'held')
        self.assertEqual(len(blocked_isolated), 1)
        hidden = blocked_isolated[0].parent
        with self.fm_run(**params) as fm:
            self.assertTrue(poll(lambda: not self.row_paths('RECOVERABLE') and
                                 not os.path.exists(recoverable), timeout=30), fm.output()[-3000:])
            self.assertTrue(os.path.isfile(blocked + '.ros2_medkit_unstored'))
            self.assertTrue(hidden.is_dir())

    def test_returned_directory_runs_age_check_without_unrelated_floor_eviction(self):
        with self.fm_run() as fm:
            displaced = self.record(fm, 'DISPLACED', 0.25)
            high = self.record(fm, 'HIGH', 0.25)
        original = displaced + '.original'
        os.rename(displaced, original)
        os.mkdir(displaced)
        pathlib.Path(displaced, 'sentinel').write_bytes(b'replacement')
        capacity = os.path.join(os.path.dirname(self.db), 'return_capacity')
        pathlib.Path(capacity).write_text(f'{(FLOOR_MB + 10) * MIB}\n')
        params = {'snapshots.rosbag.auto_cleanup': False,
                  **rules({'min_free_disk_mb': FLOOR_MB, 'sweep_interval_sec': 86400,
                           'fault_codes.DISPLACED.max_age_sec.active': 1,
                           'fault_codes.HIGH.priority': 100})}
        restored = False
        try:
            with self.fm_run(env_extra={CAPACITY_ENV: capacity}, **params) as fm:
                self.assertFalse(self.client.get_rosbag('DISPLACED').success)
                self.assertTrue(self.client.get_rosbag('HIGH').success)
                self.wait_retention_passes(fm, 3)
                self.assertEqual(self.row_paths('DISPLACED'), [displaced])
                staged = capacity + '.new'
                pathlib.Path(staged).write_text(f'{FLOOR_MB * MIB}\n')
                os.replace(staged, capacity)
                restored_mark = fm.mark()
                shutil.rmtree(displaced)
                os.rename(original, displaced)
                restored = True
                self.assertTrue(poll(lambda: not self.row_paths('DISPLACED'), timeout=30),
                                fm.output()[-3000:])
                self.assertIsNotNone(fm.wait_line('Retention config fault timer cancelled',
                                                  since=restored_mark), fm.output()[-3000:])
                self.assertEqual(self.row_paths('HIGH'), [high], fm.output()[-3000:])
                self.assertTrue(os.path.isdir(high))
                self.assertTrue(self.client.get_rosbag('HIGH').success)
                self.assertEqual(fm.count_lines(FREE_REMOVAL), 0, fm.output()[-3000:])
        finally:
            if not restored:
                shutil.rmtree(displaced)
                os.rename(original, displaced)

    def test_found_live_bag_keeps_identity_while_storage_is_unavailable(self):
        _, rows = self.start_unavailable(('OLD',))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            fresh = self.record(fm, 'FRESH', 0.25)
        with self.fm_run(without_permission_override=True) as fm:
            self.assertEqual(self.startup_check(fm).group(4), 'false')
            self.assertTrue(os.path.isdir(fresh))
            self.addCleanup(os.chmod, self.storage, 0o755)
            os.chmod(self.storage, 0o600)
            mark = fm.mark()
            self.assertTrue(self.client.clear('FRESH').success)
            self.assertIsNotNone(fm.wait_line('Failed to remove recording', since=mark),
                                 fm.output()[-3000:])
            self.assertIn(('FRESH', fresh), self.stored_rows())
            os.chmod(self.storage, 0o755)
            self.record(fm, 'TRIGGER', 0.25)
            self.assertTrue(poll(lambda: not os.path.exists(fresh) and
                                 not any(code == 'FRESH' for code, _ in self.stored_rows())),
                            fm.output()[-3000:])
            self.assertFalse(any(code == 'FRESH' for code, _ in self.stored_rows()))

    def test_unreadable_marked_root_reports_storage_fault_until_recovery(self):
        """A failed journal scan must still let the availability check report the storage fault."""
        with self.fm_run() as fm:
            recorded = self.record(fm, 'FIRST', 0.25)
        self.addCleanup(os.chmod, self.storage, 0o755)
        os.chmod(self.storage, 0)
        with self.fm_run(without_permission_override=True) as fm:
            self.assertIsNotNone(fm.wait_line(STORAGE_UNAVAILABLE), fm.output()[-3000:])
            self.wait_storage_fault('CONFIRMED')
            self.assertEqual(self.row_paths('FIRST'), [recorded])
            os.chmod(self.storage, 0o755)
            self.wait_storage_fault('CLEARED')
            self.assertEqual(self.row_paths('FIRST'), [recorded])
            shutil.rmtree(recorded)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)), [])
            self.assertEqual(self.row_paths('FIRST'), [])

    def test_legacy_root_recovers_after_repeated_unreadable_checks(self):
        with self.fm_run() as fm:
            recorded = self.record(fm, 'FIRST', 0.25)
        self.make_legacy(self.storage)
        self.addCleanup(os.chmod, self.storage, 0o755)
        os.chmod(self.storage, 0)
        with self.fm_run(without_permission_override=True) as fm:
            self.assertIsNotNone(fm.wait_line(STORAGE_UNAVAILABLE), fm.output()[-3000:])
            self.wait_storage_fault('CONFIRMED')
            self.assertTrue(poll(lambda: fm.count_lines(r'rosbag storage check:') >= 3),
                            fm.output()[-3000:])
            (store_id,) = sqlite_store_ids(self.db)
            self.assertEqual(store_markers(self.storage), [])
            os.chmod(self.storage, 0o755)
            self.wait_storage_fault('CLEARED')
            self.assertEqual(self.row_paths('FIRST'), [recorded])
            self.assertEqual(store_markers(self.storage), [store_id])

    def test_legacy_pending_root_recovers_after_repeated_unreadable_checks(self):
        with self.fm_run(without_permission_override=True) as fm:
            recorded = self.record(fm, 'ONLY', 0.25)
            os.chmod(recorded, 0)
            try:
                self.assertTrue(self.client.clear('ONLY').success)
                self.assertIsNotNone(fm.wait_line('Failed to remove recording'),
                                     fm.output()[-3000:])
                self.assertEqual(self.row_paths('ONLY'), [recorded])
            finally:
                os.chmod(recorded, 0o755)
        self.make_legacy(self.storage)
        self.addCleanup(os.chmod, self.storage, 0o755)
        os.chmod(self.storage, 0)
        with self.fm_run(without_permission_override=True) as fm:
            self.assertIsNotNone(fm.wait_line(STORAGE_UNAVAILABLE), fm.output()[-3000:])
            self.assertTrue(poll(lambda: fm.count_lines(r'rosbag storage check:') >= 3),
                            fm.output()[-3000:])
            (store_id,) = sqlite_store_ids(self.db)
            os.chmod(self.storage, 0o755)
            self.wait_storage_fault('CLEARED')
            self.assertEqual(store_markers(self.storage), [store_id])
            self.assertEqual(self.row_paths('ONLY'), [recorded])
            self.assertTrue(os.path.isdir(recorded))

    def test_store_from_before_the_marker_names_a_marker_to_create(self):
        rows = self.legacy_with_directories_removed(('FIRST',))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            store_id = self.named_marker(fm)
            self.assertEqual(sqlite_store_ids(self.db), [store_id])
            self.assertEqual(store_markers(self.storage), [])
            marker = os.path.join(self.storage, STORE_MARKER_PREFIX + store_id)
            self.assertIn(f'touch {marker}', fm.wait_line(STORAGE_UNAVAILABLE, timeout=0).string)
            self.assertIn(STORE_MARKER_PREFIX + store_id,
                          self.client.get_fault(STORAGE_CODE).fault.description)
            # The operator takes the disk as it is.
            create_store_marker(self.storage, store_id)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)), [])
            self.wait_storage_fault('CLEARED')
            # The call that found the marker removed the rows of the recordings not on the disk.
            self.assertEqual(self.stored_rows(), [])

    def test_store_from_before_the_marker_found_again_in_the_same_run(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        self.make_legacy(self.unmounted)
        self.assertFalse(os.path.exists(self.storage))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            store_id = self.named_marker(fm)
            self.mount()
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(second), os.path.basename(first)])
            self.wait_storage_fault('CLEARED')
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
        # The listing wrote the marker of the id the start saved.
        self.assertEqual(store_markers(self.storage), [store_id])
        self.assertEqual(sqlite_store_ids(self.db), [store_id])
        with self.fm_run() as fm:
            self.assertEqual(self.marker_state(fm), 'match')
            self.assertEqual(self.storage_fault_statuses(), ['CLEARED'])

    def test_preupgrade_recording_without_identity_returns_on_first_request(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        self.make_legacy(self.unmounted)
        sqlite_exec(self.db, "UPDATE rosbag_files SET directory_identity = ''")
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.mount()
            listing = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listing.success, listing.error_message)
            self.assertEqual(sorted(listing.file_paths), sorted([first, second]))
            self.assertTrue(self.client.get_rosbag('FIRST').success)
            self.assertTrue(self.client.get_rosbag('SECOND').success)
            self.wait_storage_fault('CLEARED')
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))

    def test_returned_marked_legacy_recording_is_visible_to_first_get_fault(self):
        (recorded,), rows = self.start_unavailable(('FIRST',))
        sqlite_exec(self.db, "UPDATE rosbag_files SET directory_identity = ''")
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.mount()
            detail = self.client.get_fault('FIRST')
            self.assertTrue(detail.success, detail.error_message)
            self.assertTrue(any(snapshot.type == 'rosbag' and snapshot.bulk_data_id ==
                                os.path.basename(recorded)
                                for snapshot in detail.environment_data.snapshots))

    def test_returned_marked_legacy_recording_is_visible_to_first_get_snapshots(self):
        (recorded,), rows = self.start_unavailable(('FIRST',))
        sqlite_exec(self.db, "UPDATE rosbag_files SET directory_identity = ''")
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.mount()
            request = GetSnapshots.Request()
            request.fault_code = 'FIRST'
            response = self.client.call_node_service(GetSnapshots, 'get_snapshots', request)
            self.assertTrue(response.success, response.error_message)
            self.assertTrue(json.loads(response.data)['rosbag']['available'])
            self.assertTrue(os.path.isdir(recorded))

    def test_marker_of_a_store_from_before_the_marker_outlives_a_refused_clear(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        self.make_legacy(self.unmounted)
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            store_id = self.named_marker(fm)
            self.mount()
            # WAL mode: the node keeps reading, and its clear of the own fault waits, then fails.
            lock = sqlite3.connect(self.db, isolation_level=None, timeout=30.0)
            lock.execute('BEGIN EXCLUSIVE')
            try:
                self.assertFalse(self.client.list_rosbags(all_recordings=True).success)
                self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
                self.assertEqual(store_markers(self.storage), [store_id])
                self.assertIsNotNone(fm.wait_line(r'ListRosbags failed: .*database is locked'),
                                     fm.output()[-3000:])
            finally:
                lock.execute('ROLLBACK')
                lock.close()
            statuses = []

            def cleared():
                statuses[:] = self.storage_fault_statuses()
                return statuses == ['CLEARED']
            deadline = (RETENTION_TIMER_SEC + BUSY_TIMEOUT_SEC) * SCALE
            self.assertTrue(poll(cleared, timeout=deadline),
                            f'{STORAGE_CODE} is {statuses}\n' + fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
        self.assertEqual(store_markers(self.storage), [store_id])
        with self.fm_run() as fm:
            self.assertEqual(self.marker_state(fm), 'match')
            self.assertEqual(self.storage_fault_statuses(), ['CLEARED'])

    def test_marker_not_written_on_recovery_is_retried(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        self.make_legacy(self.unmounted)
        # Without the capabilities that bypass the permission of the storage directory.
        with self.fm_run(without_permission_override=True) as fm:
            self.assert_started_unavailable(fm, rows)
            store_id = self.named_marker(fm)
            self.mount()
            self.addCleanup(os.chmod, self.storage, 0o755)
            os.chmod(self.storage, 0o555)
            mark = fm.mark()
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(second), os.path.basename(first)])
            self.assertIsNotNone(fm.wait_line(MARKER_NOT_CREATED, since=mark),
                                 fm.output()[-3000:])
            self.wait_storage_fault('CLEARED')
            self.assertEqual(store_markers(self.storage), [])
            os.chmod(self.storage, 0o755)
            self.assertTrue(poll(lambda: store_markers(self.storage) == [store_id]),
                            fm.output()[-3000:])
        with self.fm_run() as fm:
            self.assertEqual(self.marker_state(fm), 'match')

    def test_moved_storage_path_serves_the_recordings_where_they_are(self):
        with self.fm_run() as fm:
            old = self.record(fm, 'OLD', 0.25)
        earlier = self.storage
        (store_id,) = store_markers(earlier)
        self.storage = os.path.join(os.path.dirname(self.db), 'moved', 'bags')
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(check.group(4), 'true', check.string)
            self.assertEqual(self.marker_state(fm), 'missing')
            moved = fm.wait_line(PATH_MOVED, timeout=0)
            self.assertIsNotNone(moved, fm.output()[-3000:])
            self.assertEqual(moved.groups(), (self.storage, '1'))
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 0, fm.output()[-3000:])
            self.assertEqual(self.storage_fault_statuses(), [])
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(old)])
            served = self.client.get_rosbag('OLD')
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(served.file_path, old)
            new = self.record(fm, 'NEW', 0.25)
        # The first recording in the new path wrote the marker of the saved id there.
        self.assertEqual(store_markers(self.storage), [store_id])
        self.assertEqual(sorted(self.stored_rows()), [('NEW', new), ('OLD', old)])
        with self.fm_run() as fm:
            self.assertEqual(self.marker_state(fm), 'match')
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 0, fm.output()[-3000:])

    def test_startup_counts_same_named_recordings_in_distinct_directories(self):
        with self.fm_run() as fm:
            old = self.record(fm, 'OLD', 0.25)
        self.storage = os.path.join(os.path.dirname(self.db), 'moved', 'bags')
        with self.fm_run() as fm:
            fresh = self.record(fm, 'FRESH', 0.25)
        # A storage_path move followed by a clock rollback can reuse a basename.
        same_name = os.path.join(self.storage, os.path.basename(old))
        os.rename(fresh, same_name)
        with sqlite3.connect(self.db) as db:
            db.execute('UPDATE rosbag_files SET file_path = ?, recording_id = ? '
                       'WHERE file_path = ?',
                       (same_name, os.path.basename(old), fresh))
        with self.fm_run() as fm:
            self.assertEqual(self.startup_check(fm).group(2), '2', fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()), [('FRESH', same_name), ('OLD', old)])
            self.assertEqual(self.storage_fault_statuses(), [])
            by_fault = self.client.get_rosbag('FRESH')
            self.assertTrue(by_fault.success, by_fault.error_message)
            self.assertEqual(by_fault.file_path, same_name)
            self.assertEqual(list(by_fault.fault_codes), ['FRESH'])
            by_id = self.client.get_rosbag(recording_id=os.path.basename(old))
            self.assertFalse(by_id.success)
            self.assertIn('multiple directories', by_id.error_message)
        shutil.rmtree(old)
        with self.fm_run() as fm:
            self.assertEqual(self.startup_check(fm).group(2), '2', fm.output()[-3000:])
            self.assertEqual(self.stored_rows(), [('FRESH', same_name)])
            self.assertTrue(os.path.isdir(same_name))

    def test_listing_revalidates_facts_after_same_named_stale_cleanup(self):
        """The listing that reaps a missing path must use the surviving bag's facts."""
        with self.fm_run() as fm:
            old = self.record(fm, 'OLD', 0.25)
        self.storage = os.path.join(os.path.dirname(self.db), 'moved', 'bags')
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            fresh = self.record(fm, 'FRESH', 0.25)
            self.assertTrue(self.client.clear('FRESH').success)
        same_name = os.path.join(self.storage, os.path.basename(old))
        os.rename(fresh, same_name)
        with sqlite3.connect(self.db) as db:
            db.execute('UPDATE rosbag_files SET file_path = ?, recording_id = ? '
                       'WHERE file_path = ?',
                       (same_name, os.path.basename(old), fresh))
        params = {'snapshots.rosbag.auto_cleanup': False,
                  **rules({'fault_codes.OLD.priority': 100, 'fault_codes.FRESH.priority': 5})}
        with self.fm_run(**params) as fm:
            before = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(before.success, before.error_message)
            self.assertEqual(sorted(before.file_paths), sorted([old, same_name]))
            shutil.rmtree(old)
            scoped = self.client.list_rosbags()
            self.assertTrue(scoped.success, scoped.error_message)
            self.assertEqual(list(scoped.file_paths), [same_name])
            self.assertEqual(list(scoped.priorities), [5])
            self.assertEqual(list(scoped.deletable), [True])
            listed = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listed.success, listed.error_message)
            self.assertEqual(list(listed.file_paths), [same_name])
            self.assertEqual(list(listed.priorities), [5])
            self.assertEqual(list(listed.deletable), [True])
            self.assertEqual(self.stored_rows(), [('FRESH', same_name)])

    def test_same_named_delete_and_listing_use_one_directory(self):
        params = {'snapshots.rosbag.auto_cleanup': False,
                  **rules({'fault_codes.OLD.priority': 100, 'fault_codes.FRESH.priority': 5})}
        with self.fm_run(**params) as fm:
            old = self.record(fm, 'OLD', 0.25)
            self.assertTrue(self.client.clear('OLD').success)
        self.storage = os.path.join(os.path.dirname(self.db), 'moved', 'bags')
        with self.fm_run(**params) as fm:
            fresh = self.record(fm, 'FRESH', 0.25)
            self.assertTrue(self.client.clear('FRESH').success)
        same_name = os.path.join(self.storage, os.path.basename(old))
        os.rename(fresh, same_name)
        with sqlite3.connect(self.db) as db:
            db.execute('UPDATE rosbag_files SET file_path = ?, recording_id = ? '
                       'WHERE file_path = ?', (same_name, os.path.basename(old), fresh))
        with self.fm_run(**params) as fm:
            listed = self.client.list_rosbags(all_recordings=True)
            self.assertTrue(listed.success, listed.error_message)
            facts = {path: (priority, deletable) for path, priority, deletable in
                     zip(listed.file_paths, listed.priorities, listed.deletable)}
            self.assertEqual(facts, {old: (100, True), same_name: (5, True)})
            deleted = self.client.delete_rosbag(os.path.basename(old), ['FRESH'])
            self.assertTrue(deleted.success, deleted.error_message)
            self.assertTrue(poll(lambda: self.stored_rows() == [('OLD', old)] and
                                 not os.path.exists(same_name), timeout=30), fm.output()[-3000:])
            self.assertTrue(os.path.isdir(old))
            self.assertTrue(self.client.get_rosbag('OLD').success)

    def test_moved_storage_path_without_its_own_disk_stays_unavailable(self):
        with self.fm_run() as fm:
            old = self.record(fm, 'OLD', 0.25)
        self.storage = os.path.join(os.path.dirname(self.db), 'moved', 'bags')
        with self.fm_run() as fm:
            new = self.record(fm, 'NEW', 0.25)
        self.unmount()
        rows = self.stored_rows()
        self.assertEqual(sorted(rows), [('NEW', new), ('OLD', old)])
        # OLD is found outside the path; the row of NEW names the path, whose disk is not mounted.
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.assertEqual(fm.count_lines(PATH_MOVED), 0, fm.output()[-3000:])
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(old)])
        self.assertEqual(sorted(self.stored_rows()), sorted(rows))

    def test_store_from_before_the_marker_on_another_filesystem_stays_unavailable(self):
        self.new_scratch_in('/dev/shm')
        rows = self.legacy_with_directories_removed(('FIRST', 'SECOND'))
        # Another filesystem than '/', as a bind mount of a bare host mount point in a container.
        self.assertNotEqual(os.stat(self.storage).st_dev, os.stat('/').st_dev)
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            store_id = self.named_marker(fm)
            self.assertEqual(sqlite_store_ids(self.db), [store_id])
            self.assertEqual(store_markers(self.storage), [])
        self.assertEqual(sorted(self.stored_rows()), sorted(rows))

    def test_zero_rows_is_available(self):
        self.assertFalse(os.path.exists(self.storage))
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(check.groups(), ('0', '0', '0', 'true'), check.string)
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 0, fm.output()[-3000:])
            self.assertEqual(self.storage_fault_statuses(), [])

    def test_delete_refused_while_unavailable(self):
        (path,), rows = self.start_unavailable(('PROTECTED',))
        recording_id = os.path.basename(path)
        with self.fm_run(**{'snapshots.rosbag.auto_cleanup': False}) as fm:
            self.assert_started_unavailable(fm, rows)
            self.assertTrue(self.client.clear('PROTECTED').success)
            self.assertEqual(self.client.get_fault('PROTECTED').fault.status, 'CLEARED')
            refused = self.client.delete_rosbag(recording_id, ['PROTECTED'])
            self.assertFalse(refused.success)
            self.assertEqual(refused.error_code, 'storage_unavailable', refused.error_message)
            self.assertEqual(self.stored_rows(), rows)
            self.mount()
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [recording_id])
            self.wait_storage_fault('CLEARED')
            mark = fm.mark()
            deleted = self.client.delete_rosbag(recording_id, ['PROTECTED'])
            self.assertTrue(deleted.success, deleted.error_message)
            self.assertFalse(self.client.get_rosbag('PROTECTED').success)
            removed = rf'Recording removed: {re.escape(recording_id)} \(DELETE\)'
            self.assertIsNotNone(fm.wait_line(removed, since=mark), fm.output()[-3000:])
            self.assertEqual(self.stored_rows(), [])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')
