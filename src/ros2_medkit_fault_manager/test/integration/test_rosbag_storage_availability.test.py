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
import os
import pathlib
import re
import shutil
import sys
import time

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    AGE_REMOVAL, AGE_SEC, FLOOR_PASS, HEALING, MIB, NS_PER_SEC, RetentionCase, rules, sqlite_exec,
    sqlite_rows, STORAGE_UNAVAILABLE, SWEEP_EVERY_SECOND, SWEEP_LINE,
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
                        r'\((\d+) MB\): (\d+) bytes of the total are recordings of the '
                        r'unavailable storage path')
QUOTA_ALONE = r'alone exceeds snapshots\.rosbag\.max_total_storage_mb'
FREE_REMOVAL = r'Recording removed: (\S+) \(min_free_disk_mb\)'


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagStorageAvailability(RetentionCase):

    def recording_ids(self, listing):
        self.assertTrue(listing.success, listing.error_message)
        return list(listing.recording_ids)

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

    def test_recovery_call_keeps_rows_it_found_missing(self):
        # The listing serves the newest first: the recovery call meets NEW, then the missing OLD.
        (old, new), rows = self.start_unavailable(('OLD', 'NEW'))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            self.mount()
            shutil.rmtree(old)
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(new)])
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            self.wait_storage_fault('CLEARED')
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                             [os.path.basename(new)])
            self.assertEqual(self.stored_rows(), [('NEW', new)])

    def test_new_recording_does_not_end_unavailable(self):
        (first, second), rows = self.start_unavailable(('FIRST', 'SECOND'))
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            # Written under the storage path while the disk is not mounted.
            fresh = self.record(fm, 'FRESH', 0.25)
            all_rows = sorted(rows + [('FRESH', fresh)])
            for _ in range(2):
                self.assertEqual(
                    self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                    [os.path.basename(fresh)])
                self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
                self.assertEqual(sorted(self.stored_rows()), all_rows)
            served = self.client.get_rosbag('FRESH')
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
            self.assertEqual(sorted(self.stored_rows()), all_rows)
            # The disk mounts over the path: the fresh recording moves under it.
            for name in os.listdir(self.storage):
                shutil.move(os.path.join(self.storage, name), self.unmounted)
            os.rmdir(self.storage)
            self.mount()
            self.assertEqual(
                self.recording_ids(self.client.list_rosbags(all_recordings=True)),
                [os.path.basename(path) for path in (fresh, second, first)])
            self.wait_storage_fault('CLEARED')
            self.assertEqual(sorted(self.stored_rows()), all_rows)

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
            self.assertEqual(self.startup_check(fm).group(3), '0')
            self.assertEqual(self.client.get_fault('HEALS').fault.status, 'CLEARED')
            self.assertEqual(self.recording_ids(self.client.list_rosbags(all_recordings=True)), [])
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

    def test_quota_names_the_protected_bytes(self):
        with self.fm_run() as fm:
            old = self.record(fm, 'OLD', 2)
        self.unmount()
        rows = self.stored_rows()
        old_bytes = [size for _, path, size, _ in sqlite_rows(self.db) if path == old]
        self.assertEqual(len(old_bytes), 1)
        # The new recording fits the quota alone; with the protected one it does not.
        with self.fm_run(**{'snapshots.rosbag.max_total_storage_mb': 3}) as fm:
            self.assert_started_unavailable(fm, rows)
            mark = fm.mark()
            fresh = self.record(fm, 'FRESH', 2)
            warned = fm.wait_line(QUOTA_OVER_PROTECTED, since=mark)
            self.assertIsNotNone(warned, fm.output()[-3000:])
            self.assertEqual(warned.groups(), (os.path.basename(fresh), '3', str(old_bytes[0])))
            self.assertEqual(fm.count_lines(QUOTA_ALONE), 0, fm.output()[-3000:])
            self.assertEqual(sorted(self.stored_rows()), sorted(rows + [('FRESH', fresh)]))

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
            self.assertEqual(self.stored_rows(), [])
            removed = rf'Recording removed: {re.escape(recording_id)} \(DELETE\)'
            self.assertIsNotNone(fm.wait_line(removed, since=mark), fm.output()[-3000:])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')
