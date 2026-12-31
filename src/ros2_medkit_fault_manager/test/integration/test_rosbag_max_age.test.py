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
The retention field max_age_sec and the age sweep against a real fault_manager_node on SQLite.

Each test starts the fault manager as its own process, sweeping every second, drives faults over
the ROS services and reads the outcome from the database file, the bag directory and the log lines.
Each sweep pass logs the time it decided with: a test that must see a pass after a moment waits for
that pass instead of for time, and an age removal is checked against the time of the pass that made
it. Other lines carry the wall-clock time they were logged at.
"""

import os
import pathlib
import re
import sys
import time

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    AGE_REMOVAL, AGE_SEC, base_params, expired_at, FaultManager, HEALING, line_stamp_ns,
    NS_PER_SEC, poll, RetentionCase, rules, sqlite_exec, SWEEP_EVERY_SECOND, SWEEP_LINE,
)
import yaml  # noqa: E402

POLICY_LINE = r'Rosbag retention rules: (.*)'
CLEAR_KEEPS = "Fault '{}' cleared; keeping its recordings"
HEAL_KEEPS = "Fault '{}' healed; keeping its recordings"
# A post-fault window long enough for a burst, and for a FAILED report to restart the age well
# before the first age expires.
WINDOW_SEC = 3.0

# Each invalid value, the texts the own fault's description must hold.
INVALID_CASES = {
    'negative active': ({'defaults': {'max_age_sec': {'active': -1}}},
                        ['defaults.max_age_sec.active', 'got -1']),
    'double cleared': ({'severity': {'ERROR': {'max_age_sec': {'cleared': 5.0}}}},
                       ['severity.ERROR.max_age_sec.cleared', 'double']),
    'max_age_sec as a scalar': ({'defaults': {'max_age_sec': 5}},
                                ['defaults.max_age_sec', 'active, healed and cleared']),
    'unknown status key': ({'fault_codes': {'PAUSES': {'max_age_sec': {'paused': 5}}}},
                           ['fault_codes.PAUSES.max_age_sec.paused', "'paused'"]),
    'sweep_interval_sec 0': ({'sweep_interval_sec': 0}, ['sweep_interval_sec', 'got 0']),
    'sweep_interval_sec above a day': ({'sweep_interval_sec': 86401},
                                       ['sweep_interval_sec', 'got 86401']),
}

# Keys one segment or more past the grammar: each stops the fault manager with exit code 1.
SHIFTED_CASES = {
    'dotted code with max_age_sec under it': (
        {'fault_codes': {'A.B': {'max_age_sec': {'active': 5}}}},
        'snapshots.rosbag.retention.fault_codes.A.B.max_age_sec.active'),
    'dotted code with max_age_sec as its field': (
        {'fault_codes': {'A.B': {'max_age_sec': 5}}},
        'snapshots.rosbag.retention.fault_codes.A.B.max_age_sec'),
}


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRosbagMaxAge(RetentionCase):

    def write_params(self, retention):
        """Write a parameters file holding `retention` under snapshots.rosbag.retention."""
        path = os.path.join(os.path.dirname(self.db), 'retention.yaml')
        tree = {'fault_manager': {'ros__parameters': {'snapshots': {'rosbag': {
            'retention': retention}}}}}
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def pass_after(self, fm, moment_ns, since=0):
        """Return the first sweep pass that decided at `moment_ns` or later, and its index."""
        index = since
        while True:
            line, at = fm.wait_line_at(SWEEP_LINE, since=index)
            self.assertIsNotNone(line, 'no sweep pass:\n' + fm.output()[-3000:])
            if int(line.group(1)) >= moment_ns:
                return line, at
            index = at + 1

    def fm_clock_past(self, fm, code, moment_ns):
        """Report `code` FAILED again until the fault manager logs it later than `moment_ns`."""

        def past():
            mark = fm.mark()
            self.assertTrue(self.client.report(code).accepted)
            line = fm.wait_line(rf'(?:Fault updated|New fault reported): {code} ', since=mark)
            self.assertIsNotNone(line, fm.output()[-3000:])
            return line_stamp_ns(line.string) > moment_ns

        self.assertTrue(poll(past, interval=0.2), fm.output()[-3000:])

    def test_active_ages_out(self):
        self.check_active_ages_out()

    def test_new_failed_restarts_the_age(self):
        """A FAILED report after the recording is stored starts the age again."""
        with self.fm_run(**rules({'defaults.max_age_sec.active': AGE_SEC,
                                  **SWEEP_EVERY_SECOND})) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            path = self.record(fm, 'RESTART', 0.25)
            first = self.last_failed_ns('RESTART')
            # Two sweep periods pass on the fault manager's clock: a pass falls between the two
            # expiries, and the second report stays well inside the age.
            self.fm_clock_past(fm, 'CLOCK', first + 2 * NS_PER_SEC)
            self.assertTrue(self.client.report('RESTART').accepted)
            second = self.last_failed_ns('RESTART')
            self.assertLess(second, first + AGE_SEC * NS_PER_SEC,
                            'the second FAILED came after the first age expired')
            self.assertEqual(self.row_paths('RESTART'), [path])

            # Without the restart this pass would remove the recording.
            line, index = self.pass_after(fm, expired_at(first), since=mark)
            self.assertLess(int(line.group(1)), expired_at(second),
                            'the restarted age expired before the check: ' + line.string)
            self.assertEqual(int(line.group(2)), 0, line.string)
            self.assertEqual(self.row_paths('RESTART'), [path])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')

            removed, at = fm.wait_line_at(AGE_REMOVAL.format('active'), since=index)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(path))
            swept = self.removing_pass(fm, at)
            self.assertGreaterEqual(int(swept.group(1)), expired_at(second), swept.string)
            self.assert_recording_gone('RESTART', path)

    def check_ages_from_last_failed(self, code, status, params, change, change_line):
        """
        Check that a fault aged past the limit at a status change goes at the next pass.

        The last FAILED report of `code` is older than the limit when `change()` heals or clears
        it; `change_line` is logged at that change. The recording goes at the first pass after it.
        """
        with self.fm_run(**params, **rules({f'defaults.max_age_sec.{status}': AGE_SEC,
                                            **SWEEP_EVERY_SECOND})) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            path = self.record(fm, code, 0.25)
            expiry = expired_at(self.last_failed_ns(code))
            self.pass_after(fm, expiry, since=mark)
            # Active with no active limit: the recording stays.
            self.assertEqual(self.row_paths(code), [path])

            mark = fm.mark()
            change()
            changed = fm.wait_line(re.escape(change_line), since=mark)
            self.assertIsNotNone(changed, fm.output()[-3000:])
            changed_ns = line_stamp_ns(changed.string)
            self.assertGreaterEqual(changed_ns, expiry)
            removed, index = fm.wait_line_at(AGE_REMOVAL.format(status), since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(path))
            self.removing_pass(fm, index)
            # A pass that decided after the status line read the new status: the first such pass
            # removes, so none of them ends before the removal.
            skipped = [line for line in fm.lines_between(mark, index)
                       if re.search(SWEEP_LINE, line)
                       and int(re.search(SWEEP_LINE, line).group(1)) > changed_ns]
            self.assertEqual(skipped, [], 'not removed at the first pass after the change:\n'
                             + ''.join(fm.lines_between(mark, index + 1)))
            self.assert_recording_gone(code, path)

    def test_healed_ages_from_the_last_failed(self):
        self.check_ages_from_last_failed(
            'HEALS_OLD', 'healed', HEALING, lambda: self.heal('HEALS_OLD'),
            HEAL_KEEPS.format('HEALS_OLD'))

    def test_cleared_ages_from_the_last_failed(self):
        self.check_ages_from_last_failed(
            'CLEARS_OLD', 'cleared', {'snapshots.rosbag.auto_cleanup': False},
            lambda: self.assertTrue(self.client.clear('CLEARS_OLD').success),
            CLEAR_KEEPS.format('CLEARS_OLD'))

    def test_explicit_zero_wins(self):
        """A code whose rule sets max_age_sec.active: 0 keeps its recording past the default."""
        with self.fm_run(**rules({'defaults.max_age_sec.active': AGE_SEC,
                                  'fault_codes.ZERO.max_age_sec.active': 0,
                                  **SWEEP_EVERY_SECOND})) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            kept = self.record(fm, 'ZERO', 0.25)
            dies = self.record(fm, 'DIES', 0.25)
            self.assertLessEqual(self.last_failed_ns('ZERO'), self.last_failed_ns('DIES'))
            removed, index = fm.wait_line_at(AGE_REMOVAL.format('active'), since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(dies))
            swept = self.removing_pass(fm, index)
            self.assertGreaterEqual(int(swept.group(1)), expired_at(self.last_failed_ns('DIES')),
                                    swept.string)
            # The pass that removed DIES decided after the age of ZERO had passed too.
            self.assertGreaterEqual(int(swept.group(1)), expired_at(self.last_failed_ns('ZERO')))
            self.assertEqual(self.row_paths('ZERO'), [kept])
            self.assertTrue(os.path.isdir(kept), f'{kept} is gone')
            self.assert_recording_gone('DIES', dies)

    def test_shared_recording_loses_one_link(self):
        """The aged fault of a burst loses its link; the other fault keeps the directory."""
        with self.fm_run(**{'snapshots.rosbag.duration_after_sec': WINDOW_SEC,
                            **rules({'fault_codes.SHARE_OLD.max_age_sec.active': AGE_SEC,
                                     **SWEEP_EVERY_SECOND})}) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            path = self.record(fm, 'SHARE_OLD', 0.25, burst=('SHARE_KEPT',))
            self.assertEqual(sorted(self.stored_rows()),
                             [('SHARE_KEPT', path), ('SHARE_OLD', path)])
            expiry = expired_at(self.last_failed_ns('SHARE_OLD'))
            swept = fm.wait_line(r'retention sweep: now=(\d+) removed=1\b', since=mark)
            self.assertIsNotNone(swept, fm.output()[-3000:])
            self.assertGreaterEqual(int(swept.group(1)), expiry, swept.string)
            self.assertEqual(self.stored_rows(), [('SHARE_KEPT', path)])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')
            self.assertEqual(fm.count_lines(r'Recording removed: ', since=mark), 0)
            served = self.client.get_rosbag(recording_id=os.path.basename(path))
            self.assertTrue(served.success, served.error_message)
            self.assertEqual(list(served.fault_codes), ['SHARE_KEPT'])

    def test_future_time_never_deletes(self):
        """A last FAILED time in the future is a negative age: the recording stays."""
        with self.fm_run() as fm:
            future_path = self.record(fm, 'FUTURE', 0.25)
            past_path = self.record(fm, 'PAST', 0.25)
        future_ns = time.time_ns() + 86400 * NS_PER_SEC
        # Both columns: the startup repairs a last_occurred_ns later than last_failed_ns.
        sqlite_exec(self.db, 'UPDATE faults SET last_occurred_ns = ?, last_failed_ns = ? '
                    'WHERE fault_code = ?', future_ns, future_ns, 'FUTURE')
        with self.fm_run(**rules({'defaults.max_age_sec.active': AGE_SEC,
                                  **SWEEP_EVERY_SECOND})) as fm:
            self.assert_rules_valid(fm)
            self.assertEqual(self.last_failed_ns('FUTURE'), future_ns)
            removed, index = fm.wait_line_at(AGE_REMOVAL.format('active'))
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(past_path))
            swept = self.removing_pass(fm, index)
            self.assertGreaterEqual(int(swept.group(1)), expired_at(self.last_failed_ns('PAST')),
                                    swept.string)
            # The same pass read FUTURE and kept it.
            self.assertEqual(self.row_paths('FUTURE'), [future_path])
            self.assertTrue(os.path.isdir(future_path), f'{future_path} is gone')

    def test_sweep_only_with_a_max_age(self):
        """The sweep runs only when a rule sets a max age; the policy line says which."""
        with self.subTest('no max age'):
            with self.fm_run(**rules({'defaults.priority': 10, **SWEEP_EVERY_SECOND})) as fm:
                self.assert_rules_valid(fm)
                policy = fm.wait_line(POLICY_LINE)
                self.assertIsNotNone(policy, fm.output()[-3000:])
                self.assertIn('sweep: off', policy.group(1))
                self.record(fm, 'NO_SWEEP', 0.25)
                # Three sweep periods pass on the fault manager's own clock.
                self.fm_clock_past(fm, 'NO_SWEEP', line_stamp_ns(policy.string) + 3 * NS_PER_SEC)
                self.assertEqual(fm.count_lines(SWEEP_LINE), 0, fm.output()[-3000:])

        for name, retention, interval in (
                ('a max age', {'defaults.max_age_sec.cleared': 3600, **SWEEP_EVERY_SECOND}, 1),
                ('the default interval', {'severity.WARN.max_age_sec.healed': 3600}, 60)):
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(**rules(retention)) as fm:
                    self.assert_rules_valid(fm)
                    policy = fm.wait_line(POLICY_LINE)
                    self.assertIsNotNone(policy, fm.output()[-3000:])
                    self.assertIn(f'sweep: every {interval} s', policy.group(1))
                    if interval == 1:
                        self.assertIsNotNone(fm.wait_line(SWEEP_LINE), fm.output()[-3000:])

    def test_invalid_values_degrade(self):
        """Each invalid value degrades with the own fault naming the key."""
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

    def test_degrade_deletes_nothing_by_age(self):
        """A valid max age beside an invalid value: no sweep and no age deletion."""
        retention = {'defaults': {'max_age_sec': {'active': AGE_SEC}}, 'sweep_interval_sec': 0}
        with self.fm_run(params_file=self.write_params(retention)) as fm:
            self.assertIsNotNone(fm.wait_line(r'Invalid rosbag retention configuration'),
                                 fm.output()[-3000:])
            path = self.record(fm, 'DEGRADED', 0.25)
            failed = self.last_failed_ns('DEGRADED')
            # Another code moves the clock: a report of DEGRADED would restart its age.
            self.fm_clock_past(fm, 'CLOCK', expired_at(failed) + 2 * NS_PER_SEC)
            self.assertEqual(self.last_failed_ns('DEGRADED'), failed)
            self.assertEqual(self.row_paths('DEGRADED'), [path])
            self.assertTrue(os.path.isdir(path), f'{path} is gone')
            self.assertEqual(fm.count_lines(SWEEP_LINE), 0, fm.output()[-3000:])

    def test_shifted_key_exits(self):
        """A deeper key that is not max_age_sec.<status> keeps its hard rejection."""
        for name, (retention, key) in SHIFTED_CASES.items():
            with self.subTest(name):
                self.new_scratch()
                fm = FaultManager(base_params(self.db, self.storage),
                                  params_file=self.write_params(retention))
                try:
                    self.assertEqual(fm.wait_exit(), 1, fm.output()[-3000:])
                finally:
                    fm.kill()
                output = fm.output()
                self.assertIn('too many key segments', output)
                self.assertIn(key, output)
                self.assertNotIn('FaultManager node started', output)
