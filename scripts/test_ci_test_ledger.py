#!/usr/bin/env python3
# Copyright 2026 ahmedsleem109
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
"""Tests of ci_test_ledger.py on JUnit files written by a real ctest run."""

import csv
import io
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ci_test_ledger  # noqa: E402

CMAKE_PROJECT = """
cmake_minimum_required(VERSION 3.16)
project(ledger_probe NONE)
enable_testing()
add_test(NAME passes COMMAND sh -c "exit 0")
add_test(NAME fails COMMAND sh -c "exit 3")
add_test(NAME times_out COMMAND sh -c "sleep 5")
set_tests_properties(times_out PROPERTIES TIMEOUT 1)
add_test(NAME disabled COMMAND sh -c "exit 0")
set_tests_properties(disabled PROPERTIES DISABLED TRUE)
"""


def real_ctest_junit():
    """ctest.junit from running the probe project, as the CI jobs write it."""
    work = pathlib.Path(tempfile.mkdtemp())
    try:
        (work / 'src').mkdir()
        (work / 'src' / 'CMakeLists.txt').write_text(CMAKE_PROJECT)
        build = work / 'build'
        subprocess.run(['cmake', '-S', str(work / 'src'), '-B', str(build)], check=True,
                       capture_output=True)
        subprocess.run(['ctest', '--output-junit', 'test_results/ctest.junit'], cwd=build,
                       check=False, capture_output=True)
        return (build / 'test_results' / 'ctest.junit').read_bytes()
    finally:
        shutil.rmtree(work)


def write_files(root, files):
    for name, data in files.items():
        path = pathlib.Path(root, name)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)


def csv_zip(tests, jobs):
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, 'w') as archive:
        for name, fields, rows in (('tests.csv', ci_test_ledger.TEST_FIELDS, tests),
                                   ('jobs.csv', ci_test_ledger.JOB_FIELDS, jobs)):
            text = io.StringIO()
            writer = csv.DictWriter(text, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
            archive.writestr(name, text.getvalue())
    return buffer.getvalue()


META = {'created': '2026-12-07', 'workflow': 'ci.yml', 'run_id': 1, 'run_attempt': '1',
        'event': 'pull_request', 'tree': 't1'}


@unittest.skipUnless(shutil.which('ctest') and shutil.which('cmake'), 'needs cmake and ctest')
class ParseRealCtestOutput(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.junit = real_ctest_junit()

    def test_each_outcome_maps_to_pass_fail_or_skip(self):
        got = {name: status for name, status, _ in ci_test_ledger.parse_junit(self.junit)}
        self.assertEqual(got, {'passes': 'pass', 'fails': 'fail', 'times_out': 'fail',
                               'disabled': 'skip'})

    def test_a_timed_out_test_keeps_its_duration(self):
        seconds = {name: s for name, _, s in ci_test_ledger.parse_junit(self.junit)}
        self.assertGreaterEqual(seconds['times_out'], 0.9)

    def test_the_package_and_job_come_from_the_artifact_path(self):
        with tempfile.TemporaryDirectory() as root:
            write_files(root, {
                'ctest-junit-build-and-test-humble-a1/ros2_medkit_gateway/test_results/'
                'ctest.junit': self.junit,
                'ctest-junit-build-and-test-humble-a1/ros2_medkit_gateway/test_results/'
                'ros2_medkit_gateway/other.xml': b'<x/>',
                # Another attempt's artifact: its rows belong to that attempt.
                'ctest-junit-build-and-test-humble-a2/ros2_medkit_gateway/test_results/'
                'ctest.junit': self.junit,
            })
            rows = ci_test_ledger.rows_from_junit_dir(root, META)
        self.assertEqual({r['package'] for r in rows}, {'ros2_medkit_gateway'})
        self.assertEqual(len(rows), 4)
        self.assertTrue(all(r['job'] == 'build-and-test-humble' for r in rows))


def row(tree, status, seconds=1.0, test='t', job='j', run_id=1, run_attempt='1'):
    return dict(META, tree=tree, job=job, package='p', test=test, status=status,
                seconds=seconds, run_id=run_id, run_attempt=run_attempt)


def api_job(name, started, conclusion='success', job_id=7):
    return {'id': job_id, 'name': name, 'conclusion': conclusion, 'started_at': started,
            'completed_at': '2026-12-07T11:00:00Z'}


def section(text, title):
    start = text.index(f'## {title}')
    end = text.find('\n## ', start + 1)
    return text[start:end if end != -1 else len(text)]


class Report(unittest.TestCase):

    def test_a_fail_and_a_pass_on_one_tree_is_a_flake(self):
        text = ci_test_ledger.report([row('t1', 'fail'), row('t1', 'pass')], [])
        self.assertIn('| j | p | t | 1 | 1 | 2 |', section(text, 'Flaky tests'))
        self.assertNotIn('| j | p | t |', section(text, 'Failures with no pass'))

    def test_a_fail_and_a_pass_on_different_trees_is_not_a_flake(self):
        # The change between the trees may have fixed the test.
        text = ci_test_ledger.report([row('t1', 'fail'), row('t2', 'pass')], [])
        self.assertNotIn('| j | p | t |', section(text, 'Flaky tests'))
        self.assertIn('| j | p | t | 1 | 1 | 2 |', section(text, 'Failures with no pass'))

    def test_the_same_test_in_two_jobs_is_two_entries(self):
        rows = [row('t1', 'fail', job='humble'), row('t1', 'pass', job='jazzy')]
        text = ci_test_ledger.report(rows, [])
        self.assertNotIn('| humble | p | t |', section(text, 'Flaky tests'))

    def test_slowest_tests_rank_by_p90(self):
        rows = [row('t1', 'pass', s, test='fast') for s in (1, 1, 1)]
        rows += [row('t1', 'pass', s, test='slow') for s in (1, 1, 50)]
        slow = section(ci_test_ledger.report(rows, []), 'Slowest tests')
        self.assertLess(slow.index('| slow |'), slow.index('| fast |'))

    def test_jobs_report_minutes_and_reds(self):
        jobs = [dict(META, job='coverage (integration)', conclusion=c, minutes=m)
                for c, m in (('success', 54.0), ('failure', 58.0), ('success', 63.0))]
        text = section(ci_test_ledger.report([], jobs), 'Jobs')
        self.assertIn('| ci.yml | coverage (integration) | 3 | 1 | 58.0 | 63.0 | 63.0 |', text)

    def test_merged_csvs_count_an_overlapping_run_once(self):
        with tempfile.TemporaryDirectory() as out:
            first = os.path.join(out, 'a.csv')
            second = os.path.join(out, 'b.csv')
            ci_test_ledger.write_csv(first, ci_test_ledger.TEST_FIELDS, [row('t1', 'pass')])
            ci_test_ledger.write_csv(second, ci_test_ledger.TEST_FIELDS,
                                     [row('t1', 'pass'), row('t1', 'fail', run_attempt='2')])
            merged = ci_test_ledger.read_csv([first, second], ci_test_ledger.TEST_KEY)
        self.assertEqual(len(merged), 2)

    def test_two_runs_with_the_same_result_and_time_are_two_rows(self):
        # The whole row is not the key: two runs can give the same test the same
        # result in the same second.
        rows = [row('t1', 'pass', run_id=1), row('t1', 'pass', run_id=2)]
        self.assertEqual(len(ci_test_ledger.dedup(rows, ci_test_ledger.TEST_KEY)), 2)


class AttemptJobs(unittest.TestCase):
    ATTEMPT_START = '2026-12-07T10:00:00Z'

    def names(self, jobs):
        rows = ci_test_ledger.job_rows_of_attempt(jobs, META, self.ATTEMPT_START)
        return [r['job'] for r in rows]

    def test_a_job_carried_over_from_an_earlier_attempt_is_left_out(self):
        jobs = [api_job('ran again', '2026-12-07T10:01:00Z'),
                api_job('carried over', '2026-12-07T09:00:00Z')]
        self.assertEqual(self.names(jobs), ['ran again'])

    def test_cancelled_skipped_and_running_jobs_are_left_out(self):
        start = '2026-12-07T10:01:00Z'
        jobs = [api_job('cancelled', start, 'cancelled'), api_job('skipped', start, 'skipped'),
                api_job('running', start, None), api_job('failed', start, 'failure')]
        self.assertEqual(self.names(jobs), ['failed'])

    def test_a_job_past_its_timeout_is_kept_as_timed_out(self):
        start = '2026-12-07T10:01:00Z'
        jobs = [api_job('timeout', start, 'cancelled', job_id=1),
                api_job('fail-fast sibling', start, 'cancelled', job_id=2)]
        rows = ci_test_ledger.job_rows_of_attempt(jobs, META, self.ATTEMPT_START,
                                                  lambda job: job['id'] == 1)
        self.assertEqual([(r['job'], r['conclusion']) for r in rows],
                         [('timeout', 'timed_out')])

    def test_a_job_row_keeps_its_id_and_minutes(self):
        (job,) = ci_test_ledger.job_rows_of_attempt(
            [api_job('j', '2026-12-07T10:30:00Z', job_id=99)], META, self.ATTEMPT_START)
        self.assertEqual((job['job_id'], job['minutes']), (99, 30.0))

    def test_the_same_job_start_from_two_files_is_one_row(self):
        rows = ci_test_ledger.job_rows_of_attempt(
            [api_job('j', '2026-12-07T10:30:00Z', job_id=1)], META, self.ATTEMPT_START)
        copy = dict(rows[0], job_id=2)  # filter=all lists a carried-over job again
        self.assertEqual(len(ci_test_ledger.dedup(rows + [copy], ci_test_ledger.JOB_KEY)), 1)


class Artifacts(unittest.TestCase):

    def test_the_job_name_comes_from_the_artifact_of_this_attempt_only(self):
        name = 'ctest-junit-sanitizer-asan-0-a2'
        self.assertEqual(ci_test_ledger.job_from_artifact(name, '2'), 'sanitizer-asan-0')
        self.assertIsNone(ci_test_ledger.job_from_artifact(name, '1'))
        self.assertIsNone(ci_test_ledger.job_from_artifact('coverage-tracefile-1', '1'))

    def test_rows_round_trip_through_an_artifact_zip(self):
        tests = [row('t1', 'pass')]
        jobs = ci_test_ledger.job_rows_of_attempt(
            [api_job('j', '2026-12-07T10:30:00Z')], META, AttemptJobs.ATTEMPT_START)
        got_tests, got_jobs = ci_test_ledger.rows_from_csv_zip(csv_zip(tests, jobs))
        self.assertEqual((got_tests[0]['test'], got_jobs[0]['job_id']), ('t', '7'))

    def test_listing_stops_at_the_first_page_older_than_the_window(self):
        class FakeApi:
            calls = []

            def json(self, path):
                self.calls.append(path)
                page = int(path.rsplit('=', 1)[1])
                day = 10 - page  # newest first: page 1 is day 9, page 2 is day 8, ...
                return {'artifacts': [{'id': i, 'created_at': f'2026-12-0{day}T00:00:00Z'}
                                      for i in range(100)]}

        api = FakeApi()
        found = ci_test_ledger.artifacts_since(api, 'test-ledger-rows', '2026-12-08T00:00:00Z')
        self.assertEqual(len(found), 200)
        self.assertEqual(len(api.calls), 3)


if __name__ == '__main__':
    unittest.main()
