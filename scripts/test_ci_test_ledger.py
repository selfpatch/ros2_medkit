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


def artifact_zip(files):
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, 'w') as archive:
        for name, data in files.items():
            archive.writestr(name, data)
    return buffer.getvalue()


META = {'created': '2026-12-07', 'workflow': 'ci.yml', 'run_id': 1, 'event': 'pull_request',
        'tree': 't1'}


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

    def test_the_package_comes_from_the_artifact_path(self):
        blob = artifact_zip({
            'ros2_medkit_gateway/test_results/ctest.junit': self.junit,
            'ros2_medkit_gateway/test_results/ros2_medkit_gateway/other.xml': b'<x/>',
        })
        rows = ci_test_ledger.rows_from_artifact_zip(blob, META, 'build-and-test-humble')
        self.assertEqual({r['package'] for r in rows}, {'ros2_medkit_gateway'})
        self.assertEqual(len(rows), 4)
        self.assertTrue(all(r['job'] == 'build-and-test-humble' for r in rows))


def row(tree, status, seconds=1.0, test='t', job='j'):
    return dict(META, tree=tree, job=job, package='p', test=test, status=status,
                seconds=seconds)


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
                                     [row('t1', 'pass'), row('t1', 'fail')])
            self.assertEqual(len(ci_test_ledger.read_csv([first, second])), 2)


if __name__ == '__main__':
    unittest.main()
