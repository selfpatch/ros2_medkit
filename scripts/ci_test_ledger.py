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
"""Test ledger: which tests flake, which are slow, and how long each CI job takes.

Every test job uploads a ``ctest-junit-<job>`` artifact: one ``ctest.junit`` per
package, written by ``ctest --output-junit``, with each test's result and duration.
This script reads those artifacts and the job timings of the CI and Quality runs
in a window, and writes:

- ``tests.csv``: one row per test result (run, job, package, test, status, seconds)
- ``jobs.csv``: one row per job (run, job, conclusion, minutes)
- ``ledger.md``: the report

A failure is counted as a flake when the same test in the same job passed on the
same git tree (the tree, not the commit: a rebase with no change in content keeps
it). A failure with no pass on its tree may be a real bug and is listed apart.
A pull request run tests the PR merged into main, so two runs of one PR tree can
test different code when main moved in between; a re-run of the same run tests
the same code.

Artifacts are kept 14 days, so the ledger has to run at least that often; the
workflow runs it weekly. ``--from-csv`` builds the report again from saved CSVs,
for example several weeks put together.

Needs ``gh`` with a token that can read Actions (GH_TOKEN in a workflow).
"""

import argparse
import csv
import datetime
import io
import json
import os
import statistics
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile

ARTIFACT_PREFIX = 'ctest-junit-'
TEST_FIELDS = ['created', 'workflow', 'run_id', 'event', 'tree', 'job', 'package', 'test',
               'status', 'seconds']
JOB_FIELDS = ['created', 'workflow', 'run_id', 'event', 'tree', 'job', 'conclusion', 'minutes']
DEFAULT_WORKFLOWS = ['ci.yml', 'quality.yml']


def parse_junit(data):
    """Return (test, status, seconds) for each testcase of one ctest.junit.

    status is 'pass', 'fail' or 'skip'. ctest writes status="run" for a pass,
    "fail" for a failure or a timeout, and "notrun"/"disabled" for a test it did
    not run.
    """
    root = ET.fromstring(data)
    results = []
    for case in root.iter('testcase'):
        raw = case.get('status', '')
        if raw == 'run' and case.find('failure') is None:
            status = 'pass'
        elif raw in ('fail', 'run'):
            status = 'fail'
        else:
            status = 'skip'
        try:
            seconds = float(case.get('time', '0'))
        except ValueError:
            seconds = 0.0
        results.append((case.get('name', ''), status, round(seconds, 2)))
    return results


def rows_from_artifact_zip(blob, meta, job):
    """Rows for every ctest.junit in one artifact zip.

    The artifact keeps the path under build/, so each file is <package>/test_results/ctest.junit.
    """
    rows = []
    with zipfile.ZipFile(io.BytesIO(blob)) as archive:
        for name in archive.namelist():
            if not name.endswith('test_results/ctest.junit'):
                continue
            package = name.split('/')[0]
            try:
                cases = parse_junit(archive.read(name))
            except ET.ParseError as error:
                print(f'warning: {job}: {name} is not valid JUnit ({error})', file=sys.stderr)
                continue
            for test, status, seconds in cases:
                rows.append(dict(meta, job=job, package=package, test=test, status=status,
                                 seconds=seconds))
    return rows


def _minutes(start, end):
    if not start or not end:
        return ''
    fmt = '%Y-%m-%dT%H:%M:%SZ'
    try:
        delta = datetime.datetime.strptime(end, fmt) - datetime.datetime.strptime(start, fmt)
    except ValueError:
        return ''
    return round(delta.total_seconds() / 60, 1)


def gh_json(path):
    out = subprocess.run(['gh', 'api', '--paginate', '--slurp', path], check=True,
                         capture_output=True, text=True).stdout
    return json.loads(out)


def gh_bytes(path):
    return subprocess.run(['gh', 'api', path], check=True, capture_output=True).stdout


def collect(repo, workflows, since):
    """Fetch the test and job rows of every completed run created on or after since."""
    test_rows, job_rows = [], []
    for workflow in workflows:
        pages = gh_json(f'repos/{repo}/actions/workflows/{workflow}/runs'
                        f'?status=completed&created=>={since}&per_page=100')
        runs = [run for page in pages for run in page.get('workflow_runs', [])]
        print(f'{workflow}: {len(runs)} runs since {since}', file=sys.stderr)
        for run in runs:
            meta = {
                'created': run['created_at'][:10],
                'workflow': workflow,
                'run_id': run['id'],
                'event': run['event'],
                'tree': (run.get('head_commit') or {}).get('tree_id', run['head_sha']),
            }
            jobs = gh_json(f'repos/{repo}/actions/runs/{run["id"]}/jobs?filter=all&per_page=100')
            for job in (j for page in jobs for j in page.get('jobs', [])):
                if job.get('conclusion') in (None, 'skipped'):
                    continue
                job_rows.append(dict(meta, job=job['name'], conclusion=job['conclusion'],
                                     minutes=_minutes(job.get('started_at'),
                                                      job.get('completed_at'))))
            artifacts = gh_json(f'repos/{repo}/actions/runs/{run["id"]}/artifacts?per_page=100')
            for art in (a for page in artifacts for a in page.get('artifacts', [])):
                if not art['name'].startswith(ARTIFACT_PREFIX) or art.get('expired'):
                    continue
                blob = gh_bytes(f'repos/{repo}/actions/artifacts/{art["id"]}/zip')
                test_rows.extend(rows_from_artifact_zip(
                    blob, meta, art['name'][len(ARTIFACT_PREFIX):]))
    return test_rows, job_rows


def _p(values, q):
    """Nearest-rank percentile; enough for a report, and defined for one value."""
    ordered = sorted(values)
    return ordered[max(0, min(len(ordered) - 1, round(q * (len(ordered) - 1))))]


def report(test_rows, job_rows, *, top=25):
    """Return the ledger as markdown."""
    lines = []
    dates = sorted({r['created'] for r in test_rows} | {r['created'] for r in job_rows})
    span = f'{dates[0]} to {dates[-1]}' if dates else 'no runs'
    lines += ['# Test ledger', '', f'Runs created {span}. '
              f'{len({r["run_id"] for r in job_rows})} runs, {len(job_rows)} jobs, '
              f'{len(test_rows)} test results.', '']

    # Jobs: how long, how often red.
    by_job = {}
    for r in job_rows:
        by_job.setdefault((r['workflow'], r['job']), []).append(r)
    lines += ['## Jobs', '',
              '| Workflow | Job | Attempts | Not green | Median min | p90 min | Max min |',
              '|---|---|---|---|---|---|---|']
    order = sorted(by_job.items(), key=lambda kv: -statistics.median(
        [float(r['minutes']) for r in kv[1] if r['minutes'] != ''] or [0]))
    for (workflow, job), rows in order:
        mins = [float(r['minutes']) for r in rows if r['minutes'] != '']
        red = sum(1 for r in rows if r['conclusion'] not in ('success',))
        if mins:
            median, p90 = statistics.median(mins), _p(mins, 0.9)
            lines.append(f'| {workflow} | {job} | {len(rows)} | {red} | '
                         f'{median:.1f} | {p90:.1f} | {max(mins):.1f} |')
        else:
            lines.append(f'| {workflow} | {job} | {len(rows)} | {red} | - | - | - |')
    lines.append('')

    # Tests: flaky = failed and passed on the same tree in the same job.
    per_test = {}
    for r in test_rows:
        key = (r['job'], r['package'], r['test'])
        per_test.setdefault(key, []).append(r)
    flaky, failing, slow = [], [], []
    for key, rows in per_test.items():
        trees = {}
        for r in rows:
            trees.setdefault(r['tree'], set()).add(r['status'])
        flaky_trees = sum(1 for s in trees.values() if {'pass', 'fail'} <= s)
        fail_only = sum(1 for s in trees.values() if 'fail' in s and 'pass' not in s)
        fails = sum(1 for r in rows if r['status'] == 'fail')
        ran = sum(1 for r in rows if r['status'] != 'skip')
        if flaky_trees:
            flaky.append((flaky_trees, fails, ran, key))
        if fail_only:
            failing.append((fail_only, fails, ran, key))
        secs = [float(r['seconds']) for r in rows if r['status'] != 'skip']
        if secs:
            slow.append((_p(secs, 0.9), statistics.median(secs), max(secs), ran, key))

    lines += ['## Flaky tests', '', 'Failed and passed on the same tree in the same job.', '',
              '| Job | Package | Test | Flaky trees | Fails | Runs |', '|---|---|---|---|---|---|']
    for trees, fails, ran, (job, pkg, test) in sorted(flaky, key=lambda x: (-x[0], -x[1]))[:top]:
        lines.append(f'| {job} | {pkg} | {test} | {trees} | {fails} | {ran} |')
    if not flaky:
        lines.append('| - | - | - | 0 | 0 | 0 |')
    lines.append('')

    lines += ['## Failures with no pass on the same tree', '',
              'A real bug of the change or a flake seen once. '
              'Read the run before calling it a flake.', '',
              '| Job | Package | Test | Trees | Fails | Runs |', '|---|---|---|---|---|---|']
    for trees, fails, ran, (job, pkg, test) in sorted(failing, key=lambda x: (-x[0], -x[1]))[:top]:
        lines.append(f'| {job} | {pkg} | {test} | {trees} | {fails} | {ran} |')
    if not failing:
        lines.append('| - | - | - | 0 | 0 | 0 |')
    lines.append('')

    lines += ['## Slowest tests', '', 'By p90 duration over the runs in the window.', '',
              '| Job | Package | Test | p90 s | Median s | Max s | Runs |',
              '|---|---|---|---|---|---|---|']
    for p90, med, mx, ran, (job, pkg, test) in sorted(slow, key=lambda x: -x[0])[:top]:
        lines.append(f'| {job} | {pkg} | {test} | {p90:.1f} | {med:.1f} | {mx:.1f} | {ran} |')
    lines.append('')
    return '\n'.join(lines)


def write_csv(path, fields, rows):
    with open(path, 'w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def read_csv(paths):
    rows, seen = [], set()
    for path in paths:
        with open(path, newline='') as handle:
            for row in csv.DictReader(handle):
                key = tuple(row.values())
                if key not in seen:  # overlapping windows list a run twice
                    seen.add(key)
                    rows.append(row)
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--repo',
                        default=os.environ.get('GITHUB_REPOSITORY', 'selfpatch/ros2_medkit'))
    parser.add_argument('--days', type=int, default=8,
                        help='window: runs created in the last DAYS days (default 8)')
    parser.add_argument('--workflow', action='append',
                        help='workflow file to read; repeat for several '
                             '(default: ci.yml, quality.yml)')
    parser.add_argument('--out', default='.', help='directory for ledger.md, tests.csv, jobs.csv')
    parser.add_argument('--from-csv', nargs=2, action='append', metavar=('TESTS', 'JOBS'),
                        help='report from saved CSVs instead of fetching; repeat to merge')
    parser.add_argument('--top', type=int, default=25, help='rows per test table (default 25)')
    args = parser.parse_args(argv)

    if args.from_csv:
        test_rows = read_csv([t for t, _ in args.from_csv])
        job_rows = read_csv([j for _, j in args.from_csv])
    else:
        since = (datetime.date.today() - datetime.timedelta(days=args.days)).isoformat()
        test_rows, job_rows = collect(args.repo, args.workflow or DEFAULT_WORKFLOWS, since)

    os.makedirs(args.out, exist_ok=True)
    write_csv(os.path.join(args.out, 'tests.csv'), TEST_FIELDS, test_rows)
    write_csv(os.path.join(args.out, 'jobs.csv'), JOB_FIELDS, job_rows)
    text = report(test_rows, job_rows, top=args.top)
    with open(os.path.join(args.out, 'ledger.md'), 'w') as handle:
        handle.write(text)
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
