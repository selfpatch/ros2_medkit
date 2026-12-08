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

Three steps, so the GitHub API is called a few times per run, not once per artifact:

1. ``rows``, as the last job of every CI and Quality run (``needs`` every job,
   skipped when the run is cancelled). It reads the ``ctest-junit-<job>-a<attempt>``
   artifacts of its own run attempt, which ``actions/download-artifact`` fetches
   without a REST call, plus two REST calls for the attempt and its jobs. It writes
   ``tests.csv`` (one row per test result) and ``jobs.csv`` (one row per job) into a
   ``test-ledger-rows`` artifact. A cancelled job costs one more call, to tell
   a timeout (kept) from a cancel (left out).
2. ``daily``, from ``test-ledger.yml`` once a day: lists the ``test-ledger-rows``
   artifacts of the last ``--hours`` (one REST call per 100) and downloads each (one
   call each), merges them into a ``test-ledger-day`` artifact kept 90 days, then
   downloads the day artifacts of the last ``--days`` and writes ``ledger.md``.
   About 80 runs a day give about 90 calls, under a tenth of GITHUB_TOKEN's 1000
   an hour; the report ends with the count.
3. ``report --from-csv``: the same report from saved CSVs, for example several
   day artifacts put together by hand.

A failure is counted as a flake when the same test in the same job passed on the
same git tree (the tree, not the commit: a rebase with no change in content keeps
it). A failure with no pass on its tree may be a real bug and is listed apart.
A pull request run tests the PR merged into main, so two runs of one PR tree can
test different code when main moved in between; a re-run of the same run tests
the same code. A re-run attempt is its own set of rows: only the jobs that ran
again in it, so a job carried over from the earlier attempt is not counted twice.
Cancelled jobs are left out: they say nothing about the test or its time. A job
past its timeout-minutes, which GitHub also calls cancelled, is kept as
'timed_out': that is the slowest job there is.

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
ROWS_ARTIFACT = 'test-ledger-rows'
DAY_ARTIFACT = 'test-ledger-day'
TEST_FIELDS = ['created', 'workflow', 'run_id', 'run_attempt', 'event', 'tree', 'job', 'package',
               'test', 'status', 'seconds']
JOB_FIELDS = ['created', 'workflow', 'run_id', 'run_attempt', 'event', 'tree', 'job', 'job_id',
              'started_at', 'conclusion', 'minutes']
# What makes a row the same row when files overlap. A test result is one test of
# one package in one job of one run attempt (an artifact holds exactly that set).
# A job is one start of one job name in one run: GitHub gives a job carried over
# into a re-run attempt a new id but keeps its start time.
TEST_KEY = ('workflow', 'run_id', 'run_attempt', 'job', 'package', 'test')
JOB_KEY = ('workflow', 'run_id', 'job', 'started_at')
TIME_FORMAT = '%Y-%m-%dT%H:%M:%SZ'


class Api:
    """gh api, counting the calls, so the report can say what the ledger cost."""

    def __init__(self, repo):
        self.repo = repo
        self.calls = 0

    def json(self, path):
        self.calls += 1
        out = subprocess.run(['gh', 'api', f'repos/{self.repo}/{path}'], check=True,
                             capture_output=True, text=True).stdout
        return json.loads(out)

    def blob(self, path):
        self.calls += 1
        return subprocess.run(['gh', 'api', f'repos/{self.repo}/{path}'], check=True,
                              capture_output=True).stdout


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


def job_from_artifact(name, attempt):
    """'ctest-junit-build-and-test-humble-a2' -> 'build-and-test-humble' for attempt 2."""
    suffix = f'-a{attempt}'
    if not name.startswith(ARTIFACT_PREFIX) or not name.endswith(suffix):
        return None
    return name[len(ARTIFACT_PREFIX):-len(suffix)]


def rows_from_junit_dir(directory, meta):
    """Test rows from the ctest-junit-* artifacts of one attempt, downloaded into directory.

    download-artifact puts each artifact in a folder of its name, and each artifact
    keeps the path under build/: <artifact>/<package>/test_results/ctest.junit.
    Artifacts of another attempt are skipped.
    """
    rows = []
    for artifact in sorted(os.listdir(directory)):
        job = job_from_artifact(artifact, meta['run_attempt'])
        if job is None:
            continue
        root = os.path.join(directory, artifact)
        for package in sorted(os.listdir(root)):
            path = os.path.join(root, package, 'test_results', 'ctest.junit')
            if not os.path.isfile(path):
                continue
            try:
                with open(path, 'rb') as handle:
                    cases = parse_junit(handle.read())
            except ET.ParseError as error:
                print(f'warning: {job}: {path} is not valid JUnit ({error})', file=sys.stderr)
                continue
            for test, status, seconds in cases:
                rows.append(dict(meta, job=job, package=package, test=test, status=status,
                                 seconds=seconds))
    return rows


def _time(text):
    try:
        return datetime.datetime.strptime(text or '', TIME_FORMAT)
    except ValueError:
        return None


def _minutes(start, end):
    start, end = _time(start), _time(end)
    if start is None or end is None:
        return ''
    return round((end - start).total_seconds() / 60, 1)


TIMEOUT_ANNOTATION = 'exceeded the maximum execution time'


def job_rows_of_attempt(jobs, meta, attempt_started, timed_out=lambda job: False):
    """One row per job that ran and finished in this attempt.

    Left out: jobs still running (the rows job itself), skipped jobs, the copies
    of jobs carried over from an earlier attempt (they start before this attempt
    did), and cancelled jobs, such as a matrix sibling stopped by fail-fast.
    GitHub also reports a job past its timeout-minutes as cancelled; timed_out(job)
    tells those apart, and they are kept with the conclusion 'timed_out'.
    """
    started = _time(attempt_started)
    rows = []
    for job in jobs:
        conclusion = job.get('conclusion')
        if conclusion in (None, 'skipped'):
            continue
        job_start = _time(job.get('started_at'))
        if started and job_start and job_start < started:
            continue
        if conclusion == 'cancelled':
            if not timed_out(job):
                continue
            conclusion = 'timed_out'
        rows.append(dict(meta, job=job['name'], job_id=job['id'],
                         started_at=job.get('started_at', ''), conclusion=conclusion,
                         minutes=_minutes(job.get('started_at'), job.get('completed_at'))))
    return rows


def collect_rows(api, run_id, attempt, workflow, junit_dir):
    """Rows of one run attempt: two REST calls and one per cancelled job.

    The JUnit files are already on disk.
    """
    run = api.json(f'actions/runs/{run_id}/attempts/{attempt}')
    meta = {
        'created': run['created_at'][:10],
        'workflow': workflow,
        'run_id': run_id,
        'run_attempt': attempt,
        'event': run['event'],
        'tree': (run.get('head_commit') or {}).get('tree_id', run['head_sha']),
    }
    jobs = api.json(f'actions/runs/{run_id}/attempts/{attempt}/jobs?per_page=100')
    if jobs.get('total_count', 0) > len(jobs.get('jobs', [])):
        print('warning: more than 100 jobs, the rest are not in the ledger', file=sys.stderr)

    def timed_out(job):  # one call, for a cancelled job only
        notes = api.json(f'check-runs/{job["id"]}/annotations')
        return any(TIMEOUT_ANNOTATION in note.get('message', '') for note in notes)

    job_rows = job_rows_of_attempt(jobs.get('jobs', []), meta, run.get('run_started_at'),
                                   timed_out)
    test_rows = rows_from_junit_dir(junit_dir, meta) if os.path.isdir(junit_dir) else []
    return test_rows, job_rows


def artifacts_since(api, name, since):
    """Unexpired artifacts called name, created at or after since."""
    found, page = [], 1
    while True:
        listing = api.json(f'actions/artifacts?name={name}&per_page=100&page={page}')
        batch = listing.get('artifacts', [])
        for art in batch:
            if art['created_at'] >= since and not art.get('expired'):
                found.append(art)
        # Newest first, but only roughly (artifacts of one run interleave), so
        # stop at a page that is older than the window as a whole.
        if len(batch) < 100 or all(art['created_at'] < since for art in batch):
            return found
        page += 1


def rows_from_csv_zip(blob):
    """(test rows, job rows) from an artifact zip holding tests.csv and jobs.csv."""
    tests, jobs = [], []
    with zipfile.ZipFile(io.BytesIO(blob)) as archive:
        names = archive.namelist()
        for name, target in (('tests.csv', tests), ('jobs.csv', jobs)):
            if name in names:
                text = archive.read(name).decode()
                target.extend(csv.DictReader(io.StringIO(text)))
    return tests, jobs


def download_rows(api, name, since):
    tests, jobs = [], []
    for art in artifacts_since(api, name, since):
        more_tests, more_jobs = rows_from_csv_zip(api.blob(f'actions/artifacts/{art["id"]}/zip'))
        tests += more_tests
        jobs += more_jobs
    return tests, jobs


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
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def dedup(rows, key):
    """Keep the first row of each key: overlapping windows list a run twice."""
    out, seen = [], set()
    for row in rows:
        k = tuple(str(row.get(field, '')) for field in key)
        if k not in seen:
            seen.add(k)
            out.append(row)
    return out


def read_csv(paths, key):
    rows = []
    for path in paths:
        with open(path, newline='') as handle:
            rows.extend(csv.DictReader(handle))
    return dedup(rows, key)


def write_all(out, test_rows, job_rows, text=None):
    os.makedirs(out, exist_ok=True)
    write_csv(os.path.join(out, 'tests.csv'), TEST_FIELDS, test_rows)
    write_csv(os.path.join(out, 'jobs.csv'), JOB_FIELDS, job_rows)
    if text is not None:
        with open(os.path.join(out, 'ledger.md'), 'w') as handle:
            handle.write(text)


def _since(**delta):
    moment = datetime.datetime.now(datetime.timezone.utc) - datetime.timedelta(**delta)
    return moment.strftime(TIME_FORMAT)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--repo',
                        default=os.environ.get('GITHUB_REPOSITORY', 'selfpatch/ros2_medkit'))
    commands = parser.add_subparsers(dest='command', required=True)

    rows = commands.add_parser('rows', help='rows of this run attempt (step 1)')
    rows.add_argument('--workflow', required=True, help='workflow file, e.g. ci.yml')
    rows.add_argument('--junit-dir', required=True,
                      help='where download-artifact put the ctest-junit-* artifacts')
    rows.add_argument('--run-id', default=os.environ.get('GITHUB_RUN_ID'))
    rows.add_argument('--run-attempt', default=os.environ.get('GITHUB_RUN_ATTEMPT', '1'))
    rows.add_argument('--out', default='rows')

    daily = commands.add_parser('daily', help='merge the day, report the window (step 2)')
    daily.add_argument('--hours', type=int, default=26,
                       help='rows artifacts of the last HOURS hours (default 26: a day and '
                            'some overlap; the overlap is removed)')
    daily.add_argument('--days', type=int, default=8,
                       help='report over the day artifacts of the last DAYS days (default 8)')
    daily.add_argument('--day-out', default='day')
    daily.add_argument('--out', default='ledger')
    daily.add_argument('--top', type=int, default=25)

    rep = commands.add_parser('report', help='report from saved CSVs (step 3)')
    rep.add_argument('--from-csv', nargs=2, action='append', metavar=('TESTS', 'JOBS'),
                     required=True, help='repeat to merge')
    rep.add_argument('--out', default='ledger')
    rep.add_argument('--top', type=int, default=25)
    args = parser.parse_args(argv)

    if args.command == 'rows':
        api = Api(args.repo)
        test_rows, job_rows = collect_rows(api, args.run_id, args.run_attempt, args.workflow,
                                           args.junit_dir)
        write_all(args.out, test_rows, job_rows)
        print(f'{len(test_rows)} test rows, {len(job_rows)} job rows, '
              f'{api.calls} REST calls', file=sys.stderr)
        return 0

    if args.command == 'daily':
        api = Api(args.repo)
        day_tests, day_jobs = download_rows(api, ROWS_ARTIFACT, _since(hours=args.hours))
        day_tests, day_jobs = dedup(day_tests, TEST_KEY), dedup(day_jobs, JOB_KEY)
        write_all(args.day_out, day_tests, day_jobs)
        # Today's day artifact is not uploaded yet, so it is added by hand.
        old_tests, old_jobs = download_rows(api, DAY_ARTIFACT, _since(days=args.days - 1))
        test_rows = dedup(day_tests + old_tests, TEST_KEY)
        job_rows = dedup(day_jobs + old_jobs, JOB_KEY)
        text = report(test_rows, job_rows, top=args.top)
        text += f'\nThis report cost {api.calls} REST calls.\n'
    else:
        test_rows = read_csv([t for t, _ in args.from_csv], TEST_KEY)
        job_rows = read_csv([j for _, j in args.from_csv], JOB_KEY)
        text = report(test_rows, job_rows, top=args.top)
    write_all(args.out, test_rows, job_rows, text)
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
