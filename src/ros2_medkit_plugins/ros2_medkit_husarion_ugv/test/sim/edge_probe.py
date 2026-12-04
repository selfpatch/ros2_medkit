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

"""Runs in the box. Shows whether the plugin reports an edge before the next report tick.

Waits for a report tick (the PASSED count of the witness code grows), puts the patch in, and
reads the plugin's report counts until the edge code has a FAILED call. A tick sends the edge
and the witness in one step, so the witness count read together with the first FAILED call
differs from the count before the patch only when the edge waited for the tick.
Writes {"before", "at_edge", "failed"} to --out.
"""
import argparse
import json
import os
import time
import urllib.request


def counts(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read())['data']


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ctl-dir', required=True)
    p.add_argument('--patch', required=True)
    p.add_argument('--component', required=True, help='the platform component')
    p.add_argument('--code', required=True, help='the code the patch raises')
    p.add_argument('--witness', required=True, help='a code that is reported at every tick')
    p.add_argument('--deadline-s', type=float, default=30)
    p.add_argument('--poll-s', type=float, default=0.01)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    url = f'http://localhost:8080/api/v1/components/{a.component}/data/fault_report_counts'
    end = time.monotonic() + a.deadline_s

    def witness(c):
        return c.get(a.witness, {}).get('passed', 0)

    first = witness(counts(url))
    while time.monotonic() < end:
        before = witness(counts(url))
        if before > first:
            break
        time.sleep(a.poll_s)
    res = {'before': before}
    tmp = os.path.join(a.ctl_dir, f'.tmp{os.getpid()}')
    with open(tmp, 'w') as f:
        f.write(a.patch)
    os.replace(tmp, os.path.join(a.ctl_dir, f'{time.time_ns()}.json'))
    while time.monotonic() < end:
        c = counts(url)
        if c.get(a.code, {}).get('failed', 0) >= 1:
            res['failed'] = c[a.code]['failed']
            res['at_edge'] = witness(c)
            break
        time.sleep(a.poll_s)
    with open(a.out + '.tmp', 'w') as f:
        json.dump(res, f)
    os.replace(a.out + '.tmp', a.out)


main()
