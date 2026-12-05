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
Run in the box: raise many flags in one message and time the confirmations.

The time runs on CLOCK_MONOTONIC until the fault manager lists every expected code CONFIRMED.
Writes {"t0", "t_all", "seen": {code: s}} to --out.
"""

import argparse
import json
import os
import time
import urllib.request


def confirmed(component):
    url = f'http://localhost:8080/api/v1/components/{component}/faults?status=all'
    with urllib.request.urlopen(url, timeout=5) as r:
        body = json.loads(r.read())
    return {f['fault_code'] for f in body.get('items', []) if f.get('status') == 'CONFIRMED'}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ctl-dir', required=True)
    p.add_argument('--patch', required=True)
    p.add_argument('--components', required=True, help='comma separated')
    p.add_argument('--codes', required=True, help='comma separated')
    p.add_argument('--deadline-s', type=float, default=30)
    p.add_argument('--poll-s', type=float, default=0.05)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    expected = set(a.codes.split(','))
    tmp = os.path.join(a.ctl_dir, f'.tmp{os.getpid()}')
    with open(tmp, 'w') as f:
        f.write(a.patch)
    res = {'t0': time.monotonic(), 'seen': {}}
    os.replace(tmp, os.path.join(a.ctl_dir, f'{time.time_ns()}.json'))
    end = res['t0'] + a.deadline_s
    while time.monotonic() < end and len(res['seen']) < len(expected):
        got = set()
        for c in a.components.split(','):
            got |= confirmed(c)
        now = time.monotonic()
        for code in expected & got:
            res['seen'].setdefault(code, round(now - res['t0'], 4))
        if len(res['seen']) < len(expected):
            time.sleep(a.poll_s)
    if len(res['seen']) == len(expected):
        res['t_all'] = max(res['seen'].values())
    res['missing'] = sorted(expected - set(res['seen']))
    with open(a.out + '.tmp', 'w') as f:
        json.dump(res, f)
    os.replace(a.out + '.tmp', a.out)


main()
