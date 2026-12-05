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

"""Runs in the box. Stops a topic of the virtual UGV and times the stale fault on CLOCK_MONOTONIC.

The wall clock can step while the fault is awaited, so neither end of the
interval is read from it. Writes {"t0", "t1", "last_absent", "first_seen"} (monotonic
seconds) to --out: the patch went in at t0, the publisher had consumed it at t1,
the fault was not CONFIRMED at a request sent at last_absent and was CONFIRMED in
the response read at first_seen.
"""
import argparse
import json
import os
import time
import urllib.request


def confirmed(url, code):
    with urllib.request.urlopen(url, timeout=5) as r:
        body = json.loads(r.read())
    return any(
        f.get('fault_code') == code and f.get('status') == 'CONFIRMED'
        for f in body.get('items', []))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ctl-dir', required=True)
    p.add_argument('--patch', required=True)
    p.add_argument('--component', required=True)
    p.add_argument('--code', required=True)
    p.add_argument('--deadline-s', type=float, default=60)
    p.add_argument('--poll-s', type=float, default=0.25)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    url = f'http://localhost:8080/api/v1/components/{a.component}/faults?status=all'
    res = {}
    tmp = os.path.join(a.ctl_dir, f'.tmp{os.getpid()}')
    with open(tmp, 'w') as f:
        f.write(a.patch)
    res['t0'] = time.monotonic()
    os.replace(tmp, os.path.join(a.ctl_dir, f'{time.time_ns()}.json'))
    end = res['t0'] + a.deadline_s
    while any(n.endswith(('.json', '.claimed')) for n in os.listdir(a.ctl_dir)):
        if time.monotonic() > end:
            break
        time.sleep(0.002)
    res['t1'] = time.monotonic()
    while time.monotonic() < end:
        sent = time.monotonic()
        if confirmed(url, a.code):
            res['first_seen'] = time.monotonic()
            break
        res['last_absent'] = sent
        time.sleep(a.poll_s)
    with open(a.out + '.tmp', 'w') as f:
        json.dump(res, f)
    os.replace(a.out + '.tmp', a.out)


main()
