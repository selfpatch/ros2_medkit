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

"""Runs in the box. Puts patches into the virtual UGV at chosen moments around the plugin's ticks.

The plugin's check tick (every 500 ms at a stale timeout of 2000 ms) is the only observer of a
source that stopped. With --event-code the probe waits for the first FAILED call of that code
after it started, which the plugin makes at a check tick, and counts time from there. Without
it the probe counts from its start. A step [offset in s, patch text, true] waits for the
offset and then for the next report tick, seen as a new PASSED request of --steady-code at the
relay, and puts the patch in right after it. The probe waits for the first driver state message
after the last patch and reads the counting relay --settle-s later: requests sent before the
message have arrived, and the next report tick (100 ms after the one before the patch) has not
come yet, which the probe records as the steady code's counts at the tick and at the read.
Writes to --out: the offsets of the patches, of the first message and of the read, the gap
between that message and the one before it, the steady counts and the relay's counts of --codes.
"""
import argparse
import json
import os
import time
import urllib.request


def get(url):
    with urllib.request.urlopen(url, timeout=5) as r:
        return json.loads(r.read())['data']


def put(ctl_dir, text):
    tmp = os.path.join(ctl_dir, f'.tmp{os.getpid()}')
    with open(tmp, 'w') as f:
        f.write(text)
    os.replace(tmp, os.path.join(ctl_dir, f'{time.time_ns()}.json'))


def read_relay(path):
    # The relay replaces its file whole, so a read is complete or fails and is repeated.
    while True:
        try:
            with open(path) as f:
                return json.load(f)['codes']
        except (OSError, ValueError):
            time.sleep(0.002)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ctl-dir', required=True)
    p.add_argument('--component', required=True, help='the platform component')
    p.add_argument('--event-code', default='',
                   help='the code whose first FAILED call is the tick; empty counts from the start')
    p.add_argument('--steady-code', required=True,
                   help='a code reported at every report tick')
    p.add_argument('--steps', required=True,
                   help='JSON list of [offset in s, patch text] or [offset, patch text, true]')
    p.add_argument('--relay', default='/tmp/relay.json')
    p.add_argument('--codes', required=True,
                   help='JSON list of the codes to read after the first message')
    p.add_argument('--settle-s', type=float, default=0.03,
                   help='the relay is read this long after the message')
    p.add_argument('--deadline-s', type=float, default=60)
    p.add_argument('--poll-s', type=float, default=0.002)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    base = f'http://localhost:8080/api/v1/components/{a.component}/data/'
    steps = json.loads(a.steps)
    end = time.monotonic() + a.deadline_s

    def failed():
        return get(base + 'fault_report_counts').get(a.event_code, {}).get('failed', 0)

    def messages():
        return get(base + 'driver_state_messages')

    def steady():
        return read_relay(a.relay).get(a.steady_code, {}).get('passed', 0)

    seen = messages()
    last_change = time.monotonic()
    if a.event_code:
        first = failed()
        while failed() <= first:
            if time.monotonic() > end:
                raise SystemExit('no tick seen')
            time.sleep(a.poll_s)
    t_event = time.monotonic()
    res = {'steps': []}
    last_step = len(steps) - 1
    for i, step in enumerate(steps):
        offset, text = step[0], step[1]
        # A wait for a moment, polled at --poll-s while the message counter is watched.
        while time.monotonic() < t_event + offset:
            n = messages()
            now = time.monotonic()
            if n != seen:
                seen = n
                last_change = now
            time.sleep(a.poll_s)
        if len(step) > 2 and step[2]:
            n0 = steady()
            while steady() == n0:
                if time.monotonic() > end:
                    raise SystemExit('no report tick seen')
                time.sleep(a.poll_s)
            res['steady_at_tick'] = steady()
        put(a.ctl_dir, text)
        res['steps'].append(time.monotonic() - t_event)
        if i == last_step:
            before = seen
    while True:
        n = messages()
        now = time.monotonic()
        if n != before:
            break
        if now > end:
            raise SystemExit('no message after the last step')
        time.sleep(a.poll_s)
    res['message'] = now - t_event
    res['gap'] = now - last_change
    t_message = now
    while time.monotonic() < t_message + a.settle_s:
        time.sleep(a.poll_s)
    res['snapshot'] = time.monotonic() - t_event
    codes = read_relay(a.relay)
    none = {'failed': 0, 'passed': 0}
    res['steady_at_read'] = codes.get(a.steady_code, none)['passed']
    res['relay'] = {c: codes.get(c, none) for c in json.loads(a.codes)}
    with open(a.out + '.tmp', 'w') as f:
        json.dump(res, f)
    os.replace(a.out + '.tmp', a.out)


main()
