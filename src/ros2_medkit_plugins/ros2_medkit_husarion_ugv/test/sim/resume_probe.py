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

"""Runs in the box. Ends a driver topic outage at a chosen moment after a check tick of the plugin.

The plugin's check tick (every 500 ms at a stale timeout of 2000 ms) is the only observer of a
source that stopped. The probe waits for the first FAILED call of --event-code after it started,
which the plugin makes at a check tick, and counts time from there. The check ticks are then
known: every 500 ms after that call. It puts each patch of --steps in at its offset, waits for
the first driver state message after the last patch, and reads the counting relay --settle-s later.
Writes to --out: the offsets of the patches and of the first message, the gap between that message
and the one before it, and the relay's counts of --codes at that moment.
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


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ctl-dir', required=True)
    p.add_argument('--component', required=True, help='the platform component')
    p.add_argument('--event-code', required=True,
                   help='the code whose first FAILED call is the tick')
    p.add_argument('--steps', required=True, help='JSON list of [offset in s, patch text]')
    p.add_argument('--relay', default='/tmp/relay.json')
    p.add_argument('--codes', required=True,
                   help='JSON list of the codes to read after the first message')
    p.add_argument('--settle-s', type=float, default=0.06,
                   help='the relay is read this long after the message')
    p.add_argument('--deadline-s', type=float, default=60)
    p.add_argument('--poll-s', type=float, default=0.005)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    base = f'http://localhost:8080/api/v1/components/{a.component}/data/'
    steps = json.loads(a.steps)
    end = time.monotonic() + a.deadline_s

    def failed():
        return get(base + 'fault_report_counts').get(a.event_code, {}).get('failed', 0)

    def messages():
        return get(base + 'driver_state_messages')

    first = failed()
    seen = messages()
    last_change = time.monotonic()
    while failed() <= first:
        if time.monotonic() > end:
            raise SystemExit('no tick seen')
        time.sleep(a.poll_s)
    t_event = time.monotonic()
    res = {'steps': []}
    last_step = len(steps) - 1
    for i, (offset, text) in enumerate(steps):
        # A wait for a moment, polled at --poll-s while the message counter is watched.
        while time.monotonic() < t_event + offset:
            n = messages()
            now = time.monotonic()
            if n != seen:
                seen = n
                last_change = now
            time.sleep(a.poll_s)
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
    with open(a.relay) as f:
        relay = json.load(f)
    none = {'failed': 0, 'passed': 0}
    res['relay'] = {c: relay['codes'].get(c, none) for c in json.loads(a.codes)}
    with open(a.out + '.tmp', 'w') as f:
        json.dump(res, f)
    os.replace(a.out + '.tmp', a.out)


main()
