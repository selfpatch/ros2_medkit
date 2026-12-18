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
relay, then (with --tail-code) for the PASSED request of the last code of that tick, and puts
the patch in right after it. The probe waits for the first driver state message after the last
patch and reads the counting relay --settle-s later: requests sent before the message have
arrived, and the next report tick has not come yet, which the probe records as the steady
code's counts at the tick and at the read.
Writes to --out: the offsets of the patches, of the first message and of the read, the gap
between that message and the one before it, the steady counts, the relay's counts of --codes
and of every code that starts with --prefix at each patch and at the read, and the
plugin's own count of the steady code at the last patch and at the read.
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
                   help='the code whose first FAILED call is the tick; empty: from the start')
    p.add_argument('--steady-code', required=True,
                   help='a code reported at every report tick that the patches do not silence')
    p.add_argument('--tail-code', default='',
                   help='the last code a report tick sends; empty: none')
    p.add_argument('--steps', required=True,
                   help='JSON list of [offset in s, patch text] or [offset, patch text, true]')
    p.add_argument('--relay', default='/tmp/relay.json')
    p.add_argument('--codes', required=True,
                   help='JSON list of the codes to read at the patches and after the message')
    p.add_argument('--prefix', default='', help='every code with this prefix is read too')
    p.add_argument('--quiet-s', type=float, default=0,
                   help='without --tail-code, wait before a patch until no request with the '
                        'prefix arrived for this long')
    p.add_argument('--settle-s', type=float, default=0.02,
                   help='the relay is read this long after the message')
    p.add_argument('--deadline-s', type=float, default=60)
    p.add_argument('--poll-s', type=float, default=0.002)
    p.add_argument('--out', required=True)
    a = p.parse_args()
    base = f'http://localhost:8080/api/v1/components/{a.component}/data/'
    steps = json.loads(a.steps)
    wanted = json.loads(a.codes)
    end = time.monotonic() + a.deadline_s
    none = {'failed': 0, 'passed': 0}

    def failed():
        return get(base + 'fault_report_counts').get(a.event_code, {}).get('failed', 0)

    def messages():
        return get(base + 'driver_state_messages')

    def passed(code):
        return read_relay(a.relay).get(code, none)['passed']

    def snapshot():
        codes = read_relay(a.relay)
        return {c: codes.get(c, none) for c in sorted(set(wanted) | {
            c for c in codes if a.prefix and c.startswith(a.prefix)})}

    def prefix_total():
        return sum(v['failed'] + v['passed'] for c, v in read_relay(a.relay).items()
                   if a.prefix and c.startswith(a.prefix))

    def plugin_count(code):
        # The plugin's own count of PASSED calls, which the relay's lag does not touch.
        return get(base + 'fault_report_counts').get(code, none)['passed']

    def wait_tick():
        # Waits for a new PASSED request of the steady code and returns the tail code's count from
        # the last relay read before it. The tail request comes later in the same tick, but the
        # relay can take both in before the probe polls again (seen on jazzy): a count of the tail
        # code taken after the steady code moved already holds this tick's request, and a wait for
        # a new one then ends a whole report interval late.
        poll_s = a.poll_s
        codes = read_relay(a.relay)
        n0 = codes.get(a.steady_code, none)['passed']
        tail0 = codes.get(a.tail_code, none)['passed'] if a.tail_code else 0
        while True:
            if time.monotonic() > end:
                raise SystemExit(f'no report tick seen for {a.steady_code}')
            time.sleep(poll_s)  # nosemgrep: medkit-test-sleep -- relay poll, no test_utils here
            codes = read_relay(a.relay)
            if codes.get(a.steady_code, none)['passed'] != n0:
                return tail0
            if a.tail_code:
                tail0 = codes.get(a.tail_code, none)['passed']

    def wait_new(code, n0=None):
        if n0 is None:
            n0 = passed(code)
        while passed(code) == n0:
            if time.monotonic() > end:
                raise SystemExit(f'no report tick seen for {code}')
            time.sleep(a.poll_s)

    # The reporter holds back the first PASSED calls of a code, so the plugin's count stays above
    # the relay's by a constant: the smallest difference seen while the relay is at rest.
    held = {}
    for code in (a.steady_code, a.tail_code):
        if code:
            held[code] = min(plugin_count(code) - passed(code) for _ in range(40))
    seen = messages()
    last_change = time.monotonic()
    if a.event_code:
        first = failed()
        while failed() <= first:
            if time.monotonic() > end:
                raise SystemExit('no tick seen')
            time.sleep(a.poll_s)
    t_event = time.monotonic()
    res = {'steps': [], 'at_steps': []}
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
            tail0 = wait_tick()
            res['steady_at_tick'] = passed(a.steady_code)
            res['tick'] = time.monotonic() - t_event
            if a.tail_code:
                wait_new(a.tail_code, tail0)
            if a.quiet_s and not a.tail_code:
                total = prefix_total()
                quiet_since = time.monotonic()
                while time.monotonic() < quiet_since + a.quiet_s:
                    if time.monotonic() > end:
                        raise SystemExit('the relay did not go quiet')
                    time.sleep(a.poll_s)
                    now_total = prefix_total()
                    if now_total != total:
                        total = now_total
                        quiet_since = time.monotonic()
        if len(step) > 2 and step[2]:
            # The relay is caught up when it has all the calls but the held back ones.
            for code in held:
                while passed(code) < plugin_count(code) - held[code]:
                    if time.monotonic() > end:
                        raise SystemExit('the relay did not catch up')
                    time.sleep(a.poll_s)
        res['at_steps'].append(snapshot())
        if len(step) > 2 and step[2]:
            res['steady_at_tick'] = passed(a.steady_code)
        res['plugin_at_patch'] = plugin_count(a.steady_code)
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
    res['steady_at_read'] = passed(a.steady_code)
    res['plugin_at_read'] = plugin_count(a.steady_code)
    res['relay'] = snapshot()
    with open(a.out + '.tmp', 'w') as f:
        json.dump(res, f)
    os.replace(a.out + '.tmp', a.out)


main()
