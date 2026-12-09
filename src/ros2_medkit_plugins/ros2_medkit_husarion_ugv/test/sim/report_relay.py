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

"""Counting relay for /fault_manager/report_fault.

Serves /fault_manager/report_fault, counts every request that arrives per fault
code and event type, answers at once and forwards the request to the real fault
manager (started with the service remapped to /fault_manager_real/report_fault).
The counts are written to --out as JSON within 10 ms of every request and every answer:
{"total": {"failed": n, "passed": n}, "codes": {code: {"failed": n, "passed": n}},
 "answered": {"total": {...}, "codes": {...}}}
"answered" counts the requests the real fault manager has answered. --forward-delay-s
holds each request back that long before it is forwarded (a test of the ordering of the
counts against the fault manager's state).
With --plugin-counts-url the relay reads the plugin's report counts over that URL when the
first PASSED request of a code arrives, and writes the plugin's PASSED call count of the code
at that moment to "first_passed_calls": {code: n}. The gateway answers after the plugin's
report tick ended, so n is the number of the delivered call or later. A read that fails after
a few attempts stores null there and the error in "first_passed_read_errors".
"""

import argparse
import collections
import json
import json as _json
import os
import queue
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from ros2_medkit_msgs.srv import ReportFault


# Queue depth of the relay's service and of its client to the real service. A
# KEEP_LAST 10 request queue drops requests under the plugin's report tick, and
# the relay must count every request the plugin sends.
QUEUE_DEPTH = 1000

# The read of the plugin's count: a few attempts that end well inside the longest report interval
# (3 s), so a read that still fails is recorded at once.
READ_ATTEMPTS = 3
READ_TIMEOUT_S = 0.6
READ_PAUSE_S = 0.1


class Relay(Node):

    def __init__(self, out, forward_delay_s, counts_url):
        super().__init__('report_relay')
        self.out = out
        self.forward_delay_s = forward_delay_s
        self.counts_url = counts_url
        self.reads = queue.Queue()
        self.pending = collections.deque()
        self.counts = {
            'total': {'failed': 0, 'passed': 0}, 'codes': {},
            'answered': {'total': {'failed': 0, 'passed': 0}, 'codes': {}}}
        qos = QoSProfile(depth=QUEUE_DEPTH)
        self.client = self.create_client(
            ReportFault, '/fault_manager_real/report_fault', qos_profile=qos)
        self.create_service(
            ReportFault, '/fault_manager/report_fault', self.on_request, qos_profile=qos)
        self.create_timer(0.01, self.forward_due)
        self.create_timer(0.01, self.collect_reads)
        self.create_timer(0.01, self.flush)
        self.dirty = False
        self.write()

    def write(self):
        tmp = self.out + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.counts, f)
        os.replace(tmp, self.out)

    def flush(self):
        """Write the counts at most every 10 ms: a write per request slows the report tick."""
        if self.dirty:
            self.dirty = False
            self.write()

    def on_request(self, request, response):
        key = 'passed' if request.event_type == ReportFault.Request.EVENT_PASSED else 'failed'
        self.counts['total'][key] += 1
        if key == 'failed':
            self.get_logger().info('relay failed %s' % request.fault_code)
        entry = self.counts['codes'].setdefault(request.fault_code, {'failed': 0, 'passed': 0})
        entry[key] += 1
        if key == 'passed' and entry[key] == 1 and self.counts_url:
            threading.Thread(
                target=self.read_plugin_count, args=(request.fault_code,), daemon=True).start()
        self.dirty = True
        self.pending.append((time.monotonic() + self.forward_delay_s, request, key))
        response.accepted = True
        return response

    def read_plugin_count(self, code):
        """Read the plugin's count in a thread: the read blocks until its report tick ended."""
        calls = None
        error = None
        for _ in range(READ_ATTEMPTS):
            try:
                with urllib.request.urlopen(self.counts_url, timeout=READ_TIMEOUT_S) as r:
                    calls = _json.loads(r.read())['data'][code]['passed']
                error = None
                break
            except (OSError, ValueError, KeyError) as e:
                error = repr(e)
                time.sleep(READ_PAUSE_S)
        self.reads.put((code, calls, error))

    def collect_reads(self):
        changed = False
        while True:
            try:
                code, calls, error = self.reads.get_nowait()
            except queue.Empty:
                break
            self.counts.setdefault('first_passed_calls', {})[code] = calls
            if error is not None:
                self.counts.setdefault('first_passed_read_errors', {})[code] = error
            changed = True
        if changed:
            self.write()

    def forward_due(self):
        while self.pending and self.pending[0][0] <= time.monotonic():
            _, request, key = self.pending.popleft()
            future = self.client.call_async(request)
            future.add_done_callback(lambda _f, c=request.fault_code, k=key: self.on_answer(c, k))

    def on_answer(self, code, key):
        answered = self.counts['answered']
        answered['total'][key] += 1
        answered['codes'].setdefault(code, {'failed': 0, 'passed': 0})[key] += 1
        self.dirty = True


def main():
    parser = argparse.ArgumentParser(description='Counting relay for the report_fault service')
    parser.add_argument('--out', default='/tmp/relay.json')
    parser.add_argument('--forward-delay-s', type=float, default=0.0)
    parser.add_argument('--plugin-counts-url', default='')
    args = parser.parse_args()
    rclpy.init()
    node = Relay(args.out, args.forward_delay_s, args.plugin_counts_url)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
