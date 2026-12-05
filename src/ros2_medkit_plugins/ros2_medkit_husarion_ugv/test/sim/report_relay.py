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
The counts are written to --out as JSON after every request and every answer:
{"total": {"failed": n, "passed": n}, "codes": {code: {"failed": n, "passed": n}},
 "answered": {"total": {...}, "codes": {...}}}
"answered" counts the requests the real fault manager has answered. --forward-delay-s
holds each request back that long before it is forwarded (a test of the ordering of the
counts against the fault manager's state).
"""

import argparse
import collections
import json
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from ros2_medkit_msgs.srv import ReportFault


# Queue depth of the relay's service and of its client to the real service. A
# KEEP_LAST 10 request queue drops requests under the plugin's report tick, and
# the relay must count every request the plugin sends.
QUEUE_DEPTH = 1000


class Relay(Node):

    def __init__(self, out, forward_delay_s):
        super().__init__('report_relay')
        self.out = out
        self.forward_delay_s = forward_delay_s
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
        self.write()

    def write(self):
        tmp = self.out + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.counts, f)
        os.replace(tmp, self.out)

    def on_request(self, request, response):
        key = 'passed' if request.event_type == ReportFault.Request.EVENT_PASSED else 'failed'
        self.counts['total'][key] += 1
        if key == 'failed':
            self.get_logger().info('relay failed %s' % request.fault_code)
        self.counts['codes'].setdefault(request.fault_code, {'failed': 0, 'passed': 0})[key] += 1
        self.write()
        self.pending.append((time.monotonic() + self.forward_delay_s, request, key))
        response.accepted = True
        return response

    def forward_due(self):
        while self.pending and self.pending[0][0] <= time.monotonic():
            _, request, key = self.pending.popleft()
            future = self.client.call_async(request)
            future.add_done_callback(lambda _f, c=request.fault_code, k=key: self.on_answer(c, k))

    def on_answer(self, code, key):
        answered = self.counts['answered']
        answered['total'][key] += 1
        answered['codes'].setdefault(code, {'failed': 0, 'passed': 0})[key] += 1
        self.write()


def main():
    parser = argparse.ArgumentParser(description='Counting relay for the report_fault service')
    parser.add_argument('--out', default='/tmp/relay.json')
    parser.add_argument('--forward-delay-s', type=float, default=0.0)
    args = parser.parse_args()
    rclpy.init()
    node = Relay(args.out, args.forward_delay_s)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
