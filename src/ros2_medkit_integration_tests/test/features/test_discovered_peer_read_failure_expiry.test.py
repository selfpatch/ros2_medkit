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

"""A discovered peer that fails while a refresh reads it starts its expiry bound then.

A real aggregator discovers a stand-in peer in this process, which announces
itself over mDNS on a service name used by this test alone. The stand-in then
answers one more ``/health`` and fails every request after it, so a refresh
finds it healthy, fails to read it, and finds it unhealthy on the health check
made after the failed read. Its bound starts at that health check: the peer is
removed at the first refresh that comes ``aggregation.discovered_peer_expiry_ms``
after it, and not one refresh later.

The refresh interval is longer than the bound, so a peer whose bound started
only at the next refresh would still be listed after that refresh.
"""

import http.server
import json
import os
import socket
import struct
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

AGG_PORT = get_test_port(0)
STAND_IN_PORT = get_test_port(1)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
SERVICE = f'_medkit-readfail-{os.getpid()}._tcp.local'
STAND_IN = 'read_failure_peer'
EXPIRY_MS = 1000
REFRESH_MS = 3000
# Margin for the time between a health check and the expiry pass after it.
SLACK_S = 0.5
# A failed health check asks /health twice at once; requests closer than this
# belong to one check.
SAME_CHECK_S = 0.5
MDNS_GROUP = ('224.0.0.251', 5353)


class _StandIn(http.server.BaseHTTPRequestHandler):
    """Answers like a peer with nothing to declare until it is told to die."""

    lock = threading.Lock()
    phase = 'live'  # live -> dying (one more /health 200) -> dead (every request 500)
    dead_health = []

    def do_GET(self):  # noqa: N802
        with _StandIn.lock:
            if _StandIn.phase == 'dying' and self.path == f'{API_BASE_PATH}/health':
                _StandIn.phase = 'dead'
                self._send(200, {'status': 'healthy'})
                return
            if _StandIn.phase == 'dead':
                if self.path == f'{API_BASE_PATH}/health':
                    _StandIn.dead_health.append(time.monotonic())
                self._send(500, {'error_code': 'internal-error', 'message': 'stand-in'})
                return
        if self.path == f'{API_BASE_PATH}/health':
            self._send(200, {'status': 'healthy'})
        else:
            self._send(200, {'items': []})

    def _send(self, status, body):
        data = json.dumps(body).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


def _labels(name):
    out = b''
    for label in name.split('.'):
        raw = label.encode('ascii')
        out += bytes([len(raw)]) + raw
    return out + b'\x00'


def _announcement():
    """Build an mDNS response: PTR from the service to the instance, SRV with the port."""
    instance = f'{STAND_IN}.{SERVICE}'
    header = struct.pack('!HHHHHH', 0, 0x8400, 0, 1, 0, 1)
    ptr_data = _labels(instance)
    ptr = _labels(SERVICE) + struct.pack('!HHIH', 12, 1, 120, len(ptr_data)) + ptr_data
    srv_data = struct.pack('!HHH', 0, 0, STAND_IN_PORT) + _labels('read-failure-stand-in.local')
    srv = _labels(instance) + struct.pack('!HHIH', 33, 0x8001, 120, len(srv_data)) + srv_data
    return header + ptr + srv


def generate_test_description():
    aggregator = create_gateway_node(
        name='read_failure_aggregator',
        port=AGG_PORT,
        extra_params={
            'refresh_interval_ms': REFRESH_MS,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 1000,
            'aggregation.announce': False,
            'aggregation.discover': True,
            'aggregation.mdns_service': SERVICE,
            'aggregation.mdns_name': 'read_failure_aggregator',
            'aggregation.discovered_peer_expiry_ms': EXPIRY_MS,
        },
    )
    return (
        launch.LaunchDescription([aggregator, launch_testing.actions.ReadyToTest()]),
        {'aggregator': aggregator},
    )


def _peers():
    r = requests.get(f'{AGG_URL}/health', timeout=5)
    return {p.get('name'): p.get('status') for p in r.json().get('peers', [])}


def _poll(predicate, timeout=DISCOVERY_TIMEOUT):
    deadline = time.monotonic() + timeout
    while True:
        try:
            value = predicate()
        except (requests.exceptions.RequestException, ValueError):
            value = None
        if value is not None or time.monotonic() >= deadline:
            return value
        time.sleep(DISCOVERY_INTERVAL)


class TestDiscoveredPeerReadFailureExpiry(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.server = http.server.ThreadingHTTPServer(('0.0.0.0', STAND_IN_PORT), _StandIn)
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.announcing = threading.Event()
        cls.announcing.set()
        cls.stopped = threading.Event()

        def announce():
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
            packet = _announcement()
            try:
                while not cls.stopped.wait(DISCOVERY_INTERVAL):
                    if cls.announcing.is_set():
                        sock.sendto(packet, MDNS_GROUP)
            finally:
                sock.close()

        threading.Thread(target=announce, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.stopped.set()
        cls.server.shutdown()
        cls.server.server_close()

    def test_1_the_stand_in_is_discovered(self):
        online = _poll(lambda: True if _peers().get(STAND_IN) == 'online' else None)
        self.assertTrue(online, f'the stand-in was not discovered: {_poll(_peers, 0)}')

    def test_2_its_bound_starts_at_the_failed_read(self):
        self.assertEqual(_peers().get(STAND_IN), 'online')
        self.announcing.clear()
        with _StandIn.lock:
            _StandIn.phase = 'dying'
        removed = _poll(lambda: True if STAND_IN not in _peers() else None)
        self.assertTrue(removed, f'the stand-in was not removed: {_poll(_peers, 0)}')
        with _StandIn.lock:
            requests_at = list(_StandIn.dead_health)
        checks = []
        for at in requests_at:
            if not checks or at - checks[-1][-1] >= SAME_CHECK_S:
                checks.append([at])
            else:
                checks[-1].append(at)
        checks = [check[0] for check in checks]
        # The first failing check is the one after the failed read; each one
        # after it is a refresh, and the last of them is the refresh that removed it.
        self.assertGreaterEqual(len(checks), 2, f'health checks after the failed read: {checks}')
        bound_s = EXPIRY_MS / 1000.0
        kept_past_bound = [round(t - checks[0], 2) for t in checks[1:-1]
                           if t - checks[0] >= bound_s + SLACK_S]
        self.assertEqual(kept_past_bound, [],
                         'refreshes that kept the peer this many seconds after its read failed')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
