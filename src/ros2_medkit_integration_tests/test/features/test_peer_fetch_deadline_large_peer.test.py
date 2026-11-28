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

"""A peer that is slow only because it is large is merged under the default fetch deadline.

A stand-in peer lists AREA_COUNT Areas and FUNCTION_COUNT Functions and answers
each Area's subareas and each Function's detail after REQUEST_DELAY_S. A fetch
of it makes one such request per entity, so the delays alone add up to more
than the fixed part of the fetch deadline, 10 s. The part that grows with the
entities the peer lists, 5 ms each, is what lets the fetch finish.
"""

import http.server
import json
import re
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_test_port,
    get_time_scale,
    sanitizers_enabled,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

GATEWAY_PORT = get_test_port(0)
LARGE_PEER_PORT = get_test_port(1)
GATEWAY_URL = f'http://127.0.0.1:{GATEWAY_PORT}{API_BASE_PATH}'
AREA_COUNT = 1000
FUNCTION_COUNT = 1000
# Per subareas and detail request. The 2000 of them take 11 s however fast the
# host is, past the fixed 10 s; the defaults allow 10 s + 2000 * 5 ms = 20 s.
REQUEST_DELAY_S = 0.0055
AREAS = {f'large_area_{i}' for i in range(AREA_COUNT)}
FUNCTIONS = {f'large_function_{i}' for i in range(FUNCTION_COUNT)}


class _LargePeer(http.server.BaseHTTPRequestHandler):
    """Lists AREAS and FUNCTIONS, each per-entity answer after REQUEST_DELAY_S."""

    subareas_route = re.compile(rf'^{API_BASE_PATH}/areas/[^/]+/subareas$')
    function_route = re.compile(rf'^{API_BASE_PATH}/functions/([^/]+)$')

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        path = self.path.split('?', 1)[0]
        function = self.function_route.match(path)
        if path == f'{API_BASE_PATH}/health':
            self._send({'status': 'healthy'})
        elif path == f'{API_BASE_PATH}/areas':
            self._send({'items': [{'id': a, 'name': a} for a in sorted(AREAS)]})
        elif path == f'{API_BASE_PATH}/functions':
            self._send({'items': [{'id': f, 'name': f} for f in sorted(FUNCTIONS)]})
        elif self.subareas_route.match(path):
            time.sleep(REQUEST_DELAY_S)  # a peer with this much to say
            self._send({'items': []})
        elif function:
            time.sleep(REQUEST_DELAY_S)
            self._send({'id': function.group(1), 'name': function.group(1)})
        else:
            self._send({'items': []})

    def _send(self, body):
        data = json.dumps(body).encode()
        try:
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            # The gateway stopped the request at its fetch deadline.
            pass

    def log_message(self, *args):
        pass


def generate_test_description():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', LARGE_PEER_PORT), _LargePeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    params = {
        'server.host': '127.0.0.1',
        'refresh_interval_ms': 1000,
        'aggregation.enabled': True,
        'aggregation.announce': False,
        'aggregation.discover': False,
        'aggregation.peer_urls': [f'http://127.0.0.1:{LARGE_PEER_PORT}'],
        'aggregation.peer_names': ['large_peer'],
    }
    if sanitizers_enabled():
        # Instrumentation multiplies this gateway's own cost per request, so
        # both parts of the deadline are scaled with it. Elsewhere the gateway
        # runs with the defaults.
        params['aggregation.fetch_deadline_ms'] = int(10000 * get_time_scale())
        params['aggregation.fetch_deadline_per_entity_ms'] = int(5 * get_time_scale())
    gateway = create_gateway_node(port=GATEWAY_PORT, extra_params=params)
    return launch.LaunchDescription([
        gateway,
        launch_testing.actions.ReadyToTest(),
    ]), {'gateway': gateway}


def _ids(collection):
    """Return the ids the gateway lists in `collection`, empty while it does not answer."""
    try:
        response = requests.get(f'{GATEWAY_URL}/{collection}', timeout=5)
    except requests.RequestException:
        return set()
    if response.status_code != 200:
        return set()
    return {item.get('id') for item in response.json().get('items', [])}


class TestLargePeerFetchDeadline(unittest.TestCase):

    def test_a_large_peer_is_merged_under_the_default_fetch_deadline(self):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        areas, functions = set(), set()
        while not (AREAS <= areas and FUNCTIONS <= functions):
            self.assertLess(
                time.monotonic(), deadline,
                f'the large peer was not merged: {len(AREAS & areas)} of {AREA_COUNT} areas and '
                f'{len(FUNCTIONS & functions)} of {FUNCTION_COUNT} functions listed')
            time.sleep(DISCOVERY_INTERVAL)
            areas, functions = _ids('areas'), _ids('functions')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
