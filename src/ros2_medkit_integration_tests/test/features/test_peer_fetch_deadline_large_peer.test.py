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

"""A peer that is slow only because it is large is merged within its fetch deadline.

A large stand-in peer lists AREA_COUNT Areas and FUNCTION_COUNT Functions and
answers each Area's subareas and each Function's detail after REQUEST_DELAY_S.
A fetch of it makes one such request per entity, so the delays alone add up to
more than the fixed part of the default fetch deadline, 10 s. The part that
grows with the entities the peer lists, 5 ms each, is what lets the fetch
finish.

A nested stand-in lists NESTED_COUNT each of Areas, Components and Functions,
one subarea below each Area and one subcomponent below each Component. Its
gateway has a fetch deadline of NESTED_FIXED_MS plus NESTED_PER_ENTITY_MS per
entity. The requests of each entity take NESTED_ENTITY_DELAY_MS together, so
the fetch finishes only when every one of the five entity kinds is counted.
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
NESTED_GATEWAY_PORT = get_test_port(2)
NESTED_PEER_PORT = get_test_port(3)
GATEWAY_URL = f'http://127.0.0.1:{GATEWAY_PORT}{API_BASE_PATH}'
NESTED_GATEWAY_URL = f'http://127.0.0.1:{NESTED_GATEWAY_PORT}{API_BASE_PATH}'
AREA_COUNT = 1000
FUNCTION_COUNT = 1000
# Per subareas and detail request. The 2000 of them take 11 s however fast the
# host is, past the fixed 10 s; the defaults allow 10 s + 2000 * 5 ms = 20 s.
REQUEST_DELAY_S = 0.0055
AREAS = {f'large_area_{i}' for i in range(AREA_COUNT)}
FUNCTIONS = {f'large_function_{i}' for i in range(FUNCTION_COUNT)}

# The nested peer: 20 of each of the five counted kinds, 100 entities.
# Deadline 1000 + 100 * 200 = 21000 ms; delays 100 * 176 = 17600 ms. Without the
# count of any one kind the deadline is 21000 - 20 * 200 = 17000 ms, short of
# the delays alone. Scaled as one under sanitizers.
NESTED_COUNT = 20
NESTED_FIXED_MS = 1000
NESTED_PER_ENTITY_MS = 200
NESTED_ENTITY_DELAY_MS = 176
NESTED_SCALE = get_time_scale()
NESTED_AREAS = [f'nested_area_{i}' for i in range(NESTED_COUNT)]
NESTED_SUBAREAS = {a: f'nested_subarea_{i}' for i, a in enumerate(NESTED_AREAS)}
NESTED_COMPONENTS = [f'nested_comp_{i}' for i in range(NESTED_COUNT)]
NESTED_SUBCOMPONENTS = {c: f'nested_subcomp_{i}' for i, c in enumerate(NESTED_COMPONENTS)}
NESTED_FUNCTIONS = [f'nested_function_{i}' for i in range(NESTED_COUNT)]


class _StandInPeer(http.server.BaseHTTPRequestHandler):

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


class _LargePeer(_StandInPeer):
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


def _items(ids):
    return {'items': [{'id': i, 'name': i} for i in ids]}


class _NestedPeer(_StandInPeer):
    """Lists the NESTED_* entities; the requests of each take NESTED_ENTITY_DELAY_MS together."""

    subareas_route = re.compile(rf'^{API_BASE_PATH}/areas/([^/]+)/subareas$')
    subcomponents_route = re.compile(rf'^{API_BASE_PATH}/components/([^/]+)/subcomponents$')
    component_route = re.compile(rf'^{API_BASE_PATH}/components/([^/]+)$')
    function_route = re.compile(rf'^{API_BASE_PATH}/functions/([^/]+)$')

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        path = self.path.split('?', 1)[0]
        entity_delay_s = NESTED_ENTITY_DELAY_MS * NESTED_SCALE / 1000.0
        if path == f'{API_BASE_PATH}/health':
            self._send({'status': 'healthy'})
        elif path == f'{API_BASE_PATH}/areas':
            self._send(_items(NESTED_AREAS))
        elif path == f'{API_BASE_PATH}/components':
            self._send(_items(NESTED_COMPONENTS))
        elif path == f'{API_BASE_PATH}/functions':
            self._send(_items(NESTED_FUNCTIONS))
        elif match := self.subareas_route.match(path):
            # An Area's or a subarea's one request.
            time.sleep(entity_delay_s)
            child = NESTED_SUBAREAS.get(match.group(1))
            self._send(_items([child] if child else []))
        elif match := self.subcomponents_route.match(path):
            # One of a Component's or a subcomponent's two requests.
            time.sleep(entity_delay_s / 2)
            child = NESTED_SUBCOMPONENTS.get(match.group(1))
            self._send(_items([child] if child else []))
        elif match := self.component_route.match(path):
            time.sleep(entity_delay_s / 2)
            self._send({'id': match.group(1), 'name': match.group(1)})
        elif match := self.function_route.match(path):
            time.sleep(entity_delay_s)
            self._send({'id': match.group(1), 'name': match.group(1)})
        else:
            self._send({'items': []})


def _aggregator(name, port, peer_name, peer_port, extra):
    params = {
        'server.host': '127.0.0.1',
        'refresh_interval_ms': 1000,
        'aggregation.enabled': True,
        'aggregation.announce': False,
        'aggregation.discover': False,
        'aggregation.peer_urls': [f'http://127.0.0.1:{peer_port}'],
        'aggregation.peer_names': [peer_name],
    }
    params.update(extra)
    return create_gateway_node(name=name, port=port, extra_params=params)


def generate_test_description():
    for port, handler in ((LARGE_PEER_PORT, _LargePeer), (NESTED_PEER_PORT, _NestedPeer)):
        server = http.server.ThreadingHTTPServer(('127.0.0.1', port), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
    large = {}
    if sanitizers_enabled():
        # Instrumentation multiplies this gateway's own cost per request, so
        # both parts of the deadline are scaled with it. Elsewhere the gateway
        # runs with the defaults.
        large['aggregation.fetch_deadline_ms'] = int(10000 * get_time_scale())
        large['aggregation.fetch_deadline_per_entity_ms'] = int(5 * get_time_scale())
    gateway = _aggregator('large_gateway', GATEWAY_PORT, 'large_peer', LARGE_PEER_PORT, large)
    nested_gateway = _aggregator(
        'nested_gateway', NESTED_GATEWAY_PORT, 'nested_peer', NESTED_PEER_PORT, {
            'aggregation.fetch_deadline_ms': int(NESTED_FIXED_MS * NESTED_SCALE),
            'aggregation.fetch_deadline_per_entity_ms': int(NESTED_PER_ENTITY_MS * NESTED_SCALE),
        })
    return launch.LaunchDescription([
        gateway,
        nested_gateway,
        launch_testing.actions.ReadyToTest(),
    ]), {'gateway': gateway, 'nested_gateway': nested_gateway}


def _ids(url, collection):
    """Return the ids the gateway at `url` lists in `collection`; none while it is down."""
    try:
        response = requests.get(f'{url}/{collection}', timeout=5)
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
            areas, functions = _ids(GATEWAY_URL, 'areas'), _ids(GATEWAY_URL, 'functions')

    def test_every_entity_kind_counts_towards_the_fetch_deadline(self):
        expected = {
            'areas': set(NESTED_AREAS),
            'components': set(NESTED_COMPONENTS),
            'functions': set(NESTED_FUNCTIONS),
        }
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        listed = {collection: set() for collection in expected}
        while not all(expected[c] <= listed[c] for c in expected):
            self.assertLess(
                time.monotonic(), deadline,
                'the nested peer was not merged: ' + ', '.join(
                    f'{len(expected[c] & listed[c])} of {NESTED_COUNT} {c}' for c in expected))
            time.sleep(DISCOVERY_INTERVAL)
            listed = {c: _ids(NESTED_GATEWAY_URL, c) for c in expected}
        # One fetch publishes the whole peer, nested lists included.
        for area, subarea in NESTED_SUBAREAS.items():
            self.assertIn(subarea, _ids(NESTED_GATEWAY_URL, f'areas/{area}/subareas'))
        for component, subcomponent in NESTED_SUBCOMPONENTS.items():
            self.assertIn(subcomponent,
                          _ids(NESTED_GATEWAY_URL, f'components/{component}/subcomponents'))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
