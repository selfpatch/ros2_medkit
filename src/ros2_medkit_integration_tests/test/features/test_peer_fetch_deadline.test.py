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

"""An overloaded peer delays this gateway's own entities no longer than the fetch deadline.

A stand-in peer lists APP_COUNT apps and answers each app's operations and data
after APP_DELAY_S, as an overloaded ECU answers every request slowly. Each
request is well inside its read budget and its deadline; a whole read of the
peer takes 2 * APP_COUNT * APP_DELAY_S, far past the default fetch deadline of
10 s plus 5 ms for each of its APP_COUNT apps. A local node starts while a
gateway with the defaults reads the peer. Two more gateways read the same peer,
one with ``aggregation.fetch_deadline_ms`` set lower and one with
``aggregation.fetch_deadline_per_entity_ms`` at 0, and a fourth reads a peer
that answers at once.

Each case waits for its own condition: the time the local node is first served
is recorded by a watcher that runs from launch on.
"""

import http.server
import json
import re
import threading
import time
import unittest

import launch
from launch.actions import TimerAction
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    GATEWAY_STARTUP_TIMEOUT,
    get_test_port,
    get_time_scale,
)
from ros2_medkit_test_utils.launch_helpers import create_demo_nodes, create_gateway_node

SLOW_GATEWAY_PORT = get_test_port(0)
EXPLICIT_GATEWAY_PORT = get_test_port(1)
NORMAL_GATEWAY_PORT = get_test_port(2)
SLOW_PEER_PORT = get_test_port(3)
NORMAL_PEER_PORT = get_test_port(4)
FIXED_GATEWAY_PORT = get_test_port(5)
SLOW_GATEWAY_URL = f'http://127.0.0.1:{SLOW_GATEWAY_PORT}{API_BASE_PATH}'
NORMAL_GATEWAY_URL = f'http://127.0.0.1:{NORMAL_GATEWAY_PORT}{API_BASE_PATH}'
APP_COUNT = 80
APP_DELAY_S = 0.3
# The defaults of aggregation.fetch_deadline_ms and aggregation.fetch_deadline_per_entity_ms.
DEFAULT_FETCH_DEADLINE_MS = 10000
DEFAULT_PER_ENTITY_MS = 5
EXPLICIT_FETCH_DEADLINE_MS = 3000
# The deadline of one fetch of the slow peer under the defaults, which names
# APP_COUNT entities: far below the 2 * APP_COUNT * APP_DELAY_S = 48 s a whole
# read of it takes.
SLOW_PEER_DEADLINE_MS = DEFAULT_FETCH_DEADLINE_MS + APP_COUNT * DEFAULT_PER_ENTITY_MS
DEMO_START_S = 8.0
# A refresh reads the local graph before it reads its peers and publishes after.
# A node that appears during one refresh is published by the next: each of the
# two ends within the fetch deadline. The slack covers the node's own start and
# the rest of both refreshes.
SERVED_WITHIN_S = DEMO_START_S + 2 * SLOW_PEER_DEADLINE_MS / 1000.0 + 10.0 * get_time_scale()
LOCAL_APP = 'temp_sensor'
REMOTE_APP_PREFIX = 'remote_app_'
NORMAL_APPS = {f'normal_app_{i}' for i in range(20)}


class _StandInPeer(http.server.BaseHTTPRequestHandler):
    """Answers /health and an empty collection on every other route."""

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        path = self.path.split('?', 1)[0]
        if path == f'{API_BASE_PATH}/health':
            self._send({'status': 'healthy'})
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


class _SlowPeer(_StandInPeer):
    """Lists APP_COUNT apps and answers each one's operations and data after APP_DELAY_S."""

    reading_apps = threading.Event()
    # Set when a fetch asks for /functions after reading apps: it read every app.
    read_every_app = threading.Event()
    app_route = re.compile(rf'^{API_BASE_PATH}/apps/[^/]+/(operations|data)$')

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        path = self.path.split('?', 1)[0]
        if path == f'{API_BASE_PATH}/apps':
            ids = [f'{REMOTE_APP_PREFIX}{i}' for i in range(APP_COUNT)]
            self._send({'items': [{'id': app, 'name': app} for app in ids]})
        elif self.app_route.match(path):
            _SlowPeer.reading_apps.set()
            time.sleep(APP_DELAY_S)  # an overloaded peer, inside every per-request budget
            self._send({'items': []})
        else:
            if path == f'{API_BASE_PATH}/functions' and _SlowPeer.reading_apps.is_set():
                _SlowPeer.read_every_app.set()
            super().do_GET()


class _NormalPeer(_StandInPeer):
    """Lists NORMAL_APPS and answers every route at once."""

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        if self.path.split('?', 1)[0] == f'{API_BASE_PATH}/apps':
            self._send({'items': [{'id': app, 'name': app} for app in sorted(NORMAL_APPS)]})
        else:
            super().do_GET()


def _app_ids(base_url):
    """Return the ids /apps lists, or None while the gateway does not answer."""
    try:
        response = requests.get(f'{base_url}/apps', timeout=5)
    except requests.RequestException:
        return None
    if response.status_code != 200:
        return None
    return {item.get('id') for item in response.json().get('items', [])}


class _FirstServed:
    """Records when LOCAL_APP first appears in a gateway's /apps, and what else it lists then."""

    def __init__(self, base_url):
        self.base_url = base_url
        self.seen = threading.Event()
        self.origin = None
        self.after_s = None
        self.ids = set()
        self.peer_read_whole = None

    def start(self, origin, limit_s):
        self.origin = origin
        threading.Thread(target=self._watch, args=(origin, limit_s), daemon=True).start()

    def _watch(self, origin, limit_s):
        while time.monotonic() - origin < limit_s:
            ids = _app_ids(self.base_url) or set()
            if LOCAL_APP in ids:
                self.after_s = time.monotonic() - origin
                self.ids = ids
                self.peer_read_whole = _SlowPeer.read_every_app.is_set()
                self.seen.set()
                return
            time.sleep(DISCOVERY_INTERVAL)


FIRST_SERVED = _FirstServed(SLOW_GATEWAY_URL)


def _aggregator(name, port, peer_name, peer_port, extra=None):
    params = {
        'server.host': '127.0.0.1',
        'refresh_interval_ms': 1000,
        'aggregation.enabled': True,
        'aggregation.announce': False,
        'aggregation.discover': False,
        'aggregation.peer_urls': [f'http://127.0.0.1:{peer_port}'],
        'aggregation.peer_names': [peer_name],
    }
    params.update(extra or {})
    return create_gateway_node(name=name, port=port, extra_params=params)


def generate_test_description():
    for port, handler in ((SLOW_PEER_PORT, _SlowPeer), (NORMAL_PEER_PORT, _NormalPeer)):
        server = http.server.ThreadingHTTPServer(('127.0.0.1', port), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
    slow_gateway = _aggregator('slow_gateway', SLOW_GATEWAY_PORT, 'slow_peer', SLOW_PEER_PORT)
    explicit_gateway = _aggregator(
        'explicit_gateway', EXPLICIT_GATEWAY_PORT, 'slow_peer', SLOW_PEER_PORT,
        {'aggregation.fetch_deadline_ms': EXPLICIT_FETCH_DEADLINE_MS})
    fixed_gateway = _aggregator(
        'fixed_gateway', FIXED_GATEWAY_PORT, 'slow_peer', SLOW_PEER_PORT,
        {'aggregation.fetch_deadline_per_entity_ms': 0})
    normal_gateway = _aggregator(
        'normal_gateway', NORMAL_GATEWAY_PORT, 'normal_peer', NORMAL_PEER_PORT)
    FIRST_SERVED.start(time.monotonic(), SERVED_WITHIN_S + DISCOVERY_TIMEOUT)
    return launch.LaunchDescription([
        slow_gateway,
        explicit_gateway,
        fixed_gateway,
        normal_gateway,
        TimerAction(period=DEMO_START_S, actions=create_demo_nodes([LOCAL_APP])),
        launch_testing.actions.ReadyToTest(),
    ]), {'slow_gateway': slow_gateway, 'explicit_gateway': explicit_gateway,
         'fixed_gateway': fixed_gateway}


CUT_LINE = re.compile(
    r"\[WARN\].*Failed to fetch entities from peer 'slow_peer': .*was not read in full")


def _deadline_text(base_ms, per_entity_ms):
    """Return the pattern of the fetch deadline a cut fetch of the slow peer names."""
    total_ms = base_ms + APP_COUNT * per_entity_ms
    return (rf'within its fetch deadline, {total_ms}ms \(aggregation\.fetch_deadline_ms {base_ms} '
            rf'plus aggregation\.fetch_deadline_per_entity_ms {per_entity_ms} for each of '
            rf'{APP_COUNT} entities\)')


def _first_cut_line(proc_output, process, deadline_ms):
    """Wait for the first fetch of the slow peer that `process` cut, and return its line."""
    proc_output.assertWaitFor(CUT_LINE, process=process,
                              timeout=GATEWAY_STARTUP_TIMEOUT + 2 * deadline_ms / 1000.0)
    text = ''.join(out.text.decode(errors='replace') for out in proc_output[process])
    return next(line for line in text.splitlines() if CUT_LINE.search(line))


class TestPeerFetchDeadline(unittest.TestCase):

    def test_a_local_node_is_served_on_time_while_an_overloaded_peer_is_read(self):
        left_s = FIRST_SERVED.origin + SERVED_WITHIN_S - time.monotonic()
        self.assertTrue(FIRST_SERVED.seen.wait(max(left_s, 0.0) + DISCOVERY_INTERVAL),
                        f'{LOCAL_APP} was not served within {SERVED_WITHIN_S:.1f} s of launch: '
                        f'the slow peer held the refresh')
        self.assertLessEqual(
            FIRST_SERVED.after_s, SERVED_WITHIN_S,
            f'{LOCAL_APP} was served {FIRST_SERVED.after_s:.1f} s after launch, past '
            f'{SERVED_WITHIN_S:.1f} s: the slow peer held the refresh')
        self.assertEqual(sorted(i for i in FIRST_SERVED.ids if i.startswith(REMOTE_APP_PREFIX)),
                         [], 'a fetch cut at its deadline published part of the peer')
        self.assertTrue(_SlowPeer.reading_apps.is_set(), 'premise: the slow peer was read')
        self.assertFalse(FIRST_SERVED.peer_read_whole,
                         'premise: no fetch of the slow peer had finished')

    def test_the_default_fetch_deadline_warns_naming_the_peer_and_the_limit(
            self, proc_output, slow_gateway):
        line = _first_cut_line(proc_output, slow_gateway, SLOW_PEER_DEADLINE_MS)
        self.assertRegex(line, _deadline_text(DEFAULT_FETCH_DEADLINE_MS, DEFAULT_PER_ENTITY_MS))

    def test_a_set_fetch_deadline_replaces_the_default(self, proc_output, explicit_gateway):
        line = _first_cut_line(proc_output, explicit_gateway, EXPLICIT_FETCH_DEADLINE_MS)
        self.assertRegex(line, _deadline_text(EXPLICIT_FETCH_DEADLINE_MS, DEFAULT_PER_ENTITY_MS))

    def test_no_budget_per_entity_leaves_the_fixed_deadline(self, proc_output, fixed_gateway):
        line = _first_cut_line(proc_output, fixed_gateway, DEFAULT_FETCH_DEADLINE_MS)
        self.assertRegex(line, _deadline_text(DEFAULT_FETCH_DEADLINE_MS, 0))

    def test_the_default_fetch_deadline_merges_a_normal_peer_whole(self):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        ids = set()
        while not NORMAL_APPS <= ids:
            self.assertLess(time.monotonic(), deadline,
                            f'the gateway never merged all {len(NORMAL_APPS)} apps of the normal '
                            f'peer; /apps: {sorted(ids)}')
            time.sleep(DISCOVERY_INTERVAL)
            ids = _app_ids(NORMAL_GATEWAY_URL) or set()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
