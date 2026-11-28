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

"""A slow peer holds the refresh no longer than ``aggregation.fetch_deadline_ms``.

A stand-in peer lists APP_COUNT apps and answers each app's operations and data
after APP_DELAY_S. Each request is well inside its read budget and its
deadline; a whole fetch takes 2 * APP_COUNT * APP_DELAY_S. One gateway reads it
with a fetch deadline far below that, and a local node starts while it does.
A second gateway reads a stand-in that answers at once, under the default
fetch deadline.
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
)
from ros2_medkit_test_utils.launch_helpers import create_demo_nodes, create_gateway_node

DEADLINE_GATEWAY_PORT = get_test_port(0)
DEFAULT_GATEWAY_PORT = get_test_port(1)
SLOW_PEER_PORT = get_test_port(2)
NORMAL_PEER_PORT = get_test_port(3)
DEADLINE_GATEWAY_URL = f'http://127.0.0.1:{DEADLINE_GATEWAY_PORT}{API_BASE_PATH}'
DEFAULT_GATEWAY_URL = f'http://127.0.0.1:{DEFAULT_GATEWAY_PORT}{API_BASE_PATH}'
APP_COUNT = 80
APP_DELAY_S = 0.3
# Far below the 2 * APP_COUNT * APP_DELAY_S = 48 s a whole fetch of the slow peer takes.
FETCH_DEADLINE_MS = 4000
DEMO_START_S = 8.0
LOCAL_APP = 'temp_sensor'
REMOTE_APP_PREFIX = 'remote_app_'
NORMAL_APPS = {'normal_app_0', 'normal_app_1', 'normal_app_2'}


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
            time.sleep(APP_DELAY_S)  # a slow peer, inside every per-request budget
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
    deadline_gateway = _aggregator(
        'deadline_gateway', DEADLINE_GATEWAY_PORT, 'slow_peer', SLOW_PEER_PORT,
        {'aggregation.fetch_deadline_ms': FETCH_DEADLINE_MS})
    default_gateway = _aggregator(
        'default_gateway', DEFAULT_GATEWAY_PORT, 'normal_peer', NORMAL_PEER_PORT)
    return launch.LaunchDescription([
        deadline_gateway,
        default_gateway,
        TimerAction(period=DEMO_START_S, actions=create_demo_nodes([LOCAL_APP])),
        launch_testing.actions.ReadyToTest(),
    ]), {'deadline_gateway': deadline_gateway, 'default_gateway': default_gateway}


def _app_ids(base_url):
    """Return the ids /apps lists, or None while the gateway does not answer."""
    try:
        response = requests.get(f'{base_url}/apps', timeout=5)
    except requests.RequestException:
        return None
    if response.status_code != 200:
        return None
    return {item.get('id') for item in response.json().get('items', [])}


class TestPeerFetchDeadline(unittest.TestCase):

    def test_a_local_node_is_served_while_a_slow_peer_is_read(self):
        self.assertTrue(_SlowPeer.reading_apps.wait(GATEWAY_STARTUP_TIMEOUT),
                        'premise: the gateway never began reading the slow peer')
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while LOCAL_APP not in (_app_ids(DEADLINE_GATEWAY_URL) or set()):
            self.assertFalse(_SlowPeer.read_every_app.is_set(),
                             f'{LOCAL_APP} was not served before a fetch of the slow peer read '
                             f'all {APP_COUNT} apps ({2 * APP_COUNT} requests of {APP_DELAY_S} s)')
            self.assertLess(time.monotonic(), deadline, f'{LOCAL_APP} was never served')
            time.sleep(DISCOVERY_INTERVAL)

    def test_a_fetch_past_its_deadline_fails_and_keeps_nothing_of_the_peer(
            self, proc_output, deadline_gateway):
        proc_output.assertWaitFor(
            re.compile(r"Failed to fetch entities from peer 'slow_peer': .*"
                       rf'aggregation\.fetch_deadline_ms \({FETCH_DEADLINE_MS}ms'),
            process=deadline_gateway, timeout=GATEWAY_STARTUP_TIMEOUT)
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        ids = set()
        while LOCAL_APP not in ids:
            self.assertLess(time.monotonic(), deadline,
                            f'{LOCAL_APP} was never served; /apps: {sorted(ids)}')
            time.sleep(DISCOVERY_INTERVAL)
            ids = _app_ids(DEADLINE_GATEWAY_URL) or set()
        self.assertEqual(sorted(i for i in ids if i.startswith(REMOTE_APP_PREFIX)), [],
                         'a fetch cut at its deadline published part of the peer')
        self.assertFalse(_SlowPeer.read_every_app.is_set(),
                         'premise: no fetch of the slow peer finished')

    def test_the_default_fetch_deadline_merges_a_normal_peer(self):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        ids = set()
        while not NORMAL_APPS <= ids:
            self.assertLess(time.monotonic(), deadline,
                            f'the default gateway never merged {sorted(NORMAL_APPS)}; '
                            f'/apps: {sorted(ids)}')
            time.sleep(DISCOVERY_INTERVAL)
            ids = _app_ids(DEFAULT_GATEWAY_URL) or set()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
