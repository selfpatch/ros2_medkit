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

"""What /health and a peer's entity show while the first merge reads the peer.

docs/config/aggregation.rst: /health lists a peer online once a health check of
it passes, and its entities answer 404 until a refresh that read the peer
completely has finished. A stand-in peer answers /health at once and holds its
/apps answer until the test has looked.
"""

import http.server
import json
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

GATEWAY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
GATEWAY_URL = f'http://127.0.0.1:{GATEWAY_PORT}{API_BASE_PATH}'
PEER = 'held_peer'
PEER_APP = 'held_peer_app'


class _HeldPeer(http.server.BaseHTTPRequestHandler):
    """Answers /health at once; holds /apps until released."""

    apps_asked = threading.Event()
    release = threading.Event()

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        path = self.path.split('?', 1)[0]
        if path == f'{API_BASE_PATH}/health':
            self._send({'status': 'healthy'})
        elif path == f'{API_BASE_PATH}/apps':
            _HeldPeer.apps_asked.set()
            # A slow peer, held until the test has looked.
            _HeldPeer.release.wait(DISCOVERY_TIMEOUT)
            self._send({'items': [{'id': PEER_APP, 'name': PEER_APP}]})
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
            pass

    def log_message(self, *args):
        pass


def generate_test_description():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', PEER_PORT), _HeldPeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    gateway = create_gateway_node(
        name='held_peer_gateway',
        port=GATEWAY_PORT,
        extra_params={
            'server.host': '127.0.0.1',
            'aggregation.enabled': True,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://127.0.0.1:{PEER_PORT}'],
            'aggregation.peer_names': [PEER],
        },
    )
    return launch.LaunchDescription([gateway, launch_testing.actions.ReadyToTest()]), {}


class TestPeerStatusBeforeFirstMerge(unittest.TestCase):

    def test_health_and_entity_while_the_first_fetch_is_held(self):
        try:
            self.assertTrue(_HeldPeer.apps_asked.wait(DISCOVERY_TIMEOUT),
                            'the gateway never read /apps')
            deadline = time.monotonic() + DISCOVERY_TIMEOUT
            while True:
                try:
                    health = requests.get(f'{GATEWAY_URL}/health', timeout=5)
                    break
                except requests.RequestException:
                    self.assertLess(time.monotonic(), deadline, '/health never answered')
                    time.sleep(DISCOVERY_INTERVAL)
            status = {p.get('name'): p.get('status') for p in health.json().get('peers', [])}
            entity = requests.get(f'{GATEWAY_URL}/apps/{PEER_APP}', timeout=5).status_code
            self.assertFalse(_HeldPeer.release.is_set())
            self.assertEqual(entity, 404,
                             'a peer entity answers 404 while the first read of its peer runs')
            self.assertEqual(status.get(PEER), 'online',
                             '/health lists the peer online once its health check passed; '
                             f'/health: {status}')
        finally:
            _HeldPeer.release.set()

    def test_the_peer_app_is_served_once_released(self):
        _HeldPeer.release.set()
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while True:
            items = requests.get(f'{GATEWAY_URL}/apps', timeout=5).json().get('items', [])
            if PEER_APP in {item.get('id') for item in items}:
                return
            self.assertLess(time.monotonic(), deadline, f'{PEER_APP} never served')
            time.sleep(DISCOVERY_INTERVAL)
