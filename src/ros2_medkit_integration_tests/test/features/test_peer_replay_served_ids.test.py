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

"""IDs while an earlier-configured peer is replayed: a real aggregator against two stand-in peers.

The aggregator declares Component ``x``. ``peer_a``, configured first, declares
App ``x``, served as ``peer_a__x``. ``peer_b`` declares Component ``x``, merged
into the aggregator's Component and routed to ``peer_b``. One read of
``peer_a``'s ``/apps`` answers 500 while its ``/health`` answers, so the
aggregator replays ``peer_a`` from its declaration for one refresh.
"""

import http.server
import json
import os
import tempfile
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
PEER_A_PORT = get_test_port(1)
PEER_B_PORT = get_test_port(2)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
# How long peer_a holds the read after the failed one. Below aggregation.timeout_ms, so the
# aggregator waits for the answer instead of failing the read again.
HOLD_SECONDS = 5.0
READ_TIMEOUT_MS = 15000

MANIFEST_TEXT = '\n'.join([
    'manifest_version: "1.0"',
    'metadata:',
    '  name: aggregator',
    '  version: "0.1.0"',
    'config:',
    '  unmanifested_nodes: ignore',
    '  inherit_runtime_resources: false',
    'areas: []',
    'components:',
    '  - id: x',
    '    type: compute-unit',
    'apps: []',
]) + '\n'


def _write_manifest():
    fd, path = tempfile.mkstemp(prefix='medkit_replay_ids_', suffix='.yaml')
    os.write(fd, MANIFEST_TEXT.encode('utf-8'))
    os.close(fd)
    return path


MANIFEST = _write_manifest()


def _declared(entity_id):
    return {'id': entity_id, 'name': entity_id, 'x-medkit': {'source': 'manifest'}}


class _AppsRead:
    """peer_a's ``/apps``: 500 once when armed, then the next read held until released."""

    def __init__(self):
        self.lock = threading.Lock()
        self.armed = False
        self.failed = False
        self.held = threading.Event()
        self.release = threading.Event()
        self.hold_expired = False

    def answer(self):
        """Return the status for this read; holds the read after the failed one."""
        with self.lock:
            if self.armed and not self.failed:
                self.failed = True
                return 500
            hold = self.failed and not self.held.is_set()
            if hold:
                self.held.set()
        if hold and not self.release.wait(HOLD_SECONDS):
            self.hold_expired = True
        return 200


APPS_READ = _AppsRead()
PEER_B_PATHS = []
PEER_B_PATHS_LOCK = threading.Lock()


class _Peer(http.server.BaseHTTPRequestHandler):
    GETS = {}

    def do_GET(self):  # noqa: N802
        if self.path == f'{API_BASE_PATH}/health':
            self._send(200, {'status': 'healthy', 'timestamp': 0})
        elif self.path in self.GETS:
            self._send(200, self.GETS[self.path])
        else:
            self._send(200, {'items': []})

    def _send(self, status, body):
        data = json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


class _PeerA(_Peer):

    def do_GET(self):  # noqa: N802
        if self.path == f'{API_BASE_PATH}/apps':
            status = APPS_READ.answer()
            if status != 200:
                self._send(status, {'error_code': 'internal-error', 'message': 'read failed'})
            else:
                self._send(200, {'items': [_declared('x')]})
        else:
            super().do_GET()


class _PeerB(_Peer):
    GETS = {
        f'{API_BASE_PATH}/components': {'items': [_declared('x')]},
        f'{API_BASE_PATH}/components/x': _declared('x'),
    }

    def do_GET(self):  # noqa: N802
        with PEER_B_PATHS_LOCK:
            PEER_B_PATHS.append(self.path)
        super().do_GET()


def generate_test_description():
    for port, handler in ((PEER_A_PORT, _PeerA), (PEER_B_PORT, _PeerB)):
        server = http.server.ThreadingHTTPServer(('127.0.0.1', port), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
    aggregator = create_gateway_node(
        port=AGG_PORT, name='replay_ids_aggregator',
        extra_params={
            'server.host': '127.0.0.1',
            'refresh_interval_ms': 1000,
            'discovery.mode': 'manifest_only',
            'discovery.manifest_path': MANIFEST,
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': READ_TIMEOUT_MS,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://127.0.0.1:{PEER_A_PORT}',
                                      f'http://127.0.0.1:{PEER_B_PORT}'],
            'aggregation.peer_names': ['peer_a', 'peer_b'],
        })
    return launch.LaunchDescription([
        aggregator, launch_testing.actions.ReadyToTest(),
    ]), {'aggregator': aggregator}


def _ids(collection):
    response = requests.get(f'{AGG_URL}/{collection}', timeout=5)
    response.raise_for_status()
    return {item.get('id') for item in response.json().get('items', [])}


def _forwarded_to_peer_b(route):
    """Whether a GET of ``route`` on the aggregator reaches peer_b."""
    with PEER_B_PATHS_LOCK:
        PEER_B_PATHS.clear()
    response = requests.get(f'{AGG_URL}{route}', timeout=10)
    with PEER_B_PATHS_LOCK:
        reached = f'{API_BASE_PATH}{route}' in PEER_B_PATHS
    return response.status_code, reached


class TestPeerReplayServedIds(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.addClassCleanup(lambda: os.path.exists(MANIFEST) and os.unlink(MANIFEST))
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        apps = set()
        while time.monotonic() < deadline:
            try:
                apps = _ids('apps')
                if 'peer_a__x' in apps:
                    return
            except requests.RequestException:
                pass
            time.sleep(DISCOVERY_INTERVAL)
        raise AssertionError(f'peer_a never merged: {apps}')

    def test_a_merged_component_stays_with_its_peer_while_an_earlier_peer_is_replayed(self):
        status, reached = _forwarded_to_peer_b('/components/x/data')
        self.assertEqual(status, 200)
        self.assertTrue(reached, 'Component x is not routed to peer_b before the failed read')

        with APPS_READ.lock:
            APPS_READ.armed = True
        # The read after the failed one starts the next refresh: by then the
        # refresh that replayed peer_a is served, and it stays served while
        # that read is held.
        self.assertTrue(APPS_READ.held.wait(DISCOVERY_TIMEOUT),
                        'the aggregator did not read peer_a again after the failed read')
        try:
            components = _ids('components')
            apps = _ids('apps')
            status, reached = _forwarded_to_peer_b('/components/x/data')
        finally:
            APPS_READ.release.set()
        self.assertFalse(APPS_READ.hold_expired,
                         'the checks ran after the replayed refresh was replaced')
        self.assertNotIn('peer_b__x', components, "peer_b's Component was moved off x")
        self.assertIn('x', components)
        self.assertIn('peer_a__x', apps)
        self.assertEqual(status, 200)
        self.assertTrue(reached, 'Component x is no longer routed to peer_b')


@launch_testing.post_shutdown_test()
class TestPeerReplayServedIdsShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
