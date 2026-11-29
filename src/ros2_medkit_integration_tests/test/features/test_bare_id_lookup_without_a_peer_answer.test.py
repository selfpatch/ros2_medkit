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

"""A bare-id start whose lookup a peer could not answer.

A real aggregator in hybrid mode declares Function ``vehicle_health``. A
stand-in peer in this process declares, as from its manifest, the same
Function with its App ``stand_in_app``, which lists no operation, so the
aggregator's cache never holds ``long_calibration``. The stand-in answers the
start of that operation on its App, but answers the list of the Function's
operations with 503, which is the read a bare id the cache does not hold is
looked up in. Then its health
check fails: the aggregator marks it offline, keeps its declared entities, and
that read does not ask it.
"""

import http.server
import json
import os
import tempfile
import threading
import time
import unittest

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, API_BASE_PATH, get_test_port
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

AGG_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
PEER_NAME = 'stand_in_peer'
FUNCTION = 'vehicle_health'
FUNCTION_PATH = f'functions/{FUNCTION}'
LOCAL_APP = 'primary_long_calibration'
PEER_APP = 'stand_in_app'
OPERATION = 'long_calibration'
PEER_LOCATION = f'{API_BASE_PATH}/apps/{PEER_APP}/operations/{OPERATION}/executions/g1'

MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Primary ECU"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: vehicle
    name: "Vehicle"
components:
  - id: vehicle-ecu
    name: "Vehicle ECU"
    area: vehicle
apps:
  - id: {LOCAL_APP}
    name: "Primary Long Calibration"
    is_located_on: vehicle-ecu
    ros_binding:
      node_name: long_calibration
      namespace: /powertrain/engine
functions:
  - id: {FUNCTION}
    name: "Vehicle Health Monitoring"
    category: monitoring
    hosted_by:
      - {LOCAL_APP}
"""


class _StandInPeer(http.server.BaseHTTPRequestHandler):
    healthy = True
    GETS = {
        f'{API_BASE_PATH}/health': {'status': 'healthy', 'timestamp': 0},
        f'{API_BASE_PATH}/apps': {'items': [{
            'id': PEER_APP, 'name': 'Stand-in App', 'x-medkit': {'source': 'manifest'}}]},
        f'{API_BASE_PATH}/apps/{PEER_APP}': {
            'id': PEER_APP, 'name': 'Stand-in App', 'type': 'app'},
        f'{API_BASE_PATH}/functions': {'items': [{'id': FUNCTION, 'name': 'Vehicle Health'}]},
        f'{API_BASE_PATH}/{FUNCTION_PATH}': {
            'id': FUNCTION, 'name': 'Vehicle Health', 'type': 'function',
            'x-medkit': {'hosts': [PEER_APP], 'source': 'manifest'}},
    }

    def do_GET(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        path = self.path.split('?', 1)[0]
        if path == f'{API_BASE_PATH}/health' and not _StandInPeer.healthy:
            self._send(503, {'status': 'unhealthy', 'timestamp': 0})
        elif path == f'{API_BASE_PATH}/{FUNCTION_PATH}/operations':
            self._send(503, {'error_code': 'service-unavailable', 'message': 'not now'})
        elif path in self.GETS:
            self._send(200, self.GETS[path])
        else:
            self._send(200, {'items': []})

    def do_POST(self):  # noqa: N802 - the name BaseHTTPRequestHandler dispatches to
        self.rfile.read(int(self.headers.get('Content-Length', '0')))
        if self.path == f'{API_BASE_PATH}/apps/{PEER_APP}/operations/{OPERATION}/executions':
            self._send(202, {'id': 'g1', 'status': 'running'}, (('Location', PEER_LOCATION),))
        else:
            self._send(404, {'error_code': 'resource-not-found', 'message': self.path})

    def _send(self, status, body, headers=()):
        data = json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        for name, value in headers:
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


def _write_manifest(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_lookup_peer_failure_manifest_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', PEER_PORT), _StandInPeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    aggregator = create_gateway_node(
        port=AGG_PORT,
        extra_params={
            'server.host': '127.0.0.1',
            'refresh_interval_ms': 1000,
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write_manifest(MANIFEST),
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://127.0.0.1:{PEER_PORT}'],
            'aggregation.peer_names': [PEER_NAME],
        },
    )
    return (LaunchDescription([aggregator, launch_testing.actions.ReadyToTest()]),
            {'gateway_node': aggregator})


def _poll(predicate, what, timeout=90.0):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            last = predicate()
        except requests.RequestException as exc:
            last = exc
        if last is True:
            return
        time.sleep(0.5)
    raise AssertionError(f'{what} not reached within {timeout}s; last: {last}')


def _describe(response):
    location = response.headers.get('Location')
    return f'{response.status_code} Location={location} {response.text[:400]}'


def _start(operation_id):
    return requests.post(
        f'{AGG_URL}/{FUNCTION_PATH}/operations/{operation_id}/executions',
        json={'parameters': {'order': 5}}, timeout=20)


class BareIdLookupWithoutAPeerAnswerTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        def member_merged():
            response = requests.get(f'{AGG_URL}/{FUNCTION_PATH}/hosts', timeout=10)
            if response.status_code != 200:
                return _describe(response)
            ids = [item.get('id') for item in response.json().get('items', [])]
            return True if PEER_APP in ids else ids
        _poll(member_merged, 'the stand-in App is a member of the Function')

        answers = cls.answers = {}
        answers['detail'] = requests.get(
            f'{AGG_URL}/{FUNCTION_PATH}/operations/{OPERATION}', timeout=10)
        answers['bare'] = _start(OPERATION)
        answers['qualified'] = _start(f'{PEER_APP}:{OPERATION}')

        _StandInPeer.healthy = False

        def peer_offline():
            body = requests.get(f'{AGG_URL}/health', timeout=10).json()
            peers = body.get('x-medkit', {}).get('peers') or body.get('peers') or []
            status = [peer.get('status') for peer in peers if peer.get('name') == PEER_NAME]
            return True if status == ['offline'] else peers
        _poll(peer_offline, 'the aggregator marks the stand-in peer offline')
        answers['bare_offline'] = _start(OPERATION)

    def test_cache_does_not_hold_the_operation(self):
        detail = self.answers['detail']
        self.assertEqual(detail.status_code, 404, _describe(detail))

    def test_bare_id_start_is_not_responding_naming_the_peer(self):
        post = self.answers['bare']
        self.assertEqual(post.status_code, 504, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'not-responding', post.text)
        self.assertIn(PEER_NAME, post.json().get('parameters', {}).get('failed_peers', []),
                      post.text)

    def test_bare_id_start_is_not_responding_naming_an_offline_peer(self):
        post = self.answers['bare_offline']
        self.assertEqual(post.status_code, 504, _describe(post))
        self.assertEqual(post.json().get('error_code'), 'not-responding', post.text)
        self.assertIn(PEER_NAME, post.json().get('parameters', {}).get('failed_peers', []),
                      post.text)

    def test_qualified_start_still_goes_to_its_member(self):
        post = self.answers['qualified']
        self.assertEqual(post.status_code, 202, _describe(post))
        self.assertEqual(post.headers.get('Location'), PEER_LOCATION, _describe(post))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
