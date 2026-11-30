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

"""A real aggregator against six stand-in peers in this process.

``vendor_peer`` declares App ``camera_driver`` and answers its executions with a
``Location`` whose id is percent-encoded or plain; it answers a data read and an
execution whose payloads hold ``id``, ``href`` and ``entity_id`` keys, and a data
read of more than a million values. It declares App ``mismatch_app`` whose
forwarded detail names another entity, and App ``dup``.
``hostile_peer`` lists Component ``sensor_y`` and answers its detail with an id
that holds a newline. ``verbose_peer`` lists Component ``sensor_z`` and answers
its detail with an id of several kilobytes. ``file_peer`` lists Component
``cabinet`` with subcomponent ``drawer``, which stores a JSON file as bulk data.
The peer with a 200-character name declares App ``dup`` too, so its copy is
served renamed, and lists its configurations naming it in each item.
``area_peer`` declares Area ``press`` and, in it, Component ``press``, which the
aggregator serves renamed; the Area's log and fault lists name that Component
among their sources.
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
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

AGG_PORT = get_test_port(0)
VENDOR_PORT = get_test_port(1)
HOSTILE_PORT = get_test_port(2)
VERBOSE_PORT = get_test_port(3)
FILE_PORT = get_test_port(4)
LONG_PORT = get_test_port(5)
AREA_PORT = get_test_port(6)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
FORGED = '[WARN] [1700000000.000000000] [forged]: FORGED-LINE'
LONG_ID = 'z' * 5000
# The most bytes of a peer's text the aggregator quotes (kMaxQuotedPeerTextBytes).
QUOTED_BYTES = 256

# A link to an entity no peer declares: the answer rewrite removes it where it reads it.
GHOST_LINK = f'{API_BASE_PATH}/apps/ghost/manual'
PAYLOAD = {'id': 'ghost', 'href': GHOST_LINK, 'entity_id': 'ghost'}
DATA_ANSWER = {'id': 'payload', 'data': PAYLOAD, 'href': GHOST_LINK}
EXECUTION_ANSWER = {'parameters': PAYLOAD, 'href': GHOST_LINK, 'x-medkit': {'entity_id': 'ghost'}}
# More values than the aggregator parses (kMaxPeerJsonValues); its x-medkit names an unknown id.
BIG_DATA = [0] * 1_100_000
BIG_X_MEDKIT = {'status': 'data', 'entity_id': 'ghost', 'publisher_count': 1}
BIG_ANSWER = json.dumps({'id': 'big', 'data': BIG_DATA, 'x-medkit': BIG_X_MEDKIT}).encode()
STORED_FILE = {'href': GHOST_LINK, 'note': 'a JSON file stored as bulk data',
               'x-medkit': {'entity_id': 'ghost'}}
NESTED_FILE = f'{API_BASE_PATH}/components/cabinet/subcomponents/drawer/bulk-data/files/f1'
LONG_PEER = 'p' * 200
DUP_SERVED = f'{LONG_PEER}__dup'
# Each item names `dup` twice, and each name grows by the peer name and the separator
# when served: 60,000 items grow past kMaxServedIdRewriteGrowth (10 MB).
GROWING_CONFIGURATIONS = json.dumps({'items': [
    {'id': f'dup:p{i}', 'name': f'p{i}', 'x-medkit': {'source': 'dup'}} for i in range(60_000)
]}).encode()


class _Peer(http.server.BaseHTTPRequestHandler):
    GETS = {}

    def do_GET(self):  # noqa: N802
        if self.path == f'{API_BASE_PATH}/health':
            self._send(200, {'status': 'healthy', 'timestamp': 0})
        elif self.path in self.GETS:
            self._send(200, self.GETS[self.path])
        else:
            self._send(200, {'items': []})

    def _send(self, status, body, headers=()):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        for name, value in headers:
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


class _VendorPeer(_Peer):
    GETS = {
        f'{API_BASE_PATH}/apps': {'items': [
            {'id': 'camera_driver', 'name': 'Camera Driver'},
            {'id': 'mismatch_app', 'name': 'Mismatch'},
            {'id': 'dup', 'name': 'Dup'},
        ]},
        f'{API_BASE_PATH}/apps/camera_driver': {
            'id': 'camera_driver', 'name': 'Camera Driver', 'type': 'app'},
        f'{API_BASE_PATH}/apps/mismatch_app': {'id': 'admin', 'name': 'Admin', 'type': 'app'},
        f'{API_BASE_PATH}/apps/dup': {'id': 'dup', 'name': 'Dup', 'type': 'app'},
        f'{API_BASE_PATH}/apps/camera_driver/data/payload': DATA_ANSWER,
        f'{API_BASE_PATH}/apps/camera_driver/data/big': BIG_ANSWER,
    }

    def do_POST(self):  # noqa: N802
        length = int(self.headers.get('Content-Length', '0'))
        self.rfile.read(length)
        prefix = f'{API_BASE_PATH}/apps/camera_driver/operations/'
        if self.path == prefix + 'encoded/executions':
            location = f'{API_BASE_PATH}/apps/camera%5Fdriver/operations/encoded/executions/e1'
            self._send(202, {'id': 'e1', 'status': 'running'}, (('Location', location),))
        elif self.path == prefix + 'plain/executions':
            location = f'{API_BASE_PATH}/apps/camera_driver/operations/plain/executions/e2'
            self._send(202, {'id': 'e2', 'status': 'running'}, (('Location', location),))
        elif self.path == prefix + 'payload/executions':
            self._send(200, EXECUTION_ANSWER)
        else:
            self._send(404, {'error_code': 'resource-not-found', 'message': self.path})


class _HostilePeer(_Peer):
    GETS = {
        f'{API_BASE_PATH}/components': {'items': [{'id': 'sensor_y', 'name': 'Y'}]},
        f'{API_BASE_PATH}/components/sensor_y': {'id': 'sensor_y\n' + FORGED, 'name': 'Y'},
    }


class _VerbosePeer(_Peer):
    GETS = {
        f'{API_BASE_PATH}/components': {'items': [{'id': 'sensor_z', 'name': 'Z'}]},
        f'{API_BASE_PATH}/components/sensor_z': {'id': LONG_ID, 'name': 'Z'},
    }


class _FilePeer(_Peer):
    GETS = {
        f'{API_BASE_PATH}/components': {'items': [{'id': 'cabinet', 'name': 'Cabinet'}]},
        f'{API_BASE_PATH}/components/cabinet': {
            'id': 'cabinet', 'name': 'Cabinet', 'type': 'component'},
        f'{API_BASE_PATH}/components/cabinet/subcomponents': {
            'items': [{'id': 'drawer', 'name': 'Drawer'}]},
        f'{API_BASE_PATH}/components/drawer': {
            'id': 'drawer', 'name': 'Drawer', 'type': 'component',
            'x-medkit': {'parentComponentId': 'cabinet'}},
        NESTED_FILE: STORED_FILE,
    }


# The sources of an Area's log and fault lists: a Component's bare id and a node FQN.
PRESS_SOURCES = ['press', '/press/controller']
SERVED_PRESS = 'area_peer__press'


class _AreaPeer(_Peer):
    GETS = {
        f'{API_BASE_PATH}/areas': {'items': [{'id': 'press', 'name': 'Press'}]},
        f'{API_BASE_PATH}/areas/press': {'id': 'press', 'name': 'Press', 'type': 'area'},
        f'{API_BASE_PATH}/components': {'items': [{'id': 'press', 'name': 'Press PLC'}]},
        f'{API_BASE_PATH}/components/press': {
            'id': 'press', 'name': 'Press PLC', 'type': 'component'},
        f'{API_BASE_PATH}/areas/press/logs': {
            'items': [], 'x-medkit': {'entity_id': 'press', 'aggregation_sources': PRESS_SOURCES}},
        f'{API_BASE_PATH}/areas/press/faults': {
            'items': [], 'x-medkit': {'entity_id': 'press', 'aggregation_sources': PRESS_SOURCES}},
    }


class _LongNamedPeer(_Peer):
    GETS = {
        f'{API_BASE_PATH}/apps': {'items': [{'id': 'dup', 'name': 'Dup'}]},
        f'{API_BASE_PATH}/apps/dup': {'id': 'dup', 'name': 'Dup', 'type': 'app'},
        f'{API_BASE_PATH}/apps/dup/configurations': GROWING_CONFIGURATIONS,
    }


def generate_test_description():
    for port, handler in ((VENDOR_PORT, _VendorPeer), (HOSTILE_PORT, _HostilePeer),
                          (VERBOSE_PORT, _VerbosePeer), (FILE_PORT, _FilePeer),
                          (LONG_PORT, _LongNamedPeer), (AREA_PORT, _AreaPeer)):
        server = http.server.ThreadingHTTPServer(('127.0.0.1', port), handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()
    aggregator = create_gateway_node(
        port=AGG_PORT, name='stand_in_aggregator',
        extra_params={
            'server.host': '127.0.0.1',
            'refresh_interval_ms': 1000,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://127.0.0.1:{VENDOR_PORT}',
                                      f'http://127.0.0.1:{HOSTILE_PORT}',
                                      f'http://127.0.0.1:{VERBOSE_PORT}',
                                      f'http://127.0.0.1:{FILE_PORT}',
                                      f'http://127.0.0.1:{LONG_PORT}',
                                      f'http://127.0.0.1:{AREA_PORT}'],
            'aggregation.peer_names': ['vendor_peer', 'hostile_peer', 'verbose_peer',
                                       'file_peer', LONG_PEER, 'area_peer'],
        })
    return launch.LaunchDescription([
        aggregator, launch_testing.actions.ReadyToTest(),
    ]), {'aggregator': aggregator}


class TestPeerStandInForwarding(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        ids = set()
        while time.monotonic() < deadline:
            try:
                response = requests.get(f'{AGG_URL}/apps', timeout=5)
                if response.status_code == 200:
                    ids = {i.get('id') for i in response.json().get('items', [])}
                    if {'camera_driver', 'mismatch_app'} <= ids:
                        return
            except requests.RequestException:
                pass
            time.sleep(DISCOVERY_INTERVAL)
        raise AssertionError(f'vendor_peer never merged: {ids}')

    def _until(self, path, check):
        """Poll `path` on the aggregator until `check` holds for its 200 answer."""
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        body = None
        while time.monotonic() < deadline:
            response = requests.get(f'{AGG_URL}{path}', timeout=5)
            if response.status_code == 200:
                body = response.json()
                if check(body):
                    return
            time.sleep(DISCOVERY_INTERVAL)
        self.fail(f'{path} never matched: {body}')

    def _execute(self, operation):
        return requests.post(
            f'{AGG_URL}/apps/camera_driver/operations/{operation}/executions',
            json={}, timeout=15, allow_redirects=False)

    def _log_lines(self, proc_output, aggregator, anchor):
        proc_output.assertWaitFor(anchor, process=aggregator, timeout=DISCOVERY_TIMEOUT)
        text = ''.join(out.text.decode(errors='replace') for out in proc_output[aggregator])
        return text.splitlines()

    def test_a_plain_location_is_passed_on(self):
        response = self._execute('plain')
        self.assertEqual(response.status_code, 202, response.text)
        self.assertEqual(
            response.headers.get('Location'),
            f'{API_BASE_PATH}/apps/camera_driver/operations/plain/executions/e2')

    def test_a_percent_encoded_location_keeps_its_address(self):
        response = self._execute('encoded')
        self.assertEqual(response.status_code, 202, response.text)
        self.assertEqual(
            response.headers.get('Location'),
            f'{API_BASE_PATH}/apps/camera_driver/operations/encoded/executions/e1')

    def test_a_peer_detail_id_does_not_forge_a_log_line(self, proc_output, aggregator):
        lines = self._log_lines(proc_output, aggregator, 'FORGED-LINE')
        forged = [line for line in lines if line.startswith(FORGED)]
        context = [line for line in lines if 'sensor_y' in line or 'FORGED' in line]
        self.assertEqual(
            forged, [], f'a line the peer wrote starts a log line of its own: {context[:4]}')

    def test_a_long_peer_detail_id_is_cut_in_the_log_line(self, proc_output, aggregator):
        anchor = "answered the detail of Component 'sensor_z' as '"
        lines = self._log_lines(proc_output, aggregator, anchor)
        lines = [line for line in lines if anchor in line]
        self.assertTrue(lines)
        for line in lines:
            quoted = line.split(anchor, 1)[1]
            quoted_id = len(quoted) - len(quoted.lstrip('z'))
            self.assertGreaterEqual(quoted_id, 64, line[:200])
            self.assertLessEqual(quoted_id, QUOTED_BYTES, f'{len(line)} bytes: {line[:200]}')

    def test_a_data_payload_is_passed_on_as_sent(self):
        response = requests.get(f'{AGG_URL}/apps/camera_driver/data/payload', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json(), DATA_ANSWER)

    def test_an_execution_answer_is_passed_on_as_sent(self):
        response = self._execute('payload')
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json(), EXECUTION_ANSWER)

    def test_an_answer_past_the_value_bound_keeps_its_payload_and_drops_an_unknown_id(self):
        response = requests.get(f'{AGG_URL}/apps/camera_driver/data/big', timeout=30)
        self.assertEqual(response.status_code, 200, response.text[:200])
        body = response.json()
        self.assertEqual(body.get('data'), BIG_DATA)
        self.assertEqual(body.get('x-medkit'), {'status': 'data', 'publisher_count': 1})

    def test_a_json_file_under_a_nested_bulk_data_route_is_served_as_stored(self):
        self._until('/components/cabinet/subcomponents',
                    lambda body: 'drawer' in {i.get('id') for i in body.get('items', [])})
        response = requests.get(f'http://127.0.0.1:{AGG_PORT}{NESTED_FILE}', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json(), STORED_FILE)

    def test_an_answer_that_would_grow_past_the_bound_is_refused(self):
        self._until('/apps',
                    lambda body: DUP_SERVED in {i.get('id') for i in body.get('items', [])})
        response = requests.get(f'{AGG_URL}/apps/{DUP_SERVED}/configurations', timeout=30)
        self.assertEqual(response.status_code, 502, response.text[:300])
        self.assertEqual(response.json().get('vendor_code'), 'x-medkit-peer-invalid-response',
                         response.text)

    def test_an_area_lists_a_component_of_its_own_id_by_the_served_id(self):
        self._until('/components',
                    lambda body: SERVED_PRESS in {i.get('id') for i in body.get('items', [])})
        for collection in ('logs', 'faults'):
            response = requests.get(f'{AGG_URL}/areas/press/{collection}', timeout=15)
            self.assertEqual(response.status_code, 200, response.text)
            sources = response.json().get('x-medkit', {}).get('aggregation_sources')
            self.assertEqual(sources, [SERVED_PRESS, '/press/controller'], collection)

    def test_a_refused_detail_is_reported_as_an_invalid_answer(self):
        response = requests.get(f'{AGG_URL}/apps/mismatch_app', timeout=15)
        self.assertEqual(response.status_code, 502, response.text)
        self.assertEqual(response.json().get('vendor_code'), 'x-medkit-peer-invalid-response',
                         response.text)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with code {info.returncode}')
