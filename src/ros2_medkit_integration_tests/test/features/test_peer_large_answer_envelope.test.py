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

"""The envelope of a forwarded answer past the value bound names the served entity.

The aggregator declares App ``cam`` in its manifest. A stand-in peer declares
App ``cam`` too, so the aggregator serves the peer's copy as ``stand_in__cam``.
The peer answers a data read and a fault detail of ``cam`` twice: once small,
once with more than a million values in the payload. Each answer names ``cam``
in its envelope (``x-medkit.entity_id``, a snapshot's ``bulk_data_uri``), and
its payload holds the same strings under the same keys. Another data read
nests its payload past the depth bound, and a third is past the size limit of
a forwarded answer. Two more large answers cannot be outlined: one names
``x-medkit.entity_id`` twice, one holds more ``items`` than the value bound. An
operation detail past the value bound ends an object and an array with an
entity the peer never declared.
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
PEER_PORT = get_test_port(1)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
PEER_NAME = 'stand_in'
APP = 'cam'
SERVED = f'{PEER_NAME}__{APP}'
# More values than kMaxPeerJsonValues (1000000).
BIG = [0] * 1_100_000
# A payload that names the peer's entity where an envelope would.
BIG_PAYLOAD = {'x-medkit': {'entity_id': APP}, 'id': APP, 'href': f'{API_BASE_PATH}/apps/{APP}',
               'items': [{'x-medkit': {'entity_id': APP}}], 'pixels': BIG}
BIG_SNAPSHOT = {'bulk_data_uri': f'/apps/{APP}/bulk-data/rosbags/BIG', 'pixels': BIG}
# Nested deeper than kMaxPeerJsonDepth (64), and naming the peer's entity at the bottom.
DEEP = APP
for _ in range(100):
    DEEP = [DEEP]
DEEP_PAYLOAD = {'x-medkit': {'entity_id': APP}, 'nested': DEEP}
# Large answers the text rewrite does not outline, passed on as sent.
DUPLICATE_ANSWER = ('{"id": "duplicate", "data": ' + json.dumps(BIG) +
                    f', "x-medkit": {{"entity_id": "{APP}", "entity_id": "{APP}"}}}}')
CAPPED_ANSWER = json.dumps({'id': 'capped', 'items': BIG, 'x-medkit': {'entity_id': APP}})
# `ghost` is no entity of the peer: removed as the last member and the last element.
TAIL_ANSWER = json.dumps({
    'item': {'id': 'calibrate', 'name': 'calibrate',
             'x-medkit': {'member_ids': [APP, 'ghost'], 'entity_id': 'ghost'}},
    'schema': BIG})
# Past MAX_PEER_RESPONSE_SIZE (10 MiB) as JSON text.
HUGE = [0] * 4_000_000
ROS2 = {'topic': '/cam/image', 'type': 'sensor_msgs/msg/Image'}


def _data_answer(data_id, data):
    return {'id': data_id, 'data': data,
            'x-medkit': {'ros2': ROS2, 'entity_id': APP, 'status': 'data'}}


def _fault_answer(code, snapshot_data):
    snapshot = {'type': 'rosbag', 'name': code,
                'bulk_data_uri': f'/apps/{APP}/bulk-data/rosbags/{code}'}
    if snapshot_data is not None:
        snapshot['data'] = snapshot_data
    return {'item': {'code': code, 'fault_name': code, 'severity': 2, 'status': {}},
            'environment_data': {'extended_data_records': {}, 'snapshots': [snapshot]},
            'x-medkit': {'entity_id': APP}}


AGG_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Aggregator"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
components:
  - id: local-ecu
    name: "Local ECU"
apps:
  - id: {APP}
    name: "Camera (local)"
    is_located_on: local-ecu
"""


class _StandInPeer(http.server.BaseHTTPRequestHandler):
    GETS = {
        f'{API_BASE_PATH}/apps': json.dumps({'items': [{'id': APP, 'name': 'Camera (peer)'}]}),
        f'{API_BASE_PATH}/apps/{APP}': json.dumps(
            {'id': APP, 'name': 'Camera (peer)', 'type': 'app'}),
        f'{API_BASE_PATH}/apps/{APP}/data/small': json.dumps(_data_answer('small', {'v': 1})),
        f'{API_BASE_PATH}/apps/{APP}/data/big': json.dumps(_data_answer('big', BIG_PAYLOAD)),
        f'{API_BASE_PATH}/apps/{APP}/data/deep': json.dumps(_data_answer('deep', DEEP_PAYLOAD)),
        f'{API_BASE_PATH}/apps/{APP}/data/huge': json.dumps(_data_answer('huge', HUGE)),
        f'{API_BASE_PATH}/apps/{APP}/data/duplicate': DUPLICATE_ANSWER,
        f'{API_BASE_PATH}/apps/{APP}/data/capped': CAPPED_ANSWER,
        f'{API_BASE_PATH}/apps/{APP}/operations/calibrate': TAIL_ANSWER,
        f'{API_BASE_PATH}/apps/{APP}/faults/SMALL': json.dumps(_fault_answer('SMALL', None)),
        f'{API_BASE_PATH}/apps/{APP}/faults/BIG': json.dumps(_fault_answer('BIG', BIG_SNAPSHOT)),
    }

    def do_GET(self):  # noqa: N802
        if self.path == f'{API_BASE_PATH}/health':
            body = json.dumps({'status': 'healthy', 'timestamp': 0})
        else:
            body = self.GETS.get(self.path, json.dumps({'items': []}))
        data = body.encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


def _write(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_large_envelope_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', PEER_PORT), _StandInPeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    aggregator = create_gateway_node(
        port=AGG_PORT, name='large_envelope_aggregator',
        extra_params={
            'server.host': '127.0.0.1',
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write(AGG_MANIFEST),
            'discovery.manifest_strict_validation': False,
            'refresh_interval_ms': 1000,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://127.0.0.1:{PEER_PORT}'],
            'aggregation.peer_names': [PEER_NAME],
        })
    return launch.LaunchDescription([
        aggregator, launch_testing.actions.ReadyToTest(),
    ]), {'aggregator': aggregator}


class TestPeerLargeAnswerEnvelope(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        ids = set()
        while time.monotonic() < deadline:
            try:
                response = requests.get(f'{AGG_URL}/apps', timeout=5)
                if response.status_code == 200:
                    ids = {i.get('id') for i in response.json().get('items', [])}
                    if {APP, SERVED} <= ids:
                        return
            except requests.RequestException:
                pass
            time.sleep(DISCOVERY_INTERVAL)
        raise AssertionError(f'peer App never merged renamed: {ids}')

    def _get(self, path):
        return requests.get(f'{AGG_URL}/apps/{SERVED}/{path}', timeout=30)

    def _read(self, path):
        response = self._get(path)
        self.assertEqual(response.status_code, 200, response.text[:300])
        return response.json()

    def test_a_small_data_read_names_the_served_entity(self):
        body = self._read('data/small')
        self.assertEqual(body.get('x-medkit', {}).get('entity_id'), SERVED, body)

    def test_a_data_read_past_the_value_bound_names_the_served_entity(self):
        body = self._read('data/big')
        self.assertEqual(body.get('x-medkit'),
                         {'ros2': ROS2, 'entity_id': SERVED, 'status': 'data'})

    def test_a_data_payload_past_the_value_bound_is_passed_on_as_sent(self):
        body = self._read('data/big')
        self.assertEqual(body.get('id'), 'big')
        payload = body.get('data', {})
        self.assertEqual(len(payload.get('pixels', [])), len(BIG))
        self.assertEqual(payload, BIG_PAYLOAD,
                         {k: v for k, v in payload.items() if k != 'pixels'})

    def test_a_data_read_past_the_depth_bound_names_the_served_entity(self):
        body = self._read('data/deep')
        self.assertEqual(body.get('x-medkit'),
                         {'ros2': ROS2, 'entity_id': SERVED, 'status': 'data'})
        self.assertEqual(body.get('data'), DEEP_PAYLOAD)

    def test_a_data_read_past_the_size_limit_is_refused_as_before(self):
        response = self._get('data/huge')
        self.assertEqual(response.status_code, 502, response.text[:300])
        body = response.json()
        self.assertEqual(body.get('vendor_code'), 'x-medkit-peer-unavailable', body)
        self.assertIn('exceeds size limit', body.get('message', ''), body)

    def test_an_answer_naming_an_envelope_field_twice_is_passed_on_as_sent(self):
        response = self._get('data/duplicate')
        self.assertEqual(response.status_code, 200, response.text[:300])
        self.assertEqual(response.content, DUPLICATE_ANSWER.encode(), response.text[-200:])

    def test_an_answer_with_more_envelope_entries_than_the_bound_is_passed_on_as_sent(self):
        response = self._get('data/capped')
        self.assertEqual(response.status_code, 200, response.text[:300])
        self.assertEqual(response.content, CAPPED_ANSWER.encode(), response.text[-200:])

    def test_a_field_removed_at_the_end_of_an_object_and_an_array_leaves_valid_json(self):
        body = self._read('operations/calibrate')
        self.assertEqual(body['item'].get('x-medkit'), {'member_ids': [SERVED]}, body['item'])
        self.assertEqual(len(body.get('schema', [])), len(BIG))

    def test_a_small_fault_snapshot_links_the_served_entity(self):
        body = self._read('faults/SMALL')
        uri = body['environment_data']['snapshots'][0].get('bulk_data_uri')
        self.assertEqual(uri, f'/apps/{SERVED}/bulk-data/rosbags/SMALL', body)

    def test_a_fault_snapshot_past_the_value_bound_links_the_served_entity(self):
        body = self._read('faults/BIG')
        snapshot = body['environment_data']['snapshots'][0]
        self.assertEqual(
            snapshot.get('bulk_data_uri'),
            f'/apps/{SERVED}/bulk-data/rosbags/BIG',
            {k: v for k, v in snapshot.items() if k != 'data'})
        self.assertEqual(body.get('x-medkit'), {'entity_id': SERVED})
        # The snapshot's payload holds the peer's link as sent.
        self.assertEqual(snapshot.get('data'), BIG_SNAPSHOT,
                         {k: v for k, v in snapshot.get('data', {}).items() if k != 'pixels'})


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with code {info.returncode}')
