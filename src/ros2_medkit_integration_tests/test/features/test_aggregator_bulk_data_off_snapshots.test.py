#!/usr/bin/env python3
# Copyright 2026 selfpatch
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

"""A peer's fault detail loses the rosbag links the aggregator cannot serve.

The aggregator runs with ``bulk_data.enabled: false``. A stand-in peer answers
a fault detail of its App ``cam`` with two snapshots: a freeze frame and a
rosbag whose ``bulk_data_uri`` points under ``bulk-data``. That link would
answer 404 at the aggregator, so the forwarded detail keeps the freeze frame
and drops the rosbag snapshot, as a local fault detail does (issue #797).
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
PEER_PORT = get_test_port(1)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
PEER_URL = f'http://127.0.0.1:{PEER_PORT}{API_BASE_PATH}'
PEER_NAME = 'stand_in'
APP = 'cam'
CODE = 'LENS_FOGGED'

FREEZE_FRAME = {'type': 'freeze_frame', 'name': 'temperature', 'data': {'value': 41.5}}
ROSBAG = {'type': 'rosbag', 'name': CODE,
          'bulk_data_uri': f'{API_BASE_PATH}/apps/{APP}/bulk-data/rosbags/{CODE}',
          'size_bytes': 1024, 'format': 'mcap'}
FAULT_ANSWER = {
    'item': {'code': CODE, 'fault_name': CODE, 'severity': 2, 'status': {}},
    'environment_data': {'extended_data_records': {}, 'snapshots': [FREEZE_FRAME, ROSBAG]},
    'x-medkit': {'entity_id': APP},
}


class _StandInPeer(http.server.BaseHTTPRequestHandler):
    GETS = {
        f'{API_BASE_PATH}/apps': json.dumps({'items': [{'id': APP, 'name': 'Camera'}]}),
        f'{API_BASE_PATH}/apps/{APP}': json.dumps({'id': APP, 'name': 'Camera', 'type': 'app'}),
        f'{API_BASE_PATH}/apps/{APP}/faults/{CODE}': json.dumps(FAULT_ANSWER),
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


def generate_test_description():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', PEER_PORT), _StandInPeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    aggregator = create_gateway_node(
        port=AGG_PORT, name='bulk_data_off_aggregator',
        extra_params={
            'server.host': '127.0.0.1',
            'bulk_data.enabled': False,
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


class TestAggregatorBulkDataOffSnapshots(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        ids = set()
        while time.monotonic() < deadline:
            try:
                response = requests.get(f'{AGG_URL}/apps', timeout=5)
                if response.status_code == 200:
                    ids = {i.get('id') for i in response.json().get('items', [])}
                    if APP in ids:
                        return
            except requests.RequestException:
                pass
            time.sleep(DISCOVERY_INTERVAL)
        raise AssertionError(f'peer App never merged: {ids}')

    def test_01_peer_detail_has_both_snapshots(self):
        """Anti-vacuous: the peer itself answers with the rosbag link."""
        body = requests.get(f'{PEER_URL}/apps/{APP}/faults/{CODE}', timeout=10).json()
        types = [s['type'] for s in body['environment_data']['snapshots']]
        self.assertEqual(types, ['freeze_frame', 'rosbag'])

    def test_02_forwarded_detail_drops_the_rosbag_snapshot(self):
        """The aggregator keeps the freeze frame and drops the rosbag link."""
        response = requests.get(f'{AGG_URL}/apps/{APP}/faults/{CODE}', timeout=10)
        self.assertEqual(response.status_code, 200, response.text)
        snapshots = response.json()['environment_data']['snapshots']
        self.assertEqual([s['type'] for s in snapshots], ['freeze_frame'], snapshots)
        self.assertNotIn('bulk_data_uri', json.dumps(response.json()))
        # The link it would have carried is not served here.
        response = requests.get(f'{AGG_URL}/apps/{APP}/bulk-data/rosbags/{CODE}', timeout=10)
        self.assertEqual(response.status_code, 404, response.text)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'Process {info.process_name} exited with {info.returncode}',
            )
