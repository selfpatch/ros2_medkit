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

"""A forwarded error of a collection the role holds in part says nothing but its status.

The peer here is a small HTTP server in the test process, standing for a peer behind a
proxy: it declares one app and answers the app's collections with errors of three
shapes, a JSON object, a JSON array and an HTML page. Each names an item the role may
not read. The gateway under test is a real process that forwards to it.
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port
from ros2_medkit_test_utils.launch_helpers import create_gateway_node
from ros2_medkit_test_utils.role_access import gateway_params, RoleClient
from ros2_medkit_test_utils.ros_graph import wait_until

PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
APP = 'fake_app'
HIDDEN = 'hidden_item_name'

# Collection -> (status, content type, body) of the peer's answer to a forwarded GET.
ERRORS = {
    'data': (503, 'application/json',
             json.dumps({'error_code': 'service-unavailable', 'message': HIDDEN})),
    'configurations': (500, 'application/json', json.dumps([HIDDEN])),
    'faults': (502, 'text/html', f'<html><body>Bad gateway: {HIDDEN}</body></html>'),
}

LISTS = {
    ('viewer', 'GET'): [f'/apps/{APP}/{family}/granted' for family in ERRORS],
}


class FakePeer(BaseHTTPRequestHandler):
    """A peer that declares one app and fails every forwarded collection of it."""

    def log_message(self, *args):
        pass

    def send(self, status, content_type, body):
        payload = body.encode()
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        path = self.path.split('?')[0]
        items = {'items': []}
        collections = {f'/api/v1/apps/{APP}/{family}': family for family in ERRORS}
        if path == '/api/v1/health':
            self.send(200, 'application/json', json.dumps({'status': 'healthy'}))
        elif path == '/api/v1/apps':
            self.send(200, 'application/json',
                      json.dumps({'items': [{'id': APP, 'name': APP}]}))
        elif path in ('/api/v1/areas', '/api/v1/components', '/api/v1/functions',
                      f'/api/v1/apps/{APP}/operations'):
            self.send(200, 'application/json', json.dumps(items))
        elif path in collections and self.headers.get('X-Medkit-No-Fan-Out'):
            # The entity sync reads the app's data without fan-out.
            self.send(200, 'application/json', json.dumps(items))
        elif path in collections:
            self.send(*ERRORS[collections[path]])
        else:
            self.send(404, 'application/json',
                      json.dumps({'error_code': 'resource-not-found', 'message': path}))


@pytest.mark.launch_test
def generate_test_description():
    server = ThreadingHTTPServer(('127.0.0.1', PEER_PORT), FakePeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    gateway = create_gateway_node(
        port=PORT, name='fe_gw',
        extra_params=gateway_params(
            LISTS, prefix='fe',
            extra={'auth.hide_inaccessible': True,
                   'aggregation.enabled': True,
                   'aggregation.timeout_ms': 5000,
                   'aggregation.announce': False,
                   'aggregation.discover': False,
                   'aggregation.peer_urls': [f'http://127.0.0.1:{PEER_PORT}'],
                   'aggregation.peer_names': ['fake_peer']}))
    description = launch.LaunchDescription([gateway, launch_testing.actions.ReadyToTest()])
    return description, {'gw': gateway}


_state = {}


def gateway():
    if 'c' not in _state:
        c = RoleClient(PORT, prefix='fe')

        def merged():
            apps = c.request('admin', 'GET', '/apps')
            return apps.ok and APP in {i['id'] for i in apps.json().get('items', [])}

        wait_until(merged, timeout=60.0, interval=0.5, message=f'{APP} not merged from the peer')
        _state['c'] = c
    return _state['c']


class TestForwardedCollectionErrors(unittest.TestCase):

    def setUp(self):
        self.c = gateway()

    def check(self, family, expected_body):
        status, _, body = ERRORS[family]
        path = f'/apps/{APP}/{family}'
        admin = self.c.request('admin', 'GET', path)
        self.assertEqual((admin.status_code, admin.text), (status, body), path)
        viewer = self.c.request('viewer', 'GET', path)
        self.assertEqual(viewer.status_code, status, f'{path}: {viewer.text[:300]}')
        self.assertNotIn(HIDDEN, viewer.text, path)
        self.assertEqual(viewer.json(), expected_body, path)
        content_type = viewer.headers.get('Content-Type', '').split(';')[0]
        self.assertEqual(content_type, 'application/json', path)

    def test_a_json_object(self):
        self.check('data', {'error_code': 'service-unavailable', 'message': 'The request failed'})

    def test_a_json_array(self):
        self.check('configurations', {'message': 'The request failed'})

    def test_a_page_that_is_not_json(self):
        self.check('faults', {'message': 'The request failed'})


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=gw)
