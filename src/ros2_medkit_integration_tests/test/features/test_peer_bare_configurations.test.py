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

"""Bare configurations of a stand-in peer, placed by owner or by App count.

The aggregator and a stand-in peer both declare four Functions. The peer lists
the configurations of each one bare, with no source:

- ``one_app`` hosts one peer App, and the list names no owners
  (no ``x-medkit.parameters``): the one App is the owner;
- ``two_apps`` hosts two peer Apps, and the list names no owners: nothing
  places the item;
- ``ghost_owner`` names ``ghost``, an App the peer never declared, as the owner;
- ``unnamed_owner`` names owners, but none for the listed item.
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
    get_time_scale,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

AGG_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
AGG_URL = f'http://127.0.0.1:{AGG_PORT}{API_BASE_PATH}'
PEER_NAME = 'stand_in'
PARAM = 'gain'
# Once the peer's Apps are merged, its answer is in the first list; this only covers a slow peer.
ANSWER_TIMEOUT = 15.0 * get_time_scale()
DROP_REASON = 'listed with no source, and no member served here is named as its owner'
BARE_ITEMS = {'items': [{'id': PARAM, 'name': PARAM, 'type': 'parameter'}]}


def _owners(*owners):
    return {'parameters': [
        {'name': name, 'value': 1.0, 'x-medkit': {'source': source, 'node': f'/{source}'}}
        for name, source in owners]}


# Function: (peer Apps it hosts, the peer's configuration list).
FUNCTIONS = {
    'one_app': (['solo'], BARE_ITEMS),
    'two_apps': (['left', 'right'], BARE_ITEMS),
    'ghost_owner': (['owned'], dict(BARE_ITEMS, **{'x-medkit': _owners((PARAM, 'ghost'))})),
    'unnamed_owner': (['listed'], dict(BARE_ITEMS, **{'x-medkit': _owners(('other', 'listed'))})),
}
APPS = [app for hosts, _ in FUNCTIONS.values() for app in hosts]

AGG_MANIFEST = """\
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
  - id: local_host
    name: "Local host"
    is_located_on: local-ecu
functions:
""" + ''.join(
    f'  - id: {function}\n    name: "{function}"\n    hosted_by:\n      - local_host\n'
    for function in FUNCTIONS)


def _peer_answers():
    answers = {
        f'{API_BASE_PATH}/apps': {'items': [{'id': app, 'name': app} for app in APPS]},
        f'{API_BASE_PATH}/functions': {
            'items': [{'id': function, 'name': function} for function in FUNCTIONS]},
    }
    for app in APPS:
        answers[f'{API_BASE_PATH}/apps/{app}'] = {'id': app, 'name': app, 'type': 'app'}
    for function, (hosts, configurations) in FUNCTIONS.items():
        answers[f'{API_BASE_PATH}/functions/{function}'] = {
            'id': function, 'name': function, 'type': 'function', 'x-medkit': {'hosts': hosts}}
        answers[f'{API_BASE_PATH}/functions/{function}/configurations'] = configurations
    return answers


class _StandInPeer(http.server.BaseHTTPRequestHandler):
    GETS = _peer_answers()

    def do_GET(self):  # noqa: N802
        if self.path == f'{API_BASE_PATH}/health':
            body = {'status': 'healthy', 'timestamp': 0}
        else:
            body = self.GETS.get(self.path, {'items': []})
        data = json.dumps(body).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


def _write(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_bare_configurations_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    server = http.server.ThreadingHTTPServer(('127.0.0.1', PEER_PORT), _StandInPeer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    aggregator = create_gateway_node(
        port=AGG_PORT, name='bare_configurations_aggregator',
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


class TestPeerBareConfigurations(unittest.TestCase):

    def _poll(self, path, check, timeout=DISCOVERY_TIMEOUT):
        """GET `path` until `check` is true of its 200 body; return the body."""
        deadline = time.monotonic() + timeout
        body = None
        while time.monotonic() < deadline:
            try:
                response = requests.get(f'{AGG_URL}/{path}', timeout=15)
                if response.status_code == 200:
                    body = response.json()
                    if check(body):
                        return body
            except requests.RequestException:
                pass
            time.sleep(DISCOVERY_INTERVAL)
        self.fail(f'{path} never matched: {body}')

    def _configurations(self, function):
        hosts = set(FUNCTIONS[function][0])
        self._poll(f'functions/{function}/hosts',
                   lambda body: hosts <= {i.get('id') for i in body.get('items', [])})
        return self._poll(
            f'functions/{function}/configurations',
            lambda body: 'failed_peers' not in body.get('x-medkit', {}) and (
                body.get('items') or body.get('x-medkit', {}).get('peer_dropped_items')),
            ANSWER_TIMEOUT)

    def test_a_list_naming_no_owners_is_qualified_by_the_one_app(self):
        body = self._configurations('one_app')
        items = [(i.get('id'), i.get('x-medkit', {}).get('source')) for i in body['items']]
        self.assertEqual(items, [(f'solo:{PARAM}', 'solo')], body)
        self.assertNotIn('peer_dropped_items', body.get('x-medkit', {}), body)

    def _assert_dropped(self, function):
        body = self._configurations(function)
        self.assertEqual(body.get('items'), [], body)
        self.assertEqual(body['x-medkit'].get('peer_dropped_items'),
                         [{'peer': '', 'reason': DROP_REASON, 'source_id': PARAM}], body)

    def test_a_list_naming_no_owners_with_two_apps_reports_the_item_dropped(self):
        self._assert_dropped('two_apps')

    def test_an_owner_the_peer_never_declared_reports_the_item_dropped(self):
        self._assert_dropped('ghost_owner')

    def test_a_list_naming_no_owner_for_the_item_reports_it_dropped(self):
        self._assert_dropped('unnamed_owner')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with code {info.returncode}')
