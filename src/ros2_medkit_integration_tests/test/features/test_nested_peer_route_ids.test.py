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

"""Nested routes of renamed peer entities, and peer trees deeper than the read bound.

Two gateways, two DDS domains. The primary declares Component ``bay`` and Area
``blade``. The peer declares Area ``zone`` with subarea ``bay``, Component
``rack`` with subcomponent ``blade``, a chain of ten nested Areas ``d0``..``d9``
and a chain of ten nested Components ``k0``..``k9``. The primary serves the
peer's ``bay`` and ``blade`` as ``peer_b__bay`` and ``peer_b__blade``.
"""

import os
import tempfile
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    GATEWAY_STARTUP_INTERVAL,
    GATEWAY_STARTUP_TIMEOUT,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN = get_test_domain_id(0)
PEER_DOMAIN = get_test_domain_id(1)
PEER_NAME = 'peer_b'
CHAIN = 10


def _area_chain(level):
    indent = '  ' * (2 * level)
    lines = [f'{indent}  - id: d{level}']
    if level + 1 < CHAIN:
        lines.append(f'{indent}    subareas:')
        lines += _area_chain(level + 1)
    return lines


PRIMARY_MANIFEST_TEXT = '\n'.join([
    'manifest_version: "1.0"',
    'metadata:',
    '  name: primary',
    '  version: "0.1.0"',
    'config:',
    '  unmanifested_nodes: ignore',
    '  inherit_runtime_resources: false',
    'areas:',
    '  - id: blade',
    'components:',
    '  - id: bay',
    '    type: compute-unit',
    'apps: []',
]) + '\n'

PEER_MANIFEST_TEXT = '\n'.join(
    [
        'manifest_version: "1.0"',
        'metadata:',
        f'  name: {PEER_NAME}',
        '  version: "0.1.0"',
        'config:',
        '  unmanifested_nodes: ignore',
        '  inherit_runtime_resources: false',
        'areas:',
        '  - id: zone',
        '    subareas:',
        '      - id: bay',
    ]
    + _area_chain(0)
    + [
        'components:',
        '  - id: rack',
        '    type: compute-unit',
        '  - id: blade',
        '    type: compute-unit',
        '    parent_component_id: rack',
        '  - id: k0',
        '    type: compute-unit',
    ]
    + [
        line
        for i in range(1, CHAIN)
        for line in (
            f'  - id: k{i}', '    type: compute-unit', f'    parent_component_id: k{i - 1}')
    ]
    + ['apps: []']
) + '\n'


def _write(name, text):
    fd, path = tempfile.mkstemp(prefix=f'medkit_nested_{name}_', suffix='.yaml')
    os.write(fd, text.encode('utf-8'))
    os.close(fd)
    return path


PRIMARY_MANIFEST = _write('primary', PRIMARY_MANIFEST_TEXT)
PEER_MANIFEST = _write(PEER_NAME, PEER_MANIFEST_TEXT)


def _gateway(port, name, manifest_path, domain, aggregate=False):
    params = {
        'discovery.mode': 'manifest_only',
        'discovery.manifest_path': manifest_path,
        'discovery.manifest_strict_validation': False,
    }
    if aggregate:
        params.update({
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{PEER_PORT}'],
            'aggregation.peer_names': [PEER_NAME],
        })
    return create_gateway_node(
        name=name, port=port, extra_params=params, extra_env={'ROS_DOMAIN_ID': str(domain)})


def generate_test_description():
    primary = _gateway(
        PRIMARY_PORT, 'nested_primary', PRIMARY_MANIFEST, PRIMARY_DOMAIN, aggregate=True)
    peer = _gateway(PEER_PORT, 'nested_peer_b', PEER_MANIFEST, PEER_DOMAIN)
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN)),
        primary,
        peer,
        launch_testing.actions.ReadyToTest(),
    ]), {'primary': primary, 'peer': peer}


def _status(url):
    return requests.get(url, timeout=5).status_code


class TestNestedPeerRouteIds(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        for path in (PRIMARY_MANIFEST, PEER_MANIFEST):
            cls.addClassCleanup(lambda p=path: os.path.exists(p) and os.unlink(p))
        for label, url in (('primary', PRIMARY_URL), ('peer', PEER_URL)):
            deadline = time.monotonic() + GATEWAY_STARTUP_TIMEOUT
            while True:
                try:
                    if requests.get(f'{url}/health', timeout=2).ok:
                        break
                except requests.exceptions.RequestException:
                    pass
                if time.monotonic() > deadline:
                    raise AssertionError(f'{label} not healthy')
                time.sleep(GATEWAY_STARTUP_INTERVAL)
        # One refresh carries all of these: once they are served, the merge has run.
        wanted = [
            f'/areas/{PEER_NAME}__bay', f'/components/{PEER_NAME}__blade',
            '/areas/d8', '/components/k8']
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        last = {}
        while True:
            try:
                last = {route: _status(f'{PRIMARY_URL}{route}') for route in wanted}
                if all(code == 200 for code in last.values()):
                    return
            except requests.exceptions.RequestException as exc:
                last = {'error': str(exc)}
            if time.monotonic() > deadline:
                raise AssertionError(f'peer entities not merged: {last}')
            time.sleep(DISCOVERY_INTERVAL)

    def test_01_peer_serves_its_nested_route_by_its_own_id(self):
        self.assertEqual(_status(f'{PEER_URL}/areas/zone/subareas/bay/bulk-data'), 200)
        self.assertEqual(
            _status(f'{PEER_URL}/areas/zone/subareas/{PEER_NAME}__bay/bulk-data'), 404)
        self.assertEqual(_status(f'{PEER_URL}/components/rack/subcomponents/blade/bulk-data'), 200)

    def test_02_top_level_route_of_a_renamed_subarea_reaches_the_peer(self):
        self.assertEqual(_status(f'{PRIMARY_URL}/areas/{PEER_NAME}__bay/bulk-data'), 200)

    def test_03_nested_route_of_a_renamed_subarea_reaches_the_peer(self):
        r = requests.get(
            f'{PRIMARY_URL}/areas/zone/subareas/{PEER_NAME}__bay/bulk-data', timeout=5)
        self.assertEqual(r.status_code, 200, r.text)

    def test_04_top_level_route_of_a_renamed_subcomponent_reaches_the_peer(self):
        self.assertEqual(_status(f'{PRIMARY_URL}/components/{PEER_NAME}__blade/bulk-data'), 200)

    def test_05_nested_route_of_a_renamed_subcomponent_reaches_the_peer(self):
        r = requests.get(
            f'{PRIMARY_URL}/components/rack/subcomponents/{PEER_NAME}__blade/bulk-data', timeout=5)
        self.assertEqual(r.status_code, 200, r.text)

    def test_06_deepest_area_of_the_peer_is_served(self):
        self.assertEqual(_status(f'{PEER_URL}/areas/d{CHAIN - 1}'), 200)
        listed = requests.get(f'{PRIMARY_URL}/areas/d{CHAIN - 2}/subareas', timeout=5)
        listed_ids = [item.get('id') for item in listed.json().get('items', [])]
        r = requests.get(f'{PRIMARY_URL}/areas/d{CHAIN - 1}', timeout=5)
        self.assertEqual(
            r.status_code, 200,
            f'd{CHAIN - 1} is listed under d{CHAIN - 2} as {listed_ids} '
            f'but its detail answers: {r.text}')

    def test_07_deepest_component_of_the_peer_is_served(self):
        self.assertEqual(_status(f'{PEER_URL}/components/k{CHAIN - 1}'), 200)
        r = requests.get(f'{PRIMARY_URL}/components/k{CHAIN - 1}', timeout=5)
        self.assertEqual(r.status_code, 200, r.text)


@launch_testing.post_shutdown_test()
class TestNestedPeerRouteIdsShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
