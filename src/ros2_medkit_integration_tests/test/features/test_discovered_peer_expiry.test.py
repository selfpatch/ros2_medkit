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

"""A peer found over mDNS that stays unhealthy past the bound is removed.

The primary has two peers. ``configured_peer`` is named in its configuration.
``discovered_peer`` announces itself over mDNS, on a service name used by this
test alone. Both declare one Component in a manifest, so both are retained
while they are silent.

1 Both peers are merged.
2 The configured peer is killed first, then the discovered one, so the
  configured peer has been unhealthy longer than the discovered one. Once the
  discovered peer has been unhealthy for ``aggregation.discovered_peer_expiry_ms``
  it leaves ``/health`` and its Component leaves the tree. The configured peer
  stays, offline, and its Component stays, retained with ``available: false``.
3 A replacement of the discovered peer announces again and is added again.

The discovered peer listens on every interface, without authentication: a
discovered peer's URL is the source address of its mDNS answer, and a loopback
address is refused.
"""

import os
import signal
import tempfile
import time
import unittest

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PRIMARY_PORT = get_test_port(0)
DISCOVERED_PORT = get_test_port(1)
CONFIGURED_PORT = get_test_port(2)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'

DISCOVERED = 'discovered_peer'
CONFIGURED = 'configured_peer'
DISCOVERED_ECU = 'discovered_ecu'
CONFIGURED_ECU = 'configured_ecu'
EXPIRY_MS = 3000
SERVICE = f'_medkit-expiry-{os.getpid()}._tcp.local'

GATE = os.path.join(tempfile.gettempdir(), f'medkit_peer_expiry_gate_{os.getpid()}')
_KILLED_PIDS = set()


def _manifest(component_id):
    fd, path = tempfile.mkstemp(prefix=f'medkit_peer_expiry_{component_id}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as handle:
        handle.write(
            'manifest_version: "1.0"\n'
            'metadata:\n'
            f'  name: {component_id}\n'
            '  version: "1.0.0"\n'
            'config:\n'
            '  unmanifested_nodes: ignore\n'
            'components:\n'
            f'  - id: {component_id}\n'
            f'    name: {component_id}\n'
            'apps: []\n')
    return path


def _manifest_params(component_id):
    return {
        'discovery.mode': 'manifest_only',
        'discovery.manifest_path': _manifest(component_id),
        'discovery.manifest_strict_validation': False,
    }


def _remove_gate():
    if os.path.exists(GATE):
        try:
            os.unlink(GATE)
        except OSError:
            pass


def generate_test_description():
    primary = create_gateway_node(
        name='expiry_primary',
        port=PRIMARY_PORT,
        extra_params={
            **_manifest_params('primary_ecu'),
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 2000,
            'aggregation.announce': False,
            'aggregation.discover': True,
            'aggregation.mdns_service': SERVICE,
            'aggregation.mdns_name': 'expiry_primary',
            'aggregation.discovered_peer_expiry_ms': EXPIRY_MS,
            'aggregation.peer_urls': [f'http://localhost:{CONFIGURED_PORT}'],
            'aggregation.peer_names': [CONFIGURED],
        },
    )
    discovered_params = {
        **_manifest_params(DISCOVERED_ECU),
        'server.host': '0.0.0.0',
        'server.allow_unauthenticated_remote': True,
        'aggregation.enabled': True,
        'aggregation.announce': True,
        'aggregation.discover': False,
        'aggregation.mdns_service': SERVICE,
        'aggregation.mdns_name': DISCOVERED,
    }
    discovered_env = {'ROS_DOMAIN_ID': str(get_test_domain_id(1))}
    discovered = create_gateway_node(name='expiry_discovered', port=DISCOVERED_PORT,
                                     extra_params=discovered_params, extra_env=discovered_env)
    replacement = create_gateway_node(name='expiry_discovered_again', port=DISCOVERED_PORT,
                                      extra_params=discovered_params, extra_env=discovered_env)
    configured = create_gateway_node(name='expiry_configured', port=CONFIGURED_PORT,
                                     extra_params=_manifest_params(CONFIGURED_ECU),
                                     extra_env={'ROS_DOMAIN_ID': str(get_test_domain_id(2))})
    gate = ExecuteProcess(cmd=['sh', '-c', f'while [ ! -e "{GATE}" ]; do sleep 0.2; done'],
                          name='expiry_gate', output='screen')
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(get_test_domain_id(0))),
            primary,
            discovered,
            configured,
            gate,
            RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=[replacement])),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'discovered_peer': discovered, 'configured_peer': configured},
    )


def _poll(predicate, timeout=DISCOVERY_TIMEOUT):
    deadline = time.monotonic() + timeout
    while True:
        try:
            value = predicate()
        except (requests.exceptions.RequestException, ValueError):
            value = None
        if value is not None or time.monotonic() >= deadline:
            return value
        time.sleep(DISCOVERY_INTERVAL)


def _peers():
    r = requests.get(f'{PRIMARY_URL}/health', timeout=5)
    return {p.get('name'): p.get('status') for p in r.json().get('peers', [])}


def _components():
    r = requests.get(f'{PRIMARY_URL}/components', timeout=5)
    return {item.get('id'): item for item in r.json().get('items', [])}


class TestDiscoveredPeerExpiry(unittest.TestCase):
    """Runs in name order: test_2 kills both peers, test_3 replaces the discovered one."""

    expired = False

    @classmethod
    def setUpClass(cls):
        cls.addClassCleanup(_remove_gate)
        _remove_gate()

    def test_1_both_peers_are_merged(self):
        merged = _poll(lambda: True if (
            _peers().get(DISCOVERED) == 'online' and _peers().get(CONFIGURED) == 'online'
            and {DISCOVERED_ECU, CONFIGURED_ECU} <= set(_components())) else None)
        self.assertTrue(merged, f'peers={_poll(_peers, 0)} '
                                f'components={sorted(_poll(_components, 0) or [])}')

    def test_2_a_discovered_peer_expires_and_a_configured_one_stays(
            self, discovered_peer, configured_peer):
        for peer in (configured_peer, discovered_peer):
            pid = peer.process_details['pid']
            _KILLED_PIDS.add(pid)
            os.kill(pid, signal.SIGKILL)
            if peer is configured_peer:
                offline = _poll(lambda: True if _peers().get(CONFIGURED) == 'offline' else None)
                self.assertTrue(offline, f'{CONFIGURED} never marked offline: {_poll(_peers, 0)}')

        removed = _poll(lambda: True if (
            DISCOVERED not in _peers() and DISCOVERED_ECU not in _components()) else None)
        self.assertTrue(removed, f'the discovered peer was kept: peers={_poll(_peers, 0)} '
                                 f'components={sorted(_poll(_components, 0) or [])}')

        self.assertEqual(_peers().get(CONFIGURED), 'offline', 'the configured peer was removed')
        components = _components()
        self.assertIn(CONFIGURED_ECU, components, "the configured peer's Component left the tree")
        self.assertIs(components[CONFIGURED_ECU].get('x-medkit', {}).get('available'), False,
                      components[CONFIGURED_ECU])
        type(self).expired = True

    def test_3_a_removed_peer_that_announces_again_is_added_again(self):
        self.assertTrue(self.expired)
        with open(GATE, 'w', encoding='utf-8') as gate:
            gate.write('open')
        back = _poll(lambda: True if (
            _peers().get(DISCOVERED) == 'online' and DISCOVERED_ECU in _components()) else None)
        self.assertTrue(back, f'the discovered peer was not added again: peers={_poll(_peers, 0)} '
                              f'components={sorted(_poll(_components, 0) or [])}')
        self.assertNotIn('available', _components()[DISCOVERED_ECU].get('x-medkit', {}))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            allowed = set(ALLOWED_EXIT_CODES)
            if info.pid in _KILLED_PIDS:
                allowed.add(-9)
            self.assertIn(info.returncode, allowed,
                          f'{info.process_name} exited with code {info.returncode}')
        _remove_gate()
