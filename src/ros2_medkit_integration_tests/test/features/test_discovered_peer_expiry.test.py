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

The primary has a peer named in its configuration, ``configured_peer``, and two
peers that announce themselves over mDNS on a service name used by this test
alone: ``discovered_peer``, found first, and ``discovered_peer_b``. Every peer
declares a Component in a manifest, so it is retained while the peer is silent.
Both discovered peers declare the App ``camera``: the peer found first serves
it as ``camera``, the other as ``discovered_peer_b__camera``.

1 All three peers are merged.
2 ``discovered_peer`` is stopped until a refresh finds it unhealthy, resumed,
  kept healthy past the bound, and stopped again until a refresh finds it
  unhealthy: it stays, because a healthy refresh restarts the bound.
3 The configured peer is killed first, then ``discovered_peer``, so the
  configured peer has been unhealthy longer. Once ``discovered_peer`` has been
  unhealthy for ``aggregation.discovered_peer_expiry_ms`` it leaves ``/health``
  and its entities leave the tree; ``camera`` goes to ``discovered_peer_b``.
  The configured peer stays, offline, with its Component retained.
4 A gateway announces itself as ``discovered_peer`` and refuses every request
  without a token: it is added again and stays unhealthy, and nothing the
  removed peer declared comes back.
5 It is replaced by one that answers: ``discovered_peer`` takes its first-seen
  place again, and ``camera`` with it.

A discovered peer's URL is the source address of its mDNS answer, and a
loopback address is refused, so the discovered peers listen on every interface.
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
DISCOVERED_B_PORT = get_test_port(3)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'

DISCOVERED = 'discovered_peer'
DISCOVERED_B = 'discovered_peer_b'
CONFIGURED = 'configured_peer'
DISCOVERED_ECU = 'discovered_ecu'
DISCOVERED_B_ECU = 'discovered_b_ecu'
CONFIGURED_ECU = 'configured_ecu'
CAMERA = 'camera'
CAMERA_OF_B = f'{DISCOVERED_B}__{CAMERA}'
EXPIRY_MS = 5000
SERVICE = f'_medkit-expiry-{os.getpid()}._tcp.local'
JWT_SECRET = 'discovered_peer_expiry_secret_0123456789abcdef'

GATES = {name: os.path.join(tempfile.gettempdir(), f'medkit_peer_expiry_{name}_{os.getpid()}')
         for name in ('peer_b', 'refusing', 'answering')}
_KILLED_PIDS = set()


def _manifest(component_id, app_id=None):
    fd, path = tempfile.mkstemp(prefix=f'medkit_peer_expiry_{component_id}_', suffix='.yaml')
    apps = f'apps:\n  - id: {app_id}\n    name: {app_id}\n' if app_id else 'apps: []\n'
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
            + apps)
    return path


def _manifest_params(component_id, app_id=None):
    return {
        'discovery.mode': 'manifest_only',
        'discovery.manifest_path': _manifest(component_id, app_id),
        'discovery.manifest_strict_validation': False,
    }


def _announcing_params(name, component_id):
    return {
        **_manifest_params(component_id, CAMERA),
        'server.host': '0.0.0.0',
        'aggregation.enabled': True,
        'aggregation.announce': True,
        'aggregation.discover': False,
        'aggregation.mdns_service': SERVICE,
        'aggregation.mdns_name': name,
    }


def _open(gate):
    with open(GATES[gate], 'w', encoding='utf-8') as handle:
        handle.write('open')


def _remove_gates():
    for path in GATES.values():
        if os.path.exists(path):
            try:
                os.unlink(path)
            except OSError:
                pass


def _gate(name):
    return ExecuteProcess(cmd=['sh', '-c', f'while [ ! -e "{GATES[name]}" ]; do sleep 0.2; done'],
                          name=f'expiry_gate_{name}', output='screen')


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
    answering = {**_announcing_params(DISCOVERED, DISCOVERED_ECU),
                 'server.allow_unauthenticated_remote': True}
    refusing = {**_announcing_params(DISCOVERED, 'refusing_ecu'),
                'auth.enabled': True,
                'auth.require_auth_for': 'all',
                'auth.issuer': 'ros2_medkit_gateway',
                'auth.jwt_secret': JWT_SECRET,
                'auth.clients': ['expiry_client:expiry_client_secret:admin']}
    peer_b = {**_announcing_params(DISCOVERED_B, DISCOVERED_B_ECU),
              'server.allow_unauthenticated_remote': True}
    discovered_env = {'ROS_DOMAIN_ID': str(get_test_domain_id(1))}
    discovered = create_gateway_node(name='expiry_discovered', port=DISCOVERED_PORT,
                                     extra_params=answering, extra_env=discovered_env)
    refusing_peer = create_gateway_node(name='expiry_discovered_refusing', port=DISCOVERED_PORT,
                                        extra_params=refusing, extra_env=discovered_env)
    answering_peer = create_gateway_node(name='expiry_discovered_again', port=DISCOVERED_PORT,
                                         extra_params=answering, extra_env=discovered_env)
    discovered_b = create_gateway_node(name='expiry_discovered_b', port=DISCOVERED_B_PORT,
                                       extra_params=peer_b,
                                       extra_env={'ROS_DOMAIN_ID': str(get_test_domain_id(3))})
    configured = create_gateway_node(name='expiry_configured', port=CONFIGURED_PORT,
                                     extra_params=_manifest_params(CONFIGURED_ECU),
                                     extra_env={'ROS_DOMAIN_ID': str(get_test_domain_id(2))})
    gates = {name: _gate(name) for name in GATES}
    started_by = {'peer_b': discovered_b, 'refusing': refusing_peer, 'answering': answering_peer}
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(get_test_domain_id(0))),
            primary,
            discovered,
            configured,
            *gates.values(),
            *(RegisterEventHandler(OnProcessExit(target_action=gates[name], on_exit=[action]))
              for name, action in started_by.items()),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'primary': primary, 'discovered_peer': discovered, 'configured_peer': configured,
         'refusing_peer': refusing_peer},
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


def _items(collection):
    r = requests.get(f'{PRIMARY_URL}/{collection}', timeout=5)
    return {item.get('id'): item for item in r.json().get('items', [])}


def _camera_of():
    """Return the source ``camera`` is served from, and whether B's camera is prefixed."""
    apps = _items('apps')
    source = apps.get(CAMERA, {}).get('x-medkit', {}).get('source')
    return source, CAMERA_OF_B in apps


def _retained_lines(proc_output, primary, peer):
    """Count the refreshes so far that found ``peer`` unhealthy and replayed its declaration."""
    text = ''.join(chunk.text.decode(errors='replace') for chunk in proc_output[primary])
    return text.count(f"Peer '{peer}' not answering; retaining")


def _kill(process):
    pid = process.process_details['pid']
    _KILLED_PIDS.add(pid)
    os.kill(pid, signal.SIGKILL)


class TestDiscoveredPeerExpiry(unittest.TestCase):
    """Runs in name order: each case starts from the state the one before left."""

    done = set()

    @classmethod
    def setUpClass(cls):
        cls.addClassCleanup(_remove_gates)
        _remove_gates()

    def _state(self):
        components = sorted(_poll(lambda: _items('components'), 0) or [])
        return f'peers={_poll(_peers, 0)} components={components} camera={_poll(_camera_of, 0)}'

    def test_1_every_peer_is_merged(self):
        merged = _poll(lambda: True if (
            _peers().get(DISCOVERED) == 'online' and _peers().get(CONFIGURED) == 'online'
            and {DISCOVERED_ECU, CONFIGURED_ECU} <= set(_items('components'))) else None)
        self.assertTrue(merged, self._state())
        _open('peer_b')
        merged = _poll(lambda: True if (
            _peers().get(DISCOVERED_B) == 'online'
            and _camera_of() == (f'peer:{DISCOVERED}', True)) else None)
        self.assertTrue(merged, self._state())
        type(self).done.add(1)

    def test_2_a_healthy_refresh_restarts_the_bound(self, proc_output, primary, discovered_peer):
        self.assertIn(1, self.done)
        pid = discovered_peer.process_details['pid']

        def stop_until_a_refresh_retains_it():
            before = _retained_lines(proc_output, primary, DISCOVERED)
            os.kill(pid, signal.SIGSTOP)
            try:
                retained = _poll(lambda: True if _retained_lines(
                    proc_output, primary, DISCOVERED) > before else None)
                self.assertTrue(retained,
                                f'no refresh found {DISCOVERED} unhealthy: {self._state()}')
                self.assertIn(DISCOVERED, _peers(), 'removed before the bound passed')
            finally:
                os.kill(pid, signal.SIGCONT)
            back = _poll(lambda: True if _peers().get(DISCOVERED) == 'online' else None)
            self.assertTrue(back, self._state())

        stop_until_a_refresh_retains_it()
        # The claim is about time spent healthy, so the bound, shrunk to
        # EXPIRY_MS, is crossed on the clock while the peer stays online.
        healthy_until = time.monotonic() + EXPIRY_MS / 1000.0 + 1.0
        kept = _poll(lambda: True if time.monotonic() >= healthy_until else (
            None if _peers().get(DISCOVERED) == 'online' else False))
        self.assertIs(kept, True, f'{DISCOVERED} did not stay healthy: {self._state()}')
        stop_until_a_refresh_retains_it()
        type(self).done.add(2)

    def test_3_a_discovered_peer_expires_and_a_configured_one_stays(
            self, discovered_peer, configured_peer):
        self.assertIn(2, self.done)
        _kill(configured_peer)
        offline = _poll(lambda: True if _peers().get(CONFIGURED) == 'offline' else None)
        self.assertTrue(offline, self._state())
        _kill(discovered_peer)

        removed = _poll(lambda: True if (
            DISCOVERED not in _peers() and DISCOVERED_ECU not in _items('components')) else None)
        self.assertTrue(removed, f'the discovered peer was kept: {self._state()}')
        self.assertEqual(_camera_of(), (f'peer:{DISCOVERED_B}', False), self._state())

        self.assertEqual(_peers().get(CONFIGURED), 'offline', 'the configured peer was removed')
        components = _items('components')
        self.assertIn(CONFIGURED_ECU, components, "the configured peer's Component left the tree")
        self.assertIs(components[CONFIGURED_ECU].get('x-medkit', {}).get('available'), False,
                      components[CONFIGURED_ECU])
        type(self).done.add(3)

    def test_4_a_removed_peer_back_unhealthy_brings_back_none_of_its_declaration(
            self, proc_output, primary, refusing_peer):
        self.assertIn(3, self.done)
        _open('refusing')
        added = _poll(lambda: True if DISCOVERED in _peers() else None)
        self.assertTrue(added, f'the refusing peer was not added: {self._state()}')
        # Every refresh replays the silent configured peer, so two more of its
        # lines mean a whole refresh ran with the refusing peer in the list.
        seen = _retained_lines(proc_output, primary, CONFIGURED)
        refreshed = _poll(lambda: True if _retained_lines(
            proc_output, primary, CONFIGURED) >= seen + 2 else None)
        self.assertTrue(refreshed, self._state())
        self.assertNotEqual(_peers().get(DISCOVERED), 'online', self._state())
        self.assertNotIn(DISCOVERED_ECU, _items('components'), 'the removed declaration came back')
        self.assertEqual(_camera_of(), (f'peer:{DISCOVERED_B}', False), self._state())
        _kill(refusing_peer)
        type(self).done.add(4)

    def test_5_a_discovered_peer_back_gets_its_bare_id_again(self):
        self.assertIn(4, self.done)
        _open('answering')
        back = _poll(lambda: True if (
            _peers().get(DISCOVERED) == 'online' and DISCOVERED_ECU in _items('components')
            and _camera_of() == (f'peer:{DISCOVERED}', True)) else None)
        self.assertTrue(back, f'camera did not come back to {DISCOVERED}: {self._state()}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            allowed = set(ALLOWED_EXIT_CODES)
            if info.pid in _KILLED_PIDS:
                allowed.add(-9)
            self.assertIn(info.returncode, allowed,
                          f'{info.process_name} exited with code {info.returncode}')
        _remove_gates()
