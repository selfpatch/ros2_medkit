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

"""An aggregator's resource switches apply to its peers' entities (issue #797).

The aggregator runs with ``locking.enabled: false``; its peer serves locks. A
request for a peer entity reaches the aggregator first, so:

- the peer entity's detail, as the aggregator returns it, has no ``locks``
  capability and no ``locks`` link, although the peer's own answer has both;
- ``/locks`` of the peer entity answers 404 ``x-medkit-resource-not-supported``
  at the aggregator, while the peer itself still serves it.
"""

import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_TIMEOUT,
    GATEWAY_STARTUP_TIMEOUT,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_gateway_node,
)

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)
PEER_APP = 'pressure_sensor'
OFF_PARTS = ('locks',)


def generate_test_description():
    peer_domain_env = {'ROS_DOMAIN_ID': str(PEER_DOMAIN_ID)}
    primary_gateway = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'locking.enabled': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{PEER_PORT}'],
            'aggregation.peer_names': ['peer_gateway'],
        },
    )
    peer_gateway = create_gateway_node(
        name='peer_gateway_node',
        port=PEER_PORT,
        extra_env=peer_domain_env,
    )
    peer_demo_nodes = create_demo_nodes(
        [PEER_APP], lidar_faulty=False, extra_env=peer_domain_env,
    )
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN_ID)),
            primary_gateway,
            peer_gateway,
            TimerAction(period=2.0, actions=peer_demo_nodes),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': primary_gateway, 'peer_gateway': peer_gateway},
    )


def _wait_for_app(base_url, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            response = requests.get(f'{base_url}/apps', timeout=5)
            if response.status_code == 200 and any(
                item.get('id') == PEER_APP
                for item in response.json().get('items', [])
            ):
                return
        except requests.exceptions.RequestException:
            pass
        time.sleep(0.5)
    raise AssertionError(f'{PEER_APP} not listed by {base_url} in {timeout}s')


def _capability_names(detail):
    return {cap.get('name') for cap in detail.get('capabilities', [])}


class TestAggregatorResourceSwitches(unittest.TestCase):
    """Locking is off on the aggregator and on at its peer."""

    @classmethod
    def setUpClass(cls):
        _wait_for_app(PEER_URL, GATEWAY_STARTUP_TIMEOUT + DISCOVERY_TIMEOUT)
        _wait_for_app(PRIMARY_URL, GATEWAY_STARTUP_TIMEOUT + DISCOVERY_TIMEOUT)

    def test_01_peer_itself_serves_locks(self):
        """The peer lists and serves locks, so anything missing is dropped."""
        response = requests.get(f'{PEER_URL}/apps/{PEER_APP}', timeout=10)
        self.assertEqual(response.status_code, 200, response.text)
        detail = response.json()
        self.assertIn('locks', _capability_names(detail))
        self.assertIn('locks', detail)
        response = requests.get(f'{PEER_URL}/apps/{PEER_APP}/locks', timeout=10)
        self.assertEqual(response.status_code, 200, response.text)

    def test_02_aggregator_drops_locks_from_the_peer_detail(self):
        """No locks capability or link in the detail the aggregator returns."""
        response = requests.get(f'{PRIMARY_URL}/apps/{PEER_APP}', timeout=10)
        self.assertEqual(response.status_code, 200, response.text)
        detail = response.json()
        for part in OFF_PARTS:
            self.assertNotIn(part, _capability_names(detail), detail)
            self.assertNotIn(part, detail, detail)
        # Only locks are dropped: every other capability the peer lists stays.
        peer_detail = requests.get(
            f'{PEER_URL}/apps/{PEER_APP}', timeout=10).json()
        self.assertEqual(
            _capability_names(detail),
            _capability_names(peer_detail) - set(OFF_PARTS),
        )
        self.assertIn('faults', detail, detail)

    def test_03_aggregator_refuses_locks_of_the_peer_entity(self):
        """The aggregator answers 404 not-supported instead of forwarding."""
        response = requests.get(f'{PRIMARY_URL}/apps/{PEER_APP}/locks', timeout=10)
        self.assertEqual(response.status_code, 404, response.text)
        body = response.json()
        self.assertEqual(body['error_code'], 'vendor-error', body)
        self.assertEqual(
            body['vendor_code'], 'x-medkit-resource-not-supported', body)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Check process exit codes."""

    def test_exit_codes(self, proc_info):
        """Every process exits with an allowed code."""
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'Process {info.process_name} exited with {info.returncode}',
            )
