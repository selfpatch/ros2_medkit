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

"""A forward round a cycle of peers is refused before it reaches a busy gateway.

Gateway A lists B as a peer and B lists A, so they aggregate each other. B
serves A's own node, ros2_medkit_gateway, and routes it to A. A gets it back
from B, renamed to gateway_b__ros2_medkit_gateway, and routes that to B. A has
one HTTP worker. A request to A for the renamed app holds that worker while it
waits on B, so a request B sent back to A would wait for it until the forward
timeout. B must answer 508 without sending it. A refresh that reads such an
echo's resources from a peer gets that 508 too; it skips the echo and still
merges the rest of the peer.
"""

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
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

A_PORT = get_test_port(0)
B_PORT = get_test_port(1)
A_URL = f'http://localhost:{A_PORT}{API_BASE_PATH}'
B_URL = f'http://localhost:{B_PORT}{API_BASE_PATH}'
A_DOMAIN_ID = get_test_domain_id(0)
B_DOMAIN_ID = get_test_domain_id(1)
ECHO = 'gateway_b__ros2_medkit_gateway'
LOOP_DATA = f'apps/{ECHO}/data'


def _aggregation_params(peers):
    return {
        'aggregation.enabled': True,
        'aggregation.announce': False,
        'aggregation.discover': False,
        'aggregation.peer_urls': [f'http://localhost:{port}' for port, _ in peers],
        'aggregation.peer_names': [name for _, name in peers],
    }


def generate_test_description():
    gateway_a = create_gateway_node(
        port=A_PORT,
        extra_params={
            **_aggregation_params([(B_PORT, 'gateway_b')]),
            'server.http_thread_pool_size': 1,
        },
    )
    gateway_b = create_gateway_node(
        name='gateway_b_node',
        port=B_PORT,
        extra_params=_aggregation_params([(A_PORT, 'gateway_a')]),
        extra_env={'ROS_DOMAIN_ID': str(B_DOMAIN_ID)},
    )
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(A_DOMAIN_ID)),
            gateway_a,
            gateway_b,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': gateway_a, 'gateway_b': gateway_b},
    )


def _get(url, **kwargs):
    try:
        return requests.get(url, timeout=30, **kwargs)
    except requests.RequestException:
        return None


def _app_ids(url):
    response = _get(f'{url}/apps')
    if response is None or response.status_code != 200:
        return set()
    return {item.get('id') for item in response.json().get('items', [])}


def _online_peers(url):
    response = _get(f'{url}/health')
    if response is None or response.status_code != 200:
        return set()
    return {p.get('name') for p in response.json().get('peers', []) if p.get('status') == 'online'}


def _wait_for(condition, failure):
    deadline = time.monotonic() + DISCOVERY_TIMEOUT
    while not condition():
        if time.monotonic() >= deadline:
            raise AssertionError(failure)
        time.sleep(DISCOVERY_INTERVAL)


class TestPeerCycleOneWorker(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # B holds A's instance id once a health check of A has answered.
        _wait_for(lambda: 'gateway_a' in _online_peers(B_URL), 'B never saw A online')

    def test_a_forward_round_the_cycle_is_refused_while_a_has_no_free_worker(self):
        # Read from the caches only: a forward could itself go round the cycle.
        _wait_for(
            lambda: 'ros2_medkit_gateway' in _app_ids(B_URL),
            "B never merged A's entities: its reads of A went round the cycle while "
            "A's only worker waited on B")
        _wait_for(lambda: ECHO in _app_ids(A_URL), f'A never listed {ECHO}')
        response = requests.get(f'{A_URL}/{LOOP_DATA}', timeout=60)
        self.assertEqual(response.status_code, 508, response.text)
        self.assertEqual(response.json().get('vendor_code'), 'x-medkit-peer-loop', response.text)

    def test_a_peer_whose_list_holds_an_echo_round_the_cycle_is_still_merged(self):
        # B renames its own node as A reports it back. Reading that echo's
        # operations from B goes round the cycle and is refused with 508; the
        # rest of B's list must still be merged, so A lists the echo too.
        _wait_for(
            lambda: 'gateway_a__gateway_b_node' in _app_ids(A_URL),
            "A never merged B's list with B's echo of its own node in it")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with code {info.returncode}')
