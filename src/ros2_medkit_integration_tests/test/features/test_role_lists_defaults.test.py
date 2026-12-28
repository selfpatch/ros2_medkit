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

"""A gateway without role lists answers by the built-in table alone, and `/**` changes nothing.

Four gateways on the same fixture: no lists under each of `require_auth_for`
`none`, `write` and `all`, and one with all twelve lists written out as `/**`.
Samples are literal: what a role may and may not do under each level. The
widest configuration is compared route by route with the unconfigured gateway
(that comparison is what proves the lists add nothing when they say everything).
The shipped parameter file must start.
"""

import itertools
import os
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    GATEWAY_STARTUP_TIMEOUT,
    get_test_port,
    get_time_scale,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import (
    gateway_params,
    is_rbac_denied,
    RoleClient,
    sweep,
)
from ros2_medkit_test_utils.ros_graph import wait_until

PORT_NONE = get_test_port(0)
PORT_WRITE = get_test_port(1)
PORT_ALL = get_test_port(2)
PORT_WIDEST = get_test_port(3)
PORT_SHIPPED = get_test_port(4)

ROLES = ('viewer', 'operator', 'configurator')
METHODS = ('GET', 'POST', 'PUT', 'DELETE')

DATA = '/apps/engine-temp-sensor/data/powertrain/engine/temperature'
CONFIG = '/apps/engine-temp-sensor/configurations/min_temp'
START = '/apps/engine-calibration-service/operations/calibrate/executions'

ALLOWED, UNAUTHORIZED, DENIED = 'allowed', 'unauthorized', 'denied'

# (token role or None, method, path) -> outcome, per require_auth_for.
SAMPLES = {
    'all': {
        (None, 'GET', '/apps'): UNAUTHORIZED,
        (None, 'GET', '/health'): UNAUTHORIZED,
        ('viewer', 'GET', '/apps'): ALLOWED,
        ('viewer', 'GET', '/faults'): ALLOWED,
        ('viewer', 'GET', DATA): ALLOWED,
        ('viewer', 'POST', START): DENIED,
        ('viewer', 'PUT', DATA): DENIED,
        ('viewer', 'DELETE', '/faults'): DENIED,
        ('operator', 'GET', '/apps'): ALLOWED,
        ('operator', 'POST', START): ALLOWED,
        ('operator', 'PUT', DATA): ALLOWED,
        ('operator', 'PUT', CONFIG): DENIED,
        ('operator', 'DELETE', '/faults'): ALLOWED,
        ('configurator', 'PUT', CONFIG): ALLOWED,
        ('configurator', 'POST', START): ALLOWED,
        ('admin', 'POST', '/updates'): ALLOWED,
        ('admin', 'PUT', CONFIG): ALLOWED,
    },
    'write': {
        (None, 'GET', '/apps'): ALLOWED,
        (None, 'GET', '/faults'): ALLOWED,
        (None, 'PUT', DATA): UNAUTHORIZED,
        (None, 'POST', START): UNAUTHORIZED,
        ('viewer', 'GET', '/apps'): ALLOWED,
        ('viewer', 'PUT', DATA): DENIED,
        ('viewer', 'POST', START): DENIED,
        ('operator', 'PUT', DATA): ALLOWED,
        ('operator', 'PUT', CONFIG): DENIED,
        ('configurator', 'PUT', CONFIG): ALLOWED,
        ('admin', 'POST', '/updates'): ALLOWED,
    },
    'none': {
        (None, 'GET', '/apps'): ALLOWED,
        (None, 'PUT', DATA): ALLOWED,
        (None, 'POST', START): ALLOWED,
        # No requirement, so no role is consulted either.
        ('viewer', 'PUT', DATA): ALLOWED,
        ('viewer', 'DELETE', '/faults'): ALLOWED,
    },
}

SHIPPED_PARAMS = os.path.join(
    get_package_share_directory('ros2_medkit_gateway'), 'config', 'gateway_params.yaml')

WIDEST = {(role, method): ['/**'] for role in ROLES for method in METHODS}


def _gateway(port, name, require_auth_for, lists=None):
    return create_gateway_node(
        port=port, name=name,
        extra_params=gateway_params(lists, require_auth_for=require_auth_for, prefix=name))


@pytest.mark.launch_test
def generate_test_description():
    gateways = {
        'gw_none': _gateway(PORT_NONE, 'rl_none', 'none'),
        'gw_write': _gateway(PORT_WRITE, 'rl_write', 'write'),
        'gw_all': _gateway(PORT_ALL, 'rl_all', 'all'),
        'gw_widest': _gateway(PORT_WIDEST, 'rl_widest', 'all', WIDEST),
        'gw_shipped': create_gateway_node(
            port=PORT_SHIPPED, name='rl_shipped', params_file=SHIPPED_PARAMS,
            extra_params={'server.host': '127.0.0.1'}),
    }
    nodes = create_demo_nodes(['temp_sensor', 'calibration'])
    return launch.LaunchDescription([
        *gateways.values(),
        *nodes, create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), gateways


_clients = {}


def client(name, port):
    if name not in _clients:
        c = RoleClient(port, prefix=name)
        c.wait_for_discovery(required_apps={'engine-temp-sensor', 'engine-calibration-service'})
        _clients[name] = c
    return _clients[name]


def outcome(c, role, method, path):
    """Classify one request as allowed, unauthorized or denied by RBAC."""
    headers = {} if role is None else c.headers(role)
    kwargs = {'timeout': 15, 'headers': headers}
    if method in ('POST', 'PUT'):
        kwargs['json'] = {}
    response = requests.request(method, f'{c.base}{path}', **kwargs)
    if response.status_code == 401:
        return UNAUTHORIZED
    return DENIED if is_rbac_denied(response) else ALLOWED


class TestUnconfiguredGateway(unittest.TestCase):

    def _check(self, level, name, port):
        c = client(name, port)
        # Admin is never refused by RBAC: if a sampled route is missing, this says so.
        for (_, method, path) in SAMPLES[level]:
            self.assertEqual(outcome(c, 'admin', method, path), ALLOWED, f'{method} {path}')
        counts = {ALLOWED: 0, UNAUTHORIZED: 0, DENIED: 0}
        for (role, method, path), expected in SAMPLES[level].items():
            with self.subTest(level=level, role=role, method=method, path=path):
                self.assertEqual(outcome(c, role, method, path), expected)
            counts[expected] += 1
        return counts

    def test_require_auth_for_all(self):
        counts = self._check('all', 'rl_all', PORT_ALL)
        self.assertTrue(all(counts.values()), counts)

    def test_require_auth_for_write(self):
        counts = self._check('write', 'rl_write', PORT_WRITE)
        self.assertTrue(all(counts.values()), counts)

    def test_require_auth_for_none(self):
        counts = self._check('none', 'rl_none', PORT_NONE)
        self.assertGreater(counts[ALLOWED], 0)


class TestWidestConfiguration(unittest.TestCase):
    """All twelve lists set to `/**`."""

    def test_samples_match_the_unconfigured_gateway(self):
        c = client('rl_widest', PORT_WIDEST)
        for (role, method, path), expected in SAMPLES['all'].items():
            with self.subTest(role=role, method=method, path=path):
                self.assertEqual(outcome(c, role, method, path), expected)

    def test_every_route_is_let_through_as_without_lists(self):
        base = client('rl_all', PORT_ALL)
        widest = client('rl_widest', PORT_WIDEST)
        routes = base.route_list()
        self.assertEqual(sorted(routes), sorted(widest.route_list()))
        for role in ROLES:
            with self.subTest(role=role):
                expected = sweep(base, role, routes)
                self.assertEqual(sweep(widest, role, routes), expected)
                self.assertTrue(any(expected.values()))
                self.assertTrue(role == 'configurator' or not all(expected.values()))

    def test_other_methods_answer_as_without_lists(self):
        base = client('rl_all', PORT_ALL)
        widest = client('rl_widest', PORT_WIDEST)
        for role, method, path in itertools.product(
                ROLES, ('HEAD', 'PATCH', 'OPTIONS'), ('/apps', DATA, '/faults', '/health')):
            with self.subTest(role=role, method=method, path=path):
                self.assertEqual(
                    widest.request(role, method, path).status_code,
                    base.request(role, method, path).status_code)


class TestShippedParameterFile(unittest.TestCase):

    def test_gateway_loaded_from_it_starts(self):
        url = f'http://127.0.0.1:{PORT_SHIPPED}{API_BASE_PATH}/health'

        def healthy():
            try:
                return requests.get(url, timeout=2 * get_time_scale()).status_code == 200
            except requests.RequestException:
                return False

        wait_until(healthy, timeout=GATEWAY_STARTUP_TIMEOUT, interval=0.5, scale=False,
                   message='the gateway on the shipped file is not healthy')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_none, gw_write, gw_all, gw_widest, gw_shipped):
        for proc in (gw_none, gw_write, gw_all, gw_widest, gw_shipped):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
