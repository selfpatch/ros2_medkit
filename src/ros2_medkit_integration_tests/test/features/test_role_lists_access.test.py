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

"""Per-role lists decide which routes a role reaches, across all entities.

Every registered route is sent as each role to gateways started with different
lists. A request is allowed when RBAC does not refuse it (a 404, 400, 501 or 503
from a handler is an allow). The expected allowed set of each narrowed role is
written below as data; a role whose lists are untouched must be let through
exactly where an unconfigured gateway lets it through.

Admin is checked first on every address that matters: it is never refused by RBAC,
so a refusal that follows is the lists and not a route that is missing.
"""

import itertools
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import (
    gateway_params,
    is_rbac_denied,
    RoleClient,
    SERVER_ROUTES,
    sweep,
    sweep_routes,
)

PORT_BASE = get_test_port(0)
PORT_A = get_test_port(1)
PORT_CLOSED = get_test_port(2)

ROLES = ('viewer', 'operator', 'configurator')
METHODS = ('GET', 'POST', 'PUT', 'DELETE')

# Configuration A: the viewer reads the global fault list and nothing else.
LISTS_A = {('viewer', 'GET'): ['/faults']}

# Every list of every role closed.
LISTS_CLOSED = {(role, method): [''] for role in ROLES for method in METHODS}


EXPECTED_A_VIEWER = SERVER_ROUTES | {'GET /faults', 'GET /faults/stream', 'GET /faults/docs'}


def _gateway(port, name, lists):
    return create_gateway_node(
        port=port, name=name, extra_params=gateway_params(lists, prefix=name))


@pytest.mark.launch_test
def generate_test_description():
    """Three gateways on the demo manifest, differing only in their lists."""
    gateways = {
        'gw_base': _gateway(PORT_BASE, 'rl_base', {}),
        'gw_a': _gateway(PORT_A, 'rl_a', LISTS_A),
        'gw_closed': _gateway(PORT_CLOSED, 'rl_closed', LISTS_CLOSED),
    }
    nodes = create_demo_nodes(['temp_sensor', 'calibration', 'lidar_sensor', 'role_probe'])
    return launch.LaunchDescription([
        *gateways.values(),
        launch.actions.TimerAction(
            period=2.0, actions=[*nodes, create_fault_manager_node()]),
        launch_testing.actions.ReadyToTest(),
    ]), gateways


_clients = {}
_observed = {}


def client(name, port):
    if name not in _clients:
        _clients[name] = RoleClient(port, prefix=name, fixture='demo')
    return _clients[name]


def observed(name, port, role):
    """Return the allowed set of ``role`` on one gateway, swept once and kept."""
    key = (name, role)
    if key not in _observed:
        c = client(name, port)
        c.wait_for_discovery(required_apps={'engine-temp-sensor', 'engine-calibration-service'},
                             required_areas={'powertrain'})
        routes = c.route_list()
        _observed[key] = {k for k, allowed in sweep(c, role, routes).items() if allowed}
    return _observed[key]


def universe(name, port):
    routes = client(name, port).route_list()
    return {f'{m} {t}' for m, t in sweep_routes(routes)}


class TestUnconfiguredBaseline(unittest.TestCase):
    """The gateway without lists, which every other case is compared to."""

    def test_admin_reaches_every_route_and_roles_nest(self):
        everything = universe('rl_base', PORT_BASE)
        self.assertGreater(len(everything), 200)
        admin = observed('rl_base', PORT_BASE, 'admin')
        self.assertEqual(admin, everything)
        viewer = observed('rl_base', PORT_BASE, 'viewer')
        operator = observed('rl_base', PORT_BASE, 'operator')
        configurator = observed('rl_base', PORT_BASE, 'configurator')
        self.assertTrue(viewer < operator < configurator <= admin)
        self.assertTrue(SERVER_ROUTES <= viewer)

    def test_expected_sets_name_registered_routes(self):
        everything = universe('rl_base', PORT_BASE)
        self.assertEqual(
            EXPECTED_A_VIEWER - everything, set(), 'A viewer names routes that do not exist')


class TestNarrowedViewer(unittest.TestCase):
    """viewer.GET = ["/faults"]."""

    def test_viewer_reaches_global_faults_and_server_routes_only(self):
        # The same routes answer for admin.
        for path in ('/faults', '/apps', '/apps/engine-temp-sensor/faults'):
            r = client('rl_a', PORT_A).request('admin', 'GET', path)
            self.assertFalse(is_rbac_denied(r), path)
            self.assertEqual(r.status_code, 200, path)
        allowed = observed('rl_a', PORT_A, 'viewer')
        self.assertEqual(allowed, EXPECTED_A_VIEWER)
        self.assertGreater(len(universe('rl_a', PORT_A)) - len(allowed), 100)

    def test_stronger_roles_keep_everything_their_level_allows(self):
        for role in ('operator', 'configurator'):
            with self.subTest(role=role):
                self.assertEqual(
                    observed('rl_a', PORT_A, role), observed('rl_base', PORT_BASE, role))

    def test_trailing_slash_decides_as_the_same_path_without_it(self):
        base = client('rl_base', PORT_BASE)
        listed = client('rl_a', PORT_A)
        paths = ('/faults', '/faults/docs', '/apps', '/apps/engine-temp-sensor/faults')
        refused = 0
        for role in ('viewer', 'operator', 'configurator'):
            for path in paths:
                with self.subTest(role=role, path=path):
                    for gateway in (base, listed):
                        self.assertEqual(
                            is_rbac_denied(gateway.request(role, 'GET', path + '/')),
                            is_rbac_denied(gateway.request(role, 'GET', path)))
                    refused += is_rbac_denied(listed.request(role, 'GET', path + '/'))
        self.assertGreater(refused, 0)
        # `<path>/docs` is not served with a slash: the router answers 404, after authorization.
        for path in paths[:1] + paths[2:]:
            self.assertEqual(listed.request('admin', 'GET', path + '/').status_code, 200, path)

    def test_the_refusal_is_the_oauth_body_before_any_handler(self):
        r = client('rl_a', PORT_A).request('viewer', 'GET', '/apps')
        self.assertEqual(r.status_code, 403)
        self.assertEqual(r.json()['error'], 'insufficient_scope')

    def test_stream_route_follows_the_global_fault_entry(self):
        c = client('rl_a', PORT_A)
        self.assertEqual(c.probe_sse('viewer', '/faults/stream').status, 200)
        self.assertEqual(c.probe_sse('admin', '/faults/stream').status, 200)


class TestAwkwardDataIds(unittest.TestCase):
    """Collection words and shared prefixes inside a data id do not change the family."""

    IDS = (
        'probe/data/faults/operations',
        '/probe/data/faults/operations',
        'probe/battery',
        'probe/battery/cell/voltage',
    )

    def test_the_same_ids_are_refused_where_data_is_not_granted(self):
        listed = client('rl_a', PORT_A)
        for data_id in self.IDS:
            path = f'/apps/engine-temp-sensor/data/{data_id}'
            with self.subTest(data_id=data_id):
                self.assertEqual(listed.request('admin', 'GET', path).status_code, 200)
                self.assertTrue(is_rbac_denied(listed.request('viewer', 'GET', path)))


class TestEveryListClosed(unittest.TestCase):
    """GET, POST, PUT and DELETE set to [""] for all three roles."""

    def test_only_server_routes_remain(self):
        for role in ROLES:
            with self.subTest(role=role):
                self.assertEqual(observed('rl_closed', PORT_CLOSED, role), set(SERVER_ROUTES))
        self.assertEqual(
            observed('rl_closed', PORT_CLOSED, 'admin'), universe('rl_closed', PORT_CLOSED))


class TestOtherMethodsAreUntouched(unittest.TestCase):
    """HEAD, PATCH and OPTIONS answer as on the unconfigured gateway."""

    SAMPLE = ('/apps', '/apps/engine-temp-sensor', '/apps/engine-temp-sensor/data', '/faults',
              '/health')

    def test_status_matches_the_unconfigured_gateway(self):
        base = client('rl_base', PORT_BASE)
        compared = 0
        for name, port in (('rl_a', PORT_A), ('rl_closed', PORT_CLOSED)):
            other = client(name, port)
            for role, method, path in itertools.product(
                    ROLES, ('HEAD', 'PATCH', 'OPTIONS'), self.SAMPLE):
                with self.subTest(gateway=name, role=role, method=method, path=path):
                    self.assertEqual(
                        other.request(role, method, path).status_code,
                        base.request(role, method, path).status_code)
                    compared += 1
        self.assertEqual(compared, 2 * 3 * 3 * len(self.SAMPLE))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_base, gw_a, gw_closed):
        for proc in (gw_base, gw_a, gw_closed):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
