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

"""Family entries, inheritance and the write-needs-read rule, across all entities.

Every registered route is sent as each role to gateways started with different
lists. A request is allowed when RBAC does not refuse it (a 404, 400, 501 or 503
from a handler is an allow). The expected allowed set of each narrowed role is
written below as data; a role whose lists are untouched must be let through
exactly where an unconfigured gateway lets it through.

Admin is checked first on every address that matters: it is never refused by RBAC,
so a refusal that follows is the lists and not a route that is missing.
"""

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
PORT_C = get_test_port(1)

ROLES = ('viewer', 'operator', 'configurator')
METHODS = ('GET', 'POST', 'PUT', 'DELETE')
ENTITY_TYPES = ('areas', 'components', 'apps', 'functions')
SINGULAR = {'areas': 'area', 'components': 'component', 'apps': 'app', 'functions': 'function'}

# Configuration C: families across all entities, both spellings of the entity
# wildcard, an operator that adds operations on top of what the viewer reads,
# and the operator's other writes closed.
LISTS_C = {
    ('viewer', 'GET'): ['/**/data', '/*/*/faults'],
    ('operator', 'GET'): ['/**/operations'],
    ('operator', 'POST'): ['/**/operations'],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}


def entity_routes(entries):
    """Expand ``(method, suffix)`` pairs over the four entity types."""
    return {
        f'{method} /{etype}/{{{SINGULAR[etype]}_id}}{suffix}'
        for etype in ENTITY_TYPES for method, suffix in entries
    }


DATA = [('GET', '/data'), ('GET', '/data/{data_id}')]
FAULTS = [('GET', '/faults'), ('GET', '/faults/{fault_code}')]
OPERATIONS_READ = [
    ('GET', '/operations'),
    ('GET', '/operations/{operation_id}'),
    ('GET', '/operations/{operation_id}/executions'),
    ('GET', '/operations/{operation_id}/executions/{execution_id}'),
]
OPERATIONS_START = [('POST', '/operations/{operation_id}/executions')]

EXPECTED_C_VIEWER = (
    SERVER_ROUTES | entity_routes(DATA) | entity_routes(FAULTS)
    | {'GET /apps/{app_id}/data/{data_id}/docs'}
)
EXPECTED_C_OPERATOR = (
    EXPECTED_C_VIEWER | entity_routes(OPERATIONS_READ) | entity_routes(OPERATIONS_START)
)


def _gateway(port, name, lists):
    return create_gateway_node(
        port=port, name=name, extra_params=gateway_params(lists, prefix=name))


@pytest.mark.launch_test
def generate_test_description():
    """Two gateways on the demo manifest, differing only in their lists."""
    gateways = {
        'gw_base': _gateway(PORT_BASE, 'rl_base', {}),
        'gw_c': _gateway(PORT_C, 'rl_c', LISTS_C),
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
        for name, expected in (('C viewer', EXPECTED_C_VIEWER),
                               ('C operator', EXPECTED_C_OPERATOR)):
            self.assertEqual(
                expected - everything, set(), f'{name} names routes that do not exist')


class TestFamilyEntries(unittest.TestCase):
    """Families across all entities, inheritance and the write-needs-read rule."""

    def test_viewer_reaches_the_families_in_both_spellings(self):
        c = client('rl_c', PORT_C)
        for path in ('/apps/engine-temp-sensor/data', '/areas/powertrain/faults', '/faults'):
            self.assertEqual(c.request('admin', 'GET', path).status_code, 200, path)
        self.assertEqual(observed('rl_c', PORT_C, 'viewer'), EXPECTED_C_VIEWER)

    def test_operator_adds_operations_to_what_the_viewer_reads(self):
        self.assertEqual(observed('rl_c', PORT_C, 'operator'), EXPECTED_C_OPERATOR)

    def test_configurator_at_defaults_keeps_its_level(self):
        self.assertEqual(
            observed('rl_c', PORT_C, 'configurator'),
            observed('rl_base', PORT_BASE, 'configurator'))

    def test_family_entry_does_not_open_the_entity_or_the_lists(self):
        c = client('rl_c', PORT_C)
        for path in ('/apps', '/apps/engine-temp-sensor', '/apps/engine-temp-sensor/logs',
                     '/apps/engine-temp-sensor/data-categories'):
            self.assertEqual(c.request('admin', 'GET', path).status_code in (200, 501), True, path)
            self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)), path)

    def test_a_refused_request_is_refused_before_its_body_is_read(self):
        c = client('rl_c', PORT_C)
        put = '/apps/engine-temp-sensor/data/powertrain/engine/temperature'
        bad = {'data': '{not json', 'headers': {'Content-Type': 'application/json'}}
        self.assertFalse(is_rbac_denied(c.request('admin', 'PUT', put, **bad)))
        self.assertFalse(is_rbac_denied(c.request('configurator', 'PUT', put, **bad)))
        self.assertTrue(is_rbac_denied(c.request('operator', 'PUT', put, **bad)))
        start = '/apps/engine-calibration-service/operations/calibrate/executions'
        self.assertFalse(is_rbac_denied(c.request('operator', 'POST', start, **bad)))
        self.assertEqual(c.request('operator', 'POST', start, **bad).status_code, 400)


class TestAwkwardDataIds(unittest.TestCase):
    """Collection words and shared prefixes inside a data id do not change the family."""

    IDS = (
        'probe/data/faults/operations',
        '/probe/data/faults/operations',
        'probe/battery',
        'probe/battery/cell/voltage',
    )

    def test_a_data_id_is_judged_as_data(self):
        admin = client('rl_c', PORT_C)
        for data_id in self.IDS:
            path = f'/apps/engine-temp-sensor/data/{data_id}'
            with self.subTest(data_id=data_id):
                self.assertEqual(admin.request('admin', 'GET', path).status_code, 200)
                # viewer holds "/**/data" here, and holds neither faults nor operations
                self.assertFalse(is_rbac_denied(admin.request('viewer', 'GET', path)))
                self.assertFalse(is_rbac_denied(admin.request('operator', 'GET', path)))
                self.assertTrue(is_rbac_denied(
                    admin.request('viewer', 'GET', '/apps/engine-temp-sensor/operations')))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_base, gw_c):
        for proc in (gw_base, gw_c):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
