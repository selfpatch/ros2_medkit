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

"""Entries that name one resource: an ID after a family, or after the global fault routes.

Two gateways on the demo manifest. One carries resource entries in every landed family for
the three roles, and every registered route is sent to it under four bindings: the expected
set of each role is literal data below, so a decision that hangs on the resource ID, the entity
or the collection shows up as one address allowed and its neighbour refused. The other carries
one entry per spelling and per prefix. Admin is sent to every address first and must reach a
handler there, so a refusal that follows is the lists and not a missing route.
"""

import time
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
    binding_set,
    gateway_params,
    is_rbac_denied,
    RoleClient,
    SERVER_ROUTES,
    sweep_addresses,
    sweep_routes,
)
from ros2_medkit_test_utils.role_fixtures import check_rows

PORT_R = get_test_port(0)
PORT_S = get_test_port(1)

TEMPERATURE = 'powertrain/engine/temperature'

# Resource entries in every landed family that has resources, for every method that has a
# route there. The operator and configurator lists name resources the viewer cannot read, and
# every write list names addresses a GET list covers. The operation and the fault codes
# of the sweep do not exist, so an allowed write finds nothing to change.
LISTS_R = {
    ('viewer', 'GET'): [
        f'/apps/engine-temp-sensor/data/{TEMPERATURE}',
        '/apps/engine-temp-sensor/configurations/min_temp',
        '/apps/engine-temp-sensor/logs/configuration',
        '/areas/perception/faults/*',
        '/faults/stream',
    ],
    ('operator', 'GET'): ['/apps/engine-calibration-service/operations/rl_op'],
    ('operator', 'POST'): ['/apps/engine-calibration-service/operations/rl_op'],
    ('operator', 'PUT'): [
        f'/apps/engine-temp-sensor/data/{TEMPERATURE}',
        '/apps/engine-calibration-service/operations/rl_op',
    ],
    ('operator', 'DELETE'): [
        '/areas/perception/faults/*',
        '/apps/engine-calibration-service/operations/rl_op',
    ],
    ('configurator', 'GET'): [
        '/apps/engine-temp-sensor/configurations/max_temp',
        '/apps/engine-temp-sensor/status',
    ],
    ('configurator', 'POST'): [''],
    ('configurator', 'PUT'): [
        '/apps/engine-temp-sensor/configurations/min_temp',
        '/apps/engine-temp-sensor/logs/configuration',
        '/apps/engine-temp-sensor/status/restart',
    ],
    ('configurator', 'DELETE'): ['/apps/engine-temp-sensor/configurations/max_temp'],
}

# One address per spelling and per prefix: a wildcard across `/`, two exact IDs that are
# prefixes of a granted topic, faults of one area by wildcard and one operator delete.
LISTS_S = {
    ('viewer', 'GET'): [
        '/apps/engine-temp-sensor/data/powertrain/*',
        '/apps/engine-temp-monitor/data/powertrain/engine',
        f'/apps/engine-calibration-service/data/{TEMPERATURE}',
        '/functions/*',
    ],
    ('operator', 'DELETE'): ['/areas/perception/faults/*'],
}

# The sweep fills every route from these. A and B share the entities and differ in
# resources; C and D move to another app and area, so the entity part of an entry is
# judged too.
SWEEP_BINDINGS = (
    binding_set(area_id='perception', component_id='engine-ecu', app_id='engine-temp-sensor',
                function_id='engine-monitoring', subarea_id='lidar',
                subcomponent_id='temp-sensor-hw',
                data_id=TEMPERATURE, config_id='min_temp', operation_id='rl_op',
                fault_code='RL_FAULT_A'),
    binding_set(area_id='perception', component_id='engine-ecu', app_id='engine-temp-sensor',
                function_id='engine-monitoring', subarea_id='lidar',
                subcomponent_id='temp-sensor-hw',
                data_id='powertrain/engine/rpm', config_id='max_temp', operation_id='rl_other',
                fault_code='RL_FAULT_B'),
    binding_set(area_id='chassis', component_id='brake-ecu', app_id='engine-calibration-service',
                function_id='brake-system', subarea_id='brakes', subcomponent_id='rpm-sensor-hw',
                data_id=TEMPERATURE, config_id='min_temp', operation_id='rl_op',
                fault_code='RL_FAULT_A'),
    binding_set(area_id='chassis', component_id='brake-ecu', app_id='engine-calibration-service',
                function_id='brake-system', subarea_id='brakes', subcomponent_id='rpm-sensor-hw',
                data_id='powertrain/engine/rpm', config_id='max_temp', operation_id='rl_other',
                fault_code='RL_FAULT_B'),
)
SWEEP_DOCS = (
    '/faults/stream', '/apps/{app_id}/data/{data_id}', '/apps/{app_id}/configurations/{config_id}',
    '/apps/{app_id}/operations/{operation_id}', '/areas/{area_id}/faults/{fault_code}',
    '/apps/{app_id}/logs/configuration', '/apps/{app_id}/status',
)

TEMP = '/apps/engine-temp-sensor'
CALIB = '/apps/engine-calibration-service'
# What the viewer reads: one resource of each family, the faults of one area, the stream.
EXPECTED_R_VIEWER = {
    f'GET {TEMP}/data/{TEMPERATURE}', f'GET {TEMP}/data/{TEMPERATURE}/docs',
    f'GET {TEMP}/configurations/min_temp', f'GET {TEMP}/configurations/min_temp/docs',
    f'GET {TEMP}/logs/configuration', f'GET {TEMP}/logs/configuration/docs',
    'GET /areas/perception/faults/RL_FAULT_A', 'GET /areas/perception/faults/RL_FAULT_A/docs',
    'GET /areas/perception/faults/RL_FAULT_B', 'GET /areas/perception/faults/RL_FAULT_B/docs',
    'GET /faults/stream', 'GET /faults/stream/docs',
}
# The operator adds one operation, with its executions, and writes to resources it can read.
EXPECTED_R_OPERATOR = EXPECTED_R_VIEWER | {
    f'GET {CALIB}/operations/rl_op', f'GET {CALIB}/operations/rl_op/docs',
    f'GET {CALIB}/operations/rl_op/executions',
    f'GET {CALIB}/operations/rl_op/executions/rlprobe',
    f'POST {CALIB}/operations/rl_op/executions',
    f'PUT {CALIB}/operations/rl_op/executions/rlprobe',
    f'DELETE {CALIB}/operations/rl_op/executions/rlprobe',
    f'PUT {TEMP}/data/{TEMPERATURE}',
    'DELETE /areas/perception/faults/RL_FAULT_A', 'DELETE /areas/perception/faults/RL_FAULT_B',
}
# The configurator adds one parameter to read and delete, the lifecycle status of one app and
# one restart; its PUT list also holds what the operator may put.
EXPECTED_R_CONFIGURATOR = EXPECTED_R_OPERATOR | {
    f'GET {TEMP}/configurations/max_temp', f'GET {TEMP}/configurations/max_temp/docs',
    f'DELETE {TEMP}/configurations/max_temp',
    f'GET {TEMP}/status', f'GET {TEMP}/status/docs',
    f'PUT {TEMP}/configurations/min_temp',
    f'PUT {TEMP}/logs/configuration',
    f'PUT {TEMP}/status/restart',
}


def _gateway(port, name, lists):
    return create_gateway_node(
        port=port, name=name, extra_params=gateway_params(lists, prefix=name))


@pytest.mark.launch_test
def generate_test_description():
    """Two gateways on the demo manifest, differing only in their lists."""
    gateways = {
        'gw_r': _gateway(PORT_R, 'rl_r', LISTS_R),
        'gw_s': _gateway(PORT_S, 'rl_s', LISTS_S),
    }
    nodes = create_demo_nodes(['temp_sensor', 'calibration', 'lidar_sensor'])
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
        _clients[name] = RoleClient(port, prefix=name, fixture=name)
    return _clients[name]


def universe(name, port):
    routes = client(name, port).route_list()
    return {f'{m} {t}' for m, t in sweep_routes(routes)}


def wait_for_lidar_faults(c):
    """Wait, as admin, until the lidar app's faults are listed under its area."""
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        r = c.request('admin', 'GET', '/areas/perception/faults')
        if r.status_code == 200 and r.json().get('items'):
            return {item['fault_code'] for item in r.json()['items']}
        time.sleep(0.5)
    raise AssertionError('no fault under /areas/perception after 60 s')


def ready(name, port):
    c = client(name, port)
    c.wait_for_discovery(required_apps={'engine-temp-sensor', 'engine-calibration-service'},
                         required_areas={'powertrain', 'perception'})
    return c


def swept(name, port, role):
    key = (name, role)
    if key not in _observed:
        c = ready(name, port)
        _observed[key] = sweep_addresses(
            c, role, c.route_list(), SWEEP_BINDINGS, SWEEP_DOCS)
    return _observed[key]


class TestResourceEntriesSweep(unittest.TestCase):
    """LISTS_R: the addresses each role is let through, over every route and four bindings."""

    def check(self, role, expected):
        allowed = swept('rl_r', PORT_R, role)
        self.assertTrue(SERVER_ROUTES <= allowed, 'server routes are open to every role')
        self.assertEqual(allowed - SERVER_ROUTES, expected)
        # Both sides of the decision are populated: the sweep sent far more than it let through.
        sent = len(universe('rl_r', PORT_R))
        self.assertGreater(len(expected), 10)
        self.assertGreater(sent, 200)

    def test_viewer_is_let_through_on_its_resources_only(self):
        self.check('viewer', EXPECTED_R_VIEWER)

    def test_operator_adds_one_operation_and_the_writes_it_may_make(self):
        self.check('operator', EXPECTED_R_OPERATOR)

    def test_configurator_adds_a_parameter_a_status_and_a_restart(self):
        self.check('configurator', EXPECTED_R_CONFIGURATOR)


class TestResourceEntriesNeedTheirOwnGrants(unittest.TestCase):
    """The collection, the entity and the entity list are not opened by a resource entry."""

    ROWS = [
        ('viewer', 'GET', f'{TEMP}/data/{TEMPERATURE}', True),
        ('viewer', 'GET', f'{TEMP}/data', False),
        ('viewer', 'GET', f'{TEMP}/configurations', False),
        ('viewer', 'GET', f'{TEMP}/logs', False),
        ('viewer', 'GET', '/areas/perception/faults', False),
        ('viewer', 'GET', '/faults', False),
        ('viewer', 'GET', TEMP, False),
        ('viewer', 'GET', '/areas/perception', False),
        ('viewer', 'GET', '/apps', False),
        ('viewer', 'GET', '/functions', False),
        ('viewer', 'GET', f'{TEMP}/data/{TEMPERATURE}/', True),
        ('viewer', 'GET', f'{TEMP}/data/', False),
        ('viewer', 'GET', f'{TEMP}/data/powertrain/engine/rpm', False),
        ('viewer', 'GET', f'{CALIB}/data/{TEMPERATURE}', False),
        ('operator', 'POST', f'{CALIB}/operations/rl_op/executions', True),
        ('operator', 'POST', f'{CALIB}/operations/rl_other/executions', False),
        ('operator', 'POST', f'{TEMP}/operations/rl_op/executions', False),
        ('operator', 'GET', f'{CALIB}/operations', False),
        ('operator', 'DELETE', '/areas/perception/faults/RL_FAULT_A', True),
        ('operator', 'DELETE', '/areas/perception/faults', False),
        ('operator', 'DELETE', '/areas/perception/faults/', False),
        ('operator', 'DELETE', '/areas/chassis/faults/RL_FAULT_A', False),
        ('configurator', 'PUT', f'{TEMP}/status/restart', True),
        ('configurator', 'PUT', f'{TEMP}/status/shutdown', False),
        ('configurator', 'PUT', f'{TEMP}/status/force-shutdown', False),
        ('configurator', 'PUT', f'{TEMP}/status/start', False),
        ('configurator', 'PUT', '/components/engine-ecu/status/restart', False),
        ('configurator', 'PUT', f'{TEMP}/configurations/max_temp', False),
        ('configurator', 'PUT', f'{TEMP}/configurations/min_temp', True),
        ('configurator', 'DELETE', f'{TEMP}/configurations/min_temp', False),
        ('configurator', 'DELETE', f'{TEMP}/configurations/max_temp', True),
        ('configurator', 'DELETE', f'{TEMP}/configurations', False),
    ]

    def test_rows(self):
        c = ready('rl_r', PORT_R)
        allowed, refused = check_rows(self, c, self.ROWS, any_admin_status=True)
        self.assertGreater(allowed, 5)
        self.assertGreater(refused, 5)


class TestSpellingsAndWildcards(unittest.TestCase):
    """LISTS_S: one address, one decision per spelling; `*` spans `/`; IDs match whole."""

    ROWS = [
        # one topic in every spelling the data route accepts
        *[('viewer', 'GET', f'{TEMP}/data/{spelling}', True) for spelling in (
            TEMPERATURE, f'/{TEMPERATURE}', '%2Fpowertrain%2Fengine%2Ftemperature',
            'powertrain%2Fengine%2Ftemperature', f'{TEMPERATURE}/')],
        # `*` matches a run with `/` in it, and only under its own prefix
        ('viewer', 'GET', f'{TEMP}/data/powertrain/engine/rpm', True),
        ('viewer', 'GET', f'{TEMP}/data/powertrain/x/y/z', True),
        ('viewer', 'GET', f'{TEMP}/data/chassis/engine/rpm', False),
        ('viewer', 'GET', f'{TEMP}/data/%2Fchassis%2Fengine%2Frpm', False),
        # the collection list is not an empty resource ID
        ('viewer', 'GET', f'{TEMP}/data', False),
        ('viewer', 'GET', f'{TEMP}/data/', False),
        # an exact ID opens that ID, not the one below it, and not the one above it
        ('viewer', 'GET', '/apps/engine-temp-monitor/data/powertrain/engine', True),
        ('viewer', 'GET', '/apps/engine-temp-monitor/data/%2Fpowertrain%2Fengine', True),
        ('viewer', 'GET', f'/apps/engine-temp-monitor/data/{TEMPERATURE}', False),
        ('viewer', 'GET', f'{CALIB}/data/{TEMPERATURE}', True),
        ('viewer', 'GET', f'{CALIB}/data/powertrain/engine', False),
        ('viewer', 'GET', f'{CALIB}/data/powertrain/engine/temperature/more', False),
        # an entry on one app does not open the same topic on another
        ('viewer', 'GET', f'/apps/lidar-sensor/data/{TEMPERATURE}', False),
        # a whole-entity entry over every ID opens the list of its type and nothing else
        ('viewer', 'GET', '/functions', True),
        ('viewer', 'GET', '/functions/engine-monitoring', True),
        ('viewer', 'GET', '/functions/engine-monitoring/data', True),
        ('viewer', 'GET', '/apps', False),
        ('viewer', 'GET', '/areas', False),
        ('viewer', 'GET', TEMP, False),
        ('viewer', 'GET', '/apps/engine-temp-monitor', False),
        # the operator's delete covers one fault, not the collection, however it is spelled
        ('operator', 'DELETE', '/areas/perception/faults/NOT_THERE', True),
        ('operator', 'DELETE', '/areas/perception/faults/', False),
        ('operator', 'DELETE', '/areas/perception/faults', False),
        ('operator', 'DELETE', '/areas/powertrain/faults/NOT_THERE', False),
        ('operator', 'DELETE', '/apps/lidar-sensor/faults/NOT_THERE', False),
    ]

    def test_rows(self):
        c = ready('rl_s', PORT_S)
        allowed, refused = check_rows(self, c, self.ROWS, any_admin_status=True)
        self.assertGreater(allowed, 10)
        self.assertGreater(refused, 10)

    def test_refused_clear_leaves_the_faults_listed(self):
        c = ready('rl_s', PORT_S)
        listed = wait_for_lidar_faults(c)
        self.assertTrue(listed)
        for path in ('/areas/perception/faults/', '/areas/perception/faults'):
            r = c.request('operator', 'DELETE', path)
            self.assertTrue(is_rbac_denied(r), path)
            after = c.request('admin', 'GET', '/areas/perception/faults').json()['items']
            self.assertTrue(listed <= {item['fault_code'] for item in after}, path)

    def test_the_refusal_names_the_scope_and_not_a_missing_route(self):
        c = ready('rl_s', PORT_S)
        r = c.request('viewer', 'GET', f'{TEMP}/data/')
        self.assertEqual(r.status_code, 403)
        self.assertEqual(r.json()['error'], 'insufficient_scope')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_r, gw_s):
        for proc in (gw_r, gw_s):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
