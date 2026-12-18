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

"""A path with a trailing slash is authorized exactly like the same path without it.

The router serves ``/faults/`` as ``/faults``. Authorization must decide the same
for every role and every ``require_auth_for`` value, with and without role lists.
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
    ALLOWED,
    DENIED,
    gateway_params,
    rbac_outcome,
    RoleClient,
)

LEVELS = {'none': get_test_port(0), 'write': get_test_port(1), 'all': get_test_port(2)}
PORT_LISTS = get_test_port(3)

ROLES = (None, 'viewer', 'operator', 'configurator', 'admin')

DATA = '/apps/engine-temp-sensor/data/powertrain/engine/temperature'
START = '/apps/engine-calibration-service/operations/calibrate/executions'
CONFIG = '/apps/engine-temp-sensor/configurations/min_temp'

# Paths whose built-in answer differs between roles, so a spelling that changed a
# decision would show. Writes aim at ids that exist nowhere.
SAMPLES = (
    ('GET', '/faults'),
    ('GET', '/faults/docs'),
    ('GET', '/apps'),
    ('GET', '/apps/engine-temp-sensor'),
    ('GET', '/apps/engine-temp-sensor/configurations'),
    ('GET', '/areas/powertrain/faults'),
    ('PUT', DATA),
    ('PUT', CONFIG),
    ('POST', START),
    ('DELETE', '/apps/rlprobe/configurations'),
    ('DELETE', '/apps/rlprobe/faults'),
    ('POST', '/updates'),
)

# Role lists: the viewer reads faults only, the operator adds operations.
LISTS = {
    ('viewer', 'GET'): ['/faults'],
    ('operator', 'GET'): ['/**/operations'],
    ('operator', 'POST'): ['/**/operations'],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}


def _gateway(port, name, level, lists=None):
    return create_gateway_node(
        port=port, name=name,
        extra_params=gateway_params(lists, require_auth_for=level, prefix=name))


@pytest.mark.launch_test
def generate_test_description():
    gateways = {f'gw_{level}': _gateway(port, f'sl_{level}', level)
                for level, port in LEVELS.items()}
    gateways['gw_lists'] = _gateway(PORT_LISTS, 'sl_lists', 'all', LISTS)
    nodes = create_demo_nodes(['temp_sensor', 'calibration'])
    return launch.LaunchDescription([
        *gateways.values(),
        launch.actions.TimerAction(period=2.0, actions=[*nodes, create_fault_manager_node()]),
        launch_testing.actions.ReadyToTest(),
    ]), gateways


_clients = {}


def client(name, port):
    if name not in _clients:
        c = RoleClient(port, prefix=name, fixture='demo')
        c.wait_for_discovery(required_apps={'engine-temp-sensor', 'engine-calibration-service'})
        _clients[name] = c
    return _clients[name]


class TestTrailingSlash(unittest.TestCase):

    def _same_decision(self, name, port):
        c = client(name, port)
        seen = set()
        for method, path in SAMPLES:
            for role in ROLES:
                with self.subTest(role=role, method=method, path=path):
                    plain = rbac_outcome(c, role, method, path)
                    slashed = rbac_outcome(c, role, method, path + '/')
                    self.assertEqual(slashed, plain)
                    seen.add(plain)
        return seen

    def test_without_lists(self):
        for level, port in LEVELS.items():
            with self.subTest(level=level):
                seen = self._same_decision(f'sl_{level}', port)
                if level != 'none':
                    self.assertIn(DENIED, seen)
                self.assertIn(ALLOWED, seen)

    def test_with_lists(self):
        seen = self._same_decision('sl_lists', PORT_LISTS)
        self.assertTrue({ALLOWED, DENIED} <= seen, seen)

    def test_a_narrowed_role_is_refused_the_same_on_both_spellings(self):
        c = client('sl_lists', PORT_LISTS)
        for path in ('/apps', '/apps/engine-temp-sensor/data'):
            self.assertEqual(rbac_outcome(c, 'admin', 'GET', path + '/'), ALLOWED)
            for spelling in (path, path + '/'):
                self.assertEqual(rbac_outcome(c, 'viewer', 'GET', spelling), DENIED, spelling)
        for spelling in ('/faults', '/faults/'):
            self.assertEqual(rbac_outcome(c, 'viewer', 'GET', spelling), ALLOWED, spelling)

    def test_built_in_table_still_refuses_by_role(self):
        c = client('sl_all', LEVELS['all'])
        for spelling in (CONFIG, CONFIG + '/'):
            self.assertEqual(rbac_outcome(c, 'admin', 'PUT', spelling), ALLOWED)
            self.assertEqual(rbac_outcome(c, 'configurator', 'PUT', spelling), ALLOWED)
            for role in ('viewer', 'operator'):
                self.assertEqual(rbac_outcome(c, role, 'PUT', spelling), DENIED, spelling)


class TestDoubledSlash(unittest.TestCase):
    """Only one trailing slash is dropped; a doubled one is another path, as before."""

    def test_a_doubled_slash_decides_as_on_the_base_for_every_role(self):
        for name, port in (('sl_all', LEVELS['all']), ('sl_lists', PORT_LISTS)):
            c = client(name, port)
            for path in ('//', '/faults//', '/apps//'):
                with self.subTest(gateway=name, path=path):
                    # admin matches every path; the other roles match only routes
                    self.assertEqual(rbac_outcome(c, 'admin', 'GET', path), ALLOWED)
                    for role in ('viewer', 'operator', 'configurator'):
                        self.assertEqual(rbac_outcome(c, role, 'GET', path), DENIED, role)
            # the same roles do reach the root and the fault list with one slash
            self.assertEqual(rbac_outcome(c, 'viewer', 'GET', '/'), ALLOWED)
            self.assertEqual(rbac_outcome(c, 'viewer', 'GET', '/faults/'), ALLOWED)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_none, gw_write, gw_all, gw_lists):
        for proc in (gw_none, gw_write, gw_all, gw_lists):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
