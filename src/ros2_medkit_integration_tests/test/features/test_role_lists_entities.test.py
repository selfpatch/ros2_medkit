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

"""Entity entries, the entity tree and data bound to the entity.

One manifest carries a four-level area chain, a component chain, a component with an
area and a parent component, and parent cycles of each kind. Gateways differ only in
their lists. Every row is literal data: (role, method, path, allowed). Before any
refusal admin is sent to the same address and must reach a handler, so a refusal is
the lists and not a missing entity.
"""

import os
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port, get_time_scale
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import (
    admin_reaches,
    check_rows,
    start_demo_node,
    stop_process,
    TREE_APPS,
    TREE_AREAS,
    TREE_MANIFEST,
    TREE_NODES,
    TREE_TOPICS,
    wait_for_data,
    write_manifest,
)
from ros2_medkit_test_utils.ros_graph import wait_until

PORTS = {name: get_test_port(i)
         for i, name in enumerate(('t', 'f', 'w', 'b', 'n', 'p', 'x', 'y', 'z', 'q'))}

# A node named `dup` runs undeclared and becomes an app that shares its id with the component.
MANIFEST = write_manifest(
    TREE_MANIFEST.replace('unmanifested_nodes: warn', 'unmanifested_nodes: include_as_orphan'))

TOPIC_UNAVAILABLE = 'x-medkit-ros2-topic-unavailable'

# Tree: viewer reads the whole plant area.
LISTS_T = {('viewer', 'GET'): ['/areas/plant']}

# Families: a family of one area, a whole function, one app's data, one component's operations.
LISTS_F = {
    ('viewer', 'GET'): [
        '/areas/yard/faults', '/functions/f-temp', '/apps/a-probe/data',
        '/components/rack/operations'],
}

# Write needs read: the operator reads the plant area and may delete faults of two apps,
# one inside the plant and one outside. The startup check cannot tell, the request does.
LISTS_W = {
    ('viewer', 'GET'): ['/faults'],
    ('operator', 'GET'): ['/areas/plant'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): ['/apps/a-temp/faults', '/apps/a-probe/faults'],
}

# Data binding: the operator reads four apps, writes the data of two, and calls one app's
# operations.
LISTS_B = {
    ('viewer', 'GET'): ['/apps/a-temp', '/apps/a-mon', '/apps/dup'],
    ('operator', 'GET'): [
        '/apps/a-temp', '/apps/a-mon', '/apps/a-probe', '/apps/a-calib/operations',
        '/apps/a-ghost'],
    ('operator', 'POST'): ['/apps/a-calib/operations'],
    ('operator', 'PUT'): ['/apps/a-temp/data', '/apps/a-mon/data'],
    ('operator', 'DELETE'): [''],
}

# Plugin entity: the provider decides what its entity serves. Tree edges: `both` sits in the
# area yard and under the component rack, and the viewer holds yard alone; `plugin_orphan`
# names a parent component that exists nowhere, and the viewer holds that parent's name.
LISTS_P = {('viewer', 'GET'): [
    '/apps/test_plc_app', '/areas/yard', '/components/list_plugin_ghost',
    '/apps/plugin_orphan/operations']}

# Resource entries: the prefix pair `battery` / `battery/cell/voltage` and the topic whose name
# holds collection words, the parameters that differ in one character a pattern could read as
# special, an aggregated address with the member prefix, and an app that appears later.
PROBE_TOPICS = ('probe/data/faults/operations', 'probe/battery', 'probe/battery/cell/voltage',
                'probe/peer_gateway__probe')
LISTS_X = {
    ('viewer', 'GET'): [
        '/apps/a-probe/data/probe/battery',
        '/apps/a-probe/data/probe/data/faults/operations',
        '/apps/a-probe/data/probe/peer_gateway__probe',
        '/apps/a-probe/configurations/gain.p',
        '/apps/a-probe/configurations/gain+(p)',
        '/components/loose/data/a-probe:probe/battery',
        '/components/loose/data/a-probe:probe/battery/cell/voltage',
        '/apps/latep/data/latens/battery',
    ],
}

# The same decisions from one entry per topic and from one wildcard.
LISTS_Y = {('viewer', 'GET'): [f'/apps/a-probe/data/{topic}' for topic in PROBE_TOPICS]}
LISTS_Z = {('viewer', 'GET'): ['/apps/a-probe/data/probe/*']}

# The same item as in LISTS_X, with the entry written with a `/` after the member prefix.
LISTS_Q = {('viewer', 'GET'): ['/components/loose/data/a-probe:/probe/battery']}

# Landed families of each entity type: collection routes the type has, the relations
# and the docs page. A family that answers 501 is still not refused by the lists.
FAMILIES = {
    'areas': ('data', 'data-categories', 'data-groups', 'operations', 'configurations',
              'faults', 'logs', 'subareas', 'components', 'contains', 'docs'),
    'components': ('data', 'data-categories', 'data-groups', 'operations', 'configurations',
                   'faults', 'logs', 'status', 'depends-on', 'hosts', 'subcomponents', 'docs'),
    'apps': ('data', 'data-categories', 'data-groups', 'operations', 'configurations',
             'faults', 'logs', 'status', 'belongs-to', 'depends-on', 'is-located-on', 'docs'),
    'functions': ('data', 'data-categories', 'data-groups', 'operations', 'configurations',
                  'faults', 'logs', 'hosts', 'docs'),
}
# Families no entity entry opens, as far as the type has a route for them.
CLOSED_FAMILIES = {
    'areas': ('bulk-data', 'triggers'),
    'components': ('bulk-data', 'triggers', 'cyclic-subscriptions', 'locks', 'scripts'),
    'apps': ('bulk-data', 'triggers', 'cyclic-subscriptions', 'locks', 'scripts'),
    'functions': ('bulk-data', 'triggers', 'cyclic-subscriptions'),
}


def family_rows(entity_type, entity_id, allowed_families):
    closed_families = CLOSED_FAMILIES[entity_type]
    return (
        [('viewer', 'GET', f'/{entity_type}/{entity_id}/{f}', True) for f in allowed_families]
        + [('viewer', 'GET', f'/{entity_type}/{entity_id}/{f}', False) for f in closed_families]
    )


# Rows are (role, method, path, allowed).
ROWS_T = [
    ('viewer', 'GET', '/areas/plant', True),
    ('viewer', 'GET', '/areas/plant/data', True),
    ('viewer', 'GET', '/areas/plant/subareas', True),
    ('viewer', 'GET', '/areas/line', True),
    ('viewer', 'GET', '/areas/cell/faults', True),
    ('viewer', 'GET', '/components/rack', True),
    ('viewer', 'GET', '/components/shelf/operations', True),
    ('viewer', 'GET', '/components/both/data', True),
    ('viewer', 'GET', '/apps/a-temp/data', True),
    ('viewer', 'GET', '/apps/a-calib/configurations', True),
    ('viewer', 'GET', '/apps/a-mon/faults', True),
    ('viewer', 'GET', '/areas', False),
    ('viewer', 'GET', '/apps', False),
    ('viewer', 'GET', '/components', False),
    ('viewer', 'GET', '/areas/yard', False),
    ('viewer', 'GET', '/areas/yard/data', False),
    ('viewer', 'GET', '/components/loose', False),
    ('viewer', 'GET', '/apps/a-probe/data', False),
    ('viewer', 'GET', '/functions/f-temp', False),
    ('viewer', 'GET', '/faults', False),
    ('viewer', 'GET', '/apps/a-temp/bulk-data', False),
    ('viewer', 'GET', '/apps/a-temp/cyclic-subscriptions', False),
    ('viewer', 'GET', '/areas/plant/subareas/line/bulk-data', False),
    # Parent cycles: answered, and refused because the walk never reaches the plant.
    ('viewer', 'GET', '/areas/acyc1/data', False),
    ('viewer', 'GET', '/areas/aself', False),
    ('viewer', 'GET', '/components/ccyc1', False),
    ('viewer', 'GET', '/apps/a-cyc/data', False),
    # Roles at their defaults keep everything their level allows.
    ('operator', 'GET', '/apps/a-probe/data', True),
    ('operator', 'GET', '/areas', True),
    ('configurator', 'GET', '/areas/yard', True),
]

ROWS_FAMILIES_T = (
    family_rows('areas', 'plant', FAMILIES['areas'])
    + family_rows('components', 'rack', FAMILIES['components'])
    + family_rows('apps', 'a-temp', FAMILIES['apps'])
)
ROWS_FAMILIES_F = family_rows('functions', 'f-temp', FAMILIES['functions'])

ROWS_F = [
    ('viewer', 'GET', '/areas/yard/faults', True),
    ('viewer', 'GET', '/functions/f-temp', True),
    ('viewer', 'GET', '/functions/f-temp/data', True),
    ('viewer', 'GET', '/functions/f-temp/operations', True),
    ('viewer', 'GET', '/apps/a-probe/data', True),
    ('viewer', 'GET', '/apps/a-probe/data/probe/battery', True),
    ('viewer', 'GET', '/components/rack/operations', True),
    # A family entry is not the entity, and not what is below it.
    ('viewer', 'GET', '/areas/yard', False),
    ('viewer', 'GET', '/areas/yard/data', False),
    ('viewer', 'GET', '/components/both/faults', False),
    ('viewer', 'GET', '/areas/plant/faults', False),
    ('viewer', 'GET', '/components/rack/data', False),
    ('viewer', 'GET', '/components/shelf/operations', False),
    # A function does not cover the apps it hosts.
    ('viewer', 'GET', '/apps/a-temp', False),
    ('viewer', 'GET', '/apps/a-temp/data', False),
    ('viewer', 'GET', '/apps/a-temp/operations', False),
    # The granted app's data is not granted through its component, area or function.
    ('viewer', 'GET', '/apps/a-probe/operations', False),
    ('viewer', 'GET', '/components/loose/data', False),
    ('viewer', 'GET', '/components/loose/data/probe/battery', False),
    ('viewer', 'GET', '/components/loose/data/a-probe:probe/battery', False),
]

# `both` through its area edge only; `plugin_orphan` through its own family entry only.
ROWS_P = [
    ('viewer', 'GET', '/areas/yard', True),
    ('viewer', 'GET', '/components/both', True),
    ('viewer', 'GET', '/components/both/data', True),
    ('viewer', 'GET', '/apps/a-calib/data', True),
    ('viewer', 'GET', '/apps/plugin_orphan/operations', True),
    ('viewer', 'GET', '/areas/plant', False),
    ('viewer', 'GET', '/components/rack/data', False),
    ('viewer', 'GET', '/components/shelf', False),
    ('viewer', 'GET', '/apps/a-temp/data', False),
    ('viewer', 'GET', '/apps/plugin_orphan', False),
    ('viewer', 'GET', '/apps/plugin_orphan/data', False),
]

ROWS_W = [
    ('operator', 'DELETE', '/apps/a-temp/faults/NOT_THERE', True),
    ('operator', 'DELETE', '/apps/a-probe/faults/NOT_THERE', False),
    ('operator', 'GET', '/apps/a-temp/faults', True),
    ('operator', 'GET', '/apps/a-probe/faults', False),
    ('operator', 'GET', '/faults', True),
]

OP_START = 'calibrate/executions'
ROWS_B = [
    ('operator', 'POST', f'/apps/a-calib/operations/{OP_START}', True),
    ('operator', 'GET', '/apps/a-calib/operations', True),
    ('operator', 'GET', '/apps/a-temp/configurations', True),
    # The same operation and parameter through an aggregating entity are other addresses.
    ('operator', 'POST', f'/components/both/operations/{OP_START}', False),
    ('operator', 'POST', f'/components/both/operations/a-calib:{OP_START}', False),
    ('operator', 'POST', f'/areas/yard/operations/{OP_START}', False),
    ('operator', 'GET', '/components/both/operations', False),
    ('operator', 'GET', '/components/shelf/configurations', False),
    ('operator', 'GET', '/components/shelf/configurations/a-temp:min_temp', False),
    ('operator', 'GET', '/functions/f-temp/data', False),
    ('operator', 'GET', '/apps/a-calib/data', False),
    # Families outside the landed set are closed to a narrowed role.
    ('operator', 'GET', '/apps/a-temp/cyclic-subscriptions', False),
    ('operator', 'GET', '/apps/a-temp/triggers', False),
    ('operator', 'GET', '/apps/a-temp/locks', False),
    # A role at its default lists keeps everything its level allows.
    ('configurator', 'GET', '/components/both/operations', True),
    ('configurator', 'GET', '/apps/a-calib/data', True),
]

# Own topics of a-temp (publishes) and a-mon (subscribes), and two foreign topics: one in
# a-temp's own namespace (a-rpm publishes it) and one in another namespace.
OWN_PUB = '/apps/a-temp/data/powertrain/engine/temperature'
OWN_SUB = '/apps/a-mon/data/powertrain/engine/temperature'
FOREIGN_SPELLINGS = (
    '/apps/a-temp/data/powertrain/engine/rpm',
    '/apps/a-temp/data//powertrain/engine/rpm',
    '/apps/a-temp/data/%2Fpowertrain%2Fengine%2Frpm',
    '/apps/a-temp/data/probe/battery',
    '/apps/a-temp/data//probe/battery',
    '/apps/a-temp/data/%2Fprobe%2Fbattery',
)
TEMPERATURE_BODY = {'type': 'sensor_msgs/msg/Temperature', 'data': {'temperature': 21.5}}
BATTERY_BODY = {'type': 'std_msgs/msg/Int32', 'data': {'data': 7}}


def plugin_path():
    return os.path.join(
        get_package_prefix('ros2_medkit_gateway'), 'lib', 'ros2_medkit_gateway',
        'libtest_data_provider_plugin.so')


def list_plugin_path():
    return os.path.join(
        get_package_prefix('ros2_medkit_integration_tests'), 'lib',
        'ros2_medkit_integration_tests', 'liblist_test_plugin.so')


def _gateway(name, lists, extra=None, env=None):
    return create_gateway_node(
        port=PORTS[name], name=f'en_{name}', extra_env=env,
        extra_params=gateway_params(
            lists, prefix=f'en_{name}',
            extra={'discovery.manifest_path': MANIFEST, 'discovery.mode': 'hybrid',
                   **(extra or {})}))


@pytest.mark.launch_test
def generate_test_description():
    gateways = {
        'gw_t': _gateway('t', LISTS_T),
        'gw_f': _gateway('f', LISTS_F),
        'gw_w': _gateway('w', LISTS_W),
        'gw_b': _gateway('b', LISTS_B),
        'gw_n': _gateway('n', {}, {'auth.enabled': False, 'auth.clients': ['']}),
        'gw_x': _gateway('x', LISTS_X),
        'gw_y': _gateway('y', LISTS_Y),
        'gw_z': _gateway('z', LISTS_Z),
        'gw_q': _gateway('q', LISTS_Q),
        'gw_p': _gateway(
            'p', LISTS_P,
            {'plugins': ['test_data_provider', 'list_test'],
             'plugins.test_data_provider.path': plugin_path(),
             'plugins.list_test.path': list_plugin_path()},
            env={'LIST_TEST_PLUGIN_ORPHAN_ENTITY': '1'}),
    }
    nodes = create_demo_nodes(TREE_NODES) + [launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='dup', namespace='/dupns', output='screen')]
    return launch.LaunchDescription([
        *gateways.values(),
        *nodes, create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), gateways


_clients = {}


def client(name):
    if name not in _clients:
        c = RoleClient(PORTS[name], prefix=f'en_{name}')
        if name not in ('n', 'p'):
            c.wait_for_discovery(required_apps=TREE_APPS, required_areas=TREE_AREAS)
            wait_for_data(c, {**TREE_TOPICS, 'dup': {'/dupns/battery'}})
        _clients[name] = c
    return _clients[name]


class TestTreeCoverage(unittest.TestCase):

    def test_whole_entity_entry_covers_what_is_below_and_nothing_else(self):
        allowed, refused = check_rows(self, client('t'), ROWS_T)
        self.assertGreater(allowed, 5)
        self.assertGreater(refused, 5)

    def test_the_gateway_answers_after_the_cycles(self):
        c = client('t')
        for path in ('/areas/acyc1/data', '/components/ccyc1/data', '/areas/aself/data',
                     '/apps/a-cyc/data'):
            c.request('viewer', 'GET', path)
        self.assertEqual(c.request('admin', 'GET', '/health').status_code, 200)

    def test_deepest_app_is_answered_within_the_request_timeout(self):
        c = client('t')
        # plant > line > cell > rack > shelf > a-temp
        response = c.request('viewer', 'GET', '/apps/a-temp/data', timeout=5 * get_time_scale())
        self.assertEqual(response.status_code, 200)

    def test_an_area_edge_covers_a_component_with_two_parents_and_a_missing_parent_nothing(self):
        c = client('p')
        c.wait_for_discovery(required_apps={'a-calib', 'a-temp', 'plugin_orphan'},
                             required_areas={'yard', 'plant'})
        self.assertEqual(c.request('admin', 'GET', '/components/list_plugin_ghost').status_code,
                         404)
        both = c.request('admin', 'GET', '/components/both').json()
        self.assertEqual(both['x-medkit']['parentComponentId'], 'rack')
        self.assertEqual(both['x-medkit']['area'], 'yard')
        allowed, refused = check_rows(self, c, ROWS_P)
        self.assertEqual((allowed, refused), (5, 6))


class TestLandedFamilies(unittest.TestCase):

    def test_every_landed_family_of_a_granted_entity_is_open_and_the_rest_closed(self):
        allowed, refused = check_rows(
            self, client('t'), ROWS_FAMILIES_T, any_admin_status=True)
        self.assertEqual(allowed, 11 + 12 + 12)
        self.assertEqual(refused, 2 + 5 + 5)

    def test_every_landed_family_of_a_granted_function(self):
        allowed, refused = check_rows(
            self, client('f'), ROWS_FAMILIES_F, any_admin_status=True)
        self.assertEqual(allowed, len(FAMILIES['functions']))
        self.assertEqual(refused, len(CLOSED_FAMILIES['functions']))


class TestFamiliesAndAggregatedAddresses(unittest.TestCase):

    def test_family_entries_function_and_aggregated_data(self):
        allowed, refused = check_rows(self, client('f'), ROWS_F)
        self.assertGreater(allowed, 5)
        self.assertGreater(refused, 5)

    def test_operations_and_parameters_are_per_address(self):
        allowed, refused = check_rows(self, client('b'), ROWS_B)
        self.assertGreater(allowed, 3)
        self.assertGreater(refused, 8)


class TestWriteNeedsRead(unittest.TestCase):

    def test_write_on_an_address_the_reads_do_not_cover_is_refused(self):
        allowed, refused = check_rows(self, client('w'), ROWS_W)
        self.assertGreater(allowed, 2)
        self.assertGreater(refused, 1)


def listed(c, path):
    response = c.request('admin', 'GET', path)
    return {i['id'] for i in response.json().get('items', [])} if response.ok else set()


class TestPluginEntity(unittest.TestCase):

    def test_a_narrowed_role_reads_through_the_provider_of_a_plugin_entity(self):
        c = RoleClient(PORTS['p'], prefix='en_p')
        wait_until(lambda: {'test_plc_app', 'en_p'} <= listed(c, '/apps'), timeout=60.0,
                   interval=0.5, message='the plugin app is not listed')
        path = '/apps/test_plc_app/data/temperature'
        admin = c.request('admin', 'GET', path)
        self.assertEqual(admin.status_code, 200, admin.text)
        viewer = c.request('viewer', 'GET', path)
        self.assertEqual(viewer.status_code, 200, viewer.text)
        self.assertEqual(viewer.json(), admin.json())
        # The provider, not the ROS data list, says what the entity holds.
        missing = '/apps/test_plc_app/data/no_such_item'
        self.assertEqual(c.request('viewer', 'GET', missing).json(),
                         c.request('admin', 'GET', missing).json())
        # The gateway's own node is an app the viewer holds no entry for.
        other = '/apps/en_p/data'
        admin_reaches(c, 'GET', other)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', other)))


class TestDataBoundToTheEntity(unittest.TestCase):

    def _topic_unavailable(self, response):
        self.assertEqual(response.status_code, 404, response.text)
        self.assertEqual(response.json().get('vendor_code'), TOPIC_UNAVAILABLE, response.text)

    def test_a_narrowed_role_reads_only_the_entitys_own_topics(self):
        c = client('b')
        for role in ('viewer', 'operator'):
            for path in (OWN_PUB, OWN_SUB):
                with self.subTest(role=role, path=path):
                    self.assertEqual(admin_reaches(c, 'GET', path).status_code, 200)
                    response = c.request(role, 'GET', path)
                    self.assertEqual(response.status_code, 200, response.text)
                    self.assertEqual(response.json()['id'], '/powertrain/engine/temperature')
            for path in FOREIGN_SPELLINGS:
                with self.subTest(role=role, path=path):
                    # admin reads the topic through the entity: the hole the binding closes
                    admin = admin_reaches(c, 'GET', path)
                    self.assertIn(admin.json()['x-medkit']['ros2']['topic'],
                                  ('/powertrain/engine/rpm', '/probe/battery'))
                    self._topic_unavailable(c.request(role, 'GET', path))

    def test_a_foreign_topic_and_a_topic_that_does_not_exist_are_answered_alike(self):
        c = client('b')
        foreign = '/apps/a-temp/data/powertrain/engine/rpm'
        missing = '/apps/a-temp/data/powertrain/engine/no_such_topic'
        self.assertEqual(admin_reaches(c, 'GET', foreign).status_code, 200)
        self.assertEqual(admin_reaches(c, 'GET', missing).status_code, 200)
        for role in ('viewer', 'operator'):
            with self.subTest(role=role):
                one = c.request(role, 'GET', foreign)
                two = c.request(role, 'GET', missing)
                self.assertEqual(one.status_code, two.status_code)
                bodies = [r.json() for r in (one, two)]
                for body in bodies:
                    body['parameters'].pop('topic_name')
                self.assertEqual(bodies[0], bodies[1])
        put_one = c.request('operator', 'PUT', foreign, json=BATTERY_BODY)
        put_two = c.request('operator', 'PUT', missing, json=BATTERY_BODY)
        self.assertEqual((put_one.status_code, put_two.status_code), (404, 404))

    def test_the_route_type_picks_the_entity_when_an_app_and_a_component_share_an_id(self):
        c = client('b')
        # component `dup` aggregates the rpm topic; app `dup` is a node of its own
        self.assertIn('/powertrain/engine/rpm', listed(c, '/components/dup/data'))
        self.assertIn('/dupns/battery', listed(c, '/apps/dup/data'))
        self.assertNotIn('/powertrain/engine/rpm', listed(c, '/apps/dup/data'))
        path = '/apps/dup/data/powertrain/engine/rpm'
        self.assertEqual(admin_reaches(c, 'GET', path).status_code, 200)
        for role in ('viewer', 'operator'):
            with self.subTest(role=role):
                self._topic_unavailable(c.request(role, 'GET', path))

    def test_a_narrowed_role_writes_only_the_entitys_own_topics(self):
        c = client('b')
        published = c.request('operator', 'PUT', OWN_PUB, json=TEMPERATURE_BODY)
        self.assertEqual(published.status_code, 200, published.text)
        own = c.request('admin', 'PUT', OWN_SUB, json=TEMPERATURE_BODY)
        self.assertEqual(own.status_code, 200, own.text)
        operator = c.request('operator', 'PUT', OWN_SUB, json=TEMPERATURE_BODY)
        self.assertEqual(operator.status_code, 200, operator.text)
        for path in FOREIGN_SPELLINGS[3:]:
            with self.subTest(path=path):
                admin = c.request('admin', 'PUT', path, json=BATTERY_BODY)
                self.assertEqual(admin.status_code, 200, admin.text)
                self._topic_unavailable(c.request('operator', 'PUT', path, json=BATTERY_BODY))

    def test_a_role_at_its_default_lists_is_not_bound(self):
        c = client('b')
        for path in FOREIGN_SPELLINGS:
            with self.subTest(path=path):
                self.assertEqual(c.request('configurator', 'GET', path).status_code, 200)
        put = c.request('configurator', 'PUT', FOREIGN_SPELLINGS[3], json=BATTERY_BODY)
        self.assertEqual(put.status_code, 200, put.text)

    def test_with_auth_off_the_route_answers_as_before(self):
        base = f'http://127.0.0.1:{PORTS["n"]}/api/v1'
        for path in (OWN_PUB, *FOREIGN_SPELLINGS):
            with self.subTest(path=path):
                answer = requests.get(f'{base}{path}', timeout=15 * get_time_scale())
                self.assertEqual(answer.status_code, 200)
        put = requests.put(f'{base}{FOREIGN_SPELLINGS[3]}', json=BATTERY_BODY,
                           timeout=15 * get_time_scale())
        self.assertEqual(put.status_code, 200, put.text)

    def test_an_entity_that_is_named_but_absent_is_answered_by_the_validator(self):
        c = client('b')
        path = '/apps/a-ghost/data/probe/battery'
        admin = c.request('admin', 'GET', path)
        self.assertEqual(admin.status_code, 404)
        operator = c.request('operator', 'GET', path)
        self.assertFalse(is_rbac_denied(operator))
        self.assertEqual(operator.json(), admin.json())
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)))


PROBE = '/apps/a-probe'
LOOSE = '/components/loose'

ROWS_X = [
    # the prefix pair, each way
    ('viewer', 'GET', f'{PROBE}/data/probe/battery', True),
    ('viewer', 'GET', f'{PROBE}/data/probe/battery/cell/voltage', False),
    ('viewer', 'GET', f'{PROBE}/data/probe', False),
    ('viewer', 'GET', f'{PROBE}/data/probe/data/faults/operations', True),
    ('viewer', 'GET', f'{PROBE}/data/probe/peer_gateway__probe', True),
    ('viewer', 'GET', f'{PROBE}/data', False),
    ('viewer', 'GET', PROBE, False),
    # one topic, every spelling the data route accepts
    ('viewer', 'GET', f'{PROBE}/data//probe/battery', True),
    ('viewer', 'GET', f'{PROBE}/data/%2Fprobe%2Fbattery', True),
    ('viewer', 'GET', f'{PROBE}/data/probe%2Fbattery', True),
    ('viewer', 'GET', f'{PROBE}/data/probe/battery/', True),
    ('viewer', 'GET', f'{PROBE}/data//probe/battery/cell/voltage', False),
    ('viewer', 'GET', f'{PROBE}/data/%2Fprobe%2Fbattery%2Fcell%2Fvoltage', False),
    # parameters that differ in one character
    ('viewer', 'GET', f'{PROBE}/configurations/gain.p', True),
    ('viewer', 'GET', f'{PROBE}/configurations/gainXp', False),
    ('viewer', 'GET', f'{PROBE}/configurations/gain+(p)', True),
    ('viewer', 'GET', f'{PROBE}/configurations/gainnp', False),
    ('viewer', 'GET', f'{PROBE}/configurations/gain.pp', False),
    ('viewer', 'GET', f'{PROBE}/configurations', False),
    # the member prefix is part of the ID on an aggregated address, so is the address
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:probe/battery', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:probe%2Fbattery', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:/probe/battery', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:%2Fprobe%2Fbattery', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe://probe/battery', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:/probe/battery/', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:probe/battery/', True),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:probe/battery/cell/voltage', True),
    ('viewer', 'GET', f'{LOOSE}/data/probe/battery', False),
    ('viewer', 'GET', f'{LOOSE}/data/other:probe/battery', False),
    ('viewer', 'GET', f'{LOOSE}/data/a-probe:probe/data/faults/operations', False),
    ('viewer', 'GET', f'{LOOSE}/data', False),
    ('viewer', 'GET', LOOSE, False),
    ('viewer', 'GET', '/components/rack/data/a-probe:probe/battery', False),
]

# The same rows for the list with one entry per topic and the list with one wildcard.
ROWS_YZ = [
    *[('viewer', 'GET', f'{PROBE}/data/{topic}', True) for topic in PROBE_TOPICS],
    ('viewer', 'GET', f'{PROBE}/data//probe/battery', True),
    ('viewer', 'GET', f'{PROBE}/data/%2Fprobe%2Fbattery%2Fcell%2Fvoltage', True),
    ('viewer', 'GET', f'{PROBE}/data', False),
    ('viewer', 'GET', f'{PROBE}/data/powertrain/engine/temperature', False),
    ('viewer', 'GET', '/apps/a-temp/data/probe/battery', False),
    ('viewer', 'GET', f'{PROBE}/configurations/gain.p', False),
    ('viewer', 'GET', LOOSE + '/data/a-probe:probe/battery', False),
]


class TestResourceEntries(unittest.TestCase):

    def test_prefix_pair_spellings_parameters_and_aggregated_ids(self):
        allowed, refused = check_rows(self, client('x'), ROWS_X, any_admin_status=True)
        self.assertGreater(allowed, 10)
        self.assertGreater(refused, 10)

    def test_one_item_gets_one_decision_whichever_way_the_entry_is_written(self):
        spellings = ('a-probe:probe/battery', 'a-probe:/probe/battery',
                     'a-probe:%2Fprobe%2Fbattery', 'a-probe:probe%2Fbattery',
                     'a-probe:probe/battery/')
        rows = [('viewer', 'GET', f'{LOOSE}/data/{spelling}', True) for spelling in spellings]
        rows += [('viewer', 'GET', f'{LOOSE}/data/a-probe:probe/battery/cell', False),
                 ('viewer', 'GET', f'{LOOSE}/data/probe/battery', False),
                 ('viewer', 'GET', f'{LOOSE}/data/other:/probe/battery', False)]
        for name in ('x', 'q'):
            with self.subTest(gateway=name):
                allowed, refused = check_rows(self, client(name), rows, any_admin_status=True)
                self.assertEqual((allowed, refused), (5, 3))
        c = client('x')
        # The handler does not read a trailing `/` as the same item.
        replies = {spelling: c.request('admin', 'GET', f'{LOOSE}/data/{spelling}')
                   for spelling in spellings[:-1]}
        ids = {spelling: (r.status_code, r.json().get('id')) for spelling, r in replies.items()}
        self.assertEqual(len(set(ids.values())), 1, ids)
        self.assertEqual(next(iter(ids.values()))[0], 200)

    def test_what_an_entry_opens_is_served(self):
        c = client('x')
        paths = [f'{PROBE}/data/probe/battery', f'{PROBE}/data/probe/data/faults/operations',
                 f'{PROBE}/data/probe/peer_gateway__probe', f'{PROBE}/configurations/gain.p',
                 f'{PROBE}/configurations/gain+(p)', f'{LOOSE}/data/a-probe:probe/battery',
                 f'{LOOSE}/data/a-probe:probe/battery/cell/voltage']
        for path in paths:
            with self.subTest(path=path):
                self.assertEqual(c.request('admin', 'GET', path).status_code, 200)
                self.assertEqual(c.request('viewer', 'GET', path).status_code, 200)

    def test_one_entry_per_topic_and_one_wildcard_decide_alike(self):
        counts = {name: check_rows(self, client(name), ROWS_YZ, any_admin_status=True)
                  for name in ('y', 'z')}
        self.assertEqual(counts['y'], counts['z'])
        self.assertGreater(counts['y'][0], 5)
        self.assertGreater(counts['y'][1], 4)

    def test_a_topic_that_starts_to_be_published_is_decided_by_the_same_entry(self):
        c = client('x')
        granted = '/apps/latep/data/latens/battery'
        pair = '/apps/latep/data/latens/battery/cell/voltage'
        self.assertFalse(is_rbac_denied(c.request('viewer', 'GET', granted)))
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', pair)))
        late = start_demo_node('demo_role_probe_node', 'latep', '/latens')
        try:
            wait_for_data(c, {'latep': {'/latens/battery', '/latens/battery/cell/voltage'}})
            for path in (granted, pair):
                self.assertEqual(c.request('admin', 'GET', path).status_code, 200, path)
            first = c.request('viewer', 'GET', granted)
            self.assertEqual(first.status_code, 200)
            self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', pair)))
        finally:
            stop_process(late)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(
            self, proc_info, gw_t, gw_f, gw_w, gw_b, gw_n, gw_p, gw_x, gw_y, gw_z, gw_q):
        for proc in (gw_t, gw_f, gw_w, gw_b, gw_n, gw_p, gw_x, gw_y, gw_z, gw_q):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
