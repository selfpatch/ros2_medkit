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

"""Show a role the resources it may read in every landed collection list.

The flag is ``auth.hide_inaccessible``. Admin's list of the same request is the universe of
every comparison: a hidden element is one admin lists, a shown one is one the role's own
``GET`` of that element is not refused for. Two gateways run: one on a hybrid tree with a
probe node that holds forty parameters, the other on the demo manifest for the technician
configuration.
"""

import os
import unittest
from urllib.parse import quote

from ament_index_python.packages import get_package_prefix
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port, get_time_scale
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import TREE_MANIFEST, write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT_TREE, PORT_TECH = get_test_port(0), get_test_port(1)

PROBE_PARAMS = 40


def _app(app_id, node, namespace, component=None):
    located = f'    is_located_on: {component}\n' if component else ''
    return (f'  - id: {app_id}\n    name: "{app_id}"\n{located}'
            f'    ros_binding: {{node_name: {node}, namespace: {namespace}}}\n')


# Probe nodes under their own namespace: (app, namespace, component, extra parameters).
PROBES = {
    'a-solo': ('/solo', 'solo', {}),
    'a-keep': ('/keep', 'duo', {}),
    'a-gone': ('/gone', 'duo', {}),
    'a-late': ('/late', None, {}),
}
SHELF_MANIFEST = write_manifest(
    TREE_MANIFEST.replace(
        'components:\n',
        'components:\n' + ''.join(f'  - id: {c}\n    name: "{c}"\n' for c in ('solo', 'duo')))
    .replace('\nareas:\n', '\nareas:\n  - id: xarea\n    name: "xarea"\n')
    .replace('components:\n',
             'components:\n  - id: xcomp\n    name: "xcomp"\n    area: xarea\n')
    .replace(
        'functions:\n',
        '  - id: a-xf\n    name: "a-xf"\n    is_located_on: xcomp\n    external: false\n'
        '    ros_binding: {node_name: role_probe, namespace: /xf}\n'
        + _app('a-hang', 'unresponsive_param', '/', 'shelf')
        + _app('a-hang2', 'unresponsive_two', '/', 'shelf')
        + ''.join(_app(a, 'role_probe', ns, comp) for a, (ns, comp, _) in PROBES.items())
        + 'functions:\n'))
APPS = {'a-temp', 'a-mon', 'a-calib', 'a-probe', 'a-hang', 'a-hang2'} | set(PROBES)

LISTS_TREE = {
    ('viewer', 'GET'): [
        '/apps/a-probe/data/probe/battery',
        '/apps/a-probe/configurations/gain.p',
        '/apps/a-probe/configurations/probe_late',
        '/apps/a-probe/faults/PROBE_FAULT',
        '/apps/a-probe/operations/probe_ping',
        '/apps/a-probe/operations/probe/ns_a',
        '/apps/a-probe/operations/probe/ns_c',
        '/apps/plugin_err/data/alpha',
        '/apps/a-temp/configurations/min_temp',
        '/apps/lidar_sensor/faults/LIDAR_RANGE_INVALID',
        '/apps/plugin_ids/data/alpha',
        '/apps/plugin_ids/operations/alpha',
        '/apps/plugin_noid/data/alpha',
        '/apps/plugin_map/data/alpha',
        '/components/shelf/configurations/a-temp:min_temp',
        '/components/solo/configurations/a-solo:gain.p',
        '/components/solo/operations/a-solo:probe_ping',
        '/components/duo/configurations/a-keep:gain.p',
        '/apps/a-late/configurations/probe_late',
        '/apps/long_calibration/operations/long_calibration',
    ],
    ('operator', 'GET'): [
        '/apps/a-probe/configurations/probe_param_1*',
        '/apps/a-temp/configurations/ghost_param',
        '/components/shelf/configurations/a-hang:foo',
        '/components/shelf/configurations/min_*',
        '/components/duo/configurations/probe_param_*',
        '/areas/list_plugin_area/faults',
        '/areas/xarea/faults',
        '/apps/plugin_noid/data',
        '/apps/plugin_map/data',
    ],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}

LISTS_TECH = {
    ('viewer', 'GET'): ['/faults'],
    ('operator', 'GET'): [
        '/areas/perception/faults',
        '/apps/engine-temp-sensor/data/powertrain/engine/temperature',
        '/apps/engine-calibration-service/operations',
    ],
    ('operator', 'POST'): ['/apps/engine-calibration-service/operations'],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [
        '/apps/engine-calibration-service/operations',
        '/areas/perception/faults/*',
    ],
    # The field tuner may reset the parameters of one component, and reads only that.
    ('configurator', 'GET'): ['/components/engine-ecu/configurations'],
    ('configurator', 'POST'): [''],
    ('configurator', 'PUT'): [''],
    ('configurator', 'DELETE'): ['/components/engine-ecu/configurations'],
}

# What each list of the tree gateway holds for the roles: (path, role) -> ids.
PROBE = '/apps/a-probe'


def plugin_path():
    return os.path.join(get_package_prefix('ros2_medkit_integration_tests'), 'lib',
                        'ros2_medkit_integration_tests', 'liblist_test_plugin.so')


@pytest.mark.launch_test
def generate_test_description():
    tree = create_gateway_node(
        port=PORT_TREE, name='hl_tree',
        extra_env={'LIST_TEST_PLUGIN_ERROR_ENTITY': '1', 'LIST_TEST_PLUGIN_MAP_ENTITY': '1'},
        extra_params=gateway_params(
            LISTS_TREE, prefix='hl_tree',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': SHELF_MANIFEST,
                   'auth.hide_inaccessible': True,
                   'parameter_service_negative_cache_sec': 0.0,
                   'parameter_service_timeout_sec': 0.5,
                   'plugins': ['list_test'], 'plugins.list_test.path': plugin_path()}))
    tech = create_gateway_node(
        port=PORT_TECH, name='hl_tech',
        extra_params=gateway_params(
            LISTS_TECH, prefix='hl_tech', extra={'auth.hide_inaccessible': True}))
    nodes = create_demo_nodes(['temp_sensor', 'temp_monitor', 'rpm_sensor', 'calibration',
                               'lidar_sensor', 'unresponsive_param', 'long_calibration'])
    nodes.append(launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_unresponsive_param_node',
        name='unresponsive_two', namespace='/', output='screen'))
    for namespace, _, parameters in PROBES.values():
        nodes.append(launch_ros.actions.Node(
            package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
            name='role_probe', namespace=namespace, output='screen',
            parameters=[{'param_count': 3, **parameters}]))
    probe = launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='role_probe', namespace='/probe', output='screen',
        parameters=[{'param_count': PROBE_PARAMS}])
    return launch.LaunchDescription([
        tree, tech,
        *nodes, probe, create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), {'gw_tree': tree, 'gw_tech': tech}


_clients = {}


def client(name, port, required_apps=()):
    if name not in _clients:
        c = RoleClient(port, prefix=f'hl_{name}')
        c.wait_for_discovery(required_apps=required_apps)
        _clients[name] = c
    return _clients[name]


def tree():
    return client('tree', PORT_TREE, APPS)


def items(response):
    assert response.status_code == 200, (
        f'{response.url}: {response.status_code} {response.text[:200]}')
    return response.json().get('items', [])


def ids(response, key='id'):
    return {item[key] for item in items(response)}


def element_path(collection_path, element_id):
    return f'{collection_path}/{quote(element_id.strip("/"), safe="/:+()")}'


def wait_for(predicate, what, timeout=60.0):
    return wait_until(predicate, timeout=timeout, interval=0.5, message=f'{what} did not happen')


class TestFamilies(unittest.TestCase):
    """One collection of each landed family: the granted elements, with hidden ones present."""

    def setUp(self):
        self.c = tree()

    def check(self, collection, key, role, expected):
        admin = ids(self.c.request('admin', 'GET', collection), key)
        shown = ids(self.c.request(role, 'GET', collection), key)
        # `probe_late` is granted from the start and listed once the node has declared it.
        if collection.endswith('a-probe/configurations'):
            expected = expected | ({'probe_late'} & admin)
        self.assertEqual({i.strip('/') for i in shown}, expected, f'{role} {collection}')
        self.assertGreater(len(admin - shown), 0, f'{collection} hides nothing')
        self.assertGreater(len(shown), 0)
        return admin

    def test_data(self):
        admin = self.check(f'{PROBE}/data', 'id', 'viewer', {'probe/battery'})
        self.assertGreater(len(admin), 1)

    def test_operations(self):
        admin = self.check(f'{PROBE}/operations', 'id', 'viewer',
                           {'probe_ping', 'probe/ns_a/executions', 'probe/ns_c/executions/run42'})
        self.assertGreater(len(admin), 1)

    def test_configurations(self):
        self.check(f'{PROBE}/configurations', 'id', 'viewer', {'gain.p'})
        self.check('/apps/a-temp/configurations', 'id', 'viewer', {'min_temp'})

    def test_a_wildcard_entry_lists_what_it_matches(self):
        wanted = {'gain.p'} | {f'probe_param_{i}' for i in (1, *range(10, 20))}
        self.check(f'{PROBE}/configurations', 'id', 'operator', wanted)

    def test_faults(self):
        admin = self.check('/apps/lidar_sensor/faults', 'fault_code', 'viewer',
                           {'LIDAR_RANGE_INVALID'})
        self.assertGreater(len(admin), 1)

    def test_a_role_at_its_defaults_gets_the_whole_list_byte_for_byte(self):
        # The lidar node reports its faults again every 2 s, so a pair is compared only when
        # admin's answer is the same before and after the configurator's.
        for collection in (f'{PROBE}/data', f'{PROBE}/operations', '/apps/a-temp/configurations',
                           '/apps/lidar_sensor/faults'):
            with self.subTest(collection=collection):
                for _ in range(10):
                    before = self.c.request('admin', 'GET', collection)
                    configurator = self.c.request('configurator', 'GET', collection)
                    after = self.c.request('admin', 'GET', collection)
                    if before.content == after.content:
                        break
                else:
                    self.fail(f'{collection} never held still across one pair')
                self.assertEqual(configurator.status_code, 200)
                self.assertEqual(configurator.content, before.content)


LONG_CALIBRATION = '/apps/long_calibration/operations/long_calibration'

# Lists of the tree gateway: (collection, ID field, where an element is read). Two components of
# several members, plugin lists with an ID field and the executions of one action.
TREE_LISTS = (
    (f'{PROBE}/data', 'id', None), (f'{PROBE}/operations', 'id', None),
    (f'{PROBE}/configurations', 'id', None), ('/apps/a-temp/configurations', 'id', None),
    ('/apps/lidar_sensor/faults', 'fault_code', None),
    ('/components/solo/configurations', 'id', None),
    ('/components/shelf/configurations', 'id', None),
    ('/components/duo/configurations', 'id', None),
    ('/apps/plugin_ids/data', 'id', None), ('/apps/plugin_ids/operations', 'id', None),
    (f'{LONG_CALIBRATION}/executions', 'id', None),
)

# Lists of the technician gateway: entity lists, relation lists and the collections the
# configurator reads through its own grant and through the two weaker roles.
TECH_LISTS = (
    ('/areas', 'id', None), ('/components', 'id', None), ('/apps', 'id', None),
    ('/functions', 'id', None),
    ('/components/engine-ecu/hosts', 'id', '/apps'),
    ('/areas/powertrain/components', 'id', '/components'),
    ('/areas/perception/components', 'id', '/components'),
    ('/components/engine-ecu/configurations', 'id', None),
    ('/areas/perception/faults', 'fault_code', None),
)


class TestListedIffAllowed(unittest.TestCase):
    """Every element of every list: listed if and only if a GET of it is not refused."""

    def check(self, c, role, lists):
        """Return (hidden, shown, refused lists) over ``lists`` for ``role``."""
        hidden = shown = refused_lists = 0
        for collection, key, element_base in lists:
            response = c.request(role, 'GET', collection)
            if is_rbac_denied(response):
                refused_lists += 1
                continue
            universe = ids(c.request('admin', 'GET', collection), key)
            if collection == '/components/solo/configurations':
                # One member: admin lists bare names, a member-qualified grant lists `member:name`.
                universe |= {f'a-solo:{name}' for name in universe}
            listed = ids(response, key)
            self.assertLessEqual(listed, universe, collection)
            for element in universe:
                path = element_path(element_base or collection, element)
                refused = is_rbac_denied(c.request(role, 'GET', path))
                with self.subTest(role=role, element=path):
                    self.assertEqual(element in listed, not refused)
                hidden += refused
                shown += not refused
        self.assertGreater(hidden, 0)
        self.assertGreater(shown, 0)
        return hidden, shown, refused_lists

    def tree_with_an_execution(self):
        c = tree()
        wait_for(lambda: ids(c.request('admin', 'GET', '/components/duo/configurations'))
                 >= {'a-keep:probe_param_0', 'a-gone:probe_param_0'} or None,
                 'both duo members listed')
        executions = f'{LONG_CALIBRATION}/executions'
        if not ids(c.request('admin', 'GET', executions)):
            started = c.request('admin', 'POST', executions, json={'parameters': {'order': 5}})
            self.assertEqual(started.status_code, 202, started.text[:300])
        wait_for(lambda: ids(c.request('admin', 'GET', executions)) or None, 'an execution listed')
        return c

    def test_viewer(self):
        self.check(self.tree_with_an_execution(), 'viewer', TREE_LISTS)

    def test_operator(self):
        self.check(self.tree_with_an_execution(), 'operator', TREE_LISTS)

    def test_a_narrowed_configurator_that_inherits_from_two_weaker_roles(self):
        c = client('tech', PORT_TECH, {'engine-temp-sensor', 'engine-calibration-service'})
        wait_for(lambda: items(c.request('admin', 'GET', '/areas/perception/faults')) or None,
                 'faults under the area')
        hidden, shown, refused_lists = self.check(c, 'configurator', TECH_LISTS)
        self.assertGreater(refused_lists, 0)


class TestBareWildcardOnSeveralMembers(unittest.TestCase):
    """A bare wildcard on a component of several members lists what it matches, each readable."""

    def check(self, path, expected):
        c = tree()
        admin = wait_for(lambda: (lambda listed: listed if expected <= listed else None)(
            ids(c.request('admin', 'GET', path))), f'admin lists {sorted(expected)} on {path}')
        self.assertGreater(len(admin - expected), 0)
        listed = ids(c.request('operator', 'GET', path))
        self.assertEqual(listed, expected)
        for item in sorted(admin):
            response = c.request('operator', 'GET', f'{path}/{item}')
            with self.subTest(item=item):
                if item in expected:
                    self.assertEqual(response.status_code, 200, response.text[:200])
                else:
                    self.assertTrue(is_rbac_denied(response), response.status_code)

    def test_shelf(self):
        # `min_*` matches one parameter of a-temp, which the viewer's entry also grants.
        self.check('/components/shelf/configurations', {'a-temp:min_temp'})

    def test_duo(self):
        # `probe_param_*` alone grants these: the viewer holds only a-keep's gain.p.
        self.check('/components/duo/configurations',
                   {'a-keep:gain.p'} | {f'{member}:probe_param_{i}'
                                        for member in ('a-keep', 'a-gone') for i in range(3)})


class TestConfigurationsLeakNothing(unittest.TestCase):
    """A parameter the role may not read is in no part of the configurations response."""

    def test_item_copy_and_count(self):
        c = tree()
        admin = c.request('admin', 'GET', f'{PROBE}/configurations').json()
        names = {i['name'] for i in admin['items']}
        self.assertTrue({'gain.p', 'gainXp', 'gain+(p)'} <= names)
        self.assertEqual({p['name'] for p in admin['x-medkit']['parameters']}, names)
        response = c.request('viewer', 'GET', f'{PROBE}/configurations')
        body = response.json()
        late = {'probe_late'} & names
        self.assertEqual({i['name'] for i in body['items']}, {'gain.p'} | late)
        self.assertEqual({p['name'] for p in body['x-medkit']['parameters']}, {'gain.p'} | late)
        for hidden in ('gainXp', 'gain+(p)', 'probe_param_7'):
            self.assertNotIn(hidden, response.text)
        self.assertEqual(body['x-medkit'].get('queried_nodes'), ['/probe/role_probe'])


class TestAggregatedMembers(unittest.TestCase):
    """An aggregated address names only the members that own a shown item."""

    def setUp(self):
        self.c = tree()
        self.shelf = '/components/shelf/configurations'

        def settled():
            response = self.c.request('admin', 'GET', self.shelf)
            xm = response.json().get('x-medkit', {}) if response.status_code == 200 else {}
            self.last = (response.status_code, {k: v for k, v in xm.items() if k != 'parameters'})
            return xm if len(xm.get('queried_nodes', [])) == 2 and len(
                xm.get('unavailable_nodes', [])) == 2 else None

        try:
            self.admin_xm = wait_for(settled, 'every shelf member answered or failed', timeout=20)
        except AssertionError as error:
            raise AssertionError(f'{error}: {self.last}')

    def test_member_fields_name_members_that_own_a_shown_item(self):
        admin = self.c.request('admin', 'GET', self.shelf)
        self.assertEqual(admin.status_code, 200, admin.text[:300])
        axm = admin.json()['x-medkit']
        self.assertTrue({'a-temp', 'a-mon', 'a-hang'} <= set(axm['source_ids']))
        self.assertEqual(len(axm['queried_nodes']), 2)
        self.assertIn('/unresponsive_param', axm['unavailable_nodes'])
        viewer = self.c.request('viewer', 'GET', self.shelf)
        self.assertEqual(viewer.status_code, 200)
        shown = viewer.json()
        self.assertEqual({i['id'] for i in shown['items']}, {'a-temp:min_temp'})
        self.assertEqual(shown['items'][0]['x-medkit']['source'], 'a-temp')
        self.assertEqual(shown['x-medkit']['source_ids'], ['a-temp'])
        self.assertEqual(len(shown['x-medkit']['queried_nodes']), 1)
        self.assertNotIn('unavailable_nodes', shown['x-medkit'])
        self.assertNotIn('failed_nodes', shown['x-medkit'])
        self.assertNotIn('a-mon', viewer.text)
        self.assertNotIn('a-hang', viewer.text)
        self.assertNotIn('unresponsive_param', viewer.text)

    def test_a_member_a_grant_names_is_queried_and_its_failure_is_named(self):
        admin = self.admin_xm
        self.assertEqual(set(admin['unavailable_nodes']),
                         {'/unresponsive_param', '/unresponsive_two'}, msg=str(admin))
        operator = self.c.request('operator', 'GET', self.shelf)
        self.assertEqual(operator.status_code, 200, operator.text[:300])
        xm = operator.json()['x-medkit']
        # A bare wildcard entry asks every member, and names none of them.
        self.assertEqual(xm['unavailable_nodes'], ['/unresponsive_param'])
        self.assertNotIn('failed_nodes', xm)
        self.assertEqual(xm['source_ids'], ['a-temp'])
        for hidden in ('a-mon', 'unresponsive_two', 'a-hang2'):
            self.assertNotIn(hidden, operator.text)


class TestSingleMemberComponent(unittest.TestCase):
    """A grant with a member half works on a component that has one member."""

    def test_the_qualified_item_is_listed_and_readable(self):
        c = tree()
        admin = ids(c.request('admin', 'GET', '/components/solo/configurations'))
        self.assertIn('gain.p', admin)
        response = c.request('viewer', 'GET', '/components/solo/configurations')
        self.assertEqual(ids(response), {'a-solo:gain.p'})
        item = c.request('viewer', 'GET', '/components/solo/configurations/a-solo:gain.p')
        self.assertEqual(item.status_code, 200, item.text)
        self.assertNotIn('gainXp', response.text)

    def test_a_qualified_operation_is_listed_and_readable(self):
        c = tree()
        path = '/components/solo/operations'
        admin = wait_for(lambda: ids(c.request('admin', 'GET', path)) or None, 'solo operations')
        self.assertIn('probe_ping', admin)
        self.assertEqual(c.request('admin', 'GET', f'{path}/a-solo:probe_ping').status_code, 200)
        response = c.request('viewer', 'GET', path)
        self.assertEqual(ids(response), {'a-solo:probe_ping'})
        item = c.request('viewer', 'GET', f'{path}/a-solo:probe_ping')
        self.assertEqual(item.status_code, 200, item.text)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', f'{path}/probe_ping')))


class TestNodeStops(unittest.TestCase):
    """A hidden member whose node stops between two list calls is neither named nor an error."""

    def test_the_second_list_does_not_name_the_node_and_does_not_fail(self):
        import subprocess
        c = tree()
        path = '/components/duo/configurations'
        first = c.request('viewer', 'GET', path)
        self.assertEqual(ids(first), {'a-keep:gain.p'})
        wait_for(lambda: 'a-gone:gain.p' in ids(c.request('admin', 'GET', path)) or None,
                 'admin lists the member that is about to stop')
        subprocess.run(['ros2', 'service', 'call', '/gone/probe_exit', 'std_srvs/srv/Trigger'],
                       check=False, capture_output=True, timeout=30 * get_time_scale())
        wait_for(lambda: c.request('admin', 'GET', path).json().get('x-medkit', {}).get(
            'unavailable_nodes') or None, 'admin names the stopped node')
        second = c.request('viewer', 'GET', path)
        self.assertEqual(second.status_code, 200, second.text[:300])
        self.assertEqual(ids(second), {'a-keep:gain.p'})
        for hidden in ('a-gone', '/gone'):
            self.assertNotIn(hidden, second.text)
        self.assertNotIn('partial', second.json()['x-medkit'])


class TestCollectionAccess(unittest.TestCase):
    """A collection with no granted resource is refused; one with a granted resource is a list."""

    def test_no_grant_in_the_collection_is_a_refusal(self):
        c = tree()
        for path in ('/apps/a-calib/data', '/apps/a-calib/configurations',
                     '/apps/a-temp/operations', '/apps/a-temp/faults'):
            with self.subTest(path=path):
                self.assertEqual(c.request('admin', 'GET', path).status_code, 200)
                self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)))

    def test_a_collection_whose_only_grant_names_a_missing_resource_is_empty_until_it_exists(self):
        import subprocess
        c = tree()
        path = '/apps/a-late/configurations'
        self.assertNotIn('probe_late', ids(c.request('admin', 'GET', path)))
        before = c.request('viewer', 'GET', path)
        self.assertEqual(before.status_code, 200, before.text[:300])
        self.assertEqual(before.json()['items'], [])
        subprocess.run(['ros2', 'service', 'call', '/late/probe_declare', 'std_srvs/srv/Trigger'],
                       check=True, capture_output=True, timeout=30 * get_time_scale())
        wait_for(lambda: ids(c.request('viewer', 'GET', path)) or None, 'probe_late listed')
        self.assertEqual(ids(c.request('viewer', 'GET', path)), {'probe_late'})
        ghost = c.request('operator', 'GET', '/apps/a-calib/configurations')
        self.assertTrue(is_rbac_denied(ghost))

    def test_a_parameter_declared_after_start_appears_when_it_exists(self):
        c = tree()
        before = ids(c.request('viewer', 'GET', f'{PROBE}/configurations'))
        self.assertEqual(before, {'gain.p'})
        self.assertNotIn('probe_late', ids(c.request('admin', 'GET', f'{PROBE}/configurations')))
        import subprocess
        subprocess.run(['ros2', 'service', 'call', '/probe/probe_declare', 'std_srvs/srv/Trigger'],
                       check=True, capture_output=True, timeout=30 * get_time_scale())

        def listed_now():
            return ids(c.request('viewer', 'GET', f'{PROBE}/configurations')) or None

        wait_for(lambda: 'probe_late' in listed_now() or None, 'probe_late listed')
        self.assertEqual(listed_now(), {'gain.p', 'probe_late'})


class TestPluginLists(unittest.TestCase):
    """A plugin list is filtered by its ID field; one that cannot be is whole or refused."""

    def test_a_list_with_ids_is_filtered(self):
        c = tree()
        self.assertEqual(ids(c.request('admin', 'GET', '/apps/plugin_ids/data')),
                         {'alpha', 'beta', 'gamma'})
        response = c.request('viewer', 'GET', '/apps/plugin_ids/data')
        self.assertEqual(ids(response), {'alpha'})
        self.assertEqual(response.json()['x-medkit']['total_count'], 1)
        dropped = response.json()['x-medkit']['peer_dropped_items']
        self.assertEqual([d['source_id'] for d in dropped], ['alpha'])
        self.assertNotIn('beta', response.text)

    def test_the_metadata_of_an_operations_list_follows_the_shown_items(self):
        c = tree()
        admin = c.request('admin', 'GET', '/apps/plugin_ids/operations').json()
        self.assertEqual(admin['x-medkit']['total_count'], 3)
        response = c.request('viewer', 'GET', '/apps/plugin_ids/operations')
        self.assertEqual(ids(response), {'alpha'})
        xm = response.json()['x-medkit']
        self.assertEqual(xm['total_count'], 1)
        self.assertEqual([d['source_id'] for d in xm['peer_dropped_items']], ['alpha'])
        self.assertNotIn('beta', response.text)

    def test_a_list_without_ids_is_refused_unless_the_whole_collection_is_held(self):
        c = tree()
        self.assertEqual(len(items(c.request('admin', 'GET', '/apps/plugin_noid/data'))), 3)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/apps/plugin_noid/data')))
        whole = c.request('operator', 'GET', '/apps/plugin_noid/data')
        self.assertEqual(whole.status_code, 200)
        self.assertEqual(len(items(whole)), 3)

    def test_a_list_whose_items_is_not_an_array_is_refused_unless_the_whole_collection_is_held(
            self):
        c = tree()
        path = '/apps/plugin_map/data'
        admin = c.request('admin', 'GET', path)
        self.assertEqual(admin.status_code, 200, admin.text[:300])
        self.assertEqual(set(admin.json()['items']), {'alpha', 'beta', 'gamma'})
        self.assertFalse(is_rbac_denied(c.request('viewer', 'GET', f'{path}/alpha')))
        refused = c.request('viewer', 'GET', path)
        self.assertTrue(is_rbac_denied(refused), refused.text[:300])
        self.assertNotIn('beta', refused.text)
        whole = c.request('operator', 'GET', path)
        self.assertEqual(whole.status_code, 200, whole.text[:300])
        self.assertEqual(whole.json(), admin.json())


class TestItemOperationsInDocs(unittest.TestCase):
    """An entity document holds an item operation the role may call on one resource of it."""

    CONFIG, FAULT = '/configurations/{config_id}', '/faults/{fault_code}'

    def paths(self, c, role, entity):
        response = c.request(role, 'GET', f'{entity}/docs')
        self.assertEqual(response.status_code, 200, f'{role} {entity}/docs: {response.text[:200]}')
        return set(response.json()['paths'])

    def test_exact_grants_document_their_item_operations(self):
        c = tree()
        for path in ('/apps/a-probe/configurations/gain.p', '/apps/a-probe/faults/PROBE_FAULT'):
            self.assertFalse(is_rbac_denied(c.request('viewer', 'GET', path)), path)
        probe = '/apps/a-probe'
        items = {probe + self.CONFIG, probe + self.FAULT}
        self.assertEqual(items - self.paths(c, 'admin', probe), set())
        self.assertEqual(items - self.paths(c, 'viewer', probe), set())
        # An entity whose only grant is one fault code documents the fault item, not the parameter.
        lidar = '/apps/lidar_sensor'
        self.assertTrue({lidar + self.CONFIG, lidar + self.FAULT} <= self.paths(c, 'admin', lidar))
        viewer = self.paths(c, 'viewer', lidar)
        self.assertIn(lidar + self.FAULT, viewer)
        self.assertNotIn(lidar + self.CONFIG, viewer)
        self.assertTrue(
            is_rbac_denied(c.request('viewer', 'GET', f'{lidar}/configurations/anything')))

    def test_a_role_without_such_a_grant_gets_neither(self):
        c = client('tech', PORT_TECH, {'engine-temp-sensor', 'engine-calibration-service'})
        app = '/apps/engine-temp-sensor'
        self.assertTrue({app + self.CONFIG, app + self.FAULT} <= self.paths(c, 'admin', app))
        operator = self.paths(c, 'operator', app)
        self.assertIn(app, operator)
        self.assertFalse({app + self.CONFIG, app + self.FAULT} & operator)
        for path in (f'{app}/configurations/min_temp', f'{app}/faults/ANY_CODE'):
            self.assertTrue(is_rbac_denied(c.request('operator', 'GET', path)), path)


class TestTechnician(unittest.TestCase):
    """The three-level example: global faults, one fault through the area, no mass delete."""

    CODE = 'LIDAR_FREQ_UNSUPPORTED'

    def test_the_technician_reads_clears_one_fault_and_cannot_clear_all(self):
        c = client('tech', PORT_TECH, {'engine-temp-sensor', 'engine-calibration-service'})
        codes = wait_for(lambda: {i['fault_code'] for i in c.request(
            'admin', 'GET', '/areas/perception/faults').json().get('items', [])} or None,
            'faults under the area')
        self.assertIn(self.CODE, codes)
        self.assertIn(self.CODE, ids(c.request('viewer', 'GET', '/faults'), 'fault_code'))
        self.assertIn(self.CODE, ids(c.request('operator', 'GET', '/faults'), 'fault_code'))
        area = f'/areas/perception/faults/{self.CODE}'
        self.assertEqual(c.request('operator', 'GET', area).status_code, 200)
        self.assertTrue(is_rbac_denied(c.request('operator', 'DELETE', '/faults')))
        self.assertTrue(
            is_rbac_denied(c.request('operator', 'DELETE', '/areas/perception/faults')))
        self.assertEqual(c.request('admin', 'GET', '/areas/perception/faults').status_code, 200)
        cleared = c.request('operator', 'DELETE', area)
        self.assertEqual(cleared.status_code, 204, cleared.text)
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/areas/perception/faults')))


class TestBulkReset(unittest.TestCase):
    """The 207 of a bulk reset names members only to a role that holds the whole collection."""

    def test_the_holder_resets_every_member_and_another_role_is_refused(self):
        c = client('tech', PORT_TECH, {'engine-temp-sensor', 'engine-calibration-service'})
        path = '/components/engine-ecu/configurations'
        members = {i['id'].split(':')[0] for i in items(c.request('configurator', 'GET', path))
                   if ':' in i['id']}
        self.assertGreater(len(members), 1)
        self.assertTrue(is_rbac_denied(c.request('operator', 'DELETE', path)))
        response = c.request('configurator', 'DELETE', path)
        # The calibration node rejects the reset of its read-only parameters, so the answer is 207.
        self.assertEqual(response.status_code, 207, response.text[:300])
        self.assertEqual({e['app_id'] for e in response.json()['results']}, members)


class TestPluginBodiesAreScrubbed(unittest.TestCase):
    """A role that holds a plugin collection in part sees neither the error nor the metadata."""

    def test_an_error_keeps_status_and_code_and_nothing_else(self):
        c = tree()
        admin = c.request('admin', 'GET', '/apps/plugin_err/data')
        self.assertEqual(admin.status_code, 502, admin.text)
        self.assertIn('beta exploded', admin.text)
        viewer = c.request('viewer', 'GET', '/apps/plugin_err/data')
        self.assertEqual(viewer.status_code, 502, viewer.text)
        body = viewer.json()
        self.assertEqual(body['error_code'], admin.json()['error_code'])
        self.assertNotIn('beta', viewer.text)
        self.assertNotIn('plugin_err', viewer.text)
        self.assertNotIn('parameters', body)

    def test_a_list_keeps_only_the_metadata_the_gateway_recomputes(self):
        c = tree()
        admin = c.request('admin', 'GET', '/apps/plugin_ids/data').json()
        self.assertIn('note', admin['x-medkit'])
        viewer = c.request('viewer', 'GET', '/apps/plugin_ids/data')
        self.assertNotIn('note', viewer.json()['x-medkit'])
        self.assertNotIn('beta', viewer.text)
        self.assertLessEqual(set(viewer.json()['x-medkit']),
                             {'count', 'total_count', 'peer_dropped_items'})


class TestExternalComponentFaults(unittest.TestCase):
    """component_count counts an external component that reports under its own id."""

    def test_the_component_is_counted(self):
        import subprocess
        c = tree()
        subprocess.run(
            ['ros2', 'service', 'call', '/fault_manager/report_fault',
             'ros2_medkit_msgs/srv/ReportFault',
             "{fault_code: 'EXT_FAULT', event_type: 0, severity: 2, description: 'external',"
             " source_id: 'list_plugin_comp'}"],
            check=True, capture_output=True, timeout=30 * get_time_scale())
        path = '/areas/list_plugin_area/faults'
        response = wait_for(
            lambda: (lambda r: r if r.status_code == 200 and r.json()['items'] else None)(
                c.request('operator', 'GET', path)), 'the external fault listed')
        self.assertEqual({i['fault_code'] for i in response.json()['items']}, {'EXT_FAULT'})
        self.assertEqual(response.json()['x-medkit']['component_count'], 1)


class TestExplicitNonExternalAppFaults(unittest.TestCase):
    """An app that says `external: false` is counted by its node name like any other app."""

    def test_the_component_is_counted(self):
        import subprocess
        c = tree()
        subprocess.run(
            ['ros2', 'service', 'call', '/fault_manager/report_fault',
             'ros2_medkit_msgs/srv/ReportFault',
             "{fault_code: 'XF_FAULT', event_type: 0, severity: 2, description: 'd',"
             " source_id: '/xf/role_probe'}"],
            check=True, capture_output=True, timeout=30 * get_time_scale())
        path = '/areas/xarea/faults'
        response = wait_for(
            lambda: (lambda r: r if r.status_code == 200 and r.json()['items'] else None)(
                c.request('operator', 'GET', path)), 'the fault listed')
        self.assertEqual({i['fault_code'] for i in response.json()['items']}, {'XF_FAULT'})
        self.assertEqual(response.json()['x-medkit']['component_count'], 1)


class TestAreaFaultCounts(unittest.TestCase):
    """component_count of an area's fault list counts components that own a shown fault."""

    def test_the_count_follows_the_faults_not_the_components_the_role_sees(self):
        c = client('tech', PORT_TECH, {'engine-temp-sensor', 'engine-calibration-service'})
        path = '/areas/perception/faults'
        wait_for(lambda: items(c.request('admin', 'GET', path)) or None, 'faults under the area')
        components = ids(c.request('admin', 'GET', '/areas/lidar/components'))
        owners = {comp for comp in components
                  if c.request('admin', 'GET', f'/components/{comp}/faults').json().get('items')}
        self.assertGreater(len(owners), 0)
        for comp in components:
            denied = is_rbac_denied(c.request('operator', 'GET', f'/components/{comp}'))
            self.assertTrue(denied, comp)
        response = c.request('operator', 'GET', path)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()['x-medkit']['component_count'], len(owners))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_tree, gw_tech):
        for proc in (gw_tree, gw_tech):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
