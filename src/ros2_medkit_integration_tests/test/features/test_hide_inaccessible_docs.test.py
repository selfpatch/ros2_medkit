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

"""Describe to a role in ``/docs`` only what it may use.

The flag is ``auth.hide_inaccessible``. An entity or resource document holds the
operations the role may call on that entity and the paths that carry at least one of
them; the main document holds the operations the role can call on at least one address.
Four gateways serve one tree with ninety bulk apps: the flag on with three roles that
differ (one resource, a whole entity and a family, the defaults), the flag on with an
empty ``GET`` list, the flag off with the first gateway's lists, and the flag on with
every list at its default. Admin's document of the same request is the universe of every
comparison.
"""

import concurrent.futures
import os
import re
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
    graph_provider_params,
)
from ros2_medkit_test_utils.role_access import (
    fill_template,
    gateway_params,
    is_rbac_denied,
    is_stream,
    reached,
    RoleClient,
)
from ros2_medkit_test_utils.role_fixtures import (
    TREE_APPS,
    TREE_AREAS,
    TREE_MANIFEST,
    TREE_NODES,
    wait_for_data,
    write_manifest,
)
from ros2_medkit_test_utils.ros_graph import wait_until

PORT_ON, PORT_CLOSED, PORT_OFF, PORT_FLAG = (get_test_port(i) for i in range(4))

BULK_APPS = 90
BULK = [f'bulk-{i:02d}' for i in range(BULK_APPS)]
MANIFEST = write_manifest(TREE_MANIFEST.replace(
    'functions:\n',
    ''.join(f'  - id: {app}\n    name: "{app}"\n' for app in BULK) + 'functions:\n'))

TEMPERATURE = 'powertrain/engine/temperature'

# The viewer reads one topic of a-temp and the configurations of every bulk app. The
# operator also reads the whole of a-calib and of every bulk app and one family of rack,
# and starts the operations of a-calib. The configurator is left at its defaults.
LISTS = {
    ('viewer', 'GET'): [f'/apps/a-temp/data/{TEMPERATURE}', '/apps/bulk-*/configurations'],
    ('operator', 'GET'): ['/apps/a-calib', '/components/rack/configurations', '/apps/bulk-*'],
    ('operator', 'POST'): ['/apps/a-calib/operations'],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}
LISTS_CLOSED = {('viewer', 'GET'): ['']}

GRAPH_OPERATION = ('GET', '/functions/{function_id}/x-medkit-graph')

SERVER_OPERATIONS = {
    ('GET', '/'), ('GET', '/health'), ('GET', '/version-info'), ('GET', '/docs'),
    ('GET', '/{entity_path}/docs'), ('POST', '/auth/authorize'), ('POST', '/auth/token'),
    ('POST', '/auth/revoke'),
}
ENTITY_LISTS = {('GET', '/areas'), ('GET', '/components'), ('GET', '/apps'), ('GET', '/functions')}

# Main document per role. Entities of three types can be seen
# (apps through the grants, components and areas above them); functions cannot.
VIEWER_MAIN = SERVER_OPERATIONS | ENTITY_LISTS | {
    ('GET', '/apps/{app_id}'), ('GET', '/components/{component_id}'),
    ('GET', '/areas/{area_id}'),
    ('GET', '/areas/{area_id}/subareas'), ('GET', '/areas/{area_id}/components'),
    ('GET', '/areas/{area_id}/contains'), ('GET', '/components/{component_id}/subcomponents'),
    ('GET', '/components/{component_id}/hosts'),
    ('GET', '/apps/{app_id}/data'), ('GET', '/apps/{app_id}/data/{data_id}'),
    ('GET', '/apps/{app_id}/configurations'), ('GET', '/apps/{app_id}/configurations/{config_id}'),
}
OPERATOR_MAIN = VIEWER_MAIN | {
    ('GET', f'/apps/{{app_id}}/{family}') for family in (
        'belongs-to', 'data-categories', 'data-groups', 'depends-on', 'faults',
        'faults/{fault_code}', 'is-located-on', 'logs', 'logs/configuration', 'operations',
        'operations/{operation_id}', 'operations/{operation_id}/executions',
        'operations/{operation_id}/executions/{execution_id}', 'status')
} | {
    ('GET', '/components/{component_id}/configurations'),
    ('GET', '/components/{component_id}/configurations/{config_id}'),
    ('POST', '/apps/{app_id}/operations/{operation_id}/executions'),
}
CLOSED_MAIN = SERVER_OPERATIONS | ENTITY_LISTS

# Entity and resource documents per role: {docs path: set of (METHOD, path)}.
A_CALIB_GETS = [''] + [f'/{f}' for f in (
    'belongs-to', 'configurations', 'configurations/{config_id}', 'data', 'data-categories',
    'data-groups', 'data/{data_id}', 'faults', 'faults/{fault_code}',
    'is-located-on', 'logs', 'logs/configuration', 'operations', 'operations/{operation_id}',
    'operations/{operation_id}/executions', 'operations/{operation_id}/executions/{execution_id}',
    'status', 'operations/calibrate')]


def gets(*paths):
    return {('GET', p) for p in paths}


# An item operation is held where the role may call it on one resource of the entity.
ENTITY_DOCS = {
    'viewer': {
        '/apps/a-temp': gets('/apps/a-temp', '/apps/a-temp/data', '/apps/a-temp/data/{data_id}'),
        '/apps/a-temp/data': gets('/apps/a-temp/data', '/apps/a-temp/data/{data_id}',
                                  f'/apps/a-temp/data//{TEMPERATURE}'),
        f'/apps/a-temp/data/{TEMPERATURE}': gets(f'/apps/a-temp/data/{TEMPERATURE}'),
        '/components/shelf': gets('/components/shelf', '/components/shelf/hosts'),
        '/areas/plant': gets('/areas/plant', '/areas/plant/subareas', '/areas/plant/contains'),
        '/apps/bulk-03': gets('/apps/bulk-03', '/apps/bulk-03/configurations',
                              '/apps/bulk-03/configurations/{config_id}'),
        '/apps/bulk-03/configurations': gets('/apps/bulk-03/configurations',
                                             '/apps/bulk-03/configurations/{config_id}'),
        '/apps': gets('/apps'),
    },
    'operator': {
        '/apps/a-calib': gets(*[f'/apps/a-calib{p}' for p in A_CALIB_GETS
                                if p != '/operations/calibrate'])
        | {('POST', '/apps/a-calib/operations/{operation_id}/executions')},
        '/apps/a-calib/operations': gets(
            '/apps/a-calib/operations', '/apps/a-calib/operations/calibrate',
            '/apps/a-calib/operations/{operation_id}',
            '/apps/a-calib/operations/{operation_id}/executions',
            '/apps/a-calib/operations/{operation_id}/executions/{execution_id}')
        | {('POST', '/apps/a-calib/operations/{operation_id}/executions')},
        '/components/rack/configurations': gets('/components/rack/configurations',
                                                '/components/rack/configurations/{config_id}'),
        '/components/rack': gets('/components/rack', '/components/rack/configurations',
                                 '/components/rack/configurations/{config_id}',
                                 '/components/rack/subcomponents'),
        '/areas/yard': gets('/areas/yard', '/areas/yard/components', '/areas/yard/contains'),
    },
}

# The cache bound, read from the code that enforces it.
_HEADER = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..',
                       'ros2_medkit_gateway', 'src', 'openapi', 'capability_generator.hpp')


def docs_cache_bound():
    with open(_HEADER) as handle:
        found = re.search(r'kDocsCacheMaxEntries\s*=\s*(\d+)', handle.read())
    assert found, f'no kDocsCacheMaxEntries in {_HEADER}'
    return int(found.group(1))


def _gateway(name, port, lists, flag):
    return create_gateway_node(
        port=port, name=f'hd_{name}',
        extra_params=gateway_params(
            lists, prefix=f'hd_{name}',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': MANIFEST,
                   'auth.hide_inaccessible': flag, **graph_provider_params()}))


@pytest.mark.launch_test
def generate_test_description():
    gateways = {
        'gw_on': _gateway('on', PORT_ON, LISTS, True),
        'gw_closed': _gateway('closed', PORT_CLOSED, LISTS_CLOSED, True),
        'gw_off': _gateway('off', PORT_OFF, LISTS, False),
        'gw_flag': _gateway('flag', PORT_FLAG, {}, True),
    }
    return launch.LaunchDescription([
        *gateways.values(),
        *create_demo_nodes(TREE_NODES), create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), gateways


_clients = {}


def client(name, port):
    if name not in _clients:
        c = RoleClient(port, prefix=f'hd_{name}')
        c.wait_for_discovery(required_apps=TREE_APPS | set(BULK[-1:]), required_areas=TREE_AREAS)
        wait_for_data(c, {'a-temp': {f'/{TEMPERATURE}'}})
        _clients[name] = c
    return _clients[name]


def on():
    return client('on', PORT_ON)


def operations(document):
    """Every (METHOD, path) of a document."""
    return {(method.upper(), path) for path, item in document['paths'].items()
            for method in item if method in ('get', 'post', 'put', 'delete', 'patch')}


def docs(c, role, path):
    """Return the document a role gets for ``path`` (``/`` is the main document)."""
    response = c.request(role, 'GET', '/docs' if path == '/' else f'{path}/docs')
    assert response.status_code == 200, (
        f'{role} {path}/docs: {response.status_code} {response.text[:200]}')
    return response


LEVELS = ('viewer', 'operator', 'configurator', 'admin')


def within_level(document, role):
    """Return the operations of ``document`` whose published role is at or below ``role``."""
    kept = set()
    for path, item in document['paths'].items():
        for method, operation in item.items():
            if method not in ('get', 'post', 'put', 'delete', 'patch'):
                continue
            scopes = [scope for requirement in operation.get('security', [])
                      for scope in requirement.get('bearerAuth', [])]
            if all(LEVELS.index(scope) <= LEVELS.index(role) for scope in scopes):
                kept.add((method.upper(), path))
    return kept


def without_server(document):
    """Return the document without the server URL, which names the gateway's own port."""
    document = dict(document)
    document.pop('servers', None)
    return document


def health_generation(c):
    response = c.request('admin', 'GET', '/health')
    assert response.status_code == 200, response.status_code
    return response.json()['x-medkit-entity-cache']['generation']


def within_one_generation(c, ask):
    """Return the answers of ``ask`` from a run the entity cache generation held still across."""
    def attempt():
        before = health_generation(c)
        answers = ask()
        return answers if health_generation(c) == before else None

    return wait_until(attempt, timeout=60.0, interval=0.5,
                      message='the entity cache generation never held still')


class TestEntityAndResourceDocs(unittest.TestCase):
    """An entity or resource document holds what the role may GET and call, and nothing else."""

    # @verifies REQ_INTEROP_002
    def test_each_document_holds_the_literal_set(self):
        c = on()
        hidden = 0
        for role, expected_docs in ENTITY_DOCS.items():
            for path, expected in expected_docs.items():
                with self.subTest(role=role, path=path):
                    admin = docs(c, 'admin', path).json()
                    self.assertLessEqual(expected, operations(admin))
                    document = docs(c, role, path).json()
                    self.assertEqual(operations(document), expected)
                    hidden += len(operations(admin) - expected)
                    # An operation the role keeps is the one admin's document describes.
                    for method, item_path in expected:
                        self.assertEqual(document['paths'][item_path][method.lower()],
                                         admin['paths'][item_path][method.lower()])
        self.assertGreater(hidden, 100)

    # @verifies REQ_INTEROP_002
    def test_a_concrete_path_is_listed_if_and_only_if_its_get_is_not_refused(self):
        c = on()
        checked = {True: 0, False: 0}
        for role, expected_docs in ENTITY_DOCS.items():
            for path in expected_docs:
                admin = docs(c, 'admin', path).json()['paths']
                shown = docs(c, role, path).json()['paths']
                for item_path, item in admin.items():
                    if '{' in item_path or 'get' not in item:
                        continue
                    refused = is_rbac_denied(c.request(role, 'GET', item_path.replace('//', '/')))
                    with self.subTest(role=role, docs=path, path=item_path):
                        self.assertEqual(item_path in shown, not refused)
                    checked[not refused] += 1
        self.assertGreater(checked[True], 10)
        self.assertGreater(checked[False], 10)

    # @verifies REQ_INTEROP_002
    def test_a_role_with_an_empty_get_list_gets_only_the_entity_list(self):
        closed = client('closed', PORT_CLOSED)
        self.assertGreater(len(operations(docs(closed, 'admin', '/apps').json())), 10)
        self.assertEqual(operations(docs(closed, 'viewer', '/apps').json()), gets('/apps'))
        for path in ('/apps/a-temp', '/areas/plant', f'/apps/a-temp/data/{TEMPERATURE}'):
            self.assertEqual(closed.request('admin', 'GET', f'{path}/docs').status_code, 200)
            self.assertTrue(is_rbac_denied(closed.request('viewer', 'GET', f'{path}/docs')), path)


class TestMainDocs(unittest.TestCase):
    """The main document holds every operation the role can call somewhere, and no other."""

    # @verifies REQ_INTEROP_002
    def test_the_main_document_per_role(self):
        c = on()
        admin = operations(docs(c, 'admin', '/').json())
        self.assertIn(GRAPH_OPERATION, admin)
        for role, expected in (('viewer', VIEWER_MAIN), ('operator', OPERATOR_MAIN)):
            with self.subTest(role=role):
                self.assertLessEqual(expected, admin)
                self.assertEqual(operations(docs(c, role, '/').json()), expected)
        # The configurator is at its defaults: everything but the plugin route.
        configurator = operations(docs(c, 'configurator', '/').json())
        self.assertEqual(configurator, admin - {GRAPH_OPERATION})
        closed = client('closed', PORT_CLOSED)
        self.assertIn(GRAPH_OPERATION, operations(docs(closed, 'admin', '/').json()))
        self.assertEqual(operations(docs(closed, 'viewer', '/').json()), CLOSED_MAIN)

    # @verifies REQ_INTEROP_002
    def test_a_plugin_operation_is_absent_for_every_role_but_admin(self):
        c = on()
        self.assertIn(GRAPH_OPERATION, operations(docs(c, 'admin', '/').json()))
        for role in ('viewer', 'operator', 'configurator'):
            self.assertNotIn(GRAPH_OPERATION, operations(docs(c, role, '/').json()), role)
        flag = client('flag', PORT_FLAG)
        self.assertIn(GRAPH_OPERATION, operations(docs(flag, 'admin', '/').json()))
        for role in ('viewer', 'operator', 'configurator'):
            self.assertNotIn(GRAPH_OPERATION, operations(docs(flag, role, '/').json()), role)
        graph = c.request('admin', 'GET', '/functions/f-temp/x-medkit-graph')
        self.assertTrue(reached(graph), graph.status_code)
        for role in ('viewer', 'operator', 'configurator'):
            graph = c.request(role, 'GET', '/functions/f-temp/x-medkit-graph')
            self.assertTrue(is_rbac_denied(graph), role)

    # @verifies REQ_INTEROP_002
    def test_an_operation_the_role_was_let_through_on_is_in_its_document(self):
        """Every template a role passed on some address of the fixture is documented to it."""
        c = on()
        routes = c.route_list()
        bindings = (
            {'area_id': 'plant', 'component_id': 'shelf', 'app_id': 'a-temp',
             'function_id': 'f-temp',
             'subarea_id': 'line', 'subcomponent_id': 'shelf', 'data_id': TEMPERATURE,
             'config_id': 'min_temp', 'operation_id': 'calibrate', 'fault_code': 'NO_SUCH_FAULT'},
            {'area_id': 'yard', 'component_id': 'rack', 'app_id': 'a-calib',
             'function_id': 'f-temp',
             'subarea_id': 'cell', 'subcomponent_id': 'both', 'data_id': TEMPERATURE,
             'config_id': 'gain', 'operation_id': 'calibrate', 'fault_code': 'NO_SUCH_FAULT'},
            {'area_id': 'cell', 'component_id': 'both', 'app_id': 'bulk-03',
             'function_id': 'f-temp',
             'subarea_id': 'line', 'subcomponent_id': 'rack', 'data_id': TEMPERATURE,
             'config_id': 'min_temp', 'operation_id': 'calibrate', 'fault_code': 'NO_SUCH_FAULT'},
        )
        probe = 'rlprobe'
        targets = []
        for method, template in routes:
            if '{entity_path}' in template or is_stream(method, template):
                continue
            if method == 'GET':
                for b in bindings:
                    targets.append((method, template, fill_template(template, {**dict.fromkeys(
                        re.findall(r'{(\w+)}', template), probe), **b})))
            elif template == '/apps/{app_id}/operations/{operation_id}/executions':
                # The one write a role in this fixture holds, on an operation that does not exist.
                targets.append((method, template, f'/apps/a-calib/operations/{probe}/executions'))

        def answer(role, target):
            method, _, path = target
            return c.request(role, method, path)

        with concurrent.futures.ThreadPoolExecutor(max_workers=16) as pool:
            admin = list(pool.map(lambda t: answer('admin', t), targets))
        unreached = [f'{t[0]} {t[2]}: {r.status_code}' for t, r in zip(targets, admin)
                     if is_rbac_denied(r) or not reached(r)]
        self.assertEqual(unreached, [], 'admin must reach a handler on every address')
        for role, expected in (('viewer', VIEWER_MAIN), ('operator', OPERATOR_MAIN)):
            with concurrent.futures.ThreadPoolExecutor(max_workers=16) as pool:
                results = list(pool.map(lambda t: answer(role, t), targets))
            passed = {(t[0], t[1]) for t, r in zip(targets, results) if not is_rbac_denied(r)}
            document = operations(docs(c, role, '/').json())
            with self.subTest(role=role):
                self.assertLessEqual(passed, document)
                # Every operation of the document but the server routes passed on an address here.
                self.assertEqual(passed - SERVER_OPERATIONS,
                                 expected - SERVER_OPERATIONS - {('GET', '/{entity_path}/docs')})


class TestFlagOffAndAdmin(unittest.TestCase):
    """Flag off: every role gets admin's document. Flag on: admin gets the flag-off one."""

    PATHS = ('/', '/apps/a-temp', '/apps/a-temp/data', f'/apps/a-temp/data/{TEMPERATURE}',
             '/areas/plant', '/apps/bulk-03', '/apps/bulk-03/configurations')

    # @verifies REQ_INTEROP_002
    def test_every_role_gets_admins_bytes_with_the_flag_off(self):
        off = client('off', PORT_OFF)
        compared = 0
        for path in self.PATHS:
            admin = docs(off, 'admin', path)
            for role in ('viewer', 'operator', 'configurator'):
                response = off.request(role, 'GET', '/docs' if path == '/' else f'{path}/docs')
                if is_rbac_denied(response):
                    continue
                with self.subTest(role=role, path=path):
                    self.assertEqual(response.status_code, 200)
                    self.assertEqual(response.content, admin.content)
                compared += 1
        self.assertGreaterEqual(compared, len(self.PATHS) * 2)

    # @verifies REQ_INTEROP_002
    def test_admin_gets_the_flag_off_document(self):
        off, flagged = client('off', PORT_OFF), on()
        for path in self.PATHS:
            with self.subTest(path=path):
                self.assertEqual(without_server(docs(flagged, 'admin', path).json()),
                                 without_server(docs(off, 'admin', path).json()))


class TestDefaultListsUnderTheFlag(unittest.TestCase):
    """With the flag on, a role at its default lists loses what is above its level."""

    PATHS = ('/', '/apps/a-temp', '/apps/a-temp/data', '/functions/f-temp', '/areas/plant')

    # @verifies REQ_INTEROP_002
    def test_each_role_keeps_what_its_level_can_call(self):
        c = client('flag', PORT_FLAG)
        for path in self.PATHS:
            admin = docs(c, 'admin', path).json()
            for role in ('viewer', 'operator', 'configurator'):
                expected = within_level(admin, role)
                with self.subTest(role=role, path=path):
                    self.assertEqual(operations(docs(c, role, path).json()), expected)
        # Anchors that do not depend on reading the published roles.
        main = {role: operations(docs(c, role, '/').json()) for role in LEVELS}
        executions = ('POST', '/apps/{app_id}/operations/{operation_id}/executions')
        set_parameter = ('PUT', '/apps/{app_id}/configurations/{config_id}')
        self.assertTrue({executions, set_parameter, GRAPH_OPERATION} <= main['admin'])
        self.assertNotIn(executions, main['viewer'])
        self.assertIn(executions, main['operator'])
        self.assertNotIn(set_parameter, main['operator'])
        self.assertIn(set_parameter, main['configurator'])
        self.assertEqual(main['configurator'], main['admin'] - {GRAPH_OPERATION})
        # A path with no GET route stays where the role may call its PUT.
        start = ('PUT', '/apps/a-temp/status/start')
        app = {role: operations(docs(c, role, '/apps/a-temp').json()) for role in LEVELS}
        self.assertIn(start, app['admin'])
        self.assertIn(start, app['operator'])
        viewer_app = docs(c, 'viewer', '/apps/a-temp').json()['paths']
        self.assertNotIn('/apps/a-temp/status/start', viewer_app)
        graph = '/functions/f-temp/x-medkit-graph'
        self.assertIn(graph, docs(c, 'admin', '/functions/f-temp').json()['paths'])
        self.assertNotIn(graph, docs(c, 'configurator', '/functions/f-temp').json()['paths'])


class TestCacheKeepsRolesApart(unittest.TestCase):
    """Two roles never get each other's document, in either order and past the cache bound."""

    VIEWER_FIRST, OPERATOR_FIRST = ('viewer', 'operator'), ('operator', 'viewer')
    # (path, a path only the operator's document holds, order). The bulk apps are asked for
    # once each, so the first answer of the pair is the one the cache stores.
    PAIRS = (
        ('/', '/apps/{app_id}/operations/{operation_id}/executions', VIEWER_FIRST),
        ('/', '/apps/{app_id}/operations/{operation_id}/executions', OPERATOR_FIRST),
        ('/components/rack', '/components/rack/configurations', VIEWER_FIRST),
        ('/components/rack', '/components/rack/configurations', OPERATOR_FIRST),
        ('/apps/bulk-05', '/apps/bulk-05/data', VIEWER_FIRST),
        ('/apps/bulk-06', '/apps/bulk-06/data', OPERATOR_FIRST),
    )

    # @verifies REQ_INTEROP_002
    def test_role_pairs_in_both_orders_within_one_generation(self):
        c = on()
        for path, marker, order in self.PAIRS:
            self.assertIn(marker, docs(c, 'admin', path).json()['paths'])
            answers = within_one_generation(
                c, lambda path=path, order=order: [
                    (role, docs(c, role, path).json()['paths']) for role in order])
            for role, paths in answers:
                with self.subTest(path=path, order=order, role=role):
                    if role == 'viewer':
                        self.assertNotIn(marker, paths, "the viewer got the operator's document")
                    else:
                        self.assertIn(marker, paths, "the operator got the viewer's document")

    # @verifies REQ_INTEROP_002
    def test_past_the_cache_bound_every_answer_is_the_role_s_own(self):
        c = on()
        bound = docs_cache_bound()
        roles = ('viewer', 'operator', 'configurator')
        requests_made = [(role, f'/apps/{app}') for app in BULK for role in roles]
        self.assertGreater(len(set(requests_made)), bound)
        admin = docs(c, 'admin', '/apps/bulk-00').json()['paths']
        self.assertIn('/apps/bulk-00/data', admin)
        self.assertIn('/apps/bulk-00/locks', admin)

        def check(role, app, document):
            paths = set(document['paths'])
            if role == 'viewer':
                self.assertEqual(paths, {f'/apps/{app}', f'/apps/{app}/configurations',
                                         f'/apps/{app}/configurations/{{config_id}}'}, app)
            elif role == 'operator':
                self.assertIn(f'/apps/{app}/data', paths, f'{role} {app}')
                self.assertNotIn(f'/apps/{app}/locks', paths, f'{role} {app}')
            else:
                self.assertIn(f'/apps/{app}/locks', paths, f'{role} {app}')

        def ask(item):
            role, path = item
            return role, path, docs(c, role, path).json()

        # Interleaved one way, then the other, so each role follows each other role on a path.
        # Each burst is judged only when the entity cache generation held still across it.
        for order in (requests_made, list(reversed(requests_made))):
            with concurrent.futures.ThreadPoolExecutor(max_workers=12) as pool:
                answers = within_one_generation(
                    c, lambda order=order: list(pool.map(ask, order)))
            for role, path, document in answers:
                check(role, path.rsplit('/', 1)[1], document)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_on, gw_closed, gw_off, gw_flag):
        for proc in (gw_on, gw_closed, gw_off, gw_flag):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
