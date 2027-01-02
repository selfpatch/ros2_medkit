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

"""Show a role the entity lists, relation lists, capabilities and member fields it may read.

The flag is ``auth.hide_inaccessible``. One manifest carries a four-level area chain, a
component chain, a function that hosts two apps and forty-five more apps. The viewer is
granted one data item of one app, deep in the tree; the operator is granted a whole area and
a whole function on top of that; the configurator is left at its defaults. Admin's response
to the same request is the universe of every comparison, and a hidden element is always one
admin lists.
"""

import concurrent.futures
import os
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, API_BASE_PATH, get_test_port
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)
from ros2_medkit_test_utils.role_access import gateway_params, is_rbac_denied, RoleClient
from ros2_medkit_test_utils.role_fixtures import (
    TREE_APPS,
    TREE_AREAS,
    TREE_MANIFEST,
    TREE_NODES,
    write_manifest,
)

PORT_ON, PORT_CLOSED, PORT_OFF, PORT_WILD = (get_test_port(i) for i in range(4))

BULK_APPS = 45
# needy1 and needy2 each depend on a component that is declared nowhere.
NEEDY = ('  - id: needy1\n    name: "Needy one"\n    depends_on: [ghost1]\n'
         '  - id: needy2\n    name: "Needy two"\n    depends_on: [ghost2]\n')
MANIFEST = write_manifest(
    TREE_MANIFEST.replace('components:\n', 'components:\n' + NEEDY).replace(
        'functions:\n',
        ''.join(f'  - id: bulk-{i:02d}\n    name: "Bulk {i}"\n    is_located_on: loose\n'
                for i in range(BULK_APPS)) + 'functions:\n')
    + '  - id: f-mixed\n    name: "Mixed"\n    hosted_by: [a-temp, a-rpm]\n'
      '  - id: f-other\n    name: "Other"\n    hosted_by: [a-rpm]\n')

# The viewer reads one data item of a-temp, which sits on shelf < rack < cell < line < plant.
# The operator also reads the whole yard area and the whole f-mixed function, and writes nothing.
LISTS = {
    ('viewer', 'GET'): ['/apps/a-temp/data/powertrain/engine/temperature'],
    ('operator', 'GET'): ['/areas/yard', '/functions/f-mixed', '/components/needy1',
                          '/components/ghost1', '/components/needy2',
                          '/components/list_plugin_comp'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}
LISTS_CLOSED = {('viewer', 'GET'): ['']}
# `status` exists for apps and components only.
LISTS_WILD = {('viewer', 'GET'): ['/**/status']}

TYPES = ('areas', 'components', 'apps', 'functions')
RELATIONS = {
    'areas': ('subareas', 'components', 'contains'),
    'components': ('subcomponents', 'hosts', 'depends-on'),
    'apps': ('depends-on', 'belongs-to', 'is-located-on'),
    'functions': ('hosts',),
}
# Families no entry opens, so a whole-entity grant never lists them.
NOT_LANDED = {'bulk-data', 'cyclic-subscriptions', 'triggers', 'locks', 'scripts',
              'fault-triggers', 'x-medkit-graph'}


def _plugin_path():
    return os.path.join(get_package_prefix('ros2_medkit_integration_tests'), 'lib',
                        'ros2_medkit_integration_tests', 'liblist_test_plugin.so')


def _gateway(name, port, lists, flag):
    return create_gateway_node(
        port=port, name=f'hs_{name}',
        extra_params=gateway_params(
            lists, prefix=f'hs_{name}',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': MANIFEST,
                   'auth.hide_inaccessible': flag,
                   'plugins': ['list_test'], 'plugins.list_test.path': _plugin_path()}))


@pytest.mark.launch_test
def generate_test_description():
    gateways = {
        'gw_on': _gateway('on', PORT_ON, LISTS, True),
        'gw_closed': _gateway('closed', PORT_CLOSED, LISTS_CLOSED, True),
        'gw_off': _gateway('off', PORT_OFF, LISTS, False),
        'gw_wild': _gateway('wild', PORT_WILD, LISTS_WILD, True),
    }
    nodes = create_demo_nodes(TREE_NODES)
    return launch.LaunchDescription([
        *gateways.values(),
        *nodes, create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), gateways


_clients = {}


def client(name, port):
    if name not in _clients:
        c = RoleClient(port, prefix=f'hs_{name}')
        c.wait_for_discovery(required_apps=TREE_APPS, required_areas=TREE_AREAS,
                             min_apps=len(TREE_APPS) + BULK_APPS)
        _clients[name] = c
    return _clients[name]


def on():
    return client('on', PORT_ON)


def listed(response):
    """Return the (type, id) of every item of a list response, from its own href.

    An item whose href does not name an entity fails the call, so no item goes uncounted.
    """
    assert response.status_code == 200, f'{response.url}: {response.status_code}'
    found = []
    for item in response.json().get('items', []):
        href = item.get('href', '')
        parts = href[len(API_BASE_PATH):].strip('/').split('/') \
            if href.startswith(API_BASE_PATH) else []
        assert len(parts) == 2 and parts[0] in TYPES and parts[1] == item.get('id'), (
            f'{response.url}: item without an entity href: {item}')
        found.append((parts[0], parts[1]))
    return found


def ids(response):
    return {entity_id for _, entity_id in listed(response)}


def rel(href):
    assert href.startswith(API_BASE_PATH), href
    return href[len(API_BASE_PATH):]


def capability_names(body):
    return {c['name'] for c in body.get('capabilities', [])}


def admin_lists(c):
    """Every entity and relation list admin can read, as ``{path: [(type, id), ...]}``."""
    lists = {}
    frontier = []
    for entity_type in TYPES:
        lists[f'/{entity_type}'] = listed(c.request('admin', 'GET', f'/{entity_type}'))
        frontier += lists[f'/{entity_type}']
    seen = set()
    while frontier:
        entity = frontier.pop()
        if entity in seen:
            continue
        seen.add(entity)
        for relation in RELATIONS[entity[0]]:
            path = f'/{entity[0]}/{entity[1]}/{relation}'
            response = c.request('admin', 'GET', path)
            if response.status_code == 404:  # a declared target that is not in the cache
                continue
            lists[path] = listed(response)
            frontier += lists[path]
    return lists


class TestEntityLists(unittest.TestCase):

    def setUp(self):
        self.c = on()

    def read(self, role, path):
        return ids(self.c.request(role, 'GET', path))

    def test_the_viewer_sees_the_way_to_its_grant_and_nothing_else(self):
        admin = {t: self.read('admin', f'/{t}') for t in TYPES}
        self.assertIn('yard', admin['areas'])
        self.assertIn('a-calib', admin['apps'])
        self.assertGreaterEqual(len(admin['apps']), len(TREE_APPS) + BULK_APPS)
        self.assertEqual(self.read('viewer', '/areas'), {'plant'})
        self.assertEqual(self.read('viewer', '/components'), {'rack'})
        self.assertEqual(self.read('viewer', '/apps'), {'a-temp'})
        self.assertEqual(self.read('viewer', '/functions'), set())

    def test_the_operator_sees_what_it_is_granted_and_the_way_to_it(self):
        for entity_type in TYPES:
            self.assertGreater(len(self.read('admin', f'/{entity_type}')), 1, entity_type)
        self.assertEqual(self.read('operator', '/areas'), {'plant', 'yard', 'list_plugin_area'})
        self.assertEqual(self.read('operator', '/components'),
                         {'rack', 'needy1', 'needy2', 'list_plugin_comp'})
        self.assertEqual(self.read('operator', '/apps'),
                         {'a-temp', 'a-calib', 'plugin_ids', 'plugin_noid'})
        self.assertEqual(self.read('operator', '/functions'), {'f-mixed'})

    def test_a_role_at_its_defaults_gets_admins_response_byte_for_byte(self):
        """Compare the raw bytes of the body, not the parsed JSON."""
        paths = [f'/{t}' for t in TYPES] + [
            '/areas/plant', '/components/rack', '/apps/a-temp', '/functions/f-mixed',
            '/areas/yard/contains', '/components/rack/subcomponents', '/functions/f-mixed/hosts']
        for path in paths:
            with self.subTest(path=path):
                admin = self.c.request('admin', 'GET', path)
                self.assertEqual(admin.status_code, 200)
                configurator = self.c.request('configurator', 'GET', path)
                self.assertEqual(configurator.status_code, 200)
                self.assertEqual(configurator.content, admin.content)

    def test_a_role_with_an_empty_get_list_sees_empty_lists_and_no_entity(self):
        closed = client('closed', PORT_CLOSED)
        for entity_type in TYPES:
            self.assertGreater(len(ids(closed.request('admin', 'GET', f'/{entity_type}'))), 0)
            response = closed.request('viewer', 'GET', f'/{entity_type}')
            self.assertEqual(response.status_code, 200)
            self.assertEqual(response.json()['items'], [])
        for path in ('/areas/plant', '/components/rack', '/apps/a-temp', '/functions/f-temp',
                     '/areas/plant/subareas', '/components/rack/subcomponents'):
            self.assertEqual(closed.request('admin', 'GET', path).status_code, 200)
            self.assertTrue(is_rbac_denied(closed.request('viewer', 'GET', path)), path)

    def test_an_entity_the_role_does_not_see_is_refused_on_its_detail(self):
        for role, path in (('viewer', '/areas/yard'), ('viewer', '/apps/a-calib'),
                           ('viewer', '/functions/f-mixed'), ('viewer', '/components/both'),
                           ('operator', '/apps/a-rpm'), ('operator', '/functions/f-other'),
                           ('operator', '/components/loose')):
            with self.subTest(role=role, path=path):
                self.assertEqual(self.c.request('admin', 'GET', path).status_code, 200)
                self.assertTrue(is_rbac_denied(self.c.request(role, 'GET', path)))
        for role, path in (('viewer', '/areas/plant'), ('viewer', '/components/shelf'),
                           ('viewer', '/apps/a-temp'), ('operator', '/areas/yard'),
                           ('operator', '/components/both'), ('operator', '/apps/a-calib'),
                           ('operator', '/functions/f-mixed')):
            with self.subTest(role=role, path=path):
                self.assertEqual(self.c.request(role, 'GET', path).status_code, 200)


class TestRelationLists(unittest.TestCase):

    def setUp(self):
        self.c = on()

    def read(self, role, path):
        return ids(self.c.request(role, 'GET', path))

    def test_the_relation_that_leads_to_a_visible_entity_holds_only_visible_ones(self):
        cases = (
            ('viewer', '/components/rack/subcomponents', {'shelf', 'both'}, {'shelf'}),
            ('viewer', '/components/shelf/hosts', {'a-temp', 'a-mon'}, {'a-temp'}),
            ('viewer', '/areas/plant/subareas', {'line'}, {'line'}),
            ('viewer', '/areas/cell/components', {'rack'}, {'rack'}),
            ('viewer', '/areas/plant/contains', {'rack'}, {'rack'}),
            ('operator', '/components/rack/subcomponents', {'shelf', 'both'}, {'shelf', 'both'}),
            ('operator', '/components/both/hosts', {'a-calib'}, {'a-calib'}),
            ('operator', '/areas/yard/components', {'both'}, {'both'}),
            ('operator', '/functions/f-mixed/hosts', {'a-temp', 'a-rpm'}, {'a-temp'}),
            ('operator', '/components/shelf/hosts', {'a-temp', 'a-mon'}, {'a-temp'}),
        )
        hidden = shown = 0
        for role, path, admin, expected in cases:
            with self.subTest(role=role, path=path):
                self.assertEqual(self.read('admin', path), admin)
                self.assertEqual(self.read(role, path), expected)
            hidden += len(admin - expected)
            shown += len(expected)
        self.assertGreater(hidden, 0)
        self.assertGreater(shown, 0)

    def test_any_other_relation_list_of_a_visible_entity_stays_refused(self):
        for role, path in (
                ('viewer', '/apps/a-temp/depends-on'), ('viewer', '/apps/a-temp/is-located-on'),
                ('viewer', '/apps/a-temp/belongs-to'), ('viewer', '/components/rack/hosts'),
                ('viewer', '/components/shelf/depends-on'), ('viewer', '/areas/plant/components'),
                ('viewer', '/areas/yard/components'), ('operator', '/components/rack/hosts'),
                ('operator', '/components/shelf/depends-on')):
            with self.subTest(role=role, path=path):
                self.assertEqual(self.c.request('admin', 'GET', path).status_code, 200)
                self.assertTrue(is_rbac_denied(self.c.request(role, 'GET', path)))

    def test_a_relation_list_of_an_entity_the_role_does_not_see_is_refused(self):
        for path in ('/components/both/hosts', '/areas/yard/contains', '/functions/f-other/hosts'):
            self.assertEqual(self.c.request('admin', 'GET', path).status_code, 200)
            self.assertTrue(is_rbac_denied(self.c.request('viewer', 'GET', path)), path)


class TestCapabilitiesAndMembers(unittest.TestCase):

    def setUp(self):
        self.c = on()

    def body(self, role, path):
        response = self.c.request(role, 'GET', path)
        self.assertEqual(response.status_code, 200, f'{role} {path}')
        return response.json()

    def test_a_container_lists_only_the_collections_and_relations_the_role_can_open(self):
        for role, path, expected in (
                ('viewer', '/apps/a-temp', {'data'}),
                ('viewer', '/components/rack', {'subcomponents'}),
                ('viewer', '/components/shelf', {'hosts'}),
                ('viewer', '/areas/plant', {'subareas', 'contains'}),
                ('operator', '/components/rack', {'subcomponents'}),
        ):
            with self.subTest(role=role, path=path):
                admin = self.body('admin', path)
                self.assertGreater(len(capability_names(admin) - expected), 0)
                self.assertTrue(expected <= capability_names(admin))
                body = self.body(role, path)
                self.assertEqual(capability_names(body), expected)
                for cap in body['capabilities']:
                    self.assertEqual(cap['href'], f'{API_BASE_PATH}{path}/{cap["name"]}')

    def test_both_copies_of_the_capabilities_agree(self):
        for role, paths in (('viewer', ('/components/rack', '/components/shelf')),
                            ('operator', ('/components/rack', '/components/shelf',
                                          '/components/both')),
                            ('configurator', ('/components/rack', '/components/both')),
                            ('admin', ('/components/rack', '/components/both'))):
            for path in paths:
                body = self.body(role, path)
                with self.subTest(role=role, path=path):
                    self.assertTrue(body['capabilities'])
                    self.assertEqual(body['capabilities'], body['x-medkit']['capabilities'])

    def test_the_uri_fields_keep_their_place(self):
        admin = self.body('admin', '/components/rack')
        body = self.body('viewer', '/components/rack')
        for key in ('status', 'data', 'operations', 'configurations', 'faults', 'subcomponents',
                    'hosts', 'logs'):
            self.assertEqual(body[key], admin[key], key)
        area = self.body('operator', '/areas/yard')
        for key in ('subareas', 'components', 'contains', 'data', 'operations', 'faults'):
            self.assertIn(key, area)

    def test_a_whole_entity_grant_lists_its_landed_families_only(self):
        for path in ('/areas/yard', '/components/both', '/functions/f-mixed'):
            with self.subTest(path=path):
                admin = capability_names(self.body('admin', path))
                self.assertIn('data', admin)
                self.assertTrue(admin & {'bulk-data', 'triggers'})
                self.assertEqual(capability_names(self.body('operator', path)), admin - NOT_LANDED)

    def test_a_role_at_its_defaults_keeps_every_capability(self):
        for path in ('/areas/yard', '/components/both', '/apps/a-calib', '/functions/f-mixed'):
            self.assertEqual(capability_names(self.body('configurator', path)),
                             capability_names(self.body('admin', path)), path)

    def test_a_member_field_names_only_members_the_role_sees(self):
        path = '/functions/f-mixed'
        self.assertEqual(set(self.body('admin', path)['x-medkit']['hosts']), {'a-temp', 'a-rpm'})
        self.assertEqual(self.body('operator', path)['x-medkit']['hosts'], ['a-temp'])
        self.assertEqual(self.body('configurator', path)['x-medkit']['hosts'],
                         self.body('admin', path)['x-medkit']['hosts'])
        self.assertTrue(is_rbac_denied(self.c.request('viewer', 'GET', path)))


class TestAdvertisedCapabilitiesAreReadable(unittest.TestCase):
    """Every capability href a role is shown answers anything but an RBAC refusal."""

    def check(self, role):
        c = on()
        entities = {e for members in admin_lists(c).values() for e in members}
        self.assertGreater(len(entities), 60)

        def hrefs(entity):
            response = c.request(role, 'GET', f'/{entity[0]}/{entity[1]}')
            if is_rbac_denied(response):
                return entity, []
            body = response.json()
            found = [cap['href'] for cap in body.get('capabilities', [])]
            found += [cap['href'] for cap in body.get('x-medkit', {}).get('capabilities', [])]
            return entity, found

        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            advertised = dict(pool.map(hrefs, sorted(entities)))
            followed = sorted({h for found in advertised.values() for h in found})
            answers = dict(pool.map(lambda h: (h, c.request(role, 'GET', rel(h))), followed))
        for href, response in answers.items():
            with self.subTest(role=role, href=href):
                self.assertFalse(is_rbac_denied(response), href)
        return len(followed)

    def test_viewer(self):
        self.assertGreater(self.check('viewer'), 0)

    def test_operator(self):
        self.assertGreater(self.check('operator'), 10)

    def test_configurator_at_its_defaults(self):
        self.assertGreater(self.check('configurator'), 100)


class TestMissingMembers(unittest.TestCase):
    """A declared dependency that is not in the cache is listed when its address is not refused."""

    def test_a_missing_target_follows_the_policy_on_its_own_address(self):
        c = on()
        for path, ghost in (('/components/needy1/depends-on', 'ghost1'),
                            ('/components/needy2/depends-on', 'ghost2')):
            self.assertEqual(ids(c.request('admin', 'GET', path)), {ghost})
            self.assertEqual(c.request('admin', 'GET', f'/components/{ghost}').status_code, 404)
        granted = c.request('operator', 'GET', '/components/ghost1')
        self.assertEqual(granted.status_code, 404)
        self.assertFalse(is_rbac_denied(granted))
        self.assertTrue(is_rbac_denied(c.request('operator', 'GET', '/components/ghost2')))
        self.assertEqual(ids(c.request('operator', 'GET', '/components/needy1/depends-on')),
                         {'ghost1'})
        self.assertEqual(ids(c.request('operator', 'GET', '/components/needy2/depends-on')),
                         set())


class TestWildcardFamily(unittest.TestCase):
    """A ``/**/status`` entry reaches the types that have a status route, and no other."""

    def test_a_function_is_not_made_visible_by_a_family_it_has_no_route_for(self):
        c = client('wild', PORT_WILD)
        self.assertEqual(c.request('admin', 'GET', '/functions/f-temp').status_code, 200)
        self.assertEqual(c.request('admin', 'GET', '/apps/a-temp/status').status_code, 200)
        self.assertIn('f-temp', ids(c.request('admin', 'GET', '/functions')))
        self.assertEqual(ids(c.request('viewer', 'GET', '/functions')), set())
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/functions/f-temp')))
        apps = ids(c.request('viewer', 'GET', '/apps'))
        self.assertIn('a-temp', apps)
        self.assertEqual(c.request('viewer', 'GET', '/apps/a-temp').status_code, 200)
        self.assertEqual(c.request('viewer', 'GET', '/apps/a-temp/status').status_code, 200)
        self.assertIn('plant', ids(c.request('viewer', 'GET', '/areas')))


class TestListedIffAllowed(unittest.TestCase):
    """Every element of every list: listed if and only if its own address is not refused."""

    def check(self, role):
        c = on()
        universe = admin_lists(c)
        self.assertGreater(len(universe), 100)
        element_cache = {}

        def allowed(entity):
            if entity not in element_cache:
                response = c.request(role, 'GET', f'/{entity[0]}/{entity[1]}')
                element_cache[entity] = not is_rbac_denied(response)
            return element_cache[entity]

        def read(path):
            return path, c.request(role, 'GET', path)

        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            answers = dict(pool.map(read, universe))
            elements = {e for members in universe.values() for e in members}
            list(pool.map(allowed, sorted(elements)))
        counts = {'listed': 0, 'hidden': 0, 'refused_lists': 0}
        for path, members in universe.items():
            response = answers[path]
            if is_rbac_denied(response):
                counts['refused_lists'] += 1
                continue
            shown = set(listed(response))
            self.assertLessEqual(shown, set(members), path)
            for entity in members:
                with self.subTest(role=role, path=path, element=entity):
                    self.assertEqual(entity in shown, allowed(entity))
                counts['listed' if entity in shown else 'hidden'] += 1
        self.assertGreater(counts['listed'], 0)
        return counts

    def test_viewer(self):
        counts = self.check('viewer')
        self.assertGreater(counts['hidden'], BULK_APPS)
        self.assertGreater(counts['refused_lists'], 0)

    def test_operator(self):
        counts = self.check('operator')
        self.assertGreater(counts['hidden'], BULK_APPS)
        self.assertGreater(counts['refused_lists'], 0)

    def test_configurator_at_its_defaults_hides_nothing(self):
        counts = self.check('configurator')
        self.assertEqual(counts['hidden'], 0)
        self.assertEqual(counts['refused_lists'], 0)


class TestWalk(unittest.TestCase):

    def test_a_viewer_reaches_the_app_with_its_grant_following_only_links(self):
        c = on()

        def get(href):
            response = c.request('viewer', 'GET', rel(href))
            self.assertEqual(response.status_code, 200, href)
            return response.json()

        def follow(items, wanted):
            matches = [i for i in items['items'] if i['id'] == wanted]
            self.assertEqual(len(matches), 1, f'{wanted} not on the list')
            return get(matches[0]['href'])

        plant = follow(get(f'{API_BASE_PATH}/areas'), 'plant')
        line = follow(get(plant['subareas']), 'line')
        cell = follow(get(line['subareas']), 'cell')
        rack = follow(get(cell['components']), 'rack')
        shelf = follow(get(rack['subcomponents']), 'shelf')
        self.assertEqual(ids(c.request('admin', 'GET', rel(shelf['hosts']))), {'a-temp', 'a-mon'})
        hosts = get(shelf['hosts'])
        self.assertEqual({i['id'] for i in hosts['items']}, {'a-temp'})
        app = follow(hosts, 'a-temp')
        self.assertEqual(app['id'], 'a-temp')
        self.assertEqual(capability_names(app), {'data'})
        data = get(next(cap['href'] for cap in app['capabilities'] if cap['name'] == 'data'))
        self.assertEqual([i['id'].strip('/') for i in data['items']],
                         ['powertrain/engine/temperature'])
        item = c.request('viewer', 'GET', f'/apps/a-temp/data/{data["items"][0]["id"].strip("/")}')
        self.assertEqual(item.status_code, 200)


def declared(body):
    """Drop the gateway nodes, named after themselves, and put the items in ID order.

    Each gateway discovers the nodes on its own, so the order can differ.
    """
    if 'items' not in body:
        return body
    body = dict(body)
    body['items'] = sorted((i for i in body['items'] if not i['id'].startswith('hs_')),
                           key=lambda i: i['id'])
    return body


class TestFlagOff(unittest.TestCase):
    """With the flag off the lists decide as before: nothing is shown on the way."""

    def test_the_viewer_is_refused_the_lists_and_the_containers(self):
        c = client('off', PORT_OFF)
        for path in ('/areas', '/components', '/apps', '/functions', '/areas/plant',
                     '/components/rack', '/apps/a-temp', '/components/rack/subcomponents'):
            with self.subTest(path=path):
                self.assertEqual(c.request('admin', 'GET', path).status_code, 200)
                self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', path)))

    def test_admin_and_the_defaults_answer_as_the_flag_on_gateway_does(self):
        off, flagged = client('off', PORT_OFF), on()
        for path in ('/areas', '/components', '/apps', '/functions', '/components/rack',
                     '/functions/f-mixed', '/apps/a-calib'):
            with self.subTest(path=path):
                for role in ('admin', 'configurator'):
                    a, b = off.request(role, 'GET', path), flagged.request(role, 'GET', path)
                    self.assertEqual(a.status_code, 200)
                    self.assertEqual(declared(a.json()), declared(b.json()))


class TestPluginEntity(unittest.TestCase):
    """A plugin-owned entity follows the same view as a native one."""

    def setUp(self):
        self.c = on()

    def test_detail_capabilities_and_relations_of_a_granted_plugin_entity(self):
        c = self.c
        for path in ('/components/list_plugin_comp', '/apps/plugin_ids'):
            self.assertEqual(c.request('admin', 'GET', path).status_code, 200, path)
        admin = c.request('admin', 'GET', '/apps/plugin_ids').json()
        operator = c.request('operator', 'GET', '/apps/plugin_ids')
        self.assertEqual(operator.status_code, 200, operator.text)
        self.assertEqual(capability_names(operator.json()), capability_names(admin) - NOT_LANDED)
        self.assertIn('data', capability_names(operator.json()))
        for cap in operator.json()['capabilities']:
            self.assertFalse(is_rbac_denied(c.request('operator', 'GET', rel(cap['href']))),
                             cap['href'])
        self.assertEqual(ids(c.request('operator', 'GET', '/components/list_plugin_comp/hosts')),
                         {'plugin_ids', 'plugin_noid'})
        self.assertIn('plugin_ids', ids(c.request('operator', 'GET', '/apps')))

    def test_a_plugin_entity_the_role_is_not_granted_is_hidden(self):
        c = self.c
        self.assertIn('plugin_ids', ids(c.request('admin', 'GET', '/apps')))
        self.assertNotIn('plugin_ids', ids(c.request('viewer', 'GET', '/apps')))
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/apps/plugin_ids')))
        self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/components/list_plugin_comp')))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_on, gw_closed, gw_off, gw_wild):
        for proc in (gw_on, gw_closed, gw_off, gw_wild):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
