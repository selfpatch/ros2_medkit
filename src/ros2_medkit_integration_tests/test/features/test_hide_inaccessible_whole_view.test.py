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

"""No response a role can reach names anything outside its view.

The flag is ``auth.hide_inaccessible``. A front gateway with a plugin and a peer serves a
tree whose entity names are six-character tokens that no other name and no text of the
gateway contains. For each narrowed role every registered route is sent on every
address built from admin's entity lists and a table of resource IDs, and every
``<address>/docs`` the role was let through on is read too. Each answer the role gets is
searched, field by field, for the names written below as outside its view, and for every
resource ID of the infrastructure apps (the gateways and the fault manager) but the few
gateway parameter names its own descriptions quote. Admin's answers must hold each of
those names, so a search that finds nothing has something to find. Every entity and
resource ID admin's lists hold is in the role's view, holds a searched name or is one of
those quoted parameter names.

Not searched, as the view leaves them unchanged: ``GET /``, ``/health`` and
``/version-info``, the items of the global ``/faults`` and the global fault details
under it, the reference fields ``depends-on``, ``is-located-on``, ``x-medkit.dependsOn``
and ``reporting_sources``, and the lifecycle action links of a ``status`` answer. In a
granted aggregated collection the member that owns a shown item may be named in the
item ``id`` and in the provenance fields. A hidden name the request itself carries is a
finding unless the same request with that name replaced by an unknown token gets the
same answer with the token in its place. Stream routes are not read: the global fault
stream is exempt and every other stream belongs to a family closed to both roles.
"""

import concurrent.futures
import itertools
import os
import re
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_fault_manager_node, create_gateway_node
from ros2_medkit_test_utils.launch_helpers import LIDAR_FAULTY_PARAMS
from ros2_medkit_test_utils.role_access import (
    fill_template,
    gateway_params,
    is_rbac_denied,
    is_stream,
    RoleClient,
)
from ros2_medkit_test_utils.role_fixtures import wait_for_data, write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT_F, PORT_Q = get_test_port(0), get_test_port(1)
PEER_DOMAIN = str(get_test_domain_id(1))

FRONT_MANIFEST = write_manifest("""\
manifest_version: "1.0"
metadata:
  name: "wv-front"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
  inherit_runtime_resources: true
areas:
  - id: zkar01
    name: "Top"
    subareas:
      - id: zkar02
        name: "Sub"
  - id: zkar03
    name: "Other"
components:
  - id: zkco01
    name: "First"
    area: zkar02
  - id: zkco02
    name: "Below the first"
    parent_component_id: zkco01
  - id: zkco03
    name: "Other"
    area: zkar03
apps:
  - id: zkap01
    name: "Probe one"
    is_located_on: zkco01
    ros_binding: {node_name: role_probe, namespace: /zkap01}
  - id: zkap02
    name: "Probe two"
    is_located_on: zkco01
    ros_binding: {node_name: role_probe, namespace: /zkap02}
  - id: zkap03
    name: "Probe three"
    is_located_on: zkco02
    ros_binding: {node_name: role_probe, namespace: /zkap03}
  - id: zkap04
    name: "Probe four"
    is_located_on: zkco03
    ros_binding: {node_name: role_probe, namespace: /zkap04}
  - id: zkap05
    name: "Lidar"
    is_located_on: zkco03
    ros_binding: {node_name: lidar_sensor, namespace: /zkap05}
functions:
  - id: zkfn01
    name: "Function one"
    hosted_by: [zkap01, zkap02]
  - id: zkfn02
    name: "Function two"
    hosted_by: [zkap04]
""")

PEER_MANIFEST = write_manifest("""\
manifest_version: "1.0"
metadata:
  name: "wv-peer"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
  inherit_runtime_resources: true
components:
  - id: zkpc01
    name: "Peer component"
apps:
  - id: zkpa01
    name: "Peer probe one"
    is_located_on: zkpc01
    ros_binding: {node_name: role_probe, namespace: /zkpa01}
  - id: zkpa02
    name: "Peer probe two"
    is_located_on: zkpc01
    ros_binding: {node_name: role_probe, namespace: /zkpa02}
""")

# The viewer reads single resources: of one app, of an aggregating component (one of them
# owned by a member it does not see), of a function, of a plugin app and of a peer app, and
# the global fault list. The operator reads one whole area and one whole function. The
# configurator inherits both, reads one whole app the operator also sees and clears its faults.
LISTS = {
    ('viewer', 'GET'): [
        '/apps/zkap01/data/zkap01/battery',
        '/apps/zkap01/configurations/gain.p',
        '/apps/zkap01/operations/probe_ping',
        '/components/zkco01/configurations/zkap01:gain.p',
        '/components/zkco01/data/zktp02',
        '/functions/zkfn01/data/zkap01/battery',
        '/apps/plugin_ids/data/alpha',
        '/apps/zkpa01/data/zkpa01/battery',
        '/faults',
    ],
    ('operator', 'GET'): ['/areas/zkar01', '/functions/zkfn01'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
    ('configurator', 'GET'): ['/apps/zkap01'],
    ('configurator', 'POST'): [''],
    ('configurator', 'PUT'): [''],
    ('configurator', 'DELETE'): ['/apps/zkap01/faults/*'],
}

# The resources of a role_probe app and of the lidar, as admin lists them.
# rclcpp on Humble has no type description service.
ROS_PARAMS = {'use_sim_time'} | (
    set() if os.environ.get('ROS_DISTRO') == 'humble' else {'start_type_description_service'}) | {
    f'qos_overrides./parameter_events.publisher.{q}'
    for q in ('depth', 'durability', 'history', 'reliability')}
ROS_TOPICS = {'parameter_events', 'rosout'}
PROBE_PARAMS = {'gain+(p)', 'gain.p', 'gainXp', 'param_count'} | ROS_PARAMS
PROBE_SERVICES = {'probe_declare', 'probe_exit', 'probe_param_calls', 'probe_ping'}
LIDAR_NAMES = {'angular_resolution', 'max_range', 'min_range', 'scan_frequency', 'calibrate'}
RESOURCE_NAMES_OF_ZKAP01 = {
    'cell/voltage', 'data/faults/operations', 'peer_gateway__probe', 'gainXp', 'gain+(p)',
    'param_count', 'probe_exit', 'probe_declare', 'probe_param_calls', 'ns_a/executions',
    'ns_b/executions', 'ns_c/executions', 'ns_d/executions'}
# zkap02 publishes its battery as /zktp02: the ID of the topic does not carry its owner's name.
BATTERY = {'zkap02': 'zktp02'}


def probe_ids(app):
    """Every ID admin lists for the role_probe app ``app``, on the app and on a grouping."""
    topics = {BATTERY.get(app, f'{app}/battery')} | {
        f'{app}/{t}' for t in ('battery/cell/voltage', 'data/faults/operations',
                               'peer_gateway__probe')}
    operations = PROBE_SERVICES | {f'{app}/ns_a/executions', f'{app}/ns_b/executions',
                                   f'{app}/ns_c/executions/run42', f'{app}/ns_d/executions/run42'}
    return (topics | operations | PROBE_PARAMS | ROS_TOPICS
            | {f'{app}:{n}' for n in operations | PROBE_PARAMS})


# Apps outside both views whose resources the gateway declares: the two gateways and the fault
# manager. Every ID admin lists on them is outside both views (see infrastructure_ids).
INFRASTRUCTURE_APPS = ('zkgw01', 'zkgw02', 'fault_manager')
# Gateway parameters whose names its route and schema descriptions quote. There they are
# text, so a substring search cannot tell them from a leak; they are not searched.
IN_GATEWAY_TEXT = {'auth.enabled', 'auth.require_auth_for', 'auth.public_routes',
                   'locking.default_max_expiration', 'plugins'}

# What each role sees, and what must appear in none of its answers.
VISIBLE = {
    'viewer': {'zkar01', 'zkar02', 'zkco01', 'zkap01', 'zkfn01', 'zkpc01', 'zkpa01',
               'list_plugin_area', 'list_plugin_comp', 'plugin_ids', 'zkap01/battery', 'gain.p',
               'zkap01:gain.p', 'probe_ping', 'alpha', 'zkpa01/battery', 'zktp02'},
    'operator': {'zkar01', 'zkar02', 'zkco01', 'zkco02', 'zkap01', 'zkap02', 'zkap03', 'zkfn01',
                 'zkpc01', 'zkpa01', 'list_plugin_area', 'list_plugin_comp', 'plugin_ids',
                 'alpha', 'zkpa01/battery'}
    | probe_ids('zkap01') | probe_ids('zkap02') | probe_ids('zkap03'),
}
FORBIDDEN = {
    'viewer': {'zkar03', 'zkco02', 'zkco03', 'zkap02', 'zkap03', 'zkap04', 'zkap05', 'zkfn02',
               'zkpa02', 'zkgw01', 'zkgw02', 'fault_manager', 'plugin_noid', 'LIDAR_', 'beta',
               'gamma', 'zkap01:probe_ping', 'zkpa01:gain.p', 'zkpa01:probe_ping'}
    | RESOURCE_NAMES_OF_ZKAP01 | ROS_PARAMS | ROS_TOPICS | LIDAR_NAMES,
    'operator': {'zkar03', 'zkco03', 'zkap04', 'zkap05', 'zkfn02', 'zkpa02', 'zkgw01',
                 'zkgw02', 'fault_manager', 'plugin_noid', 'LIDAR_', 'beta', 'gamma'}
    | LIDAR_NAMES | {n for n in probe_ids('zkpa01') if 'zkpa01' in n} - {'zkpa01/battery'},
}
VISIBLE['configurator'] = VISIBLE['viewer'] | VISIBLE['operator']
FORBIDDEN['configurator'] = FORBIDDEN['operator'] - VISIBLE['configurator']
# A granted aggregated collection names the member that owns a shown item: (path prefix, names).
OWNERS_SHOWN = {
    'viewer': (('/components/zkco01/data', {'zkap02'}),),
    'operator': (),
    'configurator': (),
}

# Resource IDs the sweep puts in each resource position; entity positions take every entity.
RESOURCE_VALUES = {
    'data_id': ['zkap01/battery', 'zkap01/battery/cell/voltage', 'zktp02',
                'zkpa01/battery', 'zkpa02/battery', 'alpha', 'gamma'],
    'config_id': ['gain.p', 'gainXp', 'zkap01:gain.p', 'zkap02:gain.p', 'param_count'],
    'operation_id': ['probe_ping', 'probe_exit', 'zkap01:probe_ping'],
    'fault_code': ['LIDAR_RANGE_INVALID', 'LIDAR_FREQ_UNSUPPORTED'],
}
# The writes each role is let through on. zkap01 holds none of these faults, so nothing is cleared.
WRITES = {
    'viewer': set(),
    'operator': set(),
    'configurator': {f'DELETE /apps/zkap01/faults/{code}'
                     for code in RESOURCE_VALUES['fault_code']},
}
ENTITY_POSITIONS = {'area_id': 'areas', 'subarea_id': 'areas', 'component_id': 'components',
                    'subcomponent_id': 'components', 'app_id': 'apps', 'function_id': 'functions'}
NOT_SEARCHED = {'/', '/health', '/version-info'}
# A token no name and no text of the gateway contains, for the echo control.
CONTROL = 'zkqq99'
# Wire fields left as they are: references anywhere, lifecycle links of a status answer.
REFERENCE_FIELDS = {('depends-on',), ('is-located-on',), ('x-medkit', 'dependsOn'),
                    ('reporting_sources',)}
LIFECYCLE_LINKS = {'start', 'restart', 'force-restart', 'shutdown', 'force-shutdown'}
# Fields of an aggregated collection that may name the owner of a shown item; '#' is an index.
PROVENANCE_FIELDS = {
    ('items', '#', 'id'), ('items', '#', 'x-medkit', 'source'),
    ('items', '#', 'x-medkit', 'member_ids', '#'),
    ('x-medkit', 'parameters', '#', 'x-medkit', 'source'),
    ('x-medkit', 'source_ids', '#'), ('x-medkit', 'queried_nodes', '#'),
    ('x-medkit', 'unavailable_nodes', '#'), ('x-medkit', 'failed_nodes', '#'),
    ('x-medkit', 'aggregation_sources', '#'),
    ('id',), ('x-medkit', 'source_app'),
}
TYPES = ('areas', 'components', 'apps', 'functions')
COLLECTIONS = {'data': 'id', 'operations': 'id', 'configurations': 'id', 'faults': 'fault_code'}


def _plugin_path():
    return os.path.join(get_package_prefix('ros2_medkit_integration_tests'), 'lib',
                        'ros2_medkit_integration_tests', 'liblist_test_plugin.so')


def _probe(namespace, env=None):
    app = namespace.strip('/')
    remap = [('battery', f'/{BATTERY[app]}')] if app in BATTERY else []
    return launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='role_probe', namespace=namespace, output='screen', additional_env=env or {},
        remappings=remap)


@pytest.mark.launch_test
def generate_test_description():
    peer_env = {'ROS_DOMAIN_ID': PEER_DOMAIN}
    front = create_gateway_node(
        port=PORT_F, name='zkgw01',
        extra_params=gateway_params(
            LISTS, prefix='wv',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': FRONT_MANIFEST,
                   'auth.hide_inaccessible': True,
                   'plugins': ['list_test'], 'plugins.list_test.path': _plugin_path(),
                   'aggregation.enabled': True,
                   'aggregation.timeout_ms': 5000,
                   'aggregation.announce': False,
                   'aggregation.discover': False,
                   'aggregation.peer_urls': [f'http://127.0.0.1:{PORT_Q}'],
                   'aggregation.peer_names': ['zkpeer']}))
    peer = create_gateway_node(
        name='zkgw02', port=PORT_Q, extra_env=peer_env,
        extra_params={'discovery.mode': 'hybrid', 'discovery.manifest_path': PEER_MANIFEST})
    lidar = launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_lidar_sensor',
        name='lidar_sensor', namespace='/zkap05', output='screen',
        parameters=[LIDAR_FAULTY_PARAMS])
    nodes = [_probe(f'/zkap0{i}') for i in range(1, 5)] + [lidar, create_fault_manager_node()]
    nodes += [_probe('/zkpa01', peer_env), _probe('/zkpa02', peer_env)]
    return launch.LaunchDescription([
        front, peer,
        *nodes,
        launch_testing.actions.ReadyToTest(),
    ]), {'gw_front': front, 'gw_peer': peer}


_client = []


def front():
    if not _client:
        c = RoleClient(PORT_F, prefix='wv')
        c.wait_for_discovery(
            required_apps={'zkap01', 'zkap02', 'zkap03', 'zkap04', 'zkap05', 'zkpa01', 'zkpa02',
                           'plugin_ids'},
            required_areas={'zkar01', 'zkar03'})
        wait_for_data(c, {'zkap01': {'/zkap01/battery'}, 'zkap02': {'/zktp02'},
                          'zkpa01': {'/zkpa01/battery'}})

        def reported():
            response = c.request('admin', 'GET', '/apps/zkap05/faults')
            return response.status_code == 200 and response.json().get('items')

        wait_until(reported, timeout=60.0, interval=0.5,
                   message='the lidar faults were never reported')
        _client.append(c)
    return _client[0]


_infrastructure = []


def infrastructure_ids():
    """Every resource ID admin lists on the infrastructure apps."""
    if not _infrastructure:
        c = front()
        paths = [f'/apps/{app}/{collection}' for app in INFRASTRUCTURE_APPS
                 for collection in COLLECTIONS]
        _infrastructure.append(listed_ids([(p, c.request('admin', 'GET', p)) for p in paths]))
    return _infrastructure[0]


def hidden(role):
    """Return the names searched in ``role``'s answers."""
    return FORBIDDEN[role] | (infrastructure_ids() - VISIBLE[role] - IN_GATEWAY_TEXT)


def found_names(body, names, exempt=lambda keys, name: False, keys=()):
    """Return ``[(json pointer, name)]`` for every name a string of ``body`` holds.

    ``keys`` is the field path, list indices written ``'#'``; ``exempt(keys, name)``
    excludes a field.
    """
    hits = []
    pointer = ''.join(f'/{k}' for k in keys)
    if isinstance(body, dict):
        for key, value in body.items():
            here = keys + (key,)
            if any(here[-len(field):] == field for field in REFERENCE_FIELDS):
                continue
            hits += [(f'{pointer}/{key} (key)', name) for name in names
                     if name in key and not exempt(here, name)]
            hits += found_names(value, names, exempt, here)
    elif isinstance(body, list):
        for value in body:
            hits += found_names(value, names, exempt, keys + ('#',))
    elif isinstance(body, str):
        hits += [(pointer or '/', name) for name in names
                 if name in body and not exempt(keys, name)]
    return hits


def exemption(role, path):
    """Return the field exemption for the answer to ``path``."""
    owners = set()
    for prefix, names in OWNERS_SHOWN[role]:
        if path == prefix or path.startswith(prefix + '/'):
            owners |= names
    status = path.endswith('/status')

    def exempt(keys, name):
        if status and len(keys) == 1 and keys[0] in LIFECYCLE_LINKS:
            return True
        return name in owners and keys in PROVENANCE_FIELDS
    return exempt


def searched_body(path, response):
    """Return the part of an answer the search covers, or None when it is not searched."""
    if path in NOT_SEARCHED or path.startswith('/faults/'):
        return None
    try:
        body = response.json()
    except ValueError:
        return {'raw': response.text}
    if path in ('/faults', '/faults/') and isinstance(body, dict):
        body = {k: v for k, v in body.items() if k != 'items'}
    return body


def entity_lists(c):
    """Every entity ID admin can list, by type, subareas and subcomponents included."""
    lists = {}
    for entity_type in TYPES:
        response = c.request('admin', 'GET', f'/{entity_type}')
        assert response.status_code == 200, entity_type
        ids = {i['id'] for i in response.json()['items']}
        child = {'areas': 'subareas', 'components': 'subcomponents'}.get(entity_type)
        pending = sorted(ids) if child else []
        while pending:
            response = c.request('admin', 'GET', f'/{entity_type}/{pending.pop()}/{child}')
            assert response.status_code == 200, response.url
            new = {i['id'] for i in response.json()['items']} - ids
            ids |= new
            pending += sorted(new)
        lists[entity_type] = sorted(ids)
    return lists


def admin_answers(c):
    """Admin's answers on every entity, its relation lists and its resource collections."""
    entities = entity_lists(c)
    relations = {'areas': ('subareas', 'components', 'contains'),
                 'components': ('subcomponents', 'hosts'), 'apps': (), 'functions': ('hosts',)}
    paths = [f'/{t}' for t in TYPES] + ['/faults']
    for entity_type, ids in entities.items():
        for entity_id in ids:
            paths.append(f'/{entity_type}/{entity_id}')
            paths += [f'/{entity_type}/{entity_id}/{r}' for r in relations[entity_type]]
            paths += [f'/{entity_type}/{entity_id}/{f}' for f in COLLECTIONS]
    with concurrent.futures.ThreadPoolExecutor(max_workers=16) as pool:
        return list(pool.map(lambda p: (p, c.request('admin', 'GET', p)), paths))


def listed_ids(answers):
    """Entity and resource IDs the lists among ``answers`` hold, without a leading slash."""
    ids = set()
    for path, response in answers:
        if response.status_code != 200:
            continue
        items = response.json().get('items')
        if not isinstance(items, list):
            continue
        key = COLLECTIONS.get(path.rsplit('/', 1)[1], 'id')
        ids |= {str(i[key]).lstrip('/') for i in items if isinstance(i, dict) and key in i}
    return ids


def addresses(routes, entities):
    """Every (method, path) the sweep sends: templates over entities and resource values."""
    out = []
    for method, template in routes:
        if '{entity_path}' in template or is_stream(method, template):
            continue
        params = re.findall(r'{(\w+)}', template)
        choices = [entities[ENTITY_POSITIONS[p]] if p in ENTITY_POSITIONS
                   else RESOURCE_VALUES.get(p, ['rlprobe']) for p in params]
        for combo in itertools.product(*choices):
            out.append((method, fill_template(template, dict(zip(params, combo)))))
    return out


class TestWholeView(unittest.TestCase):

    maxDiff = None

    def test_hidden_names_are_substrings_of_no_visible_name(self):
        for role in FORBIDDEN:
            for name in hidden(role):
                for visible in VISIBLE[role]:
                    self.assertNotIn(name, visible, f'{role}: {name} is part of {visible}')

    def test_admin_answers_name_every_hidden_name(self):
        everything = set().union(*(hidden(role) for role in FORBIDDEN))
        seen = set()
        for path, response in admin_answers(front()):
            body = searched_body(path, response)
            if body is not None:
                seen |= {name for _, name in found_names(body, everything)}
        self.assertEqual(everything - seen, set(), 'hidden names admin never answers with')

    def test_every_id_admin_is_shown_is_written_in_or_outside_each_view(self):
        """An ID is in the view, or holds a name the search looks for."""
        ids = listed_ids(admin_answers(front()))
        self.assertTrue({'zkap01', 'zkap01/battery', 'probe_ping', 'gain.p', 'beta'} <= ids, ids)
        for role in FORBIDDEN:
            names = hidden(role)
            unwritten = sorted(i for i in ids - VISIBLE[role] - IN_GATEWAY_TEXT
                               if not any(n in i for n in names))
            self.assertEqual(unwritten, [], f'{role}: IDs in neither VISIBLE nor FORBIDDEN')

    def check(self, role):
        c = front()
        entities = entity_lists(c)
        targets = addresses(c.route_list(), entities)
        self.assertGreater(len(targets), 1000)

        def send(target):
            method, path = target
            return method, path, c.request(role, method, path)

        with concurrent.futures.ThreadPoolExecutor(max_workers=16) as pool:
            answers = list(pool.map(send, targets))
            let_through = [p for m, p, r in answers if not is_rbac_denied(r) and m == 'GET'
                           and p not in NOT_SEARCHED and p != '/docs']
            answers += list(pool.map(send, [('GET', f'{p}/docs') for p in let_through]))

        def echoed(method, path, response, name):
            """Tell whether ``name`` swapped for an unknown token gets the same answer."""
            control = c.request(role, method, path.replace(name, CONTROL))
            return (control.status_code == response.status_code
                    and control.text.replace(CONTROL, name) == response.text)

        names = hidden(role)
        leaks = []
        echoes = 0
        searched = 0
        # The auth routes are answered to anyone.
        writes = [f'{m} {p}' for m, p, r in answers
                  if m != 'GET' and not p.startswith('/auth/') and not is_rbac_denied(r)]
        self.assertEqual(sorted(writes), sorted(WRITES[role]), f'{role} was let through on writes')
        for method, path, response in answers:
            if is_rbac_denied(response):
                continue
            body = searched_body(path, response)
            if body is None:
                continue
            searched += 1
            hits = found_names(body, names, exemption(role, path))
            echo = {n for _, n in hits if n in path and echoed(method, path, response, n)}
            echoes += len(echo)
            leaks += [f'{method} {path}: {pointer} holds {name!r}'
                      for pointer, name in hits if name not in echo]
        self.assertEqual(leaks, [], f'{role} sees names outside its view')
        print(f'{role}: {searched} answers searched, {echoes} names only echo the request')
        return searched

    def test_viewer(self):
        self.assertGreater(self.check('viewer'), 40)

    def test_operator(self):
        self.assertGreater(self.check('operator'), 200)

    def test_configurator(self):
        self.assertGreater(self.check('configurator'), 200)


class TestFaultCodesHeldElsewhere(unittest.TestCase):
    """A fault code an entity does not hold is answered alike, whether it exists or not."""

    def same_answer(self, role, method, entity_path):
        c = front()
        held = c.request(role, method, f'{entity_path}/faults/LIDAR_RANGE_INVALID')
        unknown = c.request(role, method, f'{entity_path}/faults/{CONTROL}')
        self.assertEqual(held.status_code, 404, held.text)
        echo = unknown.text.replace(CONTROL, 'LIDAR_RANGE_INVALID')
        self.assertEqual((unknown.status_code, echo), (held.status_code, held.text),
                         f'{role} {method} {entity_path}')

    def lidar_codes(self):
        response = front().request('admin', 'GET', '/apps/zkap05/faults')
        return {i['fault_code'] for i in response.json()['items']}

    def test_admin_gets_one_answer_too(self):
        self.assertIn('LIDAR_RANGE_INVALID', self.lidar_codes())
        self.same_answer('admin', 'GET', '/apps/zkap01')

    def test_a_read(self):
        for entity_path in ('/apps/zkap01', '/components/zkco01', '/areas/zkar01',
                            '/functions/zkfn01'):
            self.same_answer('operator', 'GET', entity_path)

    def test_a_clear(self):
        self.same_answer('configurator', 'DELETE', '/apps/zkap01')
        self.assertIn('LIDAR_RANGE_INVALID', self.lidar_codes())


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw_front, gw_peer):
        for proc in (gw_front, gw_peer):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=proc)
