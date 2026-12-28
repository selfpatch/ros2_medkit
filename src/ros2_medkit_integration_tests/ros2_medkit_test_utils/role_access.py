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

"""Tokens per role, the RBAC-denial predicate and route helpers for role-list tests.

A gateway running ``require_auth_for: all`` answers nothing without a bearer
token, so every helper here sends one. The allow signal of a role-list test is
"not an RBAC denial": a request that clears authorization may still answer 404,
400, 501 or 503 from its handler, and that is an allow.
"""

import concurrent.futures

import requests

from ros2_medkit_test_utils.constants import (
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_time_scale,
)
from ros2_medkit_test_utils.ros_graph import wait_until

ROLES = ('viewer', 'operator', 'configurator', 'admin')

# Weakest first.
ROLE_LADDER = ROLES

LISTED_METHODS = ('GET', 'POST', 'PUT', 'DELETE')


def client_entries(prefix='rl'):
    """Return ``auth.clients`` entries, one client per role."""
    return [f'{prefix}_{role}:{prefix}_{role}_secret:{role}' for role in ROLES]


class RoleClient:
    """Issues requests to one gateway as each of the four roles.

    ``admin_replies`` holds what admin got on an address of this gateway, so the admin
    precondition of a sweep is always read from the gateway the sweep judges.
    """

    def __init__(self, port, prefix='rl', host='127.0.0.1'):
        self.admin_replies = {}
        self.root = f'http://{host}:{port}'
        self.base = f'{self.root}{API_BASE_PATH}'
        self.prefix = prefix
        self._tokens = {}
        self._session = requests.Session()

    def close(self):
        self._session.close()

    def token(self, role, deadline_s=30.0):
        """Return a bearer token for ``role``, polling until the gateway issues one."""
        if role in self._tokens:
            return self._tokens[role]
        last = None

        def issued():
            nonlocal last
            try:
                response = self._session.post(
                    f'{self.base}/auth/authorize',
                    json={
                        'grant_type': 'client_credentials',
                        'client_id': f'{self.prefix}_{role}',
                        'client_secret': f'{self.prefix}_{role}_secret',
                    },
                    timeout=5 * get_time_scale(),
                )
            except requests.RequestException as exc:
                last = str(exc)
                return None
            last = f'{response.status_code} {response.text[:200]}'
            return response.json()['access_token'] if response.status_code == 200 else None

        token = wait_until(issued, timeout=deadline_s, interval=0.5)
        if token is None:
            raise AssertionError(f'no token for {role} within {deadline_s}s (last: {last})')
        self._tokens[role] = token
        return token

    def headers(self, role):
        return {'Authorization': f'Bearer {self.token(role)}'}

    def request(self, role, method, path, **kwargs):
        """Send ``method`` ``path`` (relative to the API prefix) as ``role``.

        A write without a body gets an empty JSON object: without a
        Content-Length the server waits for a body that never arrives.
        """
        kwargs.setdefault('timeout', 15 * get_time_scale())
        headers = dict(kwargs.pop('headers', {}))
        headers.update(self.headers(role))
        if method in ('POST', 'PUT', 'PATCH') and 'json' not in kwargs and 'data' not in kwargs:
            kwargs['json'] = {}
        return self._session.request(method, f'{self.base}{path}', headers=headers, **kwargs)

    def route_list(self):
        """Every registered route as ``(METHOD, template)``, read as admin from ``GET /``.

        The list comes from the route registry, hidden routes included, so a
        route added later is swept without a change here.
        """
        response = self.request('admin', 'GET', '/')
        assert response.status_code == 200, f'route table unreadable: {response.status_code}'
        routes = []
        for entry in response.json().get('endpoints', []):
            method, _, raw = entry.partition(' ')
            if raw.startswith(API_BASE_PATH):
                routes.append((method, raw[len(API_BASE_PATH):] or '/'))
        assert routes, 'gateway reported no routes - nothing would be proven'
        return routes

    def wait_for_discovery(self, required_apps=(), required_areas=(), min_apps=0):
        """Wait, as admin, until the named entities are discovered.

        The base class polls without a token, which under ``require_auth_for:
        all`` reads an empty tree as done.
        """
        missing = None

        def discovered():
            nonlocal missing
            try:
                apps = self.request('admin', 'GET', '/apps')
                areas = self.request('admin', 'GET', '/areas')
            except requests.RequestException:
                return False
            if apps.status_code != 200 or areas.status_code != 200:
                return False
            app_ids = {a.get('id') for a in apps.json().get('items', [])}
            area_ids = {a.get('id') for a in areas.json().get('items', [])}
            missing = (set(required_apps) - app_ids, set(required_areas) - area_ids)
            return len(app_ids) >= min_apps and not missing[0] and not missing[1]

        if not wait_until(discovered, timeout=DISCOVERY_TIMEOUT, interval=DISCOVERY_INTERVAL,
                          scale=False):
            raise AssertionError(
                f'discovery incomplete after {DISCOVERY_TIMEOUT}s (missing: {missing})')

    def probe_sse(self, role, path, read_timeout=3.0):
        """Return an ``Outcome`` for a stream route; the stream is closed after the headers.

        A 200 stream never ends, so only the headers are read. When none arrive
        within ``read_timeout`` the status is ``NO_HEADERS``.
        """
        try:
            with self._session.get(
                f'{self.base}{path}', headers=self.headers(role), stream=True,
                timeout=(5 * get_time_scale(), read_timeout * get_time_scale()),
            ) as response:
                return Outcome(response.status_code, is_rbac_denied(response), reached(response))
        except requests.exceptions.ReadTimeout:
            return Outcome(NO_HEADERS, False, False)


# Status of a stream probe that received no response headers.
NO_HEADERS = 0


class Outcome:
    """What one request showed: status, whether RBAC refused it, whether a handler answered."""

    def __init__(self, status, denied, reached):
        self.status = status
        self.denied = denied
        self.reached = reached


def is_rbac_denied(response):
    """Report whether a role list or the built-in table refused this request.

    The middleware writes an OAuth2 error (``insufficient_scope``); a handler's
    own 403 (a foreign lock, a read-only parameter) is the SOVD generic error
    and is not an RBAC denial.
    """
    if response.status_code != 403:
        return False
    try:
        body = response.json()
    except ValueError:
        return False
    return body.get('error') == 'insufficient_scope'


def reached(response):
    """Report whether a registered handler answered, as opposed to the router or the auth layer.

    A 2xx did. A non-2xx did when it carries the gateway's SOVD error body; the
    router's own miss is the one SOVD-shaped body that says only "Resource not
    found" with nothing but a status, and an OAuth error body is the auth
    layer's, so neither counts. A 401 or 403 never does, except from the auth
    routes, whose handlers answer in the OAuth format.
    """
    if 200 <= response.status_code < 300:
        return True
    try:
        body = response.json()
    except ValueError:
        return False
    if f'{API_BASE_PATH}/auth/' in response.url:
        # The auth routes answer in the OAuth error format, 401 included.
        return isinstance(body, dict) and 'error' in body
    if response.status_code in (401, 403):
        return False
    if not isinstance(body, dict) or 'error_code' not in body:
        return False
    router_miss = (body.get('message') == 'Resource not found'
                   and body.get('parameters') == {'status': 404})
    return not router_miss


def fill_template(template, bindings):
    """Replace each ``{param}`` in a route template from ``bindings``.

    Raises ``KeyError`` for a parameter the table does not know, so a route the
    test has no substitution for fails the test instead of being skipped.
    """
    out = []
    i = 0
    while i < len(template):
        if template[i] == '{':
            close = template.index('}', i)
            out.append(bindings[template[i + 1:close]])
            i = close + 1
        else:
            out.append(template[i])
            i += 1
    return ''.join(out)


ALLOWED, UNAUTHORIZED, DENIED = 'allowed', 'unauthorized', 'denied'


def rbac_outcome(client, role, method, path, **kwargs):
    """Classify one request as ``ALLOWED``, ``UNAUTHORIZED`` (401) or ``DENIED`` by RBAC.

    ``role`` None sends no credential. A write without a body gets ``{}``.
    """
    kwargs.setdefault('timeout', 15 * get_time_scale())
    kwargs.setdefault('headers', {} if role is None else client.headers(role))
    if method in ('POST', 'PUT') and 'json' not in kwargs and 'data' not in kwargs:
        kwargs['json'] = {}
    response = requests.request(method, f'{client.base}{path}', **kwargs)
    if response.status_code == 401:
        return UNAUTHORIZED
    return DENIED if is_rbac_denied(response) else ALLOWED


# ---------------------------------------------------------------------------
# Route sweeps
# ---------------------------------------------------------------------------

PROBE_ID = 'rlprobe'


def _bindings(entities, data_id, config_id, fault_code):
    return {
        'area_id': entities[0],
        'component_id': entities[1],
        'app_id': entities[2],
        'function_id': entities[3],
        'subarea_id': entities[4],
        'subcomponent_id': entities[5],
        'data_id': data_id,
        'operation_id': 'calibrate',
        'config_id': config_id,
        'fault_code': fault_code,
        'category_id': 'rosbags',
        'file_id': PROBE_ID,
        'execution_id': PROBE_ID,
        'subscription_id': PROBE_ID,
        'trigger_id': PROBE_ID,
        'lock_id': PROBE_ID,
        'script_id': PROBE_ID,
        'update_id': PROBE_ID,
        'recording_id': PROBE_ID,
        'index': '0',
    }


# Two values for every position the fixture has two of (two entities per type, two
# data ids, two parameters, two faults), so a decision that hangs on one id cannot pass.
REAL_BINDING_SETS = (
    _bindings(('powertrain', 'engine-ecu', 'engine-temp-sensor', 'engine-monitoring',
               'engine', 'temp-sensor-hw'),
              'powertrain/engine/temperature', 'min_temp', 'LIDAR_RANGE_INVALID'),
    _bindings(('chassis', 'brake-ecu', 'engine-calibration-service', 'brake-system',
               'brakes', 'rpm-sensor-hw'),
              'probe/battery', 'max_temp', 'LIDAR_CALIBRATION_REQUIRED'),
)

# Writes bind ids that exist nowhere, so an allowed destructive route finds nothing to destroy.
PROBE_BINDING_SETS = tuple(
    {**{name: f'{PROBE_ID}_{suffix}' for name in REAL_BINDING_SETS[0]},
     **{name: f'{PROBE_ID}_{suffix}/nested' for name in ('data_id', 'config_id', 'operation_id')}}
    for suffix in ('a', 'b')
)

# `<path>/docs` is one registered route whose prefix is a whole path, so the
# sweep names the documented paths it stands for.
DOCS_PATHS = ('/faults', '/apps/{app_id}', '/apps/{app_id}/data/{data_id}')

# Routes that answer without a role under any list.
SERVER_ROUTES = frozenset({
    'GET /', 'GET /health', 'GET /version-info', 'GET /docs',
    'POST /auth/authorize', 'POST /auth/token', 'POST /auth/revoke',
})


def is_stream(method, template):
    return method == 'GET' and (template == '/faults/stream' or template.endswith('/events'))


def sweep_routes(routes):
    """Expand the route list into the (method, template) pairs a sweep sends.

    The docs catch-all is replaced by the paths in ``DOCS_PATHS``. Routes that
    destroy state without a body go last.
    """
    expanded = []
    for method, template in routes:
        if '{entity_path}' in template:
            expanded.extend(('GET', f'{path}/docs') for path in DOCS_PATHS)
        else:
            expanded.append((method, template))
    return sorted(expanded, key=lambda r: (r == ('DELETE', '/faults'), r))


def _send(client, role, method, template, bindings):
    path = fill_template(template, bindings)
    if role == 'admin' and (method, path) in client.admin_replies:
        return path, client.admin_replies[(method, path)]
    if is_stream(method, template):
        outcome = client.probe_sse(role, path)
    else:
        response = client.request(role, method, path)
        outcome = Outcome(response.status_code, is_rbac_denied(response), reached(response))
    if role == 'admin':
        client.admin_replies[(method, path)] = outcome
    return path, outcome


def _probe(client, role, method, template):
    """Send one route as ``role`` under both bindings; return (key, allowed, problems)."""
    sets = REAL_BINDING_SETS if method == 'GET' else PROBE_BINDING_SETS
    key = f'{method} {template}'
    problems = []
    allowed = []
    for bindings in sets:
        path, got = _send(client, role, method, template, bindings)
        admin = got if role == 'admin' else _send(client, 'admin', method, template, bindings)[1]
        if not admin.reached or admin.denied:
            problems.append(
                f'{key} {path}: admin did not reach a handler (status {admin.status})')
        if is_stream(method, template) and not got.denied and role != 'admin' \
                and got.status != admin.status:
            problems.append(f'{key} {path}: {role} stream status {got.status}, '
                            f'admin {admin.status}')
        allowed.append(not got.denied)
    if len(set(allowed)) != 1:
        problems.append(f'{key}: {role} was allowed on one binding and refused on the other')
    return key, allowed[0], problems


def sweep(client, role, routes, workers=16):
    """Return ``{"METHOD template": allowed}`` for every route, as ``role``.

    Allowed means the request was not refused by RBAC. Every route is sent under
    two bindings; admin must reach a registered handler on each address, the
    role's decision must be the same on both, and a stream the role may open
    must answer as admin's does. Any breach fails the sweep. The one route that
    clears every fault runs alone, after the rest.
    """
    last = ('DELETE', '/faults')
    pairs = [r for r in sweep_routes(routes) if r != last]
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        results = list(pool.map(lambda r: _probe(client, role, *r), pairs))
    if last in set(routes):
        results.append(_probe(client, role, *last))
    problems = [p for _, _, found in results for p in found]
    if problems:
        raise AssertionError('sweep instrument failed:\n  ' + '\n  '.join(problems))
    return {key: allowed for key, allowed, _ in results}


def binding_set(**overrides):
    """Return a binding for every route parameter: the first real set plus ``overrides``."""
    unknown = set(overrides) - set(REAL_BINDING_SETS[0])
    assert not unknown, f'not route parameters: {sorted(unknown)}'
    return {**REAL_BINDING_SETS[0], **overrides}


def sweep_addresses(client, role, routes, binding_sets, docs_paths, workers=16):
    """Return the set of ``"METHOD path"`` that ``role`` is let through, over concrete addresses.

    Every route template is filled from every binding set, so a decision that depends on a
    resource ID shows up as one address allowed and its neighbour refused. A docs route is
    replaced by ``<path>/docs`` for each template in ``docs_paths``. Admin is sent to the
    same address first and must reach a handler there. The route that clears every fault
    runs last and alone.
    """
    last = ('DELETE', '/faults')
    concrete = {}
    for method, template in sweep_routes(routes):
        if '{entity_path}' in template:
            continue
        for bindings in binding_sets:
            concrete[(method, fill_template(template, bindings))] = template
    for path in docs_paths:
        for bindings in binding_sets:
            concrete[('GET', fill_template(path, bindings) + '/docs')] = path + '/docs'

    def probe(item):
        (method, path), template = item
        got = _send_path(client, role, method, template, path)
        admin = got if role == 'admin' else _send_path(client, 'admin', method, template, path)
        problem = None
        if not admin.reached or admin.denied:
            problem = f'{method} {path}: admin did not reach a handler (status {admin.status})'
        return method, path, got, problem

    items = [i for i in concrete.items() if i[0] != last]
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        results = list(pool.map(probe, items))
    if last in concrete:
        results.append(probe((last, concrete[last])))
    problems = [p for *_, p in results if p]
    if problems:
        raise AssertionError('sweep instrument failed:\n  ' + '\n  '.join(problems))
    return {f'{method} {path}' for method, path, got, _ in results if not got.denied}


def _send_path(client, role, method, template, path):
    if role == 'admin' and (method, path) in client.admin_replies:
        return client.admin_replies[(method, path)]
    if is_stream(method, template):
        outcome = client.probe_sse(role, path)
    else:
        response = client.request(role, method, path)
        outcome = Outcome(response.status_code, is_rbac_denied(response), reached(response))
    if role == 'admin':
        client.admin_replies[(method, path)] = outcome
    return outcome


# ---------------------------------------------------------------------------
# Gateway parameters
# ---------------------------------------------------------------------------

JWT_SECRET = 'role_lists_integration_secret_key_of_32_plus_chars'


def role_list_params(lists):
    """Map ``{(role, METHOD): [entries]}`` to ``auth.roles.<role>.<METHOD>`` parameters."""
    return {
        f'auth.roles.{role}.{method}': list(entries)
        for (role, method), entries in lists.items()
    }


def gateway_params(lists=None, require_auth_for='all', prefix='rl', extra=None):
    """Return the parameters of a role-list gateway: four clients, the demo manifest."""
    from ament_index_python.packages import get_package_share_directory
    import os
    manifest = os.path.join(
        get_package_share_directory('ros2_medkit_gateway'), 'config', 'examples',
        'demo_nodes_manifest.yaml')
    params = {
        'server.host': '127.0.0.1',
        'server.http_thread_pool_size': 24,
        'sse.max_clients': 16,
        # Gateways in one launch file share a domain; manifest_only keeps them from
        # discovering each other's nodes as apps.
        'discovery.mode': 'manifest_only',
        'discovery.manifest_path': manifest,
        'discovery.manifest_strict_validation': False,
        'auth.enabled': True,
        'auth.require_auth_for': require_auth_for,
        'auth.jwt_secret': JWT_SECRET,
        'auth.clients': client_entries(prefix),
    }
    params.update(role_list_params(lists or {}))
    params.update(extra or {})
    return params
