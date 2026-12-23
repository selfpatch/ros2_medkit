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

"""Deployment-wide OpenAPI invariants on a gateway with default parameters.

The maximal fixture in test_openapi_contract.test.py cannot catch regressions
in the reduced document. In particular, resources without a running backend
now answer a typed 404 and are omitted, whereas implemented routes can still
answer 501 for unsupported requests.
"""

import time
import unittest
from urllib.parse import unquote

import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    PARAM_SERVICE_TIMEOUT,
)
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

HTTP_METHODS = {'get', 'post', 'put', 'delete', 'patch', 'head', 'options'}
ENTITY_TYPES = ('areas', 'components', 'apps', 'functions')
STUB_COLLECTIONS = ('data-categories', 'data-groups')
DISABLED_RESOURCES = {'scripts', 'updates', 'fault-triggers'}
TRANSITIONS = ('start', 'shutdown', 'restart', 'force-shutdown', 'force-restart')


def generate_test_description():
    """Launch without gateway feature overrides."""
    return create_test_launch(demo_nodes=['calibration', 'temp_sensor'])


def references(node):
    """Yield actual JSON Reference values, not strings appearing in examples."""
    if isinstance(node, dict):
        if '$ref' in node:
            yield node['$ref']
        for value in node.values():
            yield from references(value)
    elif isinstance(node, list):
        for value in node:
            yield from references(value)


def entity_template(entity_type):
    """Return the path template used to register an entity's resources."""
    return f'/{entity_type}/{{{entity_type[:-1]}_id}}'


class TestOpenApiDefaultContract(GatewayTestCase):
    """Exercise the default gateway's document against its live HTTP API."""

    MIN_EXPECTED_APPS = 2
    REQUIRED_APPS = {'calibration', 'temp_sensor'}

    _spec = None

    def spec(self):
        """Fetch the root document once discovery is ready."""
        if TestOpenApiDefaultContract._spec is None:
            TestOpenApiDefaultContract._spec = self.get_json('/docs')
        return TestOpenApiDefaultContract._spec

    def operations(self):
        """Yield all operations from the default document."""
        for path, item in self.spec()['paths'].items():
            for method, operation in item.items():
                if method in HTTP_METHODS:
                    yield path, method, operation

    def test_every_ref_resolves(self):
        """Every local $ref must resolve against the document that carries it."""
        spec = self.spec()
        refs = set(references(spec))
        self.assertTrue(refs, 'No references in the served document')
        for ref in sorted(refs):
            with self.subTest(ref=ref):
                # This gateway emits self-contained documents (local JSON pointers).
                self.assertTrue(ref == '#' or ref.startswith('#/'), ref)
                target = spec
                if ref != '#':
                    for part in unquote(ref[2:]).split('/'):
                        key = part.replace('~1', '/').replace('~0', '~')
                        if isinstance(target, list):
                            self.assertTrue(key.isdigit(), ref)
                            self.assertLess(int(key), len(target), ref)
                            target = target[int(key)]
                        else:
                            self.assertIsInstance(target, dict, ref)
                            self.assertIn(key, target, ref)
                            target = target[key]

    def test_no_phantom_success_statuses(self):
        """Only alternate returns and partial content can declare multiple 2xx."""
        operations = list(self.operations())
        self.assertTrue(operations, 'No operations in the served document')
        for path, method, op in operations:
            with self.subTest(path=path, method=method):
                codes = {code for code in op['responses'] if code.startswith('2')}
                if not (op.get('x-medkit-alternates') or op.get('x-medkit-partial-content')):
                    self.assertLessEqual(len(codes), 1, f'phantom success: {codes}')
        # The two unconditional 501 stubs must not advertise even one 2xx.
        for entity_type in ENTITY_TYPES:
            for collection in STUB_COLLECTIONS:
                path = f'{entity_template(entity_type)}/{collection}'
                with self.subTest(path=path):
                    responses = self.spec()['paths'][path]['get']['responses']
                    self.assertFalse(any(code.startswith('2') for code in responses), responses)

    def test_gated_routes_declare_501(self):
        """Pin the documented 501s independently of the response declarations."""
        expected = [('get', '/docs'), ('get', '/{entity_path}/docs')]
        for entity_type in ENTITY_TYPES:
            base = entity_template(entity_type)
            expected.extend(('get', f'{base}/{c}') for c in STUB_COLLECTIONS)
            expected.append(('post', f'{base}/triggers'))
            if entity_type != 'areas':
                expected.extend([
                    ('post', f'{base}/cyclic-subscriptions'),
                    ('get', f'{base}/cyclic-subscriptions/{{subscription_id}}/events'),
                ])
            if entity_type in ('apps', 'components'):
                expected.append(('get', f'{base}/status'))
                expected.extend(('put', f'{base}/status/{action}') for action in TRANSITIONS)
        for method, path in expected:
            with self.subTest(method=method, path=path):
                self.assertIn('501', self.spec()['paths'][path][method]['responses'])

        # Exercise the unsupported branches that are reachable with defaults.
        # No lifecycle provider is loaded and the updates collection is off.
        app = '/apps/{app_id}'
        probes = [('put', f'{app}/status/{action}', None) for action in TRANSITIONS]
        probes.extend(('get', f'{app}/{collection}', None) for collection in STUB_COLLECTIONS)
        probes.extend([
            ('post', f'{app}/triggers', {
                'resource': f'{API_BASE_PATH}/apps/temp_sensor/updates',
                'trigger_condition': {'condition_type': 'OnChange'},
            }),
            ('post', f'{app}/cyclic-subscriptions', {
                'resource': f'{API_BASE_PATH}/updates/contract_probe/status',
                'interval': 'normal',
                'duration': 10,
            }),
        ])
        for method, template, body in probes:
            with self.subTest(method=method, path=template):
                path = template.format(app_id='temp_sensor')
                response = requests.request(
                    method, f'{self.BASE_URL}{path}', json=body, timeout=10)
                self.assertEqual(response.status_code, 501, response.text)

        observed = self.recorded_statuses()
        for method, template, _ in probes:
            with self.subTest(method=method, path=template, status=501):
                self.assertIn((method, template, 501), observed)

    def recorded_statuses(self):
        """Return the method, route template and status recorded by this gateway."""
        report = self.get_json('/x-medkit-status-coverage')
        return {(entry['method'].lower(), entry['path'], entry['status'])
                for entry in report['emitted']}

    def test_unavailable_resources_are_not_advertised(self):
        """Features without a default backend are hidden, not phantom successes."""
        root = self.get_json('/')
        for path in self.spec()['paths']:
            with self.subTest(path=path):
                self.assertFalse(DISABLED_RESOURCES.intersection(path.split('/')))
        for endpoint in root['endpoints']:
            with self.subTest(endpoint=endpoint):
                self.assertFalse(DISABLED_RESOURCES.intersection(endpoint.split('/')))
        hidden = ('/updates', '/apps/{app_id}/scripts', '/apps/{app_id}/fault-triggers')
        for template in hidden:
            path = template.format(app_id='temp_sensor')
            with self.subTest(path=path):
                r = requests.get(f'{self.BASE_URL}{path}', timeout=10)
                self.assertEqual(r.status_code, 404, r.text)
                self.assertEqual(r.json()['vendor_code'], 'x-medkit-resource-not-supported')
                self.assertEqual(r.json()['parameters']['resource'], path.rsplit('/', 1)[-1])

        # Disabled collections are omitted from OpenAPI. Their typed 404s
        # still reach the recorder because the registry mounts their stubs.
        observed = self.recorded_statuses()
        # Scripts have no registered handler without a backend, so the
        # registry recorder does not see their HTTP fallback response.
        for template in ('/updates', '/apps/{app_id}/fault-triggers'):
            with self.subTest(path=template, status=404):
                self.assertIn(('get', template, 404), observed)

    def test_every_advertised_collection_is_served(self):
        """Follow both capabilities and concrete GETs in each entity's document."""
        configuration_deadline = None
        for entity_type in ENTITY_TYPES:
            items = self.get_json(f'/{entity_type}')['items']
            if entity_type != 'areas':
                self.assertTrue(items, f'No discovered {entity_type}')
            # The default discovery does not require a manifest with areas.
            for item in items:
                base = f'/{entity_type}/{item["id"]}'
                detail = self.get_json(base)
                paths = self.get_json(f'{base}/docs')['paths']
                capabilities = {c['href'] for c in detail['capabilities']}
                self.assertTrue(capabilities, f'{base}: no advertised capabilities')
                documented = {f'{API_BASE_PATH}{path}' for path, methods in paths.items()
                              if 'get' in methods and '{' not in path}
                self.assertTrue(documented, f'{base}: no concrete GET paths')
                for href in sorted(capabilities | documented):
                    with self.subTest(href=href):
                        self.assertTrue(href.startswith(f'{API_BASE_PATH}/'), href)
                        path = href[len(API_BASE_PATH):]
                        r = requests.get(f'{self.BASE_URL}{path}', timeout=10)
                        # Discovery can precede parameter-service readiness.
                        # Share one retry budget across all entity probes so
                        # a dead service cannot multiply the CTest timeout.
                        if path.endswith('/configurations') and r.status_code == 503:
                            if configuration_deadline is None:
                                configuration_deadline = time.monotonic() + PARAM_SERVICE_TIMEOUT
                            remaining = configuration_deadline - time.monotonic()
                            if remaining > 0:
                                self.poll_endpoint_until(path, timeout=remaining)
                                r = requests.get(f'{self.BASE_URL}{path}', timeout=10)
                        self.assertIn(r.status_code, (200, 501), f'{href}: {r.text}')
                        self.assertIn(path, paths, f'{href}: missing from entity document')
                        self.assertIn(str(r.status_code), paths[path]['get']['responses'])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check all processes exited cleanly (SIGTERM allowed)."""
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
