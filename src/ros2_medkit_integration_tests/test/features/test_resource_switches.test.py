#!/usr/bin/env python3
# Copyright 2026 selfpatch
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

"""A resource the gateway does not serve is not supported.

Each ``<resource>.enabled`` switch turns one resource off. Off means:

- every route of the resource answers 404 ``x-medkit-resource-not-supported``,
  naming the resource;
- it is not in an entity's ``capabilities`` and has no link on the entity;
- it is in neither the entity's ``/docs`` nor the root ``/docs``, nor in the
  root endpoint list, and its root capability flag is false;
- creating a cyclic subscription or a trigger on it answers 501.

Three gateways: ``all_off`` with every switch off, ``watch_off`` with only
``data`` and ``faults`` off, so the subscription and trigger refusals can be
seen next to the resources that are still served, and ``updates_only`` with
``updates`` on but no update provider and the other sampled resources off, so
no sampler is left and the root reports no cyclic subscriptions.
"""

import re
import tempfile
import unittest

import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_port,
)
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import (
    create_gateway_node,
    create_test_launch,
    full_feature_gateway_params,
)

PORT_ALL_OFF = get_test_port(0)
PORT_WATCH_OFF = get_test_port(1)
PORT_UPDATES_ONLY = get_test_port(2)

APP = 'temp_sensor'

# `<param>.enabled` -> the resource it turns off, the path segments that
# resource covers, and the root capability flag that reports it (None: the
# root has no flag for it).
SWITCHES = {
    'data': ('data', ('data', 'data-categories', 'data-groups'), 'data_access'),
    'operations': ('operations', ('operations',), 'operations'),
    'configurations': ('configurations', ('configurations',), 'configurations'),
    'faults': ('faults', ('faults',), 'faults'),
    'logs': ('logs', ('logs',), 'logs'),
    'bulk_data': ('bulk-data', ('bulk-data',), 'bulk_data'),
    'cyclic_subscriptions': ('cyclic-subscriptions', ('cyclic-subscriptions',),
                             'cyclic_subscriptions'),
    'scripts': ('scripts', ('scripts',), 'scripts'),
    'status': ('status', ('status',), None),
}

_SCRIPTS_DIR = tempfile.mkdtemp(prefix='medkit-switches-')


def generate_test_description():
    """Launch the all-off gateway with a demo app, plus the watch-off one."""
    # Every optional feature on first, so a resource can only be missing
    # because its switch turned it off.
    all_off = dict(full_feature_gateway_params(_SCRIPTS_DIR))
    all_off.update({f'{param}.enabled': False for param in SWITCHES})
    launch_description, context = create_test_launch(
        port=PORT_ALL_OFF,
        demo_nodes=[APP],
        gateway_params=all_off,
        fault_manager=False,
    )
    watch_off = create_gateway_node(
        name='gateway_watch_off',
        port=PORT_WATCH_OFF,
        extra_params={
            'server.host': '127.0.0.1',
            'triggers.enabled': True,
            'data.enabled': False,
            'faults.enabled': False,
        },
    )
    launch_description.entities.insert(0, watch_off)
    context['gateway_watch_off'] = watch_off
    # updates on but no update provider, every other sampled resource off: no
    # sampler is left, so the root must not report cyclic subscriptions.
    updates_only = create_gateway_node(
        name='gateway_updates_only',
        port=PORT_UPDATES_ONLY,
        extra_params={
            'server.host': '127.0.0.1',
            'updates.enabled': True,
            'data.enabled': False,
            'faults.enabled': False,
            'configurations.enabled': False,
            'logs.enabled': False,
        },
    )
    launch_description.entities.insert(0, updates_only)
    context['gateway_updates_only'] = updates_only
    return launch_description, context


def entity_resource_path(path, segment):
    """
    Report whether a route template is `segment` under an entity.

    The entity is one of the 4 entity types, or a nested one
    (`/areas/{id}/subareas/{id}/...`, `/components/{id}/subcomponents/{id}/...`).
    """
    pattern = (r'^(/api/v1)?/(areas|components|apps|functions)/\{[a-z_]+\}/'
               r'((subareas|subcomponents)/\{[a-z_]+\}/)?'
               + re.escape(segment) + r'(/|$)')
    return re.match(pattern, path) is not None


class TestAllResourcesOff(GatewayTestCase):
    """Every switch off: nothing describes or serves those resources."""

    BASE_URL = f'http://127.0.0.1:{PORT_ALL_OFF}{API_BASE_PATH}'
    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {APP}

    def test_01_every_route_answers_not_supported(self):
        """Each covered segment answers 404, naming its resource."""
        for resource, segments, _ in SWITCHES.values():
            for segment in segments:
                with self.subTest(segment=segment):
                    r = requests.get(f'{self.BASE_URL}/apps/{APP}/{segment}', timeout=10)
                    self.assertEqual(r.status_code, 404, r.text)
                    body = r.json()
                    self.assertEqual(body['error_code'], 'vendor-error', body)
                    self.assertEqual(body['vendor_code'], 'x-medkit-resource-not-supported', body)
                    self.assertEqual(body['parameters']['resource'], resource, body)
        # The server-level fault routes belong to faults too.
        r = requests.get(f'{self.BASE_URL}/faults', timeout=10)
        self.assertEqual(r.status_code, 404, r.text)
        self.assertEqual(r.json()['parameters']['resource'], 'faults')

    def test_02_not_in_capabilities_or_links(self):
        """The entity neither lists them nor links to them."""
        detail = self.get_json(f'/apps/{APP}')
        names = [c['name'] for c in detail['capabilities']]
        for _, segments, _ in SWITCHES.values():
            for segment in segments:
                self.assertNotIn(segment, names)
                self.assertNotIn(segment, detail)
        # Anti-vacuous: what no switch covers is still there.
        self.assertIn('locks', names)
        self.assertIn('triggers', names)

    def test_03_not_in_either_document_or_the_root_list(self):
        """Entity /docs, root /docs and the root endpoint list leave them out."""
        entity_doc = self.get_json(f'/apps/{APP}/docs')
        root_doc = self.get_json('/docs')
        root = self.get_json('/')
        for _, segments, _ in SWITCHES.values():
            for segment in segments:
                with self.subTest(segment=segment):
                    self.assertEqual(
                        [p for p in entity_doc['paths'] if f'/{APP}/{segment}' in p], [])
                    self.assertEqual(
                        [p for p in root_doc['paths'] if entity_resource_path(p, segment)], [])
                    self.assertEqual(
                        [e for e in root['endpoints']
                         if entity_resource_path(e.split(' ', 1)[1], segment)], [])
        self.assertEqual([p for p in root_doc['paths'] if p.startswith('/faults')], [])
        # Anti-vacuous: the document still describes what is served.
        self.assertTrue([p for p in root_doc['paths'] if entity_resource_path(p, 'locks')])

    def test_04_root_flags_are_false(self):
        """Each resource's root capability flag reports it off."""
        flags = self.get_json('/')['capabilities']
        for _, _, flag in SWITCHES.values():
            if flag is not None:
                self.assertFalse(flags[flag], flag)
        self.assertFalse(flags['async_actions'])
        self.assertTrue(flags['locking'])

    def test_05_resource_docs_not_found(self):
        """The scoped description of a resource that is off does not exist."""
        r = requests.get(f'{self.BASE_URL}/apps/{APP}/data/docs', timeout=10)
        self.assertEqual(r.status_code, 404, r.text)


class TestWatchersOnResourceOff(GatewayTestCase):
    """data and faults off; subscriptions and triggers on them answer 501."""

    BASE_URL = f'http://127.0.0.1:{PORT_WATCH_OFF}{API_BASE_PATH}'
    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {APP}

    def assert_not_implemented(self, r, resource):
        """Check the 501 a watcher on a resource that is off gets."""
        self.assertEqual(r.status_code, 501, r.text)
        body = r.json()
        self.assertEqual(body['error_code'], 'not-implemented', body)
        self.assertEqual(body['parameters']['collection'], resource, body)

    def test_01_subscription_on_resource_off(self):
        """A cyclic subscription on data or faults is refused with 501."""
        url = f'{self.BASE_URL}/apps/{APP}/cyclic-subscriptions'
        for resource, path in (('data', 'data/temperature'), ('faults', 'faults')):
            with self.subTest(resource=resource):
                r = requests.post(url, json={
                    'resource': f'{API_BASE_PATH}/apps/{APP}/{path}',
                    'interval': 'normal', 'duration': 10}, timeout=10)
                self.assert_not_implemented(r, resource)
        # Anti-vacuous: one on a resource that is served is created.
        r = requests.post(url, json={
            'resource': f'{API_BASE_PATH}/apps/{APP}/logs',
            'interval': 'normal', 'duration': 10}, timeout=10)
        self.assertEqual(r.status_code, 201, r.text)

    def test_02_trigger_on_resource_off(self):
        """A trigger on faults is refused with 501."""
        r = requests.post(f'{self.BASE_URL}/apps/{APP}/triggers', json={
            'resource': f'{API_BASE_PATH}/apps/{APP}/faults',
            'trigger_condition': {'condition_type': 'OnChange'}}, timeout=10)
        self.assert_not_implemented(r, 'faults')

    def test_03_served_resources_still_listed(self):
        """Only data and faults are gone from the entity."""
        names = [c['name'] for c in self.get_json(f'/apps/{APP}')['capabilities']]
        for name in ('data', 'data-categories', 'data-groups', 'faults'):
            self.assertNotIn(name, names)
        for name in ('operations', 'configurations', 'logs', 'cyclic-subscriptions', 'triggers'):
            self.assertIn(name, names)


class TestUpdatesWithoutProvider(GatewayTestCase):
    """updates on without a provider, the other sampled resources off."""

    BASE_URL = f'http://127.0.0.1:{PORT_UPDATES_ONLY}{API_BASE_PATH}'
    MIN_EXPECTED_APPS = 0

    def test_01_no_sampler_no_cyclic_subscriptions(self):
        """The root reports no cyclic subscriptions and no updates."""
        flags = self.get_json('/')['capabilities']
        self.assertFalse(flags['updates'])
        self.assertFalse(flags['cyclic_subscriptions'])
        # Anti-vacuous: the gateway answers, and its switches are as launched.
        self.assertFalse(flags['data_access'])
        self.assertTrue(flags['operations'])


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Both gateways exit cleanly."""

    def test_exit_codes(self, proc_info):
        """Check that every process exited with an allowed code."""
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
