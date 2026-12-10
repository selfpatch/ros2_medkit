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

"""An aggregator's resource switches apply to its peers' entities.

The aggregator runs with ``locking.enabled: false`` (a feature that does not
run) and ``data.enabled: false`` (a resource turned off); its first peer serves
both. A request for a peer entity reaches the aggregator first, so:

- the peer entity's detail, as the aggregator returns it, has no ``locks`` and
  no ``data`` (with ``data-categories`` and ``data-groups``) capability or
  link, although the peer's own answer has them;
- a peer Component's detail loses them from ``x-medkit.capabilities`` too, the
  copy of the list a Component detail carries;
- ``/locks`` and ``/data`` of the peer entity answer 404
  ``x-medkit-resource-not-supported`` at the aggregator, while the peer itself
  still serves them;
- a cyclic subscription or a trigger on the peer entity's data answers 501 at
  the aggregator instead of being forwarded to the peer.

A second peer runs with ``locking.enabled: false``, ``data.enabled: false``,
``triggers.enabled: false`` and ``faults.enabled: false``. Its App lists
nothing the aggregator turns off, so nothing is dropped from its detail, and
the capability list must come through whole. The aggregator serves triggers, so
the other direction holds there: the App's ``/docs`` at the aggregator lists
only what both gateways serve (no ``/triggers``), and the scoped ``/docs`` of
its triggers answers 404. Its 404 ``x-medkit-resource-not-supported`` on
``GET /faults`` is an answer: the aggregator's global fault list does not name
it as a failed peer.

A subscription and a trigger the first peer already holds on its App's data
(created there directly, as before an aggregator restart with ``data`` off)
are left out of the lists the aggregator forwards, and each of their routes,
the event stream included, answers 404 at the aggregator.
"""

import re
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_TIMEOUT,
    GATEWAY_STARTUP_TIMEOUT,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PEER2_PORT = get_test_port(2)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PEER2_URL = f'http://localhost:{PEER2_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)
PEER2_DOMAIN_ID = get_test_domain_id(2)
PEER_APP = 'pressure_sensor'
PEER2_APP = 'temp_sensor'
OFF_PARTS = ('locks', 'data', 'data-categories', 'data-groups')
OFF_ROUTES = ('locks', 'data')


def generate_test_description():
    peer_domain_env = {'ROS_DOMAIN_ID': str(PEER_DOMAIN_ID)}
    peer2_domain_env = {'ROS_DOMAIN_ID': str(PEER2_DOMAIN_ID)}
    primary_gateway = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'locking.enabled': False,
            'data.enabled': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [
                f'http://localhost:{PEER_PORT}',
                f'http://localhost:{PEER2_PORT}',
            ],
            'aggregation.peer_names': ['peer_gateway', 'peer_gateway_2'],
        },
    )
    peer_gateway = create_gateway_node(
        name='peer_gateway_node',
        port=PEER_PORT,
        extra_env=peer_domain_env,
    )
    peer2_gateway = create_gateway_node(
        name='peer_gateway_2_node',
        port=PEER2_PORT,
        extra_params={
            'locking.enabled': False,
            'data.enabled': False,
            'triggers.enabled': False,
            'faults.enabled': False,
        },
        extra_env=peer2_domain_env,
    )
    peer_demo_nodes = create_demo_nodes(
        [PEER_APP], lidar_faulty=False, extra_env=peer_domain_env,
    )
    peer2_demo_nodes = create_demo_nodes(
        [PEER2_APP], lidar_faulty=False, extra_env=peer2_domain_env,
    )

    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN_ID)),
            primary_gateway,
            # The aggregator's own fault list, so GET /faults answers 200 and
            # shows which peers failed.
            create_fault_manager_node(),
            peer_gateway,
            peer2_gateway,
            TimerAction(period=2.0, actions=peer_demo_nodes + peer2_demo_nodes),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': primary_gateway, 'peer_gateway': peer_gateway},
    )


def _wait_for_app(base_url, app, deadline):
    while time.monotonic() < deadline:
        try:
            response = requests.get(f'{base_url}/apps', timeout=5)
            if response.status_code == 200 and any(
                item.get('id') == app
                for item in response.json().get('items', [])
            ):
                return
        except requests.exceptions.RequestException:
            pass
        time.sleep(0.5)
    raise AssertionError(f'{app} not listed by {base_url} in time')


def _capability_names(caps):
    return {cap.get('name') for cap in caps}


def _get(url):
    response = requests.get(url, timeout=10)
    if response.status_code != 200:
        raise AssertionError(f'GET {url}: {response.status_code} {response.text}')
    return response.json()


class TestAggregatorResourceSwitches(unittest.TestCase):
    """Locking and data are off on the aggregator and on at its first peer."""

    @classmethod
    def setUpClass(cls):
        # One deadline for all four, so the wait stays inside the CTest timeout.
        deadline = time.monotonic() + GATEWAY_STARTUP_TIMEOUT + DISCOVERY_TIMEOUT
        _wait_for_app(PEER_URL, PEER_APP, deadline)
        _wait_for_app(PEER2_URL, PEER2_APP, deadline)
        _wait_for_app(PRIMARY_URL, PEER_APP, deadline)
        _wait_for_app(PRIMARY_URL, PEER2_APP, deadline)

    def test_01_peer_itself_serves_them(self):
        """The peer lists and serves both, so anything missing is dropped."""
        detail = _get(f'{PEER_URL}/apps/{PEER_APP}')
        for name in OFF_ROUTES:
            self.assertIn(name, _capability_names(detail['capabilities']))
            self.assertIn(name, detail)
            response = requests.get(f'{PEER_URL}/apps/{PEER_APP}/{name}', timeout=10)
            self.assertEqual(response.status_code, 200, response.text)

    def test_02_aggregator_drops_them_from_the_peer_detail(self):
        """No capability or link for them in the detail it returns."""
        detail = _get(f'{PRIMARY_URL}/apps/{PEER_APP}')
        for part in OFF_PARTS:
            self.assertNotIn(part, _capability_names(detail['capabilities']), detail)
            self.assertNotIn(part, detail, detail)
        peer_detail = _get(f'{PEER_URL}/apps/{PEER_APP}')
        self.assertEqual(
            _capability_names(detail['capabilities']),
            _capability_names(peer_detail['capabilities']) - set(OFF_PARTS),
        )
        self.assertIn('faults', detail, detail)

    def test_03_aggregator_refuses_them_for_the_peer_entity(self):
        """The aggregator answers 404 not-supported instead of forwarding."""
        for name in OFF_ROUTES:
            response = requests.get(
                f'{PRIMARY_URL}/apps/{PEER_APP}/{name}', timeout=10)
            self.assertEqual(response.status_code, 404, response.text)
            body = response.json()
            self.assertEqual(body['error_code'], 'vendor-error', body)
            self.assertEqual(
                body['vendor_code'], 'x-medkit-resource-not-supported', body)

    def test_04_component_drops_them_from_both_lists(self):
        """A peer Component loses them from x-medkit.capabilities as well."""
        peer_ids = {item['id'] for item in _get(f'{PEER_URL}/components')['items']}
        with_locks = []
        for component_id in sorted(peer_ids):
            peer_detail = _get(f'{PEER_URL}/components/{component_id}')
            x_caps = peer_detail.get('x-medkit', {}).get('capabilities', [])
            if 'locks' in _capability_names(x_caps):
                with_locks.append(component_id)
        self.assertTrue(with_locks, 'no peer Component lists locks in x-medkit')
        for component_id in with_locks:
            detail = _get(f'{PRIMARY_URL}/components/{component_id}')
            x_caps = detail.get('x-medkit', {}).get('capabilities', [])
            self.assertTrue(x_caps, detail)
            self.assertNotIn(None, x_caps, detail)
            for part in OFF_PARTS:
                self.assertNotIn(part, _capability_names(detail['capabilities']), detail)
                self.assertNotIn(part, _capability_names(x_caps), detail)

    def test_05_nothing_dropped_keeps_the_capability_list(self):
        """Nothing is off for the second peer's App: the list is unchanged."""
        peer_detail = _get(f'{PEER2_URL}/apps/{PEER2_APP}')
        self.assertFalse(
            set(OFF_PARTS + ('scripts', 'fault-triggers')) & _capability_names(
                peer_detail['capabilities']),
            'the second peer must list nothing the aggregator turns off')
        detail = _get(f'{PRIMARY_URL}/apps/{PEER2_APP}')
        self.assertNotIn(None, detail['capabilities'], detail)
        self.assertEqual(len(detail['capabilities']), len(peer_detail['capabilities']))
        self.assertEqual(
            _capability_names(detail['capabilities']),
            _capability_names(peer_detail['capabilities']))

    def test_06_docs_of_a_peer_entity_list_what_both_serve(self):
        """Triggers are on here and off at the peer: /docs leaves them out."""
        self.assertTrue(_get(PRIMARY_URL + '/')['capabilities']['triggers'])

        def under(paths, collection):
            return [p for p in paths if re.search(rf'/{collection}(/|$)', p)]

        paths = _get(f'{PRIMARY_URL}/apps/{PEER2_APP}/docs')['paths']
        self.assertTrue(under(paths, 'logs'), paths)
        self.assertEqual(under(paths, 'triggers'), [], 'the peer does not serve triggers')
        response = requests.get(
            f'{PRIMARY_URL}/apps/{PEER2_APP}/triggers/docs', timeout=10)
        self.assertEqual(response.status_code, 404, response.text)
        # The first peer serves triggers: they stay in its App's /docs.
        paths = _get(f'{PRIMARY_URL}/apps/{PEER_APP}/docs')['paths']
        self.assertTrue(under(paths, 'triggers'), paths)

    def assert_not_implemented(self, response):
        self.assertEqual(response.status_code, 501, response.text)
        body = response.json()
        self.assertEqual(body['error_code'], 'not-implemented', body)
        self.assertEqual(body['parameters']['collection'], 'data', body)

    def test_07_watchers_on_off_resource_are_refused_not_forwarded(self):
        """A subscription or trigger on the peer App's data answers 501 here."""
        resource = f'{API_BASE_PATH}/apps/{PEER_APP}/data/pressure'
        response = requests.post(
            f'{PRIMARY_URL}/apps/{PEER_APP}/cyclic-subscriptions',
            json={'resource': resource, 'interval': 'normal', 'duration': 10},
            timeout=10)
        self.assert_not_implemented(response)
        response = requests.post(
            f'{PRIMARY_URL}/apps/{PEER_APP}/triggers',
            json={'resource': resource,
                  'trigger_condition': {'condition_type': 'OnChange'}},
            timeout=10)
        self.assert_not_implemented(response)
        # Anti-vacuous: on a resource served here too, they are forwarded.
        response = requests.post(
            f'{PRIMARY_URL}/apps/{PEER_APP}/triggers',
            json={'resource': f'{API_BASE_PATH}/apps/{PEER_APP}/faults',
                  'trigger_condition': {'condition_type': 'OnChange'}},
            timeout=10)
        self.assertEqual(response.status_code, 201, response.text)
        trigger_url = f"{PRIMARY_URL}/apps/{PEER_APP}/triggers/{response.json()['id']}"
        response = requests.delete(trigger_url, timeout=10)
        self.assertEqual(response.status_code, 204, response.text)

    def test_08_existing_peer_watchers_on_off_resource_are_hidden(self):
        """A data subscription and trigger the peer holds answer 404 here."""
        items = _get(f'{PEER_URL}/apps/{PEER_APP}/data')['items']
        self.assertTrue(items, 'the peer App must have data')
        data_uri = f"{API_BASE_PATH}/apps/{PEER_APP}/data/{items[0]['id']}"
        created = []

        def create(collection, body):
            response = requests.post(
                f'{PEER_URL}/apps/{PEER_APP}/{collection}', json=body, timeout=10)
            self.assertEqual(response.status_code, 201, response.text)
            created.append(f"{PEER_URL}/apps/{PEER_APP}/{collection}/{response.json()['id']}")
            return response.json()['id']

        try:
            data_sub = create('cyclic-subscriptions', {
                'resource': data_uri, 'interval': 'slow', 'duration': 120})
            logs_sub = create('cyclic-subscriptions', {
                'resource': f'{API_BASE_PATH}/apps/{PEER_APP}/logs',
                'interval': 'slow', 'duration': 120})
            # The watcher must survive pressure updates until the peer-presence check.
            data_trigger = create('triggers', {
                'resource': data_uri, 'multishot': True,
                'trigger_condition': {'condition_type': 'OnChange'}})
            cases = (('cyclic-subscriptions', data_sub, logs_sub),
                     ('triggers', data_trigger, None))
            for collection, hidden, shown in cases:
                with self.subTest(collection=collection):
                    ids = [w['id'] for w in _get(
                        f'{PRIMARY_URL}/apps/{PEER_APP}/{collection}')['items']]
                    self.assertNotIn(hidden, ids)
                    if shown is not None:
                        # Anti-vacuous: a watcher on a served resource is listed.
                        self.assertIn(shown, ids)
                    base = f'{PRIMARY_URL}/apps/{PEER_APP}/{collection}/{hidden}'
                    for method, url in (('GET', base), ('GET', base + '/events'),
                                        ('DELETE', base)):
                        # stream: an event stream that was served would not end.
                        with requests.request(method, url, timeout=10, stream=True) as response:
                            self.assertEqual(response.status_code, 404, f'{method} {url}')
                            self.assertEqual(response.json()['error_code'], 'resource-not-found')
            # The peer still holds them: DELETE above was not forwarded.
            for url in created:
                self.assertEqual(requests.get(url, timeout=10).status_code, 200, url)
            # Anti-vacuous: the served one answers at the aggregator.
            self.assertEqual(requests.get(
                f'{PRIMARY_URL}/apps/{PEER_APP}/cyclic-subscriptions/{logs_sub}',
                timeout=10).status_code, 200)
        finally:
            for url in created:
                requests.delete(url, timeout=10)

    def test_09_peer_without_faults_does_not_make_the_fault_list_partial(self):
        """A peer's 404 resource-not-supported on GET /faults is an answer."""
        response = requests.get(f'{PEER2_URL}/faults', timeout=10)
        self.assertEqual(response.status_code, 404, response.text)
        self.assertEqual(response.json()['vendor_code'], 'x-medkit-resource-not-supported')
        body = _get(f'{PRIMARY_URL}/faults')
        x_medkit = body.get('x-medkit', {})
        # The first peer has no fault manager and answers 503: it is the one
        # failed peer, which also shows the list is filled in at all.
        self.assertEqual(x_medkit.get('failed_peers'), ['peer_gateway'], x_medkit)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Check process exit codes."""

    def test_exit_codes(self, proc_info):
        """Every process exits with an allowed code."""
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'Process {info.process_name} exited with {info.returncode}',
            )
