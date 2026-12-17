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

"""A client of an aggregator addresses a renamed peer App by the id served here.

Both gateways declare an App ``shared_sensor``. The aggregator serves the
peer's copy as ``secondary_gateway__shared_sensor``. Both declare a Function
``line`` with one calibration node each, so the merged Function has one local
and one peer member, each with one node. The peer's Component ``remote-ecu``
carries absolute URLs on another host in its ``description`` and ``tags``, and
hosts five Apps, so its configurations are qualified by member; two of them
collide with a primary App and run no node: ``idle_sensor``, and ``door_plc``,
which is external, so its log scope is its bare id. Both declare an
Area ``plant``, where the peer's Component ``brake-ecu`` hosts one node, and a
Function ``aux``, whose peer side is one node with a parameter named
``ns:gain``. The peer's App ``relay`` on ``remote-ecu`` and App ``spare`` on
``spare-ecu`` collide with primary Apps; the ``relay`` node holds parameters
named by their served ids (``secondary_gateway__relay:gain``,
``secondary_gateway__spare:gain``). Both declare a Function ``mixed``, whose peer
side is the ``colon_params`` node and App ``aux_manual``, which has no ROS binding.
``aux_manual`` is on the peer's Component ``manual-ecu`` in Area ``plant``, so the
peer side of ``plant`` is one node and one App without one.
"""

import os
import sys
import tempfile
import time
import unittest
from urllib.parse import quote

from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
import launch_ros.actions
import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_INTERVAL,
    DISCOVERY_TIMEOUT,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_fault_manager_node,
    create_gateway_node,
)

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)

PEER_NAME = 'secondary_gateway'
SHARED = 'shared_sensor'
RENAMED = f'{PEER_NAME}__{SHARED}'
LOCAL_CAL = 'local_calibration'
REMOTE_CAL = 'remote_calibration'
FUNCTION = 'line'
PARAM = 'calibration_offset'
PEER_COMPONENT = 'remote-ecu'
IDLE = 'idle_sensor'
RENAMED_IDLE = f'{PEER_NAME}__{IDLE}'
PLC = 'door_plc'
RENAMED_PLC = f'{PEER_NAME}__{PLC}'
AREA = 'plant'
PLANT_CAL = 'plant_calibration'
AUX = 'aux'
COLON_APP = 'colon_params'
COLON_PARAM = 'ns:gain'
RELAY = 'relay'
RENAMED_RELAY = f'{PEER_NAME}__{RELAY}'
SPARE = 'spare'
RENAMED_SPARE = f'{PEER_NAME}__{SPARE}'
# A Function whose peer side is one node App and one App with no ROS binding.
MIXED = 'mixed'
MANUAL = 'aux_manual'


def _param_node(name, parameters):
    """Python source of a ROS 2 node `name` that declares `parameters`."""
    declares = ''.join(f'node.declare_parameter({key!r}, {value!r})\n'
                       for key, value in parameters.items())
    return (
        'import rclpy\n'
        'from rclpy.executors import ExternalShutdownException\n'
        'rclpy.init()\n'
        f'node = rclpy.create_node({name!r})\n'
        f'{declares}'
        'try:\n'
        '    rclpy.spin(node)\n'
        'except (KeyboardInterrupt, ExternalShutdownException):\n'
        '    pass\n')


# Parameter names holding colons, which rclpy and rclcpp accept.
COLON_NODE = _param_node(COLON_APP, {COLON_PARAM: 2.5})
RELAY_NODE = _param_node(RELAY, {f'{RENAMED_RELAY}:gain': 1.5, f'{RENAMED_SPARE}:gain': 3.5})
# An absolute URL on another host whose path reads like an entity URI.
EXTERNAL_MANUAL = 'https://vendor.example/api/v1/components/ecu/manual'
EXTERNAL_SHEET = f'https://vendor.example/api/v1/components/{PEER_COMPONENT}/datasheet'

PRIMARY_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Primary"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: {AREA}
    name: "Plant"
components:
  - id: primary-ecu
    name: "Primary ECU"
apps:
  - id: {SHARED}
    name: "Shared (primary)"
    is_located_on: primary-ecu
    ros_binding:
      node_name: shared_leaf
      namespace: /powertrain/shared
  - id: {IDLE}
    name: "Idle (primary)"
    is_located_on: primary-ecu
  - id: {PLC}
    name: "Door PLC (primary)"
    is_located_on: primary-ecu
  - id: {RELAY}
    name: "Relay (primary)"
    is_located_on: primary-ecu
  - id: {SPARE}
    name: "Spare (primary)"
    is_located_on: primary-ecu
  - id: {LOCAL_CAL}
    name: "Local Calibration"
    is_located_on: primary-ecu
    ros_binding:
      node_name: calibration
      namespace: /powertrain/engine
functions:
  - id: {FUNCTION}
    name: "Line"
    hosted_by:
      - {LOCAL_CAL}
  - id: {AUX}
    name: "Aux"
    hosted_by:
      - {LOCAL_CAL}
  - id: {MIXED}
    name: "Mixed"
    hosted_by:
      - {LOCAL_CAL}
"""

PEER_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Secondary"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: {AREA}
    name: "Plant"
components:
  - id: {PEER_COMPONENT}
    name: "Remote ECU"
    description: "{EXTERNAL_MANUAL}"
    tags:
      - "{EXTERNAL_SHEET}"
  - id: brake-ecu
    name: "Brake ECU"
    area: {AREA}
  - id: spare-ecu
    name: "Spare ECU"
  - id: manual-ecu
    name: "Manual ECU"
    area: {AREA}
apps:
  - id: {MANUAL}
    name: "Aux Manual"
    is_located_on: manual-ecu
  - id: {SHARED}
    name: "Shared (peer)"
    is_located_on: {PEER_COMPONENT}
    ros_binding:
      node_name: shared_leaf
      namespace: /chassis/shared
  - id: {REMOTE_CAL}
    name: "Remote Calibration"
    is_located_on: {PEER_COMPONENT}
    ros_binding:
      node_name: calibration
      namespace: /chassis/brakes
  - id: {IDLE}
    name: "Idle (peer)"
    is_located_on: {PEER_COMPONENT}
  - id: {PLC}
    name: "Door PLC (peer)"
    is_located_on: {PEER_COMPONENT}
    external: true
  - id: {COLON_APP}
    name: "Colon Params"
    is_located_on: {PEER_COMPONENT}
    ros_binding:
      node_name: {COLON_APP}
      namespace: /chassis/aux
  - id: {RELAY}
    name: "Relay (peer)"
    is_located_on: {PEER_COMPONENT}
    ros_binding:
      node_name: {RELAY}
      namespace: /chassis/relay
  - id: {SPARE}
    name: "Spare (peer)"
    is_located_on: spare-ecu
  - id: {PLANT_CAL}
    name: "Plant Calibration"
    is_located_on: brake-ecu
    ros_binding:
      node_name: calibration
      namespace: /chassis/plant
functions:
  - id: {FUNCTION}
    name: "Line"
    hosted_by:
      - {REMOTE_CAL}
  - id: {AUX}
    name: "Aux"
    hosted_by:
      - {COLON_APP}
  - id: {MIXED}
    name: "Mixed"
    hosted_by:
      - {COLON_APP}
      - {MANUAL}
"""


def _write(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_renamed_forward_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


# A node that a gateway asks for its parameters before its parameter service is discoverable is
# negative-cached. The default TTL (60 s) equals DISCOVERY_TIMEOUT, so a slow start (seen on
# lyrical) hid colon_params for the whole poll. A short TTL lets the next poll ask again.
PARAM_NEGATIVE_CACHE_SEC = 2.0


def generate_test_description():
    peer_env = {'ROS_DOMAIN_ID': str(PEER_DOMAIN_ID)}
    primary = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write(PRIMARY_MANIFEST),
            'discovery.manifest_strict_validation': False,
            'refresh_interval_ms': 1000,
            'parameter_service_negative_cache_sec': PARAM_NEGATIVE_CACHE_SEC,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{PEER_PORT}'],
            'aggregation.peer_names': [PEER_NAME],
        },
    )
    peer = create_gateway_node(
        name='secondary_gateway_node',
        port=PEER_PORT,
        extra_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write(PEER_MANIFEST),
            'discovery.manifest_strict_validation': False,
            'refresh_interval_ms': 1000,
            'parameter_service_negative_cache_sec': PARAM_NEGATIVE_CACHE_SEC,
        },
        extra_env=peer_env,
    )

    def node(executable, name, namespace, env=None):
        return launch_ros.actions.Node(
            package='ros2_medkit_integration_tests', executable=executable, name=name,
            namespace=namespace, output='screen', additional_env=env or {})

    started = [
        node('demo_shared_leaf', 'shared_leaf', '/powertrain/shared'),
        node('demo_shared_leaf', 'shared_leaf', '/chassis/shared', peer_env),
        node('demo_calibration_service', 'calibration', '/powertrain/engine'),
        node('demo_calibration_service', 'calibration', '/chassis/brakes', peer_env),
        node('demo_calibration_service', 'calibration', '/chassis/plant', peer_env),
        ExecuteProcess(
            cmd=[sys.executable, '-c', COLON_NODE, '--ros-args', '-r', '__ns:=/chassis/aux'],
            additional_env=peer_env, output='screen'),
        ExecuteProcess(
            cmd=[sys.executable, '-c', RELAY_NODE, '--ros-args', '-r', '__ns:=/chassis/relay'],
            additional_env=peer_env, output='screen'),
        create_fault_manager_node(rosbag_enabled=False),
        create_fault_manager_node(rosbag_enabled=False, extra_env=peer_env),
    ]
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN_ID)),
            primary, peer, *started,
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': primary, 'peer_gateway': peer},
    )


def _online(base_url):
    try:
        response = requests.get(f'{base_url}/apps', timeout=5)
    except requests.RequestException:
        return set()
    if response.status_code != 200:
        return set()
    return {
        item.get('id') for item in response.json().get('items', [])
        if item.get('x-medkit', {}).get('is_online')
    }


def _lists_reading_and_an_operation(app_url):
    try:
        data = requests.get(f'{app_url}/data', timeout=5)
        operations = requests.get(f'{app_url}/operations', timeout=5)
    except requests.RequestException:
        return False
    if data.status_code != 200 or operations.status_code != 200:
        return False
    topics = [item.get('id') or '' for item in data.json().get('items', [])]
    return any(t.endswith('reading') for t in topics) and bool(operations.json().get('items'))


def _lists_parameter(app_url, name):
    try:
        response = requests.get(f'{app_url}/configurations', timeout=5)
    except requests.RequestException:
        return False
    if response.status_code != 200:
        return False
    return name in [item.get('name') for item in response.json().get('items', [])]


def _ids(base_url):
    try:
        response = requests.get(f'{base_url}/apps', timeout=5)
    except requests.RequestException:
        return set()
    if response.status_code != 200:
        return set()
    return {item.get('id') for item in response.json().get('items', [])}


class TestRenamedPeerEntityForwarding(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while time.monotonic() < deadline:
            if ({SHARED, LOCAL_CAL} <= _online(PRIMARY_URL)
                    and {SHARED, REMOTE_CAL} <= _online(PEER_URL)
                    and {RENAMED, REMOTE_CAL} <= _ids(PRIMARY_URL)):
                break
            time.sleep(DISCOVERY_INTERVAL)
        else:
            raise AssertionError(
                f'not merged: primary {_ids(PRIMARY_URL)}, peer online {_online(PEER_URL)}')
        # A node is online before the graph lists its own publisher and service.
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while not _lists_reading_and_an_operation(f'{PRIMARY_URL}/apps/{RENAMED}'):
            if time.monotonic() >= deadline:
                raise AssertionError(f'{RENAMED} never listed its reading topic and an operation')
            time.sleep(DISCOVERY_INTERVAL)
        # The relay node is online before its parameter service answers. A read in that
        # gap is negative-cached by the peer for PARAM_NEGATIVE_CACHE_SEC, and a test that
        # reads once then gets 503 "(cached)". Wait until the peer reads it directly.
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while not _lists_parameter(f'{PEER_URL}/apps/{RELAY}', f'{RENAMED_SPARE}:gain'):
            if time.monotonic() >= deadline:
                raise AssertionError(f'the peer never read the parameters of {RELAY}')
            time.sleep(DISCOVERY_INTERVAL)
        # The merged Function lists the peer's parameter one fan-out after the merge.
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while time.monotonic() < deadline:
            try:
                response = requests.get(
                    f'{PRIMARY_URL}/functions/{FUNCTION}/configurations', timeout=15)
                if response.status_code == 200:
                    names = [item.get('name') for item in response.json().get('items', [])]
                    if names.count(PARAM) >= 2:
                        break
            except requests.RequestException:
                pass
            time.sleep(DISCOVERY_INTERVAL)

    # ------------------------------------------------------- request bodies

    def _create(self, collection, resource, extra):
        response = requests.post(
            f'{PRIMARY_URL}/apps/{RENAMED}/{collection}',
            json={'resource': resource, **extra}, timeout=15)
        if response.status_code == 201:
            self.addCleanup(
                requests.delete,
                f'{PRIMARY_URL}/apps/{RENAMED}/{collection}/{response.json()["id"]}',
                timeout=15)
        return response

    def _create_trigger(self):
        return self._create(
            'triggers', f'{API_BASE_PATH}/apps/{RENAMED}/faults',
            {'trigger_condition': {'condition_type': 'OnChange'}, 'multishot': True})

    def _create_subscription(self):
        return self._create(
            'cyclic-subscriptions', f'{API_BASE_PATH}/apps/{RENAMED}/faults',
            {'interval': 'normal', 'duration': 60})

    def test_a_trigger_on_the_renamed_app_is_created_with_its_served_resource(self):
        response = self._create_trigger()
        self.assertEqual(response.status_code, 201, response.text)

    def test_a_subscription_on_the_renamed_app_is_created_with_its_served_resource(self):
        response = self._create_subscription()
        self.assertEqual(response.status_code, 201, response.text)

    def test_a_trigger_created_with_the_peers_own_id_is_accepted(self):
        response = self._create(
            'triggers', f'{API_BASE_PATH}/apps/{SHARED}/faults',
            {'trigger_condition': {'condition_type': 'OnChange'}, 'multishot': True})
        self.assertEqual(response.status_code, 201, response.text)

    def test_a_refused_resource_is_echoed_as_the_client_sent_it(self):
        sent = f'{API_BASE_PATH}/apps/{RENAMED}'
        response = self._create(
            'triggers', sent, {'trigger_condition': {'condition_type': 'OnChange'}})
        self.assertEqual(response.status_code, 400, response.text)
        body = response.json()
        self.assertEqual(body.get('vendor_code'), 'x-medkit-invalid-resource-uri', body)
        self.assertEqual(body.get('parameters', {}).get('value'), sent, body)

    # -------------------------------------------------------- answer bodies

    def test_a_trigger_answer_names_the_served_entity(self):
        response = self._create_trigger()
        self.assertEqual(response.status_code, 201, response.text)
        body = response.json()
        self.assertEqual(
            response.headers.get('Location'),
            f'{API_BASE_PATH}/apps/{RENAMED}/triggers/{body["id"]}')
        self.assertEqual(
            body.get('observed_resource'), f'{API_BASE_PATH}/apps/{RENAMED}/faults', body)
        self.assertEqual(
            body.get('event_source'),
            f'{API_BASE_PATH}/apps/{RENAMED}/triggers/{body["id"]}/events', body)

    def test_a_subscription_answer_names_the_served_entity(self):
        response = self._create_subscription()
        self.assertEqual(response.status_code, 201, response.text)
        body = response.json()
        self.assertEqual(
            body.get('observed_resource'), f'{API_BASE_PATH}/apps/{RENAMED}/faults', body)
        self.assertEqual(
            body.get('event_source'),
            f'{API_BASE_PATH}/apps/{RENAMED}/cyclic-subscriptions/{body["id"]}/events', body)

    def test_collection_answers_name_the_served_entity(self):
        # An App's log list names no entity (log_handlers), the others do.
        for collection in ('data', 'operations', 'configurations', 'faults', 'logs'):
            with self.subTest(collection=collection):
                response = requests.get(f'{PRIMARY_URL}/apps/{RENAMED}/{collection}', timeout=15)
                self.assertEqual(response.status_code, 200, response.text)
                body = response.json()
                named = [body.get('x-medkit', {}).get('entity_id')] + [
                    item.get('x-medkit', {}).get('entity_id')
                    for item in body.get('items', []) if isinstance(item, dict)]
                named = [entity for entity in named if entity is not None]
                if collection != 'logs':
                    self.assertTrue(named, f'the {collection} answer names no entity: {body}')
                self.assertEqual(set(named) - {RENAMED}, set(), body)

    def test_an_error_answer_names_the_served_entity(self):
        response = requests.get(
            f'{PRIMARY_URL}/apps/{RENAMED}/configurations/no_such_parameter', timeout=15)
        self.assertEqual(response.status_code, 404, response.text)
        self.assertEqual(
            response.json().get('parameters', {}).get('entity_id'), RENAMED, response.text)

    def test_an_operation_detail_names_the_served_entity(self):
        listed = requests.get(f'{PRIMARY_URL}/apps/{RENAMED}/operations', timeout=15).json()
        ids = [item.get('id') for item in listed.get('items', [])]
        self.assertTrue(ids, listed)
        response = requests.get(
            f'{PRIMARY_URL}/apps/{RENAMED}/operations/{quote(ids[0], safe="")}', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(
            response.json().get('item', {}).get('x-medkit', {}).get('entity_id'), RENAMED,
            response.text)

    def test_a_data_read_names_the_served_entity(self):
        items = requests.get(f'{PRIMARY_URL}/apps/{RENAMED}/data', timeout=15).json()
        ids = [i.get('id') for i in items.get('items', [])]
        reading = [i for i in ids if i and i.endswith('reading')]
        self.assertTrue(reading, ids)
        response = requests.get(
            f'{PRIMARY_URL}/apps/{RENAMED}/data/{quote(reading[0], safe="")}', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(
            response.json().get('x-medkit', {}).get('entity_id'), RENAMED, response.text)

    # ------------------------------------ configurations of a forwarded entity

    def _remote_ecu_item(self, source, name=None):
        response = requests.get(
            f'{PRIMARY_URL}/components/{PEER_COMPONENT}/configurations', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        # A name with a slash is not one path segment.
        items = [
            item for item in response.json().get('items', [])
            if item.get('x-medkit', {}).get('source') == source
            and '/' not in item.get('name', '/') and name in (None, item.get('name'))]
        self.assertTrue(items, response.text)
        return items[0]

    def _remote_ecu_value(self, config_id):
        return requests.get(
            f'{PRIMARY_URL}/components/{PEER_COMPONENT}/configurations/'
            f'{quote(config_id, safe="")}', timeout=15)

    def test_a_forwarded_configuration_id_names_its_member_as_served_and_addresses_it(self):
        item = self._remote_ecu_item(RENAMED, 'use_sim_time')
        self.assertEqual(item.get('id'), f'{RENAMED}:{item.get("name")}', item)
        response = self._remote_ecu_value(item['id'])
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json()['id'], item['id'], response.text)
        written = requests.put(
            f'{PRIMARY_URL}/components/{PEER_COMPONENT}/configurations/'
            f'{quote(item["id"], safe="")}', json={'data': False}, timeout=15)
        self.assertEqual(written.status_code, 200, written.text)
        self.assertEqual(written.json()['id'], item['id'], written.text)

    def test_a_parameter_named_by_its_apps_served_id_is_read_on_that_app(self):
        config_id = f'{RENAMED_RELAY}:gain'
        response = requests.get(
            f'{PRIMARY_URL}/apps/{RENAMED_RELAY}/configurations/{quote(config_id, safe="")}',
            timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json().get('data'), 1.5, response.text)

    def test_a_parameter_named_by_a_non_members_served_id_is_read_on_a_component(self):
        response = self._remote_ecu_value(f'{RENAMED_SPARE}:gain')
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json().get('data'), 3.5, response.text)

    def test_a_forwarded_configuration_value_names_its_app_as_served(self):
        name = self._remote_ecu_item(RENAMED).get('name')
        # A member half in the peer's own id is sent as it is and names the peer's App.
        response = self._remote_ecu_value(f'{SHARED}:{name}')
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(
            response.json().get('x-medkit', {}).get('source_app'), RENAMED, response.text)
        # A member of the Component that runs no node: the peer names it in its refusal.
        missing = self._remote_ecu_value(f'{RENAMED_IDLE}:{PARAM}')
        self.assertEqual(missing.status_code, 404, missing.text)
        self.assertEqual(
            missing.json().get('parameters', {}).get('source_app'), RENAMED_IDLE, missing.text)

    def test_a_forwarded_log_list_names_its_sources_as_served(self):
        response = requests.get(f'{PRIMARY_URL}/components/{PEER_COMPONENT}/logs', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        sources = response.json().get('x-medkit', {}).get('aggregation_sources', [])
        self.assertIn(RENAMED_PLC, sources)
        self.assertNotIn(PLC, sources)
        # A node FQN is not an entity id and is passed on as the peer wrote it.
        self.assertIn('/chassis/brakes/calibration', sources)

    def test_a_forwarded_fault_list_names_its_sources_as_served(self):
        response = requests.get(f'{PRIMARY_URL}/components/{PEER_COMPONENT}/faults', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        sources = response.json().get('x-medkit', {}).get('aggregation_sources', [])
        self.assertIn(RENAMED_PLC, sources)
        self.assertNotIn(PLC, sources)
        self.assertIn('/chassis/brakes/calibration', sources)

    # ------------------------------------------- merged function parameters

    def _put(self, base, entity_path, config_id, value):
        return requests.put(
            f'{base}/{entity_path}/configurations/{quote(config_id, safe="")}',
            json={'data': value}, timeout=15)

    def _get(self, base, entity_path, config_id):
        response = requests.get(
            f'{base}/{entity_path}/configurations/{quote(config_id, safe="")}', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        return response.json().get('data')

    def _listed(self):
        response = requests.get(f'{PRIMARY_URL}/functions/{FUNCTION}/configurations', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        return [item for item in response.json().get('items', []) if item.get('name') == PARAM]

    def test_a_merged_function_lists_one_id_per_parameter(self):
        ids = [item.get('id') for item in self._listed()]
        self.assertEqual(len(ids), 2, ids)
        self.assertEqual(len(set(ids)), 2, f'one id offered for two parameters: {ids}')

    def _listed_by(self, entity_path, source):
        """Poll the configurations of `entity_path` until it lists an item of `source`."""
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        items = []
        while time.monotonic() < deadline:
            response = requests.get(f'{PRIMARY_URL}/{entity_path}/configurations', timeout=15)
            if response.status_code == 200:
                items = response.json().get('items', [])
                mine = [i for i in items if i.get('x-medkit', {}).get('source') == source]
                if mine:
                    return mine
            time.sleep(DISCOVERY_INTERVAL)
        self.fail(f'{entity_path} lists nothing of {source}: {[i.get("id") for i in items]}')

    def _value(self, entity_path, config_id):
        response = requests.get(
            f'{PRIMARY_URL}/{entity_path}/configurations/{quote(config_id, safe="")}', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        return response.json()

    def test_a_merged_area_lists_the_parameters_of_a_one_node_peer(self):
        ids = [item.get('id') for item in self._listed_by(f'areas/{AREA}', PLANT_CAL)]
        self.assertIn(f'{PLANT_CAL}:{PARAM}', ids)
        value = self._value(f'areas/{AREA}', f'{PLANT_CAL}:{PARAM}')
        node = value.get('x-medkit', {}).get('ros2', {}).get('node')
        self.assertEqual(node, '/chassis/plant/calibration', value)

    def test_a_colon_named_parameter_of_a_one_node_peer_is_listed_and_addressed(self):
        ids = [item.get('id') for item in self._listed_by(f'functions/{AUX}', COLON_APP)]
        self.assertIn(f'{COLON_APP}:{COLON_PARAM}', ids)
        value = self._value(f'functions/{AUX}', f'{COLON_APP}:{COLON_PARAM}')
        self.assertEqual(value.get('data'), 2.5, value)

    def _poll(self, url, check):
        """GET `url` until `check` returns a truthy value for its 200 body; return it."""
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        body = None
        while time.monotonic() < deadline:
            response = requests.get(url, timeout=15)
            if response.status_code == 200:
                body = response.json()
                result = check(body)
                if result:
                    return result
            time.sleep(DISCOVERY_INTERVAL)
        self.fail(f'{url} never matched: {body}')

    def test_a_peer_side_of_one_node_and_a_nodeless_app_lists_the_nodes_parameters(self):
        # The peer lists the parameter bare: its side of `mixed` has one node.
        peer_body = self._poll(
            f'{PEER_URL}/functions/{MIXED}/configurations',
            lambda body: body if any(
                i.get('name') == COLON_PARAM for i in body.get('items', [])) else None)
        peer_items = [i for i in peer_body['items'] if i.get('name') == COLON_PARAM]
        self.assertEqual(peer_items[0].get('id'), COLON_PARAM, peer_items)
        self.assertIsNone(peer_items[0].get('x-medkit', {}).get('source'), peer_items)
        # The peer's list envelope names the App the parameter is read from.
        owners = {p.get('x-medkit', {}).get('source')
                  for p in peer_body.get('x-medkit', {}).get('parameters', [])
                  if p.get('name') == COLON_PARAM}
        self.assertEqual(owners, {COLON_APP}, peer_body.get('x-medkit'))
        # Both peer Apps are members of the merged Function here.
        self._poll(
            f'{PRIMARY_URL}/functions/{MIXED}/hosts',
            lambda body: {COLON_APP, MANUAL} <= {i.get('id') for i in body.get('items', [])})
        # One answer the peer took part in.
        answer = self._poll(
            f'{PRIMARY_URL}/functions/{MIXED}/configurations',
            lambda body: body if not body.get('x-medkit', {}).get('failed_peers')
            and any(i.get('name') == PARAM for i in body.get('items', [])) else None)
        ids = [item.get('id') for item in answer.get('items', [])]
        self.assertIn(f'{COLON_APP}:{COLON_PARAM}', ids,
                      f'peer parameter not listed: {ids}, x-medkit {answer.get("x-medkit")}')
        self.assertNotIn('peer_dropped_items', answer.get('x-medkit', {}), answer.get('x-medkit'))
        value = self._value(f'functions/{MIXED}', f'{COLON_APP}:{COLON_PARAM}')
        self.assertEqual(value.get('data'), 2.5, value)

    def test_each_listed_configuration_id_writes_the_node_that_listed_it(self):
        listed = self._listed()
        peer_items = [
            item for item in listed if item.get('x-medkit', {}).get('source') == REMOTE_CAL]
        self.assertEqual(len(peer_items), 1, f'the peer item names no member: {listed}')
        self.assertEqual(peer_items[0].get('id'), f'{REMOTE_CAL}:{PARAM}', listed)
        local_ids = [item.get('id') for item in listed if item is not peer_items[0]]
        self.assertEqual(len(local_ids), 1, listed)

        self.assertEqual(self._put(PEER_URL, f'apps/{REMOTE_CAL}', PARAM, 1.0).status_code, 200)
        self.assertEqual(self._put(PRIMARY_URL, f'apps/{LOCAL_CAL}', PARAM, 2.0).status_code, 200)

        response = self._put(PRIMARY_URL, f'functions/{FUNCTION}', peer_items[0]['id'], 9.5)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(self._get(PEER_URL, f'apps/{REMOTE_CAL}', PARAM), 9.5)
        self.assertEqual(self._get(PRIMARY_URL, f'apps/{LOCAL_CAL}', PARAM), 2.0)

        response = self._put(PRIMARY_URL, f'functions/{FUNCTION}', local_ids[0], 7.5)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(self._get(PRIMARY_URL, f'apps/{LOCAL_CAL}', PARAM), 7.5)
        self.assertEqual(self._get(PEER_URL, f'apps/{REMOTE_CAL}', PARAM), 9.5)

    # -------------------------------------------------- external absolute URL

    def test_an_external_absolute_url_in_a_forwarded_detail_is_left_as_sent(self):
        peer = requests.get(f'{PEER_URL}/components/{PEER_COMPONENT}', timeout=15)
        self.assertEqual(peer.status_code, 200, peer.text)
        self.assertEqual(peer.json().get('description'), EXTERNAL_MANUAL, peer.text)
        response = requests.get(f'{PRIMARY_URL}/components/{PEER_COMPONENT}', timeout=15)
        self.assertEqual(response.status_code, 200, response.text)
        body = response.json()
        self.assertEqual(body.get('description'), EXTERNAL_MANUAL, body)
        self.assertEqual(body.get('tags'), [EXTERNAL_SHEET], body)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with code {info.returncode}')
