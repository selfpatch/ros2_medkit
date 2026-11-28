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

"""What a gateway serves of a silent peer's retained groupings.

The primary aggregates one peer, which is killed and then replaced on the same
port and domain. The primary starts once the peer serves its App's topic, so
every declaration the primary retains of the peer lists that topic. The peer
declares a peer-only Area ``peer_zone`` and a peer-only Function
``peer_only_fn``. Both keep one reachable member while the peer is silent: the
parent Component ``vehicle-ecu``, which the primary declares too and serves
itself.

1 The peer is killed; the Area and the Function report ``available: false``.
2 Their details answer 200 from the retained declaration; a retained App's
  detail answers 504, by its id and by its list ``href``.
3 An App the peer only discovered at runtime leaves the tree and answers 404.
4 A shared Function's data list still lists the peer's retained topic, marked
  ``available: false``, and the answer is ``partial``.
5 A write on the retained Area or Function answers 504 ``not-responding``; a
  read of a collection its members serve is still served.
6 The replacement peer answers; the groupings are available again.
7 Nothing was created on the groupings while the peer was silent, and a trigger
  created on them now reaches the peer: it can be read and removed.
8 A trigger is created on each grouping while the peer answers, and the peer
  is killed. The collections a grouping holds itself - its triggers and its
  bulk data - are on the peer, so each read of them answers 504
  ``not-responding``.
"""

import os
import signal
import tempfile
import time
import unittest

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_demo_nodes, create_gateway_node

PRIMARY_PORT = get_test_port(0)
PEER_PORT = get_test_port(1)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
PEER_URL = f'http://localhost:{PEER_PORT}{API_BASE_PATH}'
PRIMARY_DOMAIN_ID = get_test_domain_id(0)
PEER_DOMAIN_ID = get_test_domain_id(1)
PEER_NAME = 'secondary_gateway'

PEER_ZONE = 'peer_zone'
PEER_ONLY_FN = 'peer_only_fn'
SHARED_FN = 'shared_fn'
PARENT = 'vehicle-ecu'
PEER_SUB = 'brake-ecu'
PEER_APP = 'pressure_sensor'
PEER_TOPIC = '/chassis/brakes/pressure'
PEER_RUNTIME_APP = 'rpm_sensor'
LOCAL_APP = 'temp_sensor'

GATE = os.path.join(tempfile.gettempdir(), f'medkit_retained_groupings_gate_{os.getpid()}')
PRIMARY_GATE = os.path.join(tempfile.gettempdir(),
                            f'medkit_retained_groupings_primary_{os.getpid()}')
TIMEOUT = 90.0
_KILLED_PIDS = set()

PRIMARY_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Primary"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
components:
  - id: {PARENT}
    name: "Vehicle ECU"
apps:
  - id: {LOCAL_APP}
    name: "Engine Temperature Sensor"
    is_located_on: {PARENT}
    ros_binding:
      node_name: temp_sensor
      namespace: /powertrain/engine
functions:
  - id: {SHARED_FN}
    name: "Shared Function"
"""

PEER_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Peer"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
areas:
  - id: {PEER_ZONE}
    name: "Peer Zone"
components:
  - id: {PARENT}
    name: "Vehicle ECU"
    area: {PEER_ZONE}
  - id: {PEER_SUB}
    name: "Brake ECU"
    area: {PEER_ZONE}
    parent_component_id: {PARENT}
apps:
  - id: {PEER_APP}
    name: "Brake Pressure Sensor"
    is_located_on: {PEER_SUB}
    ros_binding:
      node_name: pressure_sensor
      namespace: /chassis/brakes
functions:
  - id: {PEER_ONLY_FN}
    name: "Peer Only Function"
    hosted_by:
      - {PARENT}
  - id: {SHARED_FN}
    name: "Shared Function"
    hosted_by:
      - {PEER_APP}
"""


def _write(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='medkit_retained_groupings_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def _remove_gates():
    for path in (GATE, PRIMARY_GATE):
        if os.path.exists(path):
            try:
                os.unlink(path)
            except OSError:
                pass


def _gate(path, name):
    return ExecuteProcess(cmd=['sh', '-c', f'while [ ! -e "{path}" ]; do sleep 0.2; done'],
                          name=name, output='screen')


def generate_test_description():
    peer_env = {'ROS_DOMAIN_ID': str(PEER_DOMAIN_ID)}
    peer_params = {
        'discovery.mode': 'hybrid',
        'discovery.manifest_path': _write(PEER_MANIFEST),
        'discovery.manifest_strict_validation': False,
    }
    primary = create_gateway_node(
        port=PRIMARY_PORT,
        extra_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write(PRIMARY_MANIFEST),
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 5000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{PEER_PORT}'],
            'aggregation.peer_names': [PEER_NAME],
        },
    )
    peer = create_gateway_node(name='retained_groupings_peer', port=PEER_PORT,
                               extra_params=peer_params,
                               extra_env=peer_env)
    replacement = create_gateway_node(name='retained_groupings_peer_again', port=PEER_PORT,
                                      extra_params=peer_params, extra_env=peer_env)
    gate = _gate(GATE, 'retained_groupings_gate')
    primary_gate = _gate(PRIMARY_GATE, 'retained_groupings_primary_gate')
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(PRIMARY_DOMAIN_ID)),
            peer,
            primary_gate,
            RegisterEventHandler(OnProcessExit(target_action=primary_gate, on_exit=[primary])),
            gate,
            RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=[replacement])),
            *create_demo_nodes([LOCAL_APP], lidar_faulty=False),
            *create_demo_nodes([PEER_APP, PEER_RUNTIME_APP], lidar_faulty=False,
                               extra_env=peer_env),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'gateway_node': primary, 'peer_gateway': peer, 'replacement_gateway': replacement},
    )


def _poll(predicate, timeout=TIMEOUT, interval=0.25):
    deadline = time.monotonic() + timeout
    while True:
        value = predicate()
        if value is not None:
            return value
        if time.monotonic() >= deadline:
            return None
        time.sleep(interval)


def _get(path):
    return requests.get(f'{PRIMARY_URL}{path}', timeout=15)


def _ids(path):
    try:
        r = _get(path)
    except requests.exceptions.RequestException:
        return set()
    if r.status_code != 200:
        return set()
    return {item.get('id') for item in r.json().get('items', [])}


def _x_medkit(path):
    r = _get(path)
    return r.json().get('x-medkit', {}) if r.status_code == 200 else None


def _trigger_body(collection, entity_id):
    return {
        'resource': f'/api/v1/{collection}/{entity_id}/data',
        'trigger_condition': {'condition_type': 'OnChange'},
        'multishot': True,
        'lifetime': 600,
    }


class TestSilentPeerRetainedGroupings(unittest.TestCase):

    triggers = {}
    silent_observed = False
    recovered = False

    @classmethod
    def setUpClass(cls):
        cls.addClassCleanup(_remove_gates)
        _remove_gates()

        def peer_serves_topic():
            try:
                r = requests.get(f'{PEER_URL}/apps/{PEER_APP}/data', timeout=5)
            except requests.exceptions.RequestException:
                return None
            items = r.json().get('items', []) if r.status_code == 200 else []
            topics = {i.get('x-medkit', {}).get('ros2', {}).get('topic') for i in items}
            return True if PEER_TOPIC in topics else None

        if not _poll(peer_serves_topic):
            raise AssertionError(f'the peer never served {PEER_TOPIC} for {PEER_APP}')
        with open(PRIMARY_GATE, 'w', encoding='utf-8') as gate:
            gate.write('open')
        merged = _poll(lambda: True if (
            {LOCAL_APP, PEER_APP, PEER_RUNTIME_APP} <= _ids('/apps')
            and PEER_ZONE in _ids('/areas')
            and PEER_ONLY_FN in _ids('/functions')
            and PARENT in _ids(f'/areas/{PEER_ZONE}/components')) else None)
        if not merged:
            raise AssertionError(
                f'merge incomplete: apps={_ids("/apps")} areas={_ids("/areas")} '
                f'functions={_ids("/functions")} zone={_ids(f"/areas/{PEER_ZONE}/components")}')

    def test_1_kill_the_peer(self, peer_gateway):
        pid = peer_gateway.process_details['pid']
        _KILLED_PIDS.add(pid)
        os.kill(pid, signal.SIGKILL)
        marked = _poll(lambda: True if (
            (_x_medkit(f'/areas/{PEER_ZONE}') or {}).get('available') is False
            and (_x_medkit(f'/functions/{PEER_ONLY_FN}') or {}).get('available') is False)
            else None)
        self.assertTrue(marked, f'zone={_get(f"/areas/{PEER_ZONE}").text} '
                                f'fn={_get(f"/functions/{PEER_ONLY_FN}").text}')
        type(self).silent_observed = True

    def test_2_details_answer_by_type_while_silent(self):
        self.assertTrue(self.silent_observed)
        area = _get(f'/areas/{PEER_ZONE}')
        function = _get(f'/functions/{PEER_ONLY_FN}')
        app = _get(f'/apps/{PEER_APP}')
        self.assertEqual(area.status_code, 200, area.text)
        self.assertEqual(function.status_code, 200, function.text)
        self.assertEqual(app.status_code, 504, app.text)
        self.assertEqual(app.json().get('error_code'), 'not-responding', app.text)
        items = _get('/apps').json().get('items', [])
        href = next(i.get('href') for i in items if i.get('id') == PEER_APP)
        via_href = requests.get(f'http://localhost:{PRIMARY_PORT}{href}', timeout=15)
        self.assertEqual(via_href.status_code, 504, via_href.text)

    def test_3_a_runtime_app_of_the_silent_peer_leaves_the_tree(self):
        self.assertTrue(self.silent_observed)
        gone = _poll(lambda: True if PEER_RUNTIME_APP not in _ids('/apps') else None)
        self.assertTrue(gone, f'{PEER_RUNTIME_APP} still listed')
        r = _get(f'/apps/{PEER_RUNTIME_APP}/data')
        self.assertEqual(r.status_code, 404, r.text)

    def test_4_a_retained_topic_is_listed_unavailable_in_a_partial_answer(self):
        self.assertTrue(self.silent_observed)
        r = _get(f'/functions/{SHARED_FN}/data')
        self.assertEqual(r.status_code, 200, r.text)
        body = r.json()
        topics = [i for i in body.get('items', [])
                  if i.get('x-medkit', {}).get('ros2', {}).get('topic') == PEER_TOPIC]
        self.assertTrue(topics, body)
        for topic in topics:
            self.assertIs(topic.get('x-medkit', {}).get('available'), False, topic)
        self.assertIs(body.get('x-medkit', {}).get('partial'), True, body.get('x-medkit'))

    def test_5_a_write_on_a_retained_grouping_answers_504(self):
        self.assertTrue(self.silent_observed)
        for collection, entity_id in (('areas', PEER_ZONE), ('functions', PEER_ONLY_FN)):
            r = requests.post(f'{PRIMARY_URL}/{collection}/{entity_id}/triggers',
                              json=_trigger_body(collection, entity_id), timeout=15)
            if r.status_code == 201:
                type(self).triggers[(collection, entity_id)] = r.json()['id']
            self.assertEqual(r.status_code, 504,
                             f'POST {collection}/{entity_id}/triggers: {r.text}')
            self.assertEqual(r.json().get('error_code'), 'not-responding', r.text)
            served = _get(f'/{collection}/{entity_id}/data')
            self.assertEqual(served.status_code, 200,
                             f'GET {collection}/{entity_id}/data: {served.text}')

    def test_6_peer_returns(self):
        self.assertTrue(self.silent_observed)
        with open(GATE, 'w', encoding='utf-8') as gate:
            gate.write('open')

        def recovered():
            zone = _x_medkit(f'/areas/{PEER_ZONE}')
            fn = _x_medkit(f'/functions/{PEER_ONLY_FN}')
            app = _get(f'/apps/{PEER_APP}')
            if zone is not None and 'available' not in zone and fn is not None \
                    and 'available' not in fn and app.status_code == 200:
                return True
            return None

        self.assertTrue(_poll(recovered), f'zone={_get(f"/areas/{PEER_ZONE}").text}')
        type(self).recovered = True

    def test_7_a_trigger_on_a_grouping_belongs_to_the_peer_that_answers_for_it(self):
        """A trigger made here while the peer was silent is unknown to it once it answers."""
        self.assertTrue(self.recovered)
        orphans = []
        for (collection, entity_id), trig_id in self.triggers.items():
            got = _get(f'/{collection}/{entity_id}/triggers/{trig_id}')
            deleted = requests.delete(f'{PRIMARY_URL}/{collection}/{entity_id}/triggers/{trig_id}',
                                      timeout=15)
            if got.status_code != 200 or deleted.status_code != 204:
                orphans.append((collection, got.status_code, deleted.status_code))
        self.assertEqual(orphans, [],
                         'triggers created while the peer was silent cannot be read or removed')

        for collection, entity_id in (('areas', PEER_ZONE), ('functions', PEER_ONLY_FN)):
            created = requests.post(f'{PRIMARY_URL}/{collection}/{entity_id}/triggers',
                                    json=_trigger_body(collection, entity_id), timeout=15)
            self.assertEqual(created.status_code, 201,
                             f'POST {collection}/{entity_id}/triggers: {created.text}')
            trig_id = created.json()['id']
            got = _get(f'/{collection}/{entity_id}/triggers/{trig_id}')
            self.assertEqual(got.status_code, 200, got.text)
            deleted = requests.delete(f'{PRIMARY_URL}/{collection}/{entity_id}/triggers/{trig_id}',
                                      timeout=15)
            self.assertEqual(deleted.status_code, 204, deleted.text)

    def test_8_a_retained_groupings_own_collections_answer_504(self, replacement_gateway):
        """A grouping's triggers and bulk data are held by its peer, not by its members."""
        self.assertTrue(self.recovered)
        created = {}
        for collection, entity_id in (('areas', PEER_ZONE), ('functions', PEER_ONLY_FN)):
            r = requests.post(f'{PRIMARY_URL}/{collection}/{entity_id}/triggers',
                              json=_trigger_body(collection, entity_id), timeout=15)
            self.assertEqual(r.status_code, 201,
                             f'POST {collection}/{entity_id}/triggers: {r.text}')
            created[(collection, entity_id)] = r.json()['id']

        pid = replacement_gateway.process_details['pid']
        _KILLED_PIDS.add(pid)
        os.kill(pid, signal.SIGKILL)
        marked = _poll(lambda: True if (
            (_x_medkit(f'/areas/{PEER_ZONE}') or {}).get('available') is False
            and (_x_medkit(f'/functions/{PEER_ONLY_FN}') or {}).get('available') is False)
            else None)
        self.assertTrue(marked, f'zone={_get(f"/areas/{PEER_ZONE}").text}')

        for (collection, entity_id), trig_id in created.items():
            base = f'/{collection}/{entity_id}'
            for path in (f'{base}/triggers/{trig_id}', f'{base}/triggers', f'{base}/bulk-data'):
                r = _get(path)
                self.assertEqual(r.status_code, 504, f'GET {path}: {r.text}')
                self.assertEqual(r.json().get('error_code'), 'not-responding', r.text)
            events = requests.get(f'{PRIMARY_URL}{base}/triggers/{trig_id}/events',
                                  stream=True, timeout=15)
            try:
                self.assertEqual(events.status_code, 504, f'GET {base}/triggers/{trig_id}/events')
            finally:
                events.close()
            served = _get(f'{base}/data')
            self.assertEqual(served.status_code, 200, f'GET {base}/data: {served.text}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            allowed = set(ALLOWED_EXIT_CODES)
            if info.pid in _KILLED_PIDS:
                allowed.add(-9)
            self.assertIn(info.returncode, allowed,
                          f'{info.process_name} exited with code {info.returncode}')
        _remove_gates()
