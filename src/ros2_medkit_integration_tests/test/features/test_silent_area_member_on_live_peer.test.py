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

"""A silent peer's Area whose Component a live peer serves.

The primary aggregates two peers, in this order: ``zone_peer`` declares the
Area ``zone_a`` and the Component ``shared_ecu`` in it; ``serving_peer``
declares ``shared_ecu`` too, with the Apps ``pressure_sensor``, which logs, and
``lidar_sensor``, which reports a fault and has parameters. Both run on the
serving peer's domain, next to its fault manager.

1 While both peers answer, the Area's logs, faults and configurations are read
  and recorded.
2 ``zone_peer`` is killed. ``zone_a`` is retained with ``available: false``;
  ``shared_ecu`` stays served by ``serving_peer``, and its logs answer
  through the primary.
3-5 ``/areas/zone_a/logs``, ``faults`` and ``configurations`` answer 200 with
  the items of the Apps on ``serving_peer``: a member another peer serves is
  asked on its own route there. The answer is partial and names ``zone_peer``.
6 ``/areas/zone_a/operations`` lists the operations of ``lidar_sensor`` as
  ``serving_peer`` lists them, each once. Its ``calibrate`` is started through
  that member on the primary with the id the Area lists, and the answer comes
  from the node on the serving peer's domain. The Area itself takes no write.
7 ``serving_peer`` is killed too. No member can be reached, and the Area's logs
  answer ``504 not-responding``.
"""

import os
import signal
import tempfile
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
import launch_testing
import launch_testing.actions
import requests
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_domain_id,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_demo_nodes,
    create_fault_manager_node,
    create_gateway_node,
)

PRIMARY_PORT = get_test_port(0)
ZONE_PORT = get_test_port(1)
SERVING_PORT = get_test_port(2)
PRIMARY_URL = f'http://localhost:{PRIMARY_PORT}{API_BASE_PATH}'
SERVING_URL = f'http://localhost:{SERVING_PORT}{API_BASE_PATH}'
ZONE_PEER = 'zone_peer'
SERVING_PEER = 'serving_peer'
AREA = 'zone_a'
COMPONENT = 'shared_ecu'
APP = 'pressure_sensor'
FAULTY_APP = 'lidar_sensor'
FAULT_CODE = 'LIDAR_RANGE_INVALID'
CALIBRATE = '/perception/lidar/calibrate'
CALIBRATED = 'LIDAR calibration completed successfully'
TIMEOUT = 90.0
_KILLED_PIDS = set()

PRIMARY_MANIFEST = """\
manifest_version: "1.0"
metadata:
  name: "Primary"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
components:
  - id: primary-ecu
    name: "Primary ECU"
"""

ZONE_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Zone"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
areas:
  - id: {AREA}
    name: "Zone A"
components:
  - id: {COMPONENT}
    name: "Shared ECU"
    area: {AREA}
"""

SERVING_MANIFEST = f"""\
manifest_version: "1.0"
metadata:
  name: "Serving"
  version: "1.0.0"
config:
  unmanifested_nodes: ignore
components:
  - id: {COMPONENT}
    name: "Shared ECU"
apps:
  - id: {APP}
    name: "Brake Pressure Sensor"
    is_located_on: {COMPONENT}
    ros_binding:
      node_name: pressure_sensor
      namespace: /chassis/brakes
  - id: {FAULTY_APP}
    name: "Lidar Sensor"
    is_located_on: {COMPONENT}
    ros_binding:
      node_name: lidar_sensor
      namespace: /perception/lidar
"""


def _write(content):
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='medkit_silent_area_member_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(content)
    return path


def generate_test_description():
    primary = create_gateway_node(
        name='silent_area_primary',
        port=PRIMARY_PORT,
        extra_params={
            'discovery.mode': 'manifest_only',
            'discovery.manifest_path': _write(PRIMARY_MANIFEST),
            'discovery.manifest_strict_validation': False,
            'aggregation.enabled': True,
            'aggregation.timeout_ms': 2000,
            'aggregation.announce': False,
            'aggregation.discover': False,
            'aggregation.peer_urls': [f'http://localhost:{ZONE_PORT}',
                                      f'http://localhost:{SERVING_PORT}'],
            'aggregation.peer_names': [ZONE_PEER, SERVING_PEER],
        },
    )
    zone_env = {'ROS_DOMAIN_ID': str(get_test_domain_id(1))}
    serving_env = {'ROS_DOMAIN_ID': str(get_test_domain_id(2))}
    zone = create_gateway_node(
        name='silent_area_zone_peer', port=ZONE_PORT, extra_env=zone_env,
        extra_params={
            'discovery.mode': 'manifest_only',
            'discovery.manifest_path': _write(ZONE_MANIFEST),
            'discovery.manifest_strict_validation': False,
        })
    serving = create_gateway_node(
        name='silent_area_serving_peer', port=SERVING_PORT, extra_env=serving_env,
        extra_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _write(SERVING_MANIFEST),
            'discovery.manifest_strict_validation': False,
        })
    return (
        LaunchDescription([
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(get_test_domain_id(0))),
            primary,
            zone,
            serving,
            create_fault_manager_node(rosbag_enabled=False),
            create_fault_manager_node(rosbag_enabled=False, extra_env=serving_env),
            *create_demo_nodes([APP, FAULTY_APP], lidar_faulty=True, extra_env=serving_env),
            launch_testing.actions.ReadyToTest(),
        ]),
        {'primary': primary, 'zone_peer': zone, 'serving_peer': serving},
    )


def _poll(predicate, timeout=TIMEOUT, interval=0.25):
    deadline = time.monotonic() + timeout
    while True:
        try:
            value = predicate()
        except (requests.exceptions.RequestException, ValueError):
            value = None
        if value is not None or time.monotonic() >= deadline:
            return value
        time.sleep(interval)


def _get(url):
    return requests.get(url, timeout=15)


def _ids(path):
    r = _get(f'{PRIMARY_URL}{path}')
    if r.status_code != 200:
        return set()
    return {item.get('id') for item in r.json().get('items', [])}


def _app_entries(body):
    return [e for e in body.get('items', [])
            if APP in ((e.get('context') or {}).get('node') or '')]


def _fault_entries(body):
    return [f for f in body.get('items', []) if f.get('fault_code') == FAULT_CODE]


def _parameter_entries(body):
    return [p for p in body.get('items', [])
            if (p.get('x-medkit') or {}).get('source') == FAULTY_APP
            or str(p.get('id', '')).startswith(f'{FAULTY_APP}:')]


READS = {
    'logs': _app_entries,
    'faults': _fault_entries,
    'configurations': _parameter_entries,
}


class TestSilentAreaMemberOnLivePeer(unittest.TestCase):

    observed = {}

    @classmethod
    def setUpClass(cls):
        for collection, entries in READS.items():
            served = _poll(lambda collection=collection, entries=entries: True if entries(
                _get(f'{SERVING_URL}/components/{COMPONENT}/{collection}').json()) else None)
            if not served:
                raise AssertionError(f'{SERVING_PEER} never served {collection} of {COMPONENT}')
        merged = _poll(lambda: True if (
            AREA in _ids('/areas') and COMPONENT in _ids(f'/areas/{AREA}/components')
            and {APP, FAULTY_APP} <= _ids('/apps')) else None)
        if not merged:
            raise AssertionError(f'merge incomplete: areas={_ids("/areas")} apps={_ids("/apps")}')

    def _read_area(self, collection):
        r = _get(f'{PRIMARY_URL}/areas/{AREA}/{collection}')
        body = r.json()
        return r.status_code, body, len(READS[collection](body))

    def test_1_area_reads_while_both_peers_answer(self):
        for collection in READS:
            status, body, found = self._read_area(collection)
            type(self).observed[f'live {collection}'] = (status, found)
            print(f'live {collection}: status={status} entries={found} '
                  f'items={len(body.get("items", []))} x-medkit={body.get("x-medkit")}')

    def test_2_kill_the_zone_peer(self, zone_peer):
        pid = zone_peer.process_details['pid']
        _KILLED_PIDS.add(pid)
        os.kill(pid, signal.SIGKILL)

        def retained_with_live_member():
            area = _get(f'{PRIMARY_URL}/areas/{AREA}')
            if area.status_code != 200:
                return None
            if area.json().get('x-medkit', {}).get('available') is not False:
                return None
            logs = _get(f'{PRIMARY_URL}/components/{COMPONENT}/logs')
            return logs.json() if logs.status_code == 200 and _app_entries(logs.json()) else None

        component_logs = _poll(retained_with_live_member)
        self.assertIsNotNone(component_logs,
                             f'area={_get(f"{PRIMARY_URL}/areas/{AREA}").text} '
                             'component logs='
                             f'{_get(f"{PRIMARY_URL}/components/{COMPONENT}/logs").text}')
        type(self).observed['component'] = len(_app_entries(component_logs))

    def _assert_retained_area_lists_the_members_items(self, collection):
        self.assertIn('component', self.observed)
        status, body, found = self._read_area(collection)
        items = len(body.get('items', []))
        live = self.observed.get(f'live {collection}')
        report = (f'area {collection}: status={status}, {found} entries of {items}, '
                  f'x-medkit={body.get("x-medkit")}; live read: {live}')
        print(report)
        self.assertEqual(status, 200, report)
        self.assertTrue(found, report)
        # The Component's route answers for its Apps, so no item comes twice.
        keys = [item.get('id', item.get('fault_code')) for item in body.get('items', [])]
        self.assertEqual(len(keys), len(set(keys)), f'{collection} items come twice: {keys}')
        xm = body.get('x-medkit') or {}
        self.assertIs(xm.get('partial'), True, report)
        self.assertEqual(xm.get('failed_peers'), [ZONE_PEER], report)

    def test_3_retained_area_logs_list_the_live_members_entries(self):
        self._assert_retained_area_lists_the_members_items('logs')

    def test_4_retained_area_faults_list_the_live_members_faults(self):
        self._assert_retained_area_lists_the_members_items('faults')

    def test_5_retained_area_configurations_list_the_live_members_parameters(self):
        self._assert_retained_area_lists_the_members_items('configurations')

    def test_6_retained_area_operations_are_the_live_members_own(self):
        self.assertIn('component', self.observed)
        r = _get(f'{PRIMARY_URL}/areas/{AREA}/operations')
        self.assertEqual(r.status_code, 200, r.text)
        items = r.json().get('items', [])
        print(f'area operations: {items}')
        ids = [item.get('id') for item in items]
        self.assertEqual(len(ids), len(set(ids)), f'operations come twice: {ids}')
        members = [item for item in items
                   if (item.get('x-medkit') or {}).get('member_ids') == [FAULTY_APP]]
        self.assertTrue(members, f'no operation of {FAULTY_APP}: {items}')
        for item in members:
            # The copy serving_peer lists under its Component, not one built here for the Area.
            self.assertEqual(item['x-medkit'].get('entity_id'), COMPONENT, item)
            self.assertIsNot(item['x-medkit'].get('available'), False, item)
        calibrate = [item for item in members
                     if (item['x-medkit'].get('ros2') or {}).get('service') == CALIBRATE]
        self.assertEqual(len(calibrate), 1, members)
        listed_id = calibrate[0]['id']

        refused = requests.post(f'{PRIMARY_URL}/areas/{AREA}/operations/{listed_id}/executions',
                                json={}, timeout=15)
        self.assertEqual(refused.status_code, 504, refused.text)
        # A qualified id names the member; on the member's own route its operation half is the id.
        member_half = f'{FAULTY_APP}:'
        operation = listed_id
        if operation.startswith(member_half):
            operation = operation[len(member_half):]
        member_url = f'{PRIMARY_URL}/apps/{FAULTY_APP}/operations/{operation}/executions'
        started = requests.post(member_url, json={}, timeout=15)
        self.assertEqual(started.status_code, 200, started.text)
        self.assertEqual(started.json().get('parameters', {}).get('message'), CALIBRATED,
                         started.text)

    def test_7_with_every_member_silent_the_area_answers_not_responding(self, serving_peer):
        self.assertIn('component', self.observed)
        pid = serving_peer.process_details['pid']
        _KILLED_PIDS.add(pid)
        os.kill(pid, signal.SIGKILL)
        answer = _poll(lambda: (lambda r: r if r.status_code == 504 else None)(
            _get(f'{PRIMARY_URL}/areas/{AREA}/logs')))
        self.assertIsNotNone(answer, _get(f'{PRIMARY_URL}/areas/{AREA}/logs').text)
        self.assertEqual(answer.json().get('error_code'), 'not-responding', answer.text)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            allowed = set(ALLOWED_EXIT_CODES)
            if info.pid in _KILLED_PIDS:
                allowed.add(-9)
            self.assertIn(info.returncode, allowed,
                          f'{info.process_name} exited with code {info.returncode}')
