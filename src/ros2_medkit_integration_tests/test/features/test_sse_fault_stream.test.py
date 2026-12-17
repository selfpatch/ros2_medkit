#!/usr/bin/env python3
# Copyright 2026 mfaferek93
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

"""End-to-end test for the SSE fault stream with a real fault manager.

Drives a fault through ReportFault (FAILED -> confirm, PASSED x2 -> heal)
and asserts both transitions arrive at an HTTP client on /faults/stream:
fault_confirmed with status CONFIRMED, then fault_cleared with status
HEALED. This is the full pipeline: service -> fault manager -> events
topic -> gateway SSE handler -> HTTP.
"""

import json
import os
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
from launch_ros.actions import Node as LaunchNode
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.node import Node
import requests
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, API_BASE_PATH, FAULT_TIMEOUT
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch


FAULT_CODE = 'SSE_E2E_HEAL_ME'
PRIME_CODE = 'SSE_E2E_PRIME'
SOURCE_ID = '/powertrain/engine/temp_sensor'


def generate_test_description():
    package = 'ros2_medkit_integration_tests'
    launch, context = create_test_launch(
        demo_nodes=['temp_sensor'],
        gateway_params={
            # Closing the client need not release a server slot until the next write.
            'sse.max_clients': 10,
            'server.http_thread_pool_size': 13,
            'plugins': ['topics_test'],
            'plugins.topics_test.path': os.path.join(
                get_package_prefix(package), 'lib', package, 'libtopics_test_plugin.so',
            ),
        },
        fault_manager=True,
        fault_manager_params={
            'storage_type': 'memory',
            # One FAILED confirms (counter -1 <= -1); two PASSED heal
            # (counter -1 -> 0 -> 1 >= 1).
            'confirmation_threshold': -1,
            'healing_enabled': True,
            'healing_threshold': 1,
            'snapshots.rosbag.enabled': False,
        },
    )
    for namespace in ('a', 'b'):
        launch.add_action(LaunchNode(
            package=package, executable='demo_rpm_sensor', name='camera', namespace=namespace,
        ))
    return launch, context


class TestSseFaultStreamE2E(GatewayTestCase):
    """Fault confirm + heal must reach an HTTP SSE client."""

    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {'temp_sensor', 'plugin_dev', 'a_camera', 'b_camera'}

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        rclpy.init()
        cls._reporter = Node('sse_fault_stream_reporter')
        cls._report_client = cls._reporter.create_client(
            ReportFault, '/fault_manager/report_fault'
        )
        assert cls._report_client.wait_for_service(timeout_sec=15.0), \
            'report_fault service not available'

    @classmethod
    def tearDownClass(cls):
        cls._reporter.destroy_node()
        rclpy.shutdown()

    def _report(self, event_type, fault_code=FAULT_CODE, source_id=SOURCE_ID):
        req = ReportFault.Request()
        req.fault_code = fault_code
        req.event_type = event_type
        req.severity = Fault.SEVERITY_ERROR
        req.description = 'SSE E2E test fault'
        req.source_id = source_id
        future = self._report_client.call_async(req)
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self._reporter, timeout_sec=0.1)
        self.assertTrue(future.done(), 'report_fault call timed out')
        self.assertTrue(future.result().accepted)

    @staticmethod
    def _pump_stream(response, frames, stop_event):
        """Collect SSE frames as dicts of field -> value."""
        current = {}
        try:
            for line in response.iter_lines(decode_unicode=True):
                if stop_event.is_set():
                    break
                if line is None:
                    continue
                if line == '':
                    if current:
                        frames.append(current)
                        current = {}
                    continue
                if line.startswith(':'):
                    continue  # keepalive comment
                key, _, value = line.partition(':')
                current[key.strip()] = value.strip()
        except Exception:  # noqa: BLE001 - closed socket on test teardown
            pass

    def _prime_stream(self, frames, field='fault'):
        """Block until the fault event pipeline demonstrably reaches the stream.

        /fault_manager/events is reliable but volatile: an event published
        before the gateway's subscription has matched the fault manager's
        publisher is lost outright, and under sanitizer load that matching can
        finish after the first report (ASan CI lost the one-shot confirm to
        exactly this race). A fresh code on every attempt ensures a new
        confirmation even if the previous fault is still active.
        """
        deadline = time.monotonic() + FAULT_TIMEOUT
        # A previous probe can arrive after the next retry has started.
        issued_codes = set()
        while time.monotonic() < deadline:
            code = f'{PRIME_CODE}_{time.monotonic_ns()}'
            issued_codes.add(code)
            self._report(ReportFault.Request.EVENT_FAILED, fault_code=code)
            settle = min(time.monotonic() + 1.0, deadline)
            while time.monotonic() < settle:
                for frame in list(frames):
                    data = frame.get('data')
                    if data is None:
                        continue
                    payload = json.loads(data)
                    if payload.get(field, {}).get('fault_code') in issued_codes:
                        return
                time.sleep(0.1)
        raise AssertionError(
            f'no {field} event for priming fault {PRIME_CODE} '
            f'within {FAULT_TIMEOUT}s; events pipeline never went live'
        )

    def _wait_for_event(self, frames, event_type, deadline, code=FAULT_CODE):
        while time.monotonic() < deadline:
            for frame in list(frames):
                if frame.get('event') != event_type or 'data' not in frame:
                    continue
                payload = json.loads(frame['data'])
                if payload['fault']['fault_code'] == code:
                    return payload
            time.sleep(0.2)
        raise AssertionError(
            f'no {event_type} for {code} on /faults/stream within '
            f'{FAULT_TIMEOUT}s; frames seen: {list(frames)}'
        )

    def _open_stream(self, url):
        frames = []
        stop_event = threading.Event()
        response = requests.get(url, stream=True, timeout=(5, 60))
        self.assertEqual(response.status_code, 200)
        pump = threading.Thread(
            target=self._pump_stream, args=(response, frames, stop_event),
            daemon=True,
        )
        pump.start()
        # Wake the reader before closing its socket so teardown does not
        # wait for the next 30-second keepalive.
        self.addCleanup(response.close)
        self.addCleanup(pump.join, timeout=5)
        self.addCleanup(self._report, ReportFault.Request.EVENT_FAILED, PRIME_CODE)
        self.addCleanup(stop_event.set)
        return frames

    def setUp(self):
        self.frames = self._open_stream(f'{self.BASE_URL}/faults/stream')
        self._prime_stream(self.frames)

    def test_confirm_and_heal_reach_http_client(self):
        self._report(ReportFault.Request.EVENT_FAILED)
        confirmed = self._wait_for_event(
            self.frames, 'fault_confirmed', time.monotonic() + FAULT_TIMEOUT
        )
        self.assertEqual(confirmed['fault']['status'], 'CONFIRMED')

        self._report(ReportFault.Request.EVENT_PASSED)
        self._report(ReportFault.Request.EVENT_PASSED)
        cleared = self._wait_for_event(
            self.frames, 'fault_cleared', time.monotonic() + FAULT_TIMEOUT
        )
        # The heal is the fault's end; status distinguishes it from a
        # manual clear.
        self.assertEqual(cleared['fault']['status'], 'HEALED')
        self.assertIn('last_passed', cleared['fault'])

    def _fault_trigger(self, entity):
        triggers = f'{self.BASE_URL}{entity}/triggers'
        created = requests.post(triggers, json={
            'resource': f'{API_BASE_PATH}{entity}/faults',
            'trigger_condition': {'condition_type': 'OnChange'},
            'multishot': True,
        }, timeout=5)
        self.assertEqual(created.status_code, 201, created.text)
        trigger = f"{triggers}/{created.json()['id']}"
        self.addCleanup(requests.delete, trigger, timeout=5)
        return trigger

    def test_fault_list_stream_and_trigger_agree(self):
        """A plugin id and a disambiguated runtime node each reach their own trigger."""
        # The trigger feed and the global stream subscribe to the volatile
        # events topic separately. Prove both paths before one-shot reports.
        probe = self._fault_trigger('/apps/temp_sensor')
        self._prime_stream(self._open_stream(f'{probe}/events'), field='payload')

        for source, kind, entity_id in (
            ('test_plugin_comp', 'components', 'test_plugin_comp'),
            ('plugin_dev', 'apps', 'plugin_dev'),
            ('/a/camera', 'apps', 'a_camera'),
            ('/b/camera', 'apps', 'b_camera'),
            ('/b/camera/diagnostic_updater', 'apps', 'b_camera'),
            ('plugin_dev/sub', 'apps', 'plugin_dev'),
            ('test_plugin_comp/channel_1', 'components', 'test_plugin_comp'),
        ):
            with self.subTest(source=source):
                entity = f'/{kind}/{entity_id}'
                code = 'SSE_' + source.strip('/').replace('/', '_').upper()
                trigger = self._fault_trigger(entity)

                if source == '/b/camera':
                    # The scoped list compares the source literally. A relative
                    # path must not reach this trigger before the real report.
                    self._report(ReportFault.Request.EVENT_FAILED, 'RELATIVE', 'b/camera')
                    relative = self._wait_for_event(
                        self.frames, 'fault_confirmed', time.monotonic() + FAULT_TIMEOUT,
                        'RELATIVE',
                    )
                    items = self.get_json(f'{entity}/faults')['items']
                    self.assertNotIn('RELATIVE', [item['fault_code'] for item in items])
                    self.assertNotIn('x-medkit', relative)

                self._report(ReportFault.Request.EVENT_FAILED, code, source)
                self.wait_for_fault(entity, code)
                event = self._wait_for_event(
                    self.frames, 'fault_confirmed', time.monotonic() + FAULT_TIMEOUT, code,
                )
                self.assertEqual(event.get('x-medkit'), {
                    'entity_type': kind, 'entity_id': entity_id,
                })
                # The trigger queues changes even before its client connects.
                url = f'{trigger}/events'
                deadline = time.monotonic() + FAULT_TIMEOUT
                with requests.get(url, stream=True, timeout=FAULT_TIMEOUT) as events:
                    self.assertEqual(events.status_code, 200)
                    for line in events.iter_lines():
                        if line.startswith(b'data:'):
                            self.assertEqual(json.loads(line[5:])['payload']['fault_code'], code)
                            break
                        self.assertLess(time.monotonic(), deadline, f'No event for {code}')
                    else:
                        self.fail(f'Trigger stream closed before {code}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """All processes exited cleanly (SIGTERM allowed for SSE teardown)."""
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}'
            )
