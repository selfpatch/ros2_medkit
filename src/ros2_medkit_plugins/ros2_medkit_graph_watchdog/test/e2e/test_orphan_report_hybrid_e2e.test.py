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
"""The hybrid linking report of a gateway that loads graph_watchdog.

Runs a real gateway with the watchdog, in hybrid mode, under ``unmanifested_nodes: error``.
The report on ``GET /health`` lists undeclared nodes in ``ros_node_fqns``. A node the app
filter removes can never be an App, so the report must not list it.
"""

import os
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch_testing
import rclpy
from rclpy.node import Node
import requests

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from harness import (  # noqa: E402, I100
    API_BASE_PATH,
    create_watchdog_test_launch,
    wait_until_watchdog_armed,
)

from ros2_medkit_test_utils.constants import (  # noqa: E402
    ALLOWED_EXIT_CODES,
    get_test_port,
    get_time_scale,
)

PORT = get_test_port()
TIME_SCALE = get_time_scale()

GATEWAY_FQN = '/ros2_medkit_gateway'
PARAM_CLIENT_FQN = '/_param_client_node'
WATCHDOG_CLIENT_NAME = '_graph_watchdog_param_client'
WATCHDOG_CLIENT_FQN = '/' + WATCHDOG_CLIENT_NAME
LATE_NODE = 'orphan_report_late_probe'
LATE_NODE_FQN = '/' + LATE_NODE


def _error_policy_manifest():
    """Copy demo_nodes_manifest.yaml with ``unmanifested_nodes: error``."""
    src = os.path.join(get_package_share_directory('ros2_medkit_gateway'), 'config', 'examples',
                       'demo_nodes_manifest.yaml')
    with open(src) as handle:
        text = handle.read()
    if text.count('unmanifested_nodes: warn') != 1:
        raise RuntimeError(f'{src} no longer sets unmanifested_nodes: warn exactly once')
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='orphan_report_hybrid_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(text.replace('unmanifested_nodes: warn', 'unmanifested_nodes: error'))
    return path


def generate_test_description():
    return create_watchdog_test_launch(
        detector_params={
            'plugins.graph_watchdog.tick_interval_ms': 200,
            'plugins.graph_watchdog.warmup_cycles': 3,
        },
        extra_gateway_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _error_policy_manifest(),
            'discovery.manifest_strict_validation': False,
        },
        demo_nodes=['calibration'],
        port=PORT,
    )


def _unmanifested_warning(body):
    for warning in body.get('warnings', []):
        if warning.get('code') == 'unmanifested_nodes':
            return warning
    return None


class TestOrphanReportHybrid(unittest.TestCase):
    """The orphan report of a hybrid gateway with graph_watchdog loaded."""

    _report = None

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls._reader = Node('orphan_report_graph_reader')
        cls._late = None

    @classmethod
    def tearDownClass(cls):
        if cls._late is not None:
            cls._late.destroy_node()
        cls._reader.destroy_node()
        rclpy.shutdown()

    def _report_after_watchdog_client(self):
        """Return a /health body from a linker run that saw the watchdog's client node.

        The late node is created only after the client node is on the graph, so a
        report that lists the late node was built from a graph holding both.
        """
        cls = type(self)
        if cls._report is not None:
            return cls._report
        self.assertTrue(wait_until_watchdog_armed(PORT, timeout=60.0 * TIME_SCALE),
                        'graph_watchdog never armed')
        deadline = time.monotonic() + 60.0 * TIME_SCALE
        while (WATCHDOG_CLIENT_NAME, '/') not in self._reader.get_node_names_and_namespaces():
            if time.monotonic() > deadline:
                self.fail(f'{WATCHDOG_CLIENT_FQN} never appeared on the graph: '
                          f'{sorted(self._reader.get_node_names_and_namespaces())}')
            time.sleep(0.2)
        cls._late = Node(LATE_NODE)

        url = f'http://127.0.0.1:{PORT}{API_BASE_PATH}/health'
        deadline = time.monotonic() + 60.0 * TIME_SCALE
        last = None
        while time.monotonic() < deadline:
            try:
                body = requests.get(url, timeout=5).json()
            except (requests.RequestException, ValueError) as error:
                last = repr(error)
                time.sleep(0.5)
                continue
            last = body
            warning = _unmanifested_warning(body)
            if warning is not None and LATE_NODE_FQN in warning.get('ros_node_fqns', []):
                cls._report = body
                return body
            time.sleep(0.5)
        self.fail(f'no /health report listed {LATE_NODE_FQN}; last: {last}')

    def test_01_report_lists_the_late_undeclared_node(self):
        body = self._report_after_watchdog_client()
        self.assertIn(LATE_NODE_FQN, _unmanifested_warning(body)['ros_node_fqns'])

    def test_02_gateway_node_is_not_listed(self):
        fqns = _unmanifested_warning(self._report_after_watchdog_client())['ros_node_fqns']
        self.assertNotIn(GATEWAY_FQN, fqns, fqns)

    def test_03_param_client_node_is_not_listed(self):
        fqns = _unmanifested_warning(self._report_after_watchdog_client())['ros_node_fqns']
        self.assertNotIn(PARAM_CLIENT_FQN, fqns, fqns)

    def test_04_watchdog_param_client_is_not_listed(self):
        fqns = _unmanifested_warning(self._report_after_watchdog_client())['ros_node_fqns']
        self.assertNotIn(WATCHDOG_CLIENT_FQN, fqns, fqns)

    def test_05_orphan_count_matches_the_list(self):
        body = self._report_after_watchdog_client()
        fqns = _unmanifested_warning(body)['ros_node_fqns']
        self.assertEqual(body['discovery']['linking']['orphan_count'], len(fqns), fqns)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    """Verify the gateway/fault_manager stack exits cleanly."""

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode,
                ALLOWED_EXIT_CODES,
                f'Process {info.process_name} exited with {info.returncode}',
            )
