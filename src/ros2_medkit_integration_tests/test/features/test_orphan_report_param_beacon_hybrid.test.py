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

"""The hybrid linking report of a gateway that loads param_beacon.

A real gateway with the plugin, in hybrid mode under ``unmanifested_nodes: error``. The report
on ``GET /health`` lists undeclared nodes in ``ros_node_fqns``. The nodes the app filter removes
and that carry a fixed name are left out, whoever created them. Another gateway's helper node is
listed like any other undeclared node.
"""

import os
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.context import Context
from rclpy.node import Node
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    get_test_port,
)
from ros2_medkit_test_utils.launch_helpers import create_gateway_node

PORT = get_test_port()
BASE_URL = f'http://127.0.0.1:{PORT}{API_BASE_PATH}'

BEACON_FQN = '/_param_beacon_node'
WITNESS = 'orphan_report_witness'
# Nodes of another gateway on the same graph. The watchdog client name is fixed,
# so it is left out here too.
FOREIGN_WATCHDOG_CLIENT = '_graph_watchdog_param_client'
FOREIGN_HELPER = '_other_gateway_sub'

_DIR = tempfile.mkdtemp(prefix='orphan-report-beacon-')
_MANIFEST = os.path.join(_DIR, 'manifest.yaml')
with open(_MANIFEST, 'w') as f:
    f.write("""\
manifest_version: "1.0"
metadata:
  name: "orphan_report_beacon"
  version: "1.0.0"
config:
  unmanifested_nodes: "error"
areas:
  - id: test_area
    name: "Test Area"
components:
  - id: test_ecu
    name: "Test ECU"
    area: test_area
apps:
  - id: absent_app
    name: "absent"
    is_located_on: test_ecu
    ros_binding:
      node_name: absent_node
      namespace: /nowhere
""")


def _beacon_path():
    return os.path.join(get_package_prefix('ros2_medkit_param_beacon'), 'lib',
                        'ros2_medkit_param_beacon', 'libparam_beacon_plugin.so')


@pytest.mark.launch_test
def generate_test_description():
    gateway = create_gateway_node(
        port=PORT,
        name=None,
        extra_params={
            'server.host': '127.0.0.1',
            'refresh_interval_ms': 1000,
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': _MANIFEST,
            'plugins': ['parameter_beacon'],
            'plugins.parameter_beacon.path': _beacon_path(),
            'plugins.parameter_beacon.poll_interval_sec': 1.0,
        },
    )
    return launch.LaunchDescription([gateway, launch_testing.actions.ReadyToTest()]), {}


class TestOrphanReportParamBeacon(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.ctx = Context()
        rclpy.init(context=cls.ctx)
        cls.reader = Node('orphan_report_reader', context=cls.ctx)
        cls.extra = []
        cls.body = None
        deadline = time.monotonic() + 60.0
        beacon_seen = False
        while not beacon_seen and time.monotonic() < deadline:
            beacon_seen = ('_param_beacon_node', '/') in cls.reader.get_node_names_and_namespaces()
            if not beacon_seen:
                time.sleep(0.2)
        assert beacon_seen, '/_param_beacon_node never appeared on the ROS graph'
        cls.extra.append(Node(FOREIGN_WATCHDOG_CLIENT, context=cls.ctx))
        cls.extra.append(Node(FOREIGN_HELPER, context=cls.ctx))
        # Same context, one participant: its node list carries all of them together.
        cls.extra.append(Node(WITNESS, context=cls.ctx))
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            try:
                body = requests.get(f'{BASE_URL}/health', timeout=5).json()
            except (requests.RequestException, ValueError):
                time.sleep(0.5)
                continue
            for w in body.get('warnings', []):
                fqns = w.get('ros_node_fqns', [])
                if w.get('code') == 'unmanifested_nodes' and f'/{WITNESS}' in fqns:
                    cls.body = body
            if cls.body is not None:
                break
            time.sleep(0.5)

    @classmethod
    def tearDownClass(cls):
        for n in cls.extra:
            n.destroy_node()
        cls.reader.destroy_node()
        rclpy.shutdown(context=cls.ctx)

    def _fqns(self):
        self.assertIsNotNone(self.body, 'no report listed the witness')
        for w in self.body['warnings']:
            if w['code'] == 'unmanifested_nodes':
                return w['ros_node_fqns']
        return []

    def test_beacon_client_node_is_not_listed(self):
        self.assertNotIn(BEACON_FQN, self._fqns(), self._fqns())

    def test_watchdog_client_node_is_not_listed_without_the_watchdog(self):
        self.assertNotIn('/' + FOREIGN_WATCHDOG_CLIENT, self._fqns(), self._fqns())

    def test_foreign_helper_node_is_listed(self):
        self.assertIn('/' + FOREIGN_HELPER, self._fqns(), self._fqns())


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES)
