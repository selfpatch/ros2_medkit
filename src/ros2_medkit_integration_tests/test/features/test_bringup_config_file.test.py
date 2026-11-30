#!/usr/bin/env python3
# Copyright 2026 ahmedsleem109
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

"""
bringup.launch.py hands a config_file:= given to it to the gateway.

A config_file given to bringup.launch.py, with no gateway_config_file, is the
gateway's config_file, as when bringup passed it on as an inherited launch
configuration. The file here sets the gateway's CORS origins and lists the
test plugin: the gateway answers that origin, and the plugin and the graph
provider both load.
"""

import os
import tempfile
import unittest

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_TIMEOUT,
    get_test_port,
)
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase

PORT = get_test_port()
BASE_URL = f'http://127.0.0.1:{PORT}{API_BASE_PATH}'
FUNCTION_ID = 'bringup_config_file_function'
ORIGIN = 'http://config-file.medkit.test'

_CONFIG_PATHS = []


def _config_yaml():
    plugin = os.path.join(
        get_package_prefix('ros2_medkit_integration_tests'),
        'lib', 'ros2_medkit_integration_tests', 'libtopics_test_plugin.so',
    )
    return f"""\
ros2_medkit_gateway:
  ros__parameters:
    cors:
      allowed_origins: ["{ORIGIN}"]
    plugins: ["topics_test"]
    plugins.topics_test.path: "{plugin}"
    plugins.topics_test.function_id: "{FUNCTION_ID}"
"""


@pytest.mark.launch_test
def generate_test_description():
    """Include bringup.launch.py, gateway only, with config_file and no gateway_config_file."""
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_bringup_config_file_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(_config_yaml())
    _CONFIG_PATHS.append(path)
    launch_file = os.path.join(
        get_package_share_directory('ros2_medkit_gateway'), 'launch', 'bringup.launch.py')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                'config_file': path,
                'server_port': str(PORT),
                'server_host': '127.0.0.1',
                'enable_fault_manager': 'false',
                'enable_log_bridge': 'false',
                'enable_action_status_bridge': 'false',
            }.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestBringupConfigFile(GatewayTestCase):
    """The config_file's CORS origins and plugin reach the gateway."""

    BASE_URL = BASE_URL

    def test_01_the_config_file_cors_origin_is_allowed(self):
        """The gateway answers the file's origin: its cors.allowed_origins applied."""
        response = requests.get(f'{BASE_URL}/health', headers={'Origin': ORIGIN}, timeout=5)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.headers.get('Access-Control-Allow-Origin'), ORIGIN)

    def test_02_the_config_file_plugin_and_the_graph_provider_load(self):
        """The plugin's Function is there and has x-medkit-graph."""
        names = self.poll_endpoint_until(
            f'/functions/{FUNCTION_ID}',
            lambda d: [c.get('name') for c in d.get('capabilities', [])] or None,
            timeout=DISCOVERY_TIMEOUT,
        )
        self.assertIn('x-medkit-graph', names)


@launch_testing.post_shutdown_test()
class TestBringupConfigFileShutdown(unittest.TestCase):
    """Every process exits cleanly."""

    @classmethod
    def tearDownClass(cls):
        for path in _CONFIG_PATHS:
            try:
                os.unlink(path)
            except OSError:
                pass

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
