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
bringup.launch.py loads a gateway_config_file's plugins next to the graph provider.

bringup.launch.py passes gateway_config_file to gateway.launch.py as its
config_file. With ros2_medkit_graph_provider installed, gateway.launch.py adds
the graph provider to the plugins the params files give the gateway. The file
here lists the test plugin in the gateway's own section, and a section for
another gateway (`/other/ros2_medkit_gateway`) after it: that section is not
this node's, so it must not replace the list. Both plugins must load: the
test plugin's area and Function appear, and the Function has the graph
provider's capability.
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

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_TIMEOUT,
    get_test_port,
)
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase

PORT = get_test_port()
BASE_URL = f'http://127.0.0.1:{PORT}{API_BASE_PATH}'
FUNCTION_ID = 'launch_config_plugin_function'

_CONFIG_PATHS = []


def _config_yaml():
    plugin = os.path.join(
        get_package_prefix('ros2_medkit_integration_tests'),
        'lib', 'ros2_medkit_integration_tests', 'libtopics_test_plugin.so',
    )
    return f"""\
ros2_medkit_gateway:
  ros__parameters:
    plugins: ["topics_test"]
    plugins.topics_test.path: "{plugin}"
    plugins.topics_test.function_id: "{FUNCTION_ID}"
/other/ros2_medkit_gateway:
  ros__parameters:
    plugins: ["not_this_gateway"]
"""


@pytest.mark.launch_test
def generate_test_description():
    """Include bringup.launch.py, gateway only, with a gateway_config_file that lists a plugin."""
    fd, path = tempfile.mkstemp(suffix='.yaml', prefix='test_bringup_gateway_config_plugins_')
    with os.fdopen(fd, 'w') as handle:
        handle.write(_config_yaml())
    _CONFIG_PATHS.append(path)
    launch_file = os.path.join(
        get_package_share_directory('ros2_medkit_gateway'), 'launch', 'bringup.launch.py')
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                'gateway_config_file': path,
                'server_port': str(PORT),
                'server_host': '127.0.0.1',
                'enable_fault_manager': 'false',
                'enable_log_bridge': 'false',
                'enable_action_status_bridge': 'false',
            }.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestGatewayLaunchConfigPlugins(GatewayTestCase):
    """The gateway_config_file's plugin and the graph provider both load."""

    BASE_URL = BASE_URL

    def test_01_the_config_file_plugin_is_loaded(self):
        """Its area is in the tree: the launch file kept `plugins: [topics_test]`."""
        self.poll_endpoint('/areas/test_plugin_area', timeout=DISCOVERY_TIMEOUT)

    def test_02_the_graph_provider_is_loaded_too(self):
        """The plugin's Function has x-medkit-graph: the graph provider was added."""
        names = self.poll_endpoint_until(
            f'/functions/{FUNCTION_ID}',
            lambda d: [c.get('name') for c in d.get('capabilities', [])] or None,
            timeout=DISCOVERY_TIMEOUT,
        )
        self.assertIn('x-medkit-graph', names)


@launch_testing.post_shutdown_test()
class TestGatewayLaunchConfigPluginsShutdown(unittest.TestCase):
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
