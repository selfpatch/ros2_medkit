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

"""``ros2_param`` sends a ``set`` again when the parameter service never answers it.

``lossy_param_node`` applies the first ``set_parameters`` request and drops its response, as a
server does when the client's response reader is not yet matched. ``ros2 param set`` waits for
that response without a limit.
"""

import sys
import unittest

from launch import LaunchDescription
from launch.actions import ExecuteProcess
import launch_testing
import launch_testing.actions

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_time_scale
from ros2_medkit_test_utils.lossy_param_node import NODE_NAME, PARAM_NAME
from ros2_medkit_test_utils.ros_graph import ros2_param

TIME_SCALE = get_time_scale()
# One attempt of the CLI. The first attempt hangs on the dropped response and is killed here.
ATTEMPT_TIMEOUT_SEC = 8 * TIME_SCALE
DISCOVERY_TIMEOUT_SEC = 30 * TIME_SCALE


def generate_test_description():
    node = ExecuteProcess(
        cmd=[sys.executable, '-m', 'ros2_medkit_test_utils.lossy_param_node'],
        name=NODE_NAME, output='screen',
    )
    return (
        LaunchDescription([node, launch_testing.actions.ReadyToTest()]),
        {'lossy_node': node},
    )


class TestRos2ParamResend(unittest.TestCase):

    def test_set_is_sent_again_after_a_lost_response(self):
        returncode, output = ros2_param(
            'set', f'/{NODE_NAME}', PARAM_NAME, 'changed',
            timeout=DISCOVERY_TIMEOUT_SEC, attempt_timeout=ATTEMPT_TIMEOUT_SEC,
        )
        self.assertEqual(returncode, 0, output)
        self.assertIn('Set parameter successful', output)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, set(ALLOWED_EXIT_CODES),
                          f'{info.process_name} exited with code {info.returncode}')
