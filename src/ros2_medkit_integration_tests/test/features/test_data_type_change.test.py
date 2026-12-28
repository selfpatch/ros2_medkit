#!/usr/bin/env python3
# Copyright 2026 g0l0va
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

"""GET data after a publisher restarts with a different message type (#957)."""

import unittest
from urllib.parse import quote

import launch_testing

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_time_scale
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch
from ros2_medkit_test_utils.ros_graph import spinning_node
from std_msgs.msg import Int32, String


def generate_test_description():
    return create_test_launch(
        demo_nodes=[],
        fault_manager=False,
        gateway_params={'refresh_interval_ms': 30000, 'data_provider.idle_safety_net_sec': 0},
    )


class TestDataTypeChange(GatewayTestCase):

    def _publish_and_read(self, message, *, wait_for_eviction=False):
        expected_type = f'std_msgs/msg/{type(message).__name__}'

        def has_sample(body):
            if not body['data'] or body['x-medkit']['ros2']['type'] != expected_type:
                return False
            self.assertEqual(body['data'], {'data': message.data})
            return True

        with spinning_node('type_pub') as node:
            publisher = node.create_publisher(type(message), '/type_topic', 10)
            node.create_timer(0.1, lambda: publisher.publish(message))
            if wait_for_eviction:
                # Check that the graph event alone invalidates the slot before
                # a GET can repair it through the read-side fallback.
                self.poll_endpoint_until(
                    '/health',
                    lambda body: body['x-medkit-data-provider']['type_change_events'] > 0,
                    timeout=8 * get_time_scale(),
                )
            self.poll_endpoint_until(
                '/apps/type_pub/data/' + quote('/type_topic', safe=''),
                has_sample,
                timeout=8 * get_time_scale(),
            )

    def test_read_after_type_change(self):
        """Read a fresh sample and matching type through the same URL.

        @verifies REQ_INTEROP_019
        """
        self._publish_and_read(String(data='hello'))
        self._publish_and_read(Int32(data=7), wait_for_eviction=True)
        # The old subscription can keep Int32 first in the graph's list of types.
        self._publish_and_read(String(data='again'))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES)
