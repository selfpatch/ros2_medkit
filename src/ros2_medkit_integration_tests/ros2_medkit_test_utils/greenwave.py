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

"""Add topics to a running ``greenwave_monitor`` through its ``~/manage_topic`` service."""

import time

from greenwave_monitor_interfaces.srv import ManageTopic

from ros2_medkit_test_utils.ros_graph import spinning_node, wait_until

# greenwave's answer to an add of a topic it already monitors, i.e. a repeat after a lost answer.
ALREADY_MONITORED = 'Topic already being monitored'
CALL_TIMEOUT_SEC = 5.0
RETRY_PAUSE_SEC = 0.5


def add_greenwave_topic(topic, *, name='greenwave_monitor', timeout=60.0):
    """Make the greenwave_monitor node ``/<name>`` monitor ``topic``.

    ``topic`` is the fully-qualified name: greenwave stamps it into
    ``DiagnosticStatus.name``, which the graph provider matches byte for byte.
    greenwave looks the topic's type up in its own view of the ROS graph and answers
    "Failed to find type for topic" until that view shows a publisher, so the add is
    repeated until greenwave takes it. Raises AssertionError at ``timeout``.
    """
    deadline = time.monotonic() + timeout
    last_answer = 'no answer'
    with spinning_node('greenwave_topic_client') as node:
        client = node.create_client(ManageTopic, f'/{name}/manage_topic')
        if not client.wait_for_service(timeout_sec=timeout):
            raise AssertionError(f'/{name}/manage_topic not available after {timeout}s')
        while time.monotonic() < deadline:
            future = client.call_async(ManageTopic.Request(topic_name=topic, add_topic=True))
            if wait_until(future.done, timeout=CALL_TIMEOUT_SEC) is None:
                client.remove_pending_request(future)
                last_answer = f'no answer within {CALL_TIMEOUT_SEC}s'
                continue
            response = future.result()
            if response.success or response.message == ALREADY_MONITORED:
                return
            last_answer = response.message
            time.sleep(RETRY_PAUSE_SEC)
    raise AssertionError(
        f'/{name} did not take {topic} within {timeout}s, last answer: {last_answer}')
