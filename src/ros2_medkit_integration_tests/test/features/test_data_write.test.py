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

"""Feature tests for data write (PUT) endpoints.

Validates publishing data to topics, validation errors for missing fields
and invalid formats, nonexistent components, and invalid JSON bodies.

Uses the host-derived default component (SOVD-aligned entity model).

"""

import threading
import unittest

import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch
from ros2_medkit_test_utils.ros_graph import spinning_node, wait_until
from std_msgs.msg import Float32


def generate_test_description():
    return create_test_launch(
        demo_nodes=['actuator', 'controller'],
        fault_manager=False,
    )


class TestDataWrite(GatewayTestCase):
    """Data write endpoint tests for publishing to topics."""

    MIN_EXPECTED_APPS = 2
    REQUIRED_APPS = {'actuator', 'controller'}

    # Cache for the dynamically-discovered host component ID
    _host_component_id = None

    def _get_host_component_id(self):
        """Get the host component ID (cached after first lookup)."""
        if TestDataWrite._host_component_id is not None:
            return TestDataWrite._host_component_id

        data = self.get_json('/components')
        components = data.get('items', [])
        self.assertEqual(
            len(components), 1,
            f'Expected exactly 1 host component, got {len(components)}'
        )
        TestDataWrite._host_component_id = components[0]['id']
        return TestDataWrite._host_component_id

    def test_publish_brake_command(self):
        """PUT /components/{component_id}/data/{topic_name} publishes data.

        Uses host-derived default component.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        topic_path = self.encode_topic_path('/chassis/brakes/command')
        response = requests.put(
            f'{self.BASE_URL}/components/{comp_id}/data/{topic_path}',
            json={'type': 'std_msgs/msg/Float32', 'data': {'data': 50.0}},
            timeout=10,
        )
        self.assertEqual(response.status_code, 200)

        data = response.json()
        # SOVD write response format with x-medkit extension
        self.assertIn('id', data)
        self.assertIn('data', data)
        self.assertIn('x-medkit', data)
        x_medkit = data['x-medkit']
        self.assertIn('ros2', x_medkit)
        self.assertEqual(x_medkit['ros2']['topic'], '/chassis/brakes/command')
        self.assertEqual(x_medkit['ros2']['type'], 'std_msgs/msg/Float32')
        self.assertEqual(x_medkit['status'], 'published')

    def test_publish_validation_missing_type(self):
        """PUT returns 400 when type is missing.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        topic_path = self.encode_topic_path('/chassis/brakes/command')
        response = requests.put(
            f'{self.BASE_URL}/components/{comp_id}/data/{topic_path}',
            json={'data': {'data': 50.0}},
            timeout=5,
        )
        self.assertEqual(response.status_code, 400)

        data = response.json()
        self.assertIn('error_code', data)
        self.assertIn('type', data['message'].lower())

    def test_publish_validation_missing_data(self):
        """PUT returns 400 when data is missing.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        topic_path = self.encode_topic_path('/chassis/brakes/command')
        response = requests.put(
            f'{self.BASE_URL}/components/{comp_id}/data/{topic_path}',
            json={'type': 'std_msgs/msg/Float32'},
            timeout=5,
        )
        self.assertEqual(response.status_code, 400)

        data = response.json()
        self.assertIn('error_code', data)
        self.assertIn('data', data['message'].lower())

    def test_publish_validation_invalid_type_format(self):
        """PUT returns 400 for invalid message type format.

        @verifies REQ_INTEROP_020
        """
        invalid_types = [
            'InvalidType',  # No slashes
            'std_msgs/Float32',  # Missing /msg/
            'std_msgs/srv/Empty',  # Wrong middle part (srv instead of msg)
            'a/b/c/d',  # Too many slashes (no /msg/)
            'a/msg/b/c',  # Too many slashes (3 instead of 2)
            '/msg/Type',  # Missing package (starts with /)
            'package/msg/',  # Missing type (ends with /)
        ]

        comp_id = self._get_host_component_id()
        topic_path = self.encode_topic_path('/chassis/brakes/command')
        for invalid_type in invalid_types:
            response = requests.put(
                f'{self.BASE_URL}/components/{comp_id}/data/{topic_path}',
                json={'type': invalid_type, 'data': {'data': 50.0}},
                timeout=5,
            )
            self.assertEqual(
                response.status_code, 400, f'Expected 400 for type: {invalid_type}'
            )

            data = response.json()
            self.assertIn('error_code', data)
            self.assertEqual(data['message'], 'Invalid message type format')

    def test_publish_nonexistent_component(self):
        """PUT returns 404 for unknown component.

        @verifies REQ_INTEROP_020
        """
        topic_path = self.encode_topic_path('/some/topic/path')
        response = requests.put(
            f'{self.BASE_URL}/components/nonexistent_component/data/{topic_path}',
            json={'type': 'std_msgs/msg/Float32', 'data': {'data': 50.0}},
            timeout=5,
        )
        self.assertEqual(response.status_code, 404)

        data = response.json()
        self.assertIn('error_code', data)
        self.assertEqual(data['message'], 'Entity not found')
        self.assertIn('parameters', data)
        self.assertEqual(data['parameters'].get('entity_id'), 'nonexistent_component')

    def test_publish_fixed_array_of_messages_one_too_many(self):
        """PUT with one element too many in a fixed array of messages is refused.

        test_msgs/msg/MultiNested has `Arrays[3] array_of_arrays`, and the
        member after it holds `std::vector`s. A fourth element, with three
        strings in its `string_values`, was written past the end of the array
        over those vectors, and the gateway process ended with a segmentation
        fault (#798). Now the write is refused with 400 naming the field, the
        gateway keeps answering, and the same write with three elements is
        published.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        topic_path = self.encode_topic_path('/data_write/multi_nested')
        url = f'{self.BASE_URL}/components/{comp_id}/data/{topic_path}'
        # Fewer than three strings and the old parser threw on the first
        # element instead of crashing.
        four = [{'string_values': ['a', 'b', 'c']} for _ in range(4)]
        response = requests.put(
            url,
            json={'type': 'test_msgs/msg/MultiNested', 'data': {'array_of_arrays': four}},
            timeout=10,
        )
        self.assertEqual(response.status_code, 400, response.text)
        body = response.json()
        self.assertEqual(body['error_code'], 'invalid-parameter')
        self.assertEqual(body['parameters']['fields'], [{
            'field': 'array_of_arrays',
            'message': 'has 4 items, the array has exactly 3',
        }])

        health = requests.get(f'{self.BASE_URL}/health', timeout=5)
        self.assertEqual(health.status_code, 200)

        response = requests.put(
            url,
            json={'type': 'test_msgs/msg/MultiNested', 'data': {'array_of_arrays': four[:3]}},
            timeout=10,
        )
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()['x-medkit']['status'], 'published')

    def test_publish_data_that_does_not_fit_the_type(self):
        """PUT with a value of the wrong JSON type or an unknown field is refused.

        dynmsg read every value from its YAML text, so "25" was published as
        25.0 and a misspelt field was dropped (#798). Now the write answers 400
        naming each field and publishes nothing, and an integer for a float
        field is still published, as a float. A node of this test subscribes to
        the topic and sees which messages arrive.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        topic = '/chassis/brakes/command'
        url = f'{self.BASE_URL}/components/{comp_id}/data/{self.encode_topic_path(topic)}'
        warm_up = 1.0

        def put(data):
            return requests.put(
                url, json={'type': 'std_msgs/msg/Float32', 'data': data}, timeout=10)

        received = []
        lock = threading.Lock()
        with spinning_node('data_write_brake_listener') as node:
            def on_message(msg):
                with lock:
                    received.append(msg.data)

            node.create_subscription(Float32, topic, on_message, 10)

            # Publish until a message arrives, so the subscription is matched.
            def matched():
                self.assertEqual(put({'data': warm_up}).status_code, 200)
                return wait_until(lambda: received, timeout=1.0)

            self.assertTrue(
                wait_until(matched, timeout=30.0, interval=0.0), 'subscription never matched')
            with lock:
                received.clear()

            response = put({'data': '25', 'dta': 1})
            self.assertEqual(response.status_code, 400, response.text)
            body = response.json()
            self.assertEqual(body['error_code'], 'invalid-parameter')
            self.assertEqual(body['parameters']['fields'], [
                {'field': 'data', 'message': 'must be a number, not a string'},
                {'field': 'dta', 'message': 'is not a field of std_msgs/msg/Float32'},
            ])

            response = put({'data': 50})
            self.assertEqual(response.status_code, 200, response.text)

            # A late copy of the warm-up value may still arrive; the first
            # other message must be the 50, not the refused 25.
            def first_after_warm_up():
                with lock:
                    return [v for v in received if v != warm_up][:1]

            first = wait_until(first_after_warm_up)
            self.assertEqual(first, [50.0])

    def test_refused_write_creates_no_publisher(self):
        """A refused PUT does not create a publisher for its topic.

        The message is serialized before the publisher is created. The refused
        write goes to a topic no other test writes; a valid write to a second
        topic follows, and once its publisher is in the graph, the first topic
        still has none.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        refused_topic = '/data_write/refused_only'
        valid_topic = '/data_write/after_refused'

        def put(topic, data):
            return requests.put(
                f'{self.BASE_URL}/components/{comp_id}/data/{self.encode_topic_path(topic)}',
                json={'type': 'std_msgs/msg/Float32', 'data': data},
                timeout=10,
            )

        with spinning_node('data_write_graph_watcher') as node:
            self.assertEqual(node.count_publishers(refused_topic), 0)
            self.assertEqual(put(refused_topic, {'data': 'x'}).status_code, 400)
            self.assertEqual(put(valid_topic, {'data': 1.0}).status_code, 200)
            self.assertTrue(
                wait_until(lambda: node.count_publishers(valid_topic) > 0),
                'the publisher of the valid write never appeared',
            )
            self.assertEqual(node.count_publishers(refused_topic), 0)

    def test_publish_data_over_the_limits_of_the_type(self):
        """PUT over a limit of the type answers 400 naming the field.

        Each case is a bounded string, a bounded sequence, a fixed array and an
        integer range of test_msgs, one step over the limit; one step inside
        it, the same write is published.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        cases = [
            ('test_msgs/msg/Strings', 'bounded_string_value', 'x' * 23, 'x' * 22,
             'has 23 bytes, the limit is 22'),
            ('test_msgs/msg/BoundedSequences', 'int32_values', [1, 2, 3, 4], [1, 2, 3],
             'has 4 items, the limit is 3'),
            ('test_msgs/msg/Arrays', 'int32_values', [1, 2], [1, 2, 3],
             'has 2 items, the array has exactly 3'),
            ('test_msgs/msg/BasicTypes', 'uint8_value', 256, 255,
             'is 256, outside uint8 (0 to 255)'),
        ]
        for msg_type, field, over, inside, message in cases:
            with self.subTest(msg_type):
                topic = '/data_write/limits/' + msg_type.rsplit('/', 1)[-1].lower()
                url = f'{self.BASE_URL}/components/{comp_id}/data/{self.encode_topic_path(topic)}'
                response = requests.put(
                    url, json={'type': msg_type, 'data': {field: over}}, timeout=10)
                self.assertEqual(response.status_code, 400, response.text)
                body = response.json()
                self.assertEqual(body['error_code'], 'invalid-parameter')
                self.assertEqual(
                    body['parameters']['fields'], [{'field': field, 'message': message}])
                self.assertEqual(body['parameters']['type'], msg_type)

                response = requests.put(
                    url, json={'type': msg_type, 'data': {field: inside}}, timeout=10)
                self.assertEqual(response.status_code, 200, response.text)

    def test_publish_invalid_json_body(self):
        """PUT returns 400 for invalid JSON body.

        @verifies REQ_INTEROP_020
        """
        comp_id = self._get_host_component_id()
        topic_path = self.encode_topic_path('/chassis/brakes/command')
        response = requests.put(
            f'{self.BASE_URL}/components/{comp_id}/data/{topic_path}',
            data='not valid json',
            headers={'Content-Type': 'application/json'},
            timeout=5,
        )
        self.assertEqual(response.status_code, 400)

        data = response.json()
        self.assertIn('error_code', data)
        self.assertIn('json', data['message'].lower())


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check all processes exited cleanly (SIGTERM allowed)."""
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}'
            )
