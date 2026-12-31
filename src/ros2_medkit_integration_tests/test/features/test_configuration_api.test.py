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

"""Feature tests for configuration API (list, get, set, reset).

Validates listing, reading, writing, and resetting ROS 2 node parameters
via the SOVD-compliant configurations endpoint.

"""

import os
import unittest

from ament_index_python.packages import get_package_prefix
import launch_testing
import launch_testing.actions
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    PARAM_SERVICE_TIMEOUT,
)
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch


# A plugin declares the gateway's one read-only parameter, plugins.<name>.path.
PLUGIN = 'minimal_plugin'
PLUGIN_PATH_PARAM = f'plugins.{PLUGIN}.path'


def _minimal_plugin_path():
    return os.path.join(get_package_prefix('ros2_medkit_gateway'), 'lib',
                        'ros2_medkit_gateway', 'libtest_minimal_plugin.so')


def generate_test_description():
    return create_test_launch(
        demo_nodes=['temp_sensor', 'dynamic_params'],
        fault_manager=False,
        gateway_params={
            'plugins': [PLUGIN],
            PLUGIN_PATH_PARAM: _minimal_plugin_path(),
        },
    )


class TestConfigurationApi(GatewayTestCase):
    """Configuration API tests for parameters."""

    MIN_EXPECTED_APPS = 2
    REQUIRED_APPS = {'temp_sensor', 'dynamic_params'}

    # Monotonic param-service readiness, cached across this class's tests.
    _param_service_ready = False
    _param_service_dead = False

    def setUp(self):
        """Wait for the node's parameter service before each test.

        The configurations endpoints read the ROS 2 parameter service on the
        temp_sensor node, which can be briefly unavailable just after discovery
        (the endpoint returns 503 until it is ready) - more likely under the
        slowdown of the sanitizer jobs. Gate every test on it being ready.

        Readiness is monotonic, so cache it on the class: only the first test
        polls (up to PARAM_SERVICE_TIMEOUT); the rest return immediately. On a
        genuinely dead service the first poll times out and marks the class dead
        so the remaining tests fail fast, instead of each paying the full
        timeout (which would blow the ctest job budget).
        """
        super().setUp()
        cls = type(self)
        if cls._param_service_ready:
            return
        if cls._param_service_dead:
            self.fail('parameter service was not ready (cached from an earlier test)')
        try:
            self.poll_endpoint_until(
                '/apps/temp_sensor/configurations',
                timeout=PARAM_SERVICE_TIMEOUT,
            )
        except AssertionError:
            cls._param_service_dead = True
            raise
        cls._param_service_ready = True

    def test_01_list_configurations(self):
        """GET /apps/{app_id}/configurations lists all parameters.

        @verifies REQ_INTEROP_048
        """
        response = requests.get(
            f'{self.BASE_URL}/apps/temp_sensor/configurations',
            timeout=10
        )
        self.assertEqual(response.status_code, 200)

        data = response.json()
        # Items array format with x-medkit extension
        self.assertIn('items', data)
        self.assertIn('x-medkit', data)
        x_medkit = data['x-medkit']
        self.assertEqual(x_medkit['entity_id'], 'temp_sensor')
        self.assertIn('parameters', x_medkit)
        self.assertIsInstance(x_medkit['parameters'], list)

        # Verify we have parameters from the demo node
        param_names = [p['name'] for p in x_medkit['parameters']]
        self.assertIn('publish_rate', param_names)
        self.assertIn('min_temp', param_names)
        self.assertIn('max_temp', param_names)
        self.assertIn('temp_step', param_names)

        # Verify parameter structure in x-medkit
        for param in x_medkit['parameters']:
            self.assertIn('name', param)
            self.assertIn('value', param)
            self.assertIn('type', param)

    def test_02_get_configuration(self):
        """GET /apps/{app_id}/configurations/{param_name} gets parameter.

        @verifies REQ_INTEROP_049
        """
        response = requests.get(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/publish_rate',
            timeout=10
        )
        self.assertEqual(response.status_code, 200)

        data = response.json()
        # SOVD ReadValue format with x-medkit extension
        self.assertIn('id', data)
        self.assertEqual(data['id'], 'publish_rate')
        self.assertIn('data', data)
        self.assertIn('x-medkit', data)
        x_medkit = data['x-medkit']
        self.assertEqual(x_medkit['entity_id'], 'temp_sensor')
        self.assertIn('parameter', x_medkit)

        param = x_medkit['parameter']
        self.assertIn('name', param)
        self.assertEqual(param['name'], 'publish_rate')
        self.assertIn('value', param)
        self.assertIn('type', param)
        self.assertEqual(param['type'], 'double')
        # Default value is 2.0
        self.assertEqual(param['value'], 2.0)

    def test_03_set_configuration(self):
        """PUT /apps/{app_id}/configurations/{param_name} sets parameter.

        This test modifies min_temp and resets it within the same test.

        @verifies REQ_INTEROP_050
        """
        # Register cleanup to reset value even if assertions fail
        self.addCleanup(
            lambda: requests.delete(
                f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
                timeout=10
            )
        )

        # Set a new value using SOVD "data" field
        response = requests.put(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
            json={'data': 80.0},
            timeout=10
        )
        self.assertEqual(response.status_code, 200)

        data = response.json()
        # SOVD write response format with x-medkit extension
        self.assertIn('id', data)
        self.assertEqual(data['id'], 'min_temp')
        self.assertIn('data', data)
        self.assertEqual(data['data'], 80.0)
        self.assertIn('x-medkit', data)
        x_medkit = data['x-medkit']
        self.assertEqual(x_medkit['entity_id'], 'temp_sensor')
        self.assertIn('parameter', x_medkit)

        param = x_medkit['parameter']
        self.assertIn('name', param)
        self.assertEqual(param['name'], 'min_temp')
        self.assertIn('value', param)
        self.assertEqual(param['value'], 80.0)
        self.assertIn('type', param)
        self.assertEqual(param['type'], 'double')

        # Verify the value was actually set by reading it back
        verify_response = requests.get(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
            timeout=10
        )
        self.assertEqual(verify_response.status_code, 200)
        verify_data = verify_response.json()
        self.assertEqual(verify_data['x-medkit']['parameter']['value'], 80.0)

    def test_04_delete_configuration_resets_to_default(self):
        """DELETE /apps/{app_id}/configurations/{param_name} resets to default.

        The DELETE method resets the parameter to its default value.
        It first changes the value, then resets it, then verifies the reset.

        @verifies REQ_INTEROP_052
        """
        # Register cleanup to reset value even if assertions fail
        self.addCleanup(
            lambda: requests.delete(
                f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
                timeout=10
            )
        )

        # First, change the value from default using SOVD "data" field
        set_response = requests.put(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
            json={'data': -50.0},
            timeout=10
        )
        self.assertEqual(set_response.status_code, 200)

        # Now reset to default via DELETE - SOVD returns 204 No Content
        response = requests.delete(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
            timeout=10
        )
        self.assertEqual(response.status_code, 204)

        # Verify the value was actually reset by reading it
        get_response = requests.get(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
            timeout=10
        )
        self.assertEqual(get_response.status_code, 200)
        get_data = get_response.json()
        # The value should be reset to default (85.0)
        self.assertEqual(get_data['x-medkit']['parameter']['value'], 85.0)

    def test_05_configurations_nonexistent_app(self):
        """GET /apps/{app_id}/configurations returns 404 for unknown app.

        @verifies REQ_INTEROP_048
        """
        response = requests.get(
            f'{self.BASE_URL}/apps/nonexistent_app/configurations',
            timeout=10
        )
        self.assertEqual(response.status_code, 404)

        data = response.json()
        self.assertIn('error_code', data)
        self.assertEqual(data['message'], 'Entity not found')
        self.assertIn('parameters', data)
        self.assertIn('entity_id', data['parameters'])
        self.assertEqual(data['parameters'].get('entity_id'), 'nonexistent_app')

    def test_06_configuration_nonexistent_parameter(self):
        """GET configurations/{param_name} returns 404 for unknown param.

        @verifies REQ_INTEROP_049
        """
        response = requests.get(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/nonexistent_param',
            timeout=10
        )
        self.assertEqual(response.status_code, 404)

        data = response.json()
        self.assertIn('error_code', data)
        self.assertIn('parameters', data)
        self.assertEqual(data['parameters'].get('id'), 'nonexistent_param')

    def test_06b_every_verb_rejects_an_oversized_config_id(self):
        """GET, PUT and DELETE all enforce the 512-character `config_id` bound.

        The OpenAPI document publishes `maxLength: 512` on every route carrying
        `{config_id}`, from one table keyed by the parameter name - so it cannot
        distinguish a route whose handler checks from one whose handler does
        not. DELETE was that route: it read the capture and never measured it,
        while GET and PUT both rejected. All three verbs are driven here so the
        published bound is backed on each of them rather than on two out of
        three. The `fault_code` half of the same table is covered by
        `test_faults_api.test.py`.

        @verifies REQ_INTEROP_049
        @verifies REQ_INTEROP_050
        @verifies REQ_INTEROP_052
        """
        oversized = 'p' * 513
        base = f'{self.BASE_URL}/apps/temp_sensor/configurations/{oversized}'
        for verb, call in (
            ('GET', lambda: requests.get(base, timeout=10)),
            ('PUT', lambda: requests.put(base, json={'data': 1.0}, timeout=10)),
            ('DELETE', lambda: requests.delete(base, timeout=10)),
        ):
            with self.subTest(verb=verb):
                response = call()
                self.assertEqual(response.status_code, 400, f'{verb}: {response.text}')
                self.assertIn('error_code', response.json())

        # A 512-character id is inside the bound, so the rejection above is the
        # length check and not the route refusing every long-ish name.
        at_limit = f'{self.BASE_URL}/apps/temp_sensor/configurations/{"p" * 512}'
        self.assertEqual(requests.get(at_limit, timeout=10).status_code, 404)

    def test_07_set_configuration_missing_value(self):
        """PUT configurations/{param_name} returns 400 when value missing.

        @verifies REQ_INTEROP_050
        """
        response = requests.put(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/min_temp',
            json={},
            timeout=10
        )
        self.assertEqual(response.status_code, 400)

        data = response.json()
        self.assertIn('error_code', data)
        # SOVD format expects "data" field
        self.assertIn('data', data['message'].lower())

    def test_07b_set_configuration_unconvertible_value(self):
        """A value that cannot become the parameter's type is 400, not 500.

        A mixed-type array makes the JSON->ParameterValue conversion throw, and
        the throw used to land in the transport's outer catch, which reports
        INTERNAL_ERROR and so answers 500 - the gateway taking the blame for a
        body the caller chose. Both write paths are covered: temp_sensor is a
        remote node (parameter service round trip) and the gateway node is its
        own, and the conversion sits on both.

        @verifies REQ_INTEROP_050
        """
        remote = requests.put(
            f'{self.BASE_URL}/apps/temp_sensor/configurations/publish_rate',
            json={'data': [1, 'not-a-number']},
            timeout=10
        )
        self.assertEqual(remote.status_code, 400, remote.text)
        self.assertEqual(remote.json()['error_code'], 'invalid-parameter')

        own = requests.put(
            f'{self.BASE_URL}/apps/ros2_medkit_gateway/configurations'
            '/refresh_interval_ms',
            json={'data': [1, 'not-a-number']},
            timeout=10
        )
        self.assertEqual(own.status_code, 400, own.text)
        self.assertEqual(own.json()['error_code'], 'invalid-parameter')

        # The rejected write must not have changed anything.
        after = self.get_json('/apps/temp_sensor/configurations/publish_rate')
        self.assertEqual(after['x-medkit']['parameter']['value'], 2.0)

    def test_07c_own_read_only_parameter_is_forbidden(self):
        """A read-only parameter of the gateway itself answers 403, as a remote one does."""
        url = (f'{self.BASE_URL}/apps/ros2_medkit_gateway/configurations/'
               f'{PLUGIN_PATH_PARAM}')
        before = requests.get(url, timeout=10)
        self.assertEqual(before.status_code, 200, before.text)
        self.assertEqual(before.json()['x-medkit']['parameter']['value'], _minimal_plugin_path())

        response = requests.put(url, json={'data': '/tmp/other_plugin.so'}, timeout=10)
        self.assertEqual(response.status_code, 403, response.text)
        self.assertEqual(response.json()['error_code'], 'vendor-error')
        self.assertEqual(response.json()['vendor_code'], 'x-medkit-ros2-parameter-read-only')

        after = requests.get(url, timeout=10)
        self.assertEqual(after.json()['x-medkit']['parameter']['value'], _minimal_plugin_path())

    def test_08_root_endpoint_includes_configurations(self):
        """Root endpoint lists configurations endpoints and capability.

        @verifies REQ_INTEROP_048
        """
        data = self.get_json('/')

        # Verify configurations endpoints are listed
        self.assertIn('endpoints', data)
        config_endpoints = [e for e in data['endpoints'] if 'configurations' in e.lower()]
        self.assertGreater(len(config_endpoints), 0, 'Should have configurations endpoints')

        # Verify configurations capability is listed
        self.assertIn('capabilities', data)
        self.assertIn('configurations', data['capabilities'])
        self.assertTrue(data['capabilities']['configurations'])

    def test_09_empty_array_keeps_the_type_of_a_dynamic_array_parameter(self):
        """An empty JSON array has no type: a dynamically typed array parameter keeps its own."""
        self.poll_endpoint_until('/apps/dynamic_params/configurations',
                                 timeout=PARAM_SERVICE_TIMEOUT)
        base = f'{self.BASE_URL}/apps/dynamic_params/configurations'
        for name, array_type in (('ints', 'int_array'), ('doubles', 'double_array'),
                                 ('flags', 'bool_array'), ('names', 'string_array'),
                                 ('bytes', 'byte_array')):
            with self.subTest(name):
                response = requests.put(f'{base}/{name}', json={'data': []}, timeout=10)
                self.assertEqual(response.status_code, 200, response.text)
                self.assertEqual(response.json()['x-medkit']['parameter']['type'], array_type)
                read = requests.get(f'{base}/{name}', timeout=10)
                self.assertEqual(read.status_code, 200, read.text)
                parameter = read.json()['x-medkit']['parameter']
                self.assertEqual((parameter['type'], parameter['value']), (array_type, []))

    def test_09b_empty_array_on_a_dynamic_scalar_parameter_is_an_empty_array(self):
        """An empty JSON array on a dynamically typed string parameter is no string "[]"."""
        self.poll_endpoint_until('/apps/dynamic_params/configurations',
                                 timeout=PARAM_SERVICE_TIMEOUT)
        url = f'{self.BASE_URL}/apps/dynamic_params/configurations/label'
        self.addCleanup(lambda: requests.delete(url, timeout=10))
        response = requests.put(url, json={'data': []}, timeout=10)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json()['x-medkit']['parameter']['type'], 'string_array')
        read = requests.get(url, timeout=10)
        self.assertEqual(read.status_code, 200, read.text)
        parameter = read.json()['x-medkit']['parameter']
        self.assertEqual((parameter['type'], parameter['value']), ('string_array', []))

    def test_10_dynamic_array_parameter_takes_the_type_of_a_non_empty_value(self):
        """A non-empty value still sets the type of a dynamically typed parameter."""
        self.poll_endpoint_until('/apps/dynamic_params/configurations',
                                 timeout=PARAM_SERVICE_TIMEOUT)
        url = f'{self.BASE_URL}/apps/dynamic_params/configurations/ints'
        self.addCleanup(lambda: requests.delete(url, timeout=10))
        response = requests.put(url, json={'data': ['x', 'y']}, timeout=10)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(response.json()['x-medkit']['parameter']['type'], 'string_array')

    def test_10b_a_float_in_a_number_array_makes_a_double_array(self):
        """Integers and a float on a dynamically typed parameter are a double array, none cut."""
        self.poll_endpoint_until('/apps/dynamic_params/configurations',
                                 timeout=PARAM_SERVICE_TIMEOUT)
        url = f'{self.BASE_URL}/apps/dynamic_params/configurations/doubles'
        self.addCleanup(lambda: requests.delete(url, timeout=10))
        for sent, expected in (([1, 2.5], ('double_array', [1.0, 2.5])),
                               ([2.5, 1], ('double_array', [2.5, 1.0])),
                               ([1, 2], ('int_array', [1, 2]))):
            with self.subTest(sent=sent):
                response = requests.put(url, json={'data': sent}, timeout=10)
                self.assertEqual(response.status_code, 200, response.text)
                parameter = response.json()['x-medkit']['parameter']
                self.assertEqual((parameter['type'], parameter['value']), expected)
                read = requests.get(url, timeout=10)
                self.assertEqual(read.status_code, 200, read.text)
                parameter = read.json()['x-medkit']['parameter']
                self.assertEqual((parameter['type'], parameter['value']), expected)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check all processes exited cleanly (SIGTERM allowed)."""
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}'
            )
