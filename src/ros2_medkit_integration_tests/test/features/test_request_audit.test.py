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

"""Exercise request audit output from a real gateway with simulated ROS services."""

import json
import os
import secrets
import subprocess
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
import requests
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ClearFault, GetFaultChecked, ListFaultsChecked, ReportFault
from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES, API_BASE_PATH, DEFAULT_PORT, GATEWAY_STARTUP_TIMEOUT,
    get_test_port, PARAM_SERVICE_TIMEOUT, PARAM_SERVICE_TIMEOUT_BASE,
)
from ros2_medkit_test_utils.coverage import get_coverage_env
from ros2_medkit_test_utils.launch_helpers import create_gateway_node
from ros2_medkit_test_utils.ros_graph import wait_until

BASE = f'http://127.0.0.1:{DEFAULT_PORT}{API_BASE_PATH}'
SENSOR_APP_ID = 'lab_632_temperature'
SENSOR_APP = f'/apps/{SENSOR_APP_ID}'
CONFIGURATIONS = f'{SENSOR_APP}/configurations'
CONFIGURATION = f'{CONFIGURATIONS}/min_temp'
SUBJECT = 'audit_test_caller'
OAUTH_SUBJECT = 'oauth_test_caller'
ROOT = 'SIMULATED_ROOT'
SYMPTOMS = ['SIMULATED_SYMPTOM_A', 'SIMULATED_SYMPTOM_B']
PLC_APP_ID = 'test_route_plc_app'
PLC_APP = f'/apps/{PLC_APP_ID}'
PLC_DATA = f'{PLC_APP}/data'
PLC_PLUGIN_DATA = f'{PLC_APP}/x-plc-data'
CALLER_ONLY_POINT = 'audit_level'
FAULT_TRIGGERS = f'{PLC_APP}/fault-triggers'
TRIGGER_FAULT = 'SIMULATED_LEVEL_HIGH'
PLUGIN_FAULTS = '/apps/test_plc_app/faults'
PLUGIN_ROOT = 'SIMULATED_PLUGIN_ROOT'
PLUGIN_SYMPTOMS = ['SIMULATED_PLUGIN_SYMPTOM_A', 'SIMULATED_PLUGIN_SYMPTOM_B']


def generate_test_description():
    jwt_secret = secrets.token_hex(32)
    client_secret = secrets.token_hex(24)
    oauth_secret = secrets.token_hex(24)
    credentials = (jwt_secret, client_secret, oauth_secret)
    sentinels = (secrets.token_hex(24), secrets.token_hex(24))
    plugin_dir = os.path.join(
        get_package_prefix('ros2_medkit_gateway'), 'lib', 'ros2_medkit_gateway',
    )
    log_env = {'RCUTILS_CONSOLE_OUTPUT_FORMAT': '[{name}] {message}'}
    gateway = create_gateway_node(
        extra_params={
            'auth.public_routes': [
                f'GET {API_BASE_PATH}{path}'
                for path in (PLC_PLUGIN_DATA, PLC_DATA, PLC_DATA + '/level')
            ],
            'plugins': ['test_route_data', 'test_data_provider'],
            'plugins.test_route_data.path':
                os.path.join(plugin_dir, 'libtest_route_data_plugin.so'),
            'plugins.test_route_data.audit_probe_subject': SUBJECT,
            'plugins.test_data_provider.path':
                os.path.join(plugin_dir, 'libtest_data_provider_plugin.so'),
            'plugins.test_data_provider.fault_code': PLUGIN_ROOT,
            'plugins.test_data_provider.auto_cleared_codes': PLUGIN_SYMPTOMS,
            'fault_triggers.poll_interval_ms': 200,
            'audit.enabled': True,
            'audit.record_for': 'all',
            'audit.exclude_paths': [
                f'{API_BASE_PATH}/health', f'{API_BASE_PATH}/apps/*/configurations',
            ],
        },
        extra_env={
            **log_env,
            'MEDKIT_AUTH_DISABLED': '0',
            'MEDKIT_JWT_SECRET': jwt_secret,
            'MEDKIT_CLIENTS': (
                f'{SUBJECT}:{client_secret}:admin,{OAUTH_SUBJECT}:{oauth_secret}:viewer'
            ),
        },
    )
    mode_params = {
        'default_off': {},
        'explicit_off': {
            'audit.enabled': False,
            'audit.record_for': 'all',
            'audit.exclude_paths': [f'{API_BASE_PATH}/health'],
        },
        'disabled_invalid': {'audit.enabled': False, 'audit.record_for': 'writte'},
        'none': {'audit.enabled': True, 'audit.record_for': 'none'},
        'write': {'audit.enabled': True, 'audit.record_for': 'write'},
        'all': {
            'audit.enabled': True,
            'audit.record_for': 'all',
            'audit.exclude_paths': [
                f'{API_BASE_PATH}/health', f'{API_BASE_PATH}/docs', f'{API_BASE_PATH}/**/docs',
            ],
        },
    }
    mode_gateways = {}
    for offset, (mode, params) in enumerate(mode_params.items(), start=1):
        port = get_test_port(offset)
        node = create_gateway_node(
            port=port, name=f'audit_mode_{mode}', extra_params=params,
            extra_env={**log_env, 'MEDKIT_AUTH_DISABLED': '1'},
        )
        mode_gateways[mode] = (node, f'http://127.0.0.1:{port}{API_BASE_PATH}')

    filtered_port = get_test_port(len(mode_gateways) + 1)
    filtered_gateway = create_gateway_node(
        port=filtered_port, name='audit_filtered_info',
        extra_params={
            'audit.enabled': True, 'audit.record_for': 'all',
            'audit.exclude_paths': [f'{API_BASE_PATH}/health'],
        },
        extra_env={**log_env, 'MEDKIT_AUTH_DISABLED': '1'},
        ros_arguments=['--log-level', 'request_audit:=warn'],
    )

    return launch.LaunchDescription([
        gateway,
        filtered_gateway,
        *(node for node, _ in mode_gateways.values()),
        launch_ros.actions.Node(
            package='ros2_medkit_integration_tests',
            executable='demo_engine_temp_sensor',
            name=SENSOR_APP_ID,
            namespace='/powertrain/engine',
            output='screen',
            additional_env=get_coverage_env('ros2_medkit_integration_tests'),
            sigterm_timeout='30',
            sigkill_timeout='15',
        ),
        launch_testing.actions.ReadyToTest(),
    ]), {
        'gateway_node': gateway,
        'filtered_gateway': filtered_gateway,
        'filtered_base': f'http://127.0.0.1:{filtered_port}{API_BASE_PATH}',
        'mode_gateways': mode_gateways,
        'credentials': credentials,
        'started_at_ms': time.time_ns() // 1_000_000,
        'write_window': [],
        'sentinels': sentinels,
        'private_values': [*credentials, *sentinels],
        'trigger_delete_paths': [],
    }


def audit_records(output):
    marker = '[request_audit] '
    return [json.loads(line.split(marker, 1)[1]) for line in output.splitlines()
            if marker in line]


class TestGatewayRequestAudit(unittest.TestCase):

    def wait_for_ok(self, client, path, headers=None, *, base=BASE, timeout=None):
        last_status = None

        def ready():
            nonlocal last_status
            request_timeout = 5 if timeout is None else min(timeout, PARAM_SERVICE_TIMEOUT)
            response = client.get(base + path, headers=headers, timeout=request_timeout)
            last_status = response.status_code
            return last_status == 200

        if not wait_until(ready, timeout=PARAM_SERVICE_TIMEOUT_BASE, interval=0.2):
            self.fail(f'Resource did not become ready: {base}{path} (last HTTP {last_status})')

    def test_configured_modes(self, proc_output, mode_gateways):
        with requests.Session() as client:
            for mode, (gateway, base) in mode_gateways.items():
                with self.subTest(mode=mode):
                    proc_output.assertWaitFor('Medkit Gateway ready on', process=gateway,
                                              timeout=GATEWAY_STARTUP_TIMEOUT)
                    self.wait_for_ok(client, CONFIGURATIONS, base=base)
                    health = client.get(base + '/health', timeout=5)
                    self.assertEqual(health.status_code, 200)
                    write = client.put(base + CONFIGURATION, json={'data': 80.0}, timeout=5)
                    self.assertEqual(write.status_code, 200)
                    self.assertEqual(write.json()['data'], 80.0)
                    if mode == 'all':
                        for path in ('/docs', '/apps/docs', f'{SENSOR_APP}/docs'):
                            with self.subTest(path=path):
                                docs = client.get(base + path, timeout=5)
                                self.assertEqual(docs.status_code, 200)
                                self.assertIn('openapi', docs.json())

    def test_invalid_enabled_mode(self):
        executable = os.path.join(
            get_package_prefix('ros2_medkit_gateway'),
            'lib', 'ros2_medkit_gateway', 'gateway_node',
        )
        result = subprocess.run(
            [executable, '--ros-args',
             '-p', 'audit.enabled:=true',
             '-p', 'audit.record_for:=writte'],
            capture_output=True, text=True, timeout=GATEWAY_STARTUP_TIMEOUT,
            env={**os.environ, 'MEDKIT_AUTH_DISABLED': '1'},
            check=False,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Invalid audit.record_for: writte', result.stdout + result.stderr)

    def test_filtered_info_counts_drops(self, proc_output, filtered_gateway, filtered_base):
        proc_output.assertWaitFor('Medkit Gateway ready on', process=filtered_gateway,
                                  timeout=GATEWAY_STARTUP_TIMEOUT)
        with requests.Session() as client:
            def audit_health():
                response = client.get(filtered_base + '/health', timeout=5)
                self.assertEqual(response.status_code, 200)
                health = response.json()
                self.assertEqual(health['status'], 'healthy')
                return health['x-medkit-audit']

            self.assertEqual(audit_health(), {'dropped': 0, 'healthy': True})
            for _ in range(4):
                response = client.get(filtered_base + '/version-info', timeout=5)
                self.assertEqual(response.status_code, 200)

            expected = {'dropped': 4, 'healthy': False}
            observed = None

            def matches():
                nonlocal observed
                observed = audit_health()
                return observed == expected

            wait_until(matches, timeout=PARAM_SERVICE_TIMEOUT_BASE)
            self.assertEqual(observed, expected)

    def test_write_rejection_early_response_and_clear(
        self, proc_output, gateway_node, credentials, sentinels, write_window,
        private_values, trigger_delete_paths,
    ):
        proc_output.assertWaitFor('Medkit Gateway ready on', process=gateway_node, timeout=30)
        with requests.Session() as client:
            login = client.post(BASE + '/auth/authorize', json={
                'grant_type': 'client_credentials',
                'client_id': SUBJECT,
                'client_secret': credentials[1],
            }, timeout=5)
            self.assertEqual(login.status_code, 200)
            tokens = login.json()
            token = tokens['access_token']
            private_values.extend((token, tokens['refresh_token']))
            spoofed = {'X-Client-Id': sentinels[0]}
            headers = {'Authorization': f'Bearer {token}', **spoofed}
            self.exercise_oauth(client, headers, credentials[2], private_values)
            self.wait_for_ok(client, PLC_APP, headers)
            authenticated = client.get(BASE + PLC_PLUGIN_DATA, headers=headers, timeout=5)
            self.assertEqual(authenticated.status_code, 200)
            self.assertEqual(authenticated.json()['caller'], {'sub': SUBJECT, 'role': 'admin'})
            anonymous = client.get(BASE + PLC_PLUGIN_DATA, headers=spoofed, timeout=5)
            self.assertEqual(anonymous.status_code, 200)
            self.assertNotIn('caller', anonymous.json())
            self.exercise_delegated_data(client, headers, spoofed)

            self.wait_for_ok(client, CONFIGURATIONS, headers)
            health = client.get(BASE + '/health', headers=headers, timeout=5)
            self.assertEqual(health.status_code, 200)
            write_window.append(time.time_ns() // 1_000_000)
            success = client.put(BASE + CONFIGURATION, json={'data': 80.0},
                                 params={'hidden': sentinels[1]}, headers=headers, timeout=5)
            write_window.append(time.time_ns() // 1_000_000)
            self.assertEqual(success.status_code, 200)
            self.assertEqual(success.json()['data'], 80.0)

            early = client.get(BASE + CONFIGURATION, headers={**headers, 'Range': 'invalid'},
                               timeout=5)
            self.assertEqual(early.status_code, 416)

            denied = client.put(BASE + CONFIGURATION, headers=spoofed, timeout=5)
            self.assertEqual(denied.status_code, 401)
            self.exercise_clear(client, headers, trigger_delete_paths)

    def exercise_delegated_data(self, client, headers, spoofed):
        for path in (PLC_DATA, PLC_DATA + '/level'):
            with self.subTest(path=path):
                authenticated = client.get(BASE + path, headers=headers, timeout=5)
                self.assertEqual(authenticated.status_code, 200)
                authenticated_data = authenticated.json()
                self.assertEqual(authenticated_data['caller'], {'sub': SUBJECT, 'role': 'admin'})

                anonymous = client.get(BASE + path, headers=spoofed, timeout=5)
                self.assertEqual(anonymous.status_code, 200)
                anonymous_data = anonymous.json()
                self.assertNotIn('caller', anonymous_data)
                if path == PLC_DATA:
                    self.assertIn(CALLER_ONLY_POINT,
                                  [item['name'] for item in authenticated_data['items']])
                    self.assertNotIn(CALLER_ONLY_POINT,
                                     [item['name'] for item in anonymous_data['items']])

        rejected = client.post(BASE + PLC_APP + '/triggers', headers=headers, timeout=10, json={
            'resource': f'{API_BASE_PATH}{PLC_DATA}/{CALLER_ONLY_POINT}',
            'trigger_condition': {'condition_type': 'OnChange'},
        })
        self.assertEqual(rejected.status_code, 400)
        self.assertIn(
            f"data point '{CALLER_ONLY_POINT}' does not exist", rejected.json()['message'],
        )

    def exercise_oauth(self, client, headers, oauth_secret, private_values):
        credentials = {'client_id': OAUTH_SUBJECT, 'client_secret': oauth_secret}
        login = client.post(BASE + '/auth/authorize', headers=headers, timeout=5,
                            json={**credentials, 'grant_type': 'client_credentials'})
        self.assertEqual(login.status_code, 200)
        tokens = login.json()
        private_values.extend((tokens['access_token'], tokens['refresh_token']))
        refresh = client.post(BASE + '/auth/token/', headers=headers, timeout=5, json={
            **credentials, 'grant_type': 'refresh_token', 'refresh_token': tokens['refresh_token'],
        })
        self.assertEqual(refresh.status_code, 200)
        refreshed_tokens = refresh.json()
        private_values.extend((
            refreshed_tokens['access_token'], refreshed_tokens['refresh_token'],
        ))
        revoked = client.post(BASE + '/auth/revoke', headers=headers, timeout=5, json={
            **credentials, 'token': refreshed_tokens['refresh_token'],
        })
        self.assertEqual(revoked.status_code, 200)

    def exercise_clear(self, client, headers, trigger_delete_paths):
        # The ROS service response is the independent oracle for this HTTP request's cascade.
        def list_faults(_request, response):
            response.success = True
            response.faults = [Fault(fault_code=ROOT, status='CONFIRMED')]
            return response

        clear_requests = []
        trigger_reported = threading.Event()

        def clear_fault(request, response):
            clear_requests.append((request.fault_code, request.skip_correlation_auto_clear))
            response.success = request.fault_code in (ROOT, TRIGGER_FAULT)
            if request.fault_code == ROOT and not request.skip_correlation_auto_clear:
                response.auto_cleared_codes = SYMPTOMS
            return response

        def report_fault(request, response):
            response.accepted = (
                request.fault_code == TRIGGER_FAULT and request.source_id == PLC_APP_ID
            )
            if response.accepted:
                trigger_reported.set()
            return response

        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node('audit_simulated_fault_manager', context=context)
        node.create_service(ListFaultsChecked, '/fault_manager/list_faults_checked', list_faults)
        node.create_service(GetFaultChecked, '/fault_manager/get_fault_checked',
                            lambda _request, reply: reply)
        node.create_service(ClearFault, '/fault_manager/clear_fault', clear_fault)
        node.create_service(ReportFault, '/fault_manager/report_fault', report_fault)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        worker = threading.Thread(target=executor.spin)
        worker.start()
        try:
            self.wait_for_ok(client, '/faults', headers, timeout=12)
            response = client.delete(BASE + '/faults', headers=headers, timeout=10)
            self.assertEqual(response.status_code, 204)

            single = client.delete(BASE + PLUGIN_FAULTS + '/' + PLUGIN_ROOT,
                                   headers=headers, timeout=10)
            self.assertEqual(single.status_code, 200)
            self.assertEqual(single.json()['auto_cleared_codes'], PLUGIN_SYMPTOMS)
            bulk = client.delete(BASE + PLUGIN_FAULTS, headers=headers, timeout=10)
            self.assertEqual(bulk.status_code, 204)
            self.exercise_fault_triggers(client, headers, trigger_reported, trigger_delete_paths)
        finally:
            executor.shutdown()
            worker.join()
            node.destroy_node()
            rclpy.shutdown(context=context)
        self.assertEqual(clear_requests, [(ROOT, False), (TRIGGER_FAULT, True)])

    def exercise_fault_triggers(self, client, headers, trigger_reported, trigger_delete_paths):
        body = {'operator': '>=', 'threshold': 80.0, 'severity': 'ERROR'}
        rejected = client.post(BASE + FAULT_TRIGGERS, headers=headers, timeout=10, json={
            **body, 'data_name': CALLER_ONLY_POINT, 'fault_code': 'SIMULATED_CALLER_PROBE',
            'active': True,
        })
        self.assertEqual(rejected.status_code, 400)
        self.assertIn(
            f"data point '{CALLER_ONLY_POINT}' does not exist", rejected.json()['message'],
        )

        crossed = client.post(BASE + FAULT_TRIGGERS, headers=headers, timeout=10, json={
            **body, 'data_name': 'level', 'fault_code': TRIGGER_FAULT,
        })
        self.assertEqual(crossed.status_code, 201)
        self.assertTrue(trigger_reported.wait(PARAM_SERVICE_TIMEOUT),
                        'Trigger fault was not reported by the expected app')
        path = f"{FAULT_TRIGGERS}/{crossed.json()['id']}"
        response = client.delete(BASE + path, headers=headers, timeout=10)
        self.assertEqual(response.status_code, 204)
        trigger_delete_paths.append(API_BASE_PATH + path)


@launch_testing.post_shutdown_test()
class TestAuditRecordsAfterDrain(unittest.TestCase):

    def test_configured_mode_records(self, proc_output, mode_gateways):
        write = ('PUT', API_BASE_PATH + CONFIGURATION, 200)
        ready = ('GET', API_BASE_PATH + CONFIGURATIONS, 200)
        for mode, (gateway, _) in mode_gateways.items():
            with self.subTest(mode=mode):
                output = ''.join(chunk.text.decode(errors='replace')
                                 for chunk in proc_output[gateway])
                observed = [(record['method'], record['path'], record['status'])
                            for record in audit_records(output)]
                if mode == 'all':
                    self.assertCountEqual(
                        [event for event in observed if event[1] != ready[1] or event[2] == 200],
                        [ready, write],
                    )
                elif mode == 'write':
                    self.assertEqual(observed, [write])
                else:
                    self.assertEqual(observed, [])

    def test_final_records(
        self, proc_info, proc_output, gateway_node, started_at_ms, write_window,
        private_values, trigger_delete_paths,
    ):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
        output = ''.join(chunk.text.decode(errors='replace')
                         for chunk in proc_output[gateway_node])
        self.assertFalse(any(value in output for value in private_values),
                         'Gateway process output contains private request data')
        records = audit_records(output)
        finished_at_ms = time.time_ns() // 1_000_000
        for record in records:
            with self.subTest(method=record['method'], path=record['path']):
                response_time = record.pop('response_time_unix_ms', None)
                self.assertIs(type(response_time), int)
                self.assertLessEqual(started_at_ms, response_time)
                self.assertLessEqual(response_time, finished_at_ms)
                if (record['method'], record['path'], record['status']) == (
                    'PUT', API_BASE_PATH + CONFIGURATION, 200
                ):
                    self.assertLessEqual(write_window[0], response_time)
                    self.assertLessEqual(response_time, write_window[1])

        self.assertCountEqual(
            [record for record in records if record['path'].startswith(API_BASE_PATH + '/auth/')],
            [{'method': 'POST', 'path': API_BASE_PATH + path, 'status': 200}
             for path in ('/auth/authorize', '/auth/authorize', '/auth/token/', '/auth/revoke')],
        )
        self.assertFalse(any(record['path'] in {
            f'{API_BASE_PATH}/health', f'{API_BASE_PATH}{CONFIGURATIONS}',
        } for record in records))

        for path in (PLC_PLUGIN_DATA, PLC_DATA, PLC_DATA + '/level'):
            with self.subTest(path=path):
                target = API_BASE_PATH + path
                self.assertCountEqual(
                    [record for record in records if record['path'] == target],
                    [{'method': 'GET', 'path': target, 'status': 200},
                     {'method': 'GET', 'path': target, 'status': 200,
                      'sub': SUBJECT, 'role': 'admin'}],
                )

        configuration_records = [
            record for record in records if record['path'] == API_BASE_PATH + CONFIGURATION
        ]
        self.assertCountEqual(
            configuration_records,
            [
                {'method': 'PUT', 'path': API_BASE_PATH + CONFIGURATION, 'status': 200,
                 'sub': SUBJECT, 'role': 'admin'},
                {'method': 'PUT', 'path': API_BASE_PATH + CONFIGURATION, 'status': 401},
                {'method': 'GET', 'path': API_BASE_PATH + CONFIGURATION, 'status': 416},
            ],
        )
        self.assertEqual(
            [record for record in records
             if record['path'] == API_BASE_PATH + '/faults' and record['method'] == 'DELETE'],
            [{'method': 'DELETE', 'path': API_BASE_PATH + '/faults', 'status': 204,
              'sub': SUBJECT, 'role': 'admin', 'cleared_fault_codes': [ROOT],
              'auto_cleared_codes': SYMPTOMS}],
        )

        self.assertCountEqual(
            [record for record in records
             if record['path'].startswith(API_BASE_PATH + PLUGIN_FAULTS)
             and record['method'] == 'DELETE'],
            [{'method': 'DELETE', 'path': API_BASE_PATH + path, 'status': status,
              'sub': SUBJECT, 'role': 'admin', 'auto_cleared_codes': PLUGIN_SYMPTOMS}
             for path, status in ((PLUGIN_FAULTS + '/' + PLUGIN_ROOT, 200), (PLUGIN_FAULTS, 204))],
        )
        self.assertEqual(len(trigger_delete_paths), 1)
        self.assertEqual(
            [record for record in records if record['method'] == 'DELETE'
             and record['path'].startswith(API_BASE_PATH + FAULT_TRIGGERS + '/')],
            [{'method': 'DELETE', 'path': trigger_delete_paths[0], 'status': 204,
              'sub': SUBJECT, 'role': 'admin', 'cleared_fault_codes': [TRIGGER_FAULT]}],
        )
