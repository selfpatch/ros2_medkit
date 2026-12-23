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

"""The documented example for three user levels starts and does what its text says.

The manifest and the gateway configuration are read from
``docs/tutorials/authentication.rst`` (the two YAML blocks after the
``role-lists-example`` label) and written to files as they stand: the clients and the
secret too. The gateway is started the way the text starts it, through
``gateway.launch.py config_file:=<the configuration>``, which layers the shipped
defaults and loads the graph provider plugin. The test overrides two things: the port
(launch argument ``server_port``) and the manifest path (the one placeholder in the
configuration). The host is the launch file's default, ``127.0.0.1``. The nodes the
manifest binds are demo nodes started under those names.
"""

import os
import tempfile
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES,
    API_BASE_PATH,
    DISCOVERY_TIMEOUT,
    get_test_port,
    get_time_scale,
)
from ros2_medkit_test_utils.launch_helpers import (
    create_fault_manager_node,
    LIDAR_FAULTY_PARAMS,
)
from ros2_medkit_test_utils.role_access import is_rbac_denied
from ros2_medkit_test_utils.ros_graph import wait_until
import yaml

PORT = get_test_port(0)
DOC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'docs',
                   'tutorials', 'authentication.rst')


def documented_yaml_blocks(path=DOC, label='.. _role-lists-example:'):
    """Return the first two YAML code blocks that follow ``label``, as text."""
    with open(path) as handle:
        lines = handle.read().splitlines()
    start = lines.index(label)
    blocks = []
    i = start
    while i < len(lines) and len(blocks) < 2:
        if lines[i].strip() == '.. code-block:: yaml':
            i += 1
            body = []
            while i < len(lines) and (not lines[i].strip() or lines[i].startswith('   ')):
                body.append(lines[i][3:])
                i += 1
            blocks.append('\n'.join(body).strip() + '\n')
        else:
            i += 1
    assert len(blocks) == 2, f'expected a manifest and a configuration after {label}'
    return blocks


MANIFEST_TEXT, CONFIG_TEXT = documented_yaml_blocks()
CONFIG = yaml.safe_load(CONFIG_TEXT)
PARAMS = CONFIG['ros2_medkit_gateway']['ros__parameters']
MANIFEST_PLACEHOLDER = PARAMS['discovery']['manifest_path']
CLIENTS = {entry.split(':')[2]: entry.split(':')[:2] for entry in PARAMS['auth']['clients']}


def _files():
    """Write the two blocks; the manifest path is the only text the test replaces."""
    directory = tempfile.mkdtemp(prefix='role-example-')
    manifest = os.path.join(directory, 'robot_manifest.yaml')
    with open(manifest, 'w') as handle:
        handle.write(MANIFEST_TEXT)
    params = os.path.join(directory, 'robot_params.yaml')
    assert CONFIG_TEXT.count(MANIFEST_PLACEHOLDER) == 1
    with open(params, 'w') as handle:
        handle.write(CONFIG_TEXT.replace(MANIFEST_PLACEHOLDER, manifest))
    return params


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('ros2_medkit_gateway'), 'launch', 'gateway.launch.py')
    gateway = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={'config_file': _files(), 'server_port': str(PORT)}.items())
    nodes = [
        launch_ros.actions.Node(
            package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
            name='battery_monitor', namespace='/', output='screen',
            remappings=[('battery', 'battery_state')]),
        launch_ros.actions.Node(
            package='ros2_medkit_integration_tests', executable='demo_calibration_service',
            name='diagnostics', namespace='/', output='screen'),
        launch_ros.actions.Node(
            package='ros2_medkit_integration_tests', executable='demo_lidar_sensor',
            name='lidar_sensor', namespace='/perception/lidar', output='screen',
            parameters=[LIDAR_FAULTY_PARAMS]),
        create_fault_manager_node(),
    ]
    return launch.LaunchDescription([
        gateway,
        *nodes,
        launch_testing.actions.ReadyToTest(),
    ]), {}


class Client:
    """Requests as the documented clients, by role."""

    def __init__(self):
        self.base = f'http://127.0.0.1:{PORT}{API_BASE_PATH}'
        self.session = requests.Session()
        self.tokens = {}

    def token(self, role):
        if role not in self.tokens:
            client_id, secret = CLIENTS[role]

            def issued():
                try:
                    response = self.session.post(f'{self.base}/auth/authorize', json={
                        'grant_type': 'client_credentials', 'client_id': client_id,
                        'client_secret': secret}, timeout=5 * get_time_scale())
                except requests.RequestException:
                    return None
                return response.json()['access_token'] if response.status_code == 200 else None

            self.tokens[role] = wait_until(issued, timeout=30.0, interval=0.5,
                                           message=f'no token for {client_id}')
        return self.tokens[role]

    def request(self, role, method, path, **kwargs):
        if method in ('POST', 'PUT') and 'json' not in kwargs:
            kwargs['json'] = {}
        return self.session.request(method, f'{self.base}{path}', timeout=15 * get_time_scale(),
                                    headers={'Authorization': f'Bearer {self.token(role)}'},
                                    **kwargs)

    def ids(self, role, path, key='id'):
        response = self.request(role, 'GET', path)
        assert response.status_code == 200, f'{role} {path}: {response.status_code}'
        return {item[key] for item in response.json()['items']}


_client = []


def client():
    if not _client:
        c = Client()

        def discovered():
            try:
                apps = c.ids('admin', '/apps')
                topics = (c.ids('admin', '/apps/battery_monitor/data')
                          if 'battery_monitor' in apps else set())
                faults = c.ids('admin', '/areas/navigation/faults', 'fault_code')
            except (AssertionError, requests.RequestException):
                return False
            wanted = {'battery_monitor', 'diagnostics', 'lidar'}
            return wanted <= apps and '/battery_state' in topics and bool(faults)

        wait_until(discovered, timeout=DISCOVERY_TIMEOUT, interval=0.5, scale=False,
                   message='the documented robot was not discovered')
        _client.append(c)
    return _client[0]


def described(document):
    """Return ``{(METHOD, path): operation}`` of an OpenAPI document."""
    return {(method.upper(), path): operation for path, item in document['paths'].items()
            for method, operation in item.items() if method in ('get', 'post', 'put', 'delete')}


def operations(document):
    return set(described(document))


def roles_named(operation):
    return [scope for requirement in operation.get('security', [])
            for scope in requirement.get('bearerAuth', [])]


class TestDocumentedExample(unittest.TestCase):

    def refused(self, c, role, method, path, **kwargs):
        """``role`` is refused; admin reads the same resource first."""
        self.assertEqual(c.request('admin', 'GET', path).status_code, 200, path)
        self.assertTrue(is_rbac_denied(c.request(role, method, path, **kwargs)),
                        f'{role} {method} {path}')

    def test_the_configuration_is_the_documented_one(self):
        self.assertEqual(PARAMS['auth']['hide_inaccessible'], True)
        self.assertEqual(PARAMS['discovery']['mode'], 'hybrid')
        self.assertEqual(set(CLIENTS), {'admin', 'configurator', 'operator', 'viewer'})
        self.assertNotIn('configurator', PARAMS['auth']['roles'])

    def test_the_monitor_reads_the_global_fault_list_and_no_entity(self):
        c = client()
        self.assertTrue(c.ids('viewer', '/faults', 'fault_code'))
        for entity_type in ('areas', 'components', 'apps', 'functions'):
            if entity_type != 'functions':
                self.assertTrue(c.ids('admin', f'/{entity_type}'), entity_type)
            self.assertEqual(c.ids('viewer', f'/{entity_type}'), set(), entity_type)
        for path in ('/areas/navigation', '/apps/battery_monitor/data/battery_state',
                     '/areas/navigation/faults', '/apps/diagnostics/operations'):
            self.refused(c, 'viewer', 'GET', path)
        document = c.request('viewer', 'GET', '/docs')
        self.assertEqual(document.status_code, 200)
        self.assertEqual({p for _, p in operations(document.json())} - {
            '/', '/health', '/version-info', '/docs', '/{entity_path}/docs', '/auth/authorize',
            '/auth/token', '/auth/revoke'}, {'/areas', '/components', '/apps', '/functions',
                                             '/faults', '/faults/stream'})

    def test_the_technician_does_what_the_text_says(self):
        c = client()
        self.assertEqual(c.ids('operator', '/areas'), {'navigation'})
        self.assertEqual(c.ids('operator', '/apps'), {'battery_monitor', 'diagnostics'})
        self.assertGreater(len(c.ids('admin', '/apps/battery_monitor/data')), 1)
        self.assertEqual(c.ids('operator', '/apps/battery_monitor/data'), {'/battery_state'})
        topic = c.request('operator', 'GET', '/apps/battery_monitor/data/battery_state')
        self.assertEqual(topic.status_code, 200)
        operation = sorted(c.ids('operator', '/apps/diagnostics/operations'))[0]
        started = c.request('operator', 'POST',
                            f'/apps/diagnostics/operations/{operation}/executions')
        self.assertIn(started.status_code, (200, 201, 202), started.text[:300])
        codes = c.ids('operator', '/areas/navigation/faults', 'fault_code')
        self.assertTrue(codes)
        self.refused(c, 'operator', 'DELETE', '/areas/navigation/faults')
        self.refused(c, 'operator', 'DELETE', '/faults')
        self.refused(c, 'operator', 'PUT', '/apps/battery_monitor/data/battery_state',
                     json={'type': 'std_msgs/msg/Int32', 'data': {'data': 1}})
        for path in ('/apps/lidar', '/apps/diagnostics/configurations',
                     '/components/nav-computer/configurations'):
            self.refused(c, 'operator', 'GET', path)
        code = sorted(codes)[0]
        cleared = c.request('operator', 'DELETE', f'/areas/navigation/faults/{code}')
        self.assertEqual(cleared.status_code, 204, cleared.text[:300])

    def test_the_field_tuner_and_the_developer_keep_their_level(self):
        c = client()
        self.assertEqual(c.ids('configurator', '/apps'), c.ids('admin', '/apps'))
        self.assertEqual(c.request('configurator', 'GET', '/apps/lidar').status_code, 200)
        names = c.ids('configurator', '/apps/diagnostics/configurations')
        self.assertIn('calibration_offset', names)
        response = c.request('configurator', 'PUT',
                             '/apps/diagnostics/configurations/calibration_offset',
                             json={'data': 1.5})
        self.assertEqual(response.status_code, 200, response.text[:300])
        self.assertTrue({'lidar', 'battery_monitor', 'diagnostics'} <= c.ids('admin', '/apps'))
        self.assertEqual(c.request('admin', 'GET', '/components/nav-computer/configurations')
                         .status_code, 200)

    def test_the_field_tuner_is_described_only_what_its_level_can_call(self):
        c = client()
        admin = described(c.request('admin', 'GET', '/docs').json())
        tuner = described(c.request('configurator', 'GET', '/docs').json())
        plugin = {k for k, operation in admin.items() if operation.get('x-medkit-plugin-served')}
        admin_only = {k for k, operation in admin.items() if roles_named(operation) == ['admin']}
        self.assertTrue(plugin, 'gateway.launch.py loads the graph provider plugin')
        self.assertEqual(set(tuner) & (plugin | admin_only), set())
        self.assertIn(('PUT', '/apps/{app_id}/configurations/{config_id}'), tuner)
        self.assertEqual(set(tuner), {k for k in admin if k not in plugin | admin_only})


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
