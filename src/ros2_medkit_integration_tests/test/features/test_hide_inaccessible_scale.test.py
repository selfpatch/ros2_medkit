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

"""Bound the cost of the flag: members no grant names are not asked, and the filter is cheap.

Four probe nodes run. ``scale_a`` holds 300 parameters and ``scale_b`` holds 2000, each behind
an app of its own. ``agg_one`` and ``agg_two`` sit under one component and count the parameter
service calls made on them. The viewer holds thirty entries on the small app and eight hundred
on the large one, the last of each matching every ``probe_param_*``, so its list is as long as
admin's and only the filter differs. It holds one entry on ``agg_one``. The budget is fixed: the
median time of the viewer's list is at most 1.5 times the median time of admin's list of the same
request, measured in the same run.
"""

import os
import statistics
import subprocess
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port, get_time_scale
from ros2_medkit_test_utils.launch_helpers import create_fault_manager_node, create_gateway_node
from ros2_medkit_test_utils.role_access import gateway_params, RoleClient
from ros2_medkit_test_utils.role_fixtures import write_manifest
from ros2_medkit_test_utils.ros_graph import wait_until

PORT = get_test_port(0)

BUDGET = 1.5
# App -> (parameters, entries of the viewer's list on it). The viewer's last entry on each app
# matches every probe parameter.
SIZES = {'p-a': 300, 'p-b': 2000}
ENTRIES = {'p-a': 30, 'p-b': 800}
REPEATS = 15

MANIFEST = write_manifest("""\
manifest_version: "1.0"
metadata:
  name: "scale"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
  inherit_runtime_resources: true
components:
  - id: rig
    name: "Rig"
apps:
  - id: p-a
    name: "Large one"
    ros_binding: {node_name: role_probe, namespace: /scale_a}
  - id: p-b
    name: "Large two"
    ros_binding: {node_name: role_probe, namespace: /scale_b}
  - id: m-one
    name: "Member one"
    is_located_on: rig
    ros_binding: {node_name: role_probe, namespace: /agg_one}
  - id: m-two
    name: "Member two"
    is_located_on: rig
    ros_binding: {node_name: role_probe, namespace: /agg_two}
""")

LISTS = {
    ('viewer', 'GET'): (
        [f'/apps/{app}/configurations/absent_{i}' for app in SIZES
         for i in range(ENTRIES[app] - 1)]
        + [f'/apps/{app}/configurations/probe_param_*' for app in SIZES]
        + ['/components/rig/configurations/m-one:probe_param_0']),
    ('operator', 'GET'): ['/components/rig/configurations/*'],
    ('operator', 'POST'): [''],
    ('operator', 'PUT'): [''],
    ('operator', 'DELETE'): [''],
}


def probe(namespace, count):
    return launch_ros.actions.Node(
        package='ros2_medkit_integration_tests', executable='demo_role_probe_node',
        name='role_probe', namespace=namespace, output='screen',
        parameters=[{'param_count': count}])


@pytest.mark.launch_test
def generate_test_description():
    gateway = create_gateway_node(
        port=PORT, name='hs_scale',
        extra_params=gateway_params(
            LISTS, prefix='hs_scale',
            extra={'discovery.mode': 'hybrid', 'discovery.manifest_path': MANIFEST,
                   'auth.hide_inaccessible': True,
                   'parameter_service_negative_cache_sec': 0.0}))
    nodes = [probe('/scale_a', SIZES['p-a']), probe('/scale_b', SIZES['p-b']),
             probe('/agg_one', 5), probe('/agg_two', 5)]
    return launch.LaunchDescription([
        gateway,
        *nodes, create_fault_manager_node(),
        launch_testing.actions.ReadyToTest(),
    ]), {'gw': gateway}


_client = []


def client():
    if not _client:
        c = RoleClient(PORT, prefix='hs_scale')
        c.wait_for_discovery(required_apps={'p-a', 'p-b', 'm-one', 'm-two'})
        _client.append(c)
    return _client[0]


def calls(namespace):
    """Return ``(list calls, get calls)`` the node under ``namespace`` has served so far."""
    result = subprocess.run(
        ['ros2', 'service', 'call', f'{namespace}/probe_param_calls', 'std_srvs/srv/Trigger'],
        check=True, capture_output=True, text=True, timeout=60 * get_time_scale())
    message = result.stdout.split("message='")[1].split("'")[0]
    listed, got = message.split()
    return int(listed), int(got)


def wait_for_parameters(c, app, count):
    def listed():
        response = c.request('admin', 'GET', f'/apps/{app}/configurations')
        return response.status_code == 200 and len(response.json()['items']) >= count

    wait_until(listed, timeout=90.0, interval=1.0,
               message=f'{app} did not list {count} parameters')


class TestMemberQueries(unittest.TestCase):
    """A member of an aggregated address that no grant names is not asked."""

    def test_an_unnamed_member_is_not_queried_for_the_role_and_is_for_admin(self):
        c = client()
        rig = '/components/rig/configurations'
        wait_for_parameters(c, 'm-one', 5)
        wait_for_parameters(c, 'm-two', 5)
        unnamed_before, named_before = calls('/agg_two'), calls('/agg_one')
        response = c.request('viewer', 'GET', rig)
        self.assertEqual(response.status_code, 200, response.text[:300])
        self.assertEqual({i['id'] for i in response.json()['items']}, {'m-one:probe_param_0'})
        self.assertEqual(calls('/agg_two'), unnamed_before)
        self.assertGreater(sum(calls('/agg_one')), sum(named_before))
        admin_before = calls('/agg_two')
        admin = c.request('admin', 'GET', rig)
        self.assertEqual(admin.status_code, 200)
        self.assertGreater(sum(calls('/agg_two')), sum(admin_before))
        self.assertIn('m-two:probe_param_0', {i['id'] for i in admin.json()['items']})

    def test_a_wildcard_grant_asks_every_member(self):
        c = client()
        before = calls('/agg_two')
        response = c.request('operator', 'GET', '/components/rig/configurations')
        self.assertEqual(response.status_code, 200)
        self.assertGreater(sum(calls('/agg_two')), sum(before))
        self.assertIn('m-two:probe_param_0', {i['id'] for i in response.json()['items']})


class TestCost(unittest.TestCase):
    """The viewer's list costs at most BUDGET times admin's, at both sizes."""

    def measure(self, app):
        c = client()
        path = f'/apps/{app}/configurations'
        wait_for_parameters(c, app, SIZES[app])
        admin_times, role_times = [], []
        for _ in range(REPEATS):
            start = time.perf_counter()
            admin = c.request('admin', 'GET', path)
            admin_times.append(time.perf_counter() - start)
            start = time.perf_counter()
            viewer = c.request('viewer', 'GET', path)
            role_times.append(time.perf_counter() - start)
            self.assertEqual(admin.status_code, 200)
            self.assertEqual(viewer.status_code, 200)
        covered = [i['id'] for i in admin.json()['items'] if i['id'].startswith('probe_param_')]
        self.assertEqual(len(covered), SIZES[app])
        self.assertGreater(len(admin.json()['items']), len(covered))
        self.assertEqual([i['id'] for i in viewer.json()['items']], covered)
        admin_median, role_median = statistics.median(admin_times), statistics.median(role_times)
        line = (f'SCALE {app} params={SIZES[app]} entries={ENTRIES[app]} '
                f'admin_median={admin_median * 1000:.1f}ms role_median={role_median * 1000:.1f}ms '
                f'ratio={role_median / admin_median:.2f}')
        if os.environ.get('SCALE_REPORT'):
            with open(os.environ['SCALE_REPORT'], 'a') as report:
                report.write(line + '\n')
        self.assertLessEqual(role_median, BUDGET * admin_median)

    def test_the_small_list(self):
        self.measure('p-a')

    def test_the_large_list(self):
        self.measure('p-b')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=gw)
