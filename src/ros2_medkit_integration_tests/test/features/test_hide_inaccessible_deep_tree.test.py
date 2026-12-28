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

"""Bound the cost of the flag on entity and relation lists of a deep tree with many entities.

The tree is an area chain and a component chain eight levels each, a thousand apps on the
deepest component and thirty apps outside the chain. The viewer holds the top area and thirty
entries that match nothing, so it is shown every app of the chain and none outside it. The
budget is the one of ``test_hide_inaccessible_scale``: the median time of the viewer's list is
at most 1.5 times the median time of admin's list of the same request, measured in the same run.
"""

import os
import statistics
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_test_port
from ros2_medkit_test_utils.launch_helpers import create_gateway_node
from ros2_medkit_test_utils.role_access import gateway_params, RoleClient
from ros2_medkit_test_utils.role_fixtures import write_manifest

PORT = get_test_port(0)

BUDGET = 1.5
REPEATS = 15
DEPTH = 8
DEEP_APPS = 1000
OUTSIDE_APPS = 30

MANIFEST = write_manifest(
    'manifest_version: "1.0"\nmetadata:\n  name: "deep"\n  version: "1.0.0"\n'
    'config:\n  unmanifested_nodes: ignore\nareas:\n'
    '  - id: z0\n    name: "z0"\n'
    + ''.join(f'  - id: z{i}\n    name: "z{i}"\n    parent_area: z{i - 1}\n'
              for i in range(1, DEPTH))
    + '  - id: elsewhere\n    name: "elsewhere"\n'
    'components:\n'
    f'  - id: k0\n    name: "k0"\n    area: z{DEPTH - 1}\n'
    + ''.join(f'  - id: k{i}\n    name: "k{i}"\n    parent_component_id: k{i - 1}\n'
              for i in range(1, DEPTH))
    + '  - id: outside\n    name: "outside"\n    area: elsewhere\n'
    'apps:\n'
    + ''.join(f'  - id: deep-{i:04d}\n    name: "deep {i}"\n    is_located_on: k{DEPTH - 1}\n'
              for i in range(DEEP_APPS))
    + ''.join(f'  - id: out-{i:02d}\n    name: "out {i}"\n    is_located_on: outside\n'
              for i in range(OUTSIDE_APPS)))

LISTS = {('viewer', 'GET'): [f'/apps/absent_{i}' for i in range(30)] + ['/areas/z0']}


@pytest.mark.launch_test
def generate_test_description():
    gateway = create_gateway_node(
        port=PORT, name='hd_deep',
        extra_params=gateway_params(
            LISTS, prefix='hd_deep',
            extra={'discovery.manifest_path': MANIFEST, 'auth.hide_inaccessible': True}))
    return launch.LaunchDescription(
        [gateway, launch_testing.actions.ReadyToTest()]), {'gw': gateway}


_client = []


def client():
    if not _client:
        c = RoleClient(PORT, prefix='hd_deep')
        c.wait_for_discovery(min_apps=DEEP_APPS + OUTSIDE_APPS, required_areas={'z0', 'elsewhere'})
        _client.append(c)
    return _client[0]


class TestCostOnADeepTree(unittest.TestCase):
    """Entity and relation lists of a deep tree cost the viewer at most BUDGET times admin's."""

    def measure(self, path, hidden):
        """Time ``path`` and check that the viewer is shown admin's list less ``hidden``."""
        c = client()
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
        admin_ids = {i['id'] for i in admin.json()['items']}
        self.assertTrue(hidden <= admin_ids)
        self.assertEqual({i['id'] for i in viewer.json()['items']}, admin_ids - hidden)
        admin_median, role_median = statistics.median(admin_times), statistics.median(role_times)
        line = (f'SCALE deep {path} items={len(admin_ids)} '
                f'admin_median={admin_median * 1000:.1f}ms role_median={role_median * 1000:.1f}ms '
                f'ratio={role_median / admin_median:.2f}')
        if os.environ.get('SCALE_REPORT'):
            with open(os.environ['SCALE_REPORT'], 'a') as report:
                report.write(line + '\n')
        self.assertLessEqual(role_median, BUDGET * admin_median, line)
        return admin_ids

    def test_the_app_list(self):
        listed = self.measure('/apps', {f'out-{i:02d}' for i in range(OUTSIDE_APPS)})
        self.assertEqual(len(listed), DEEP_APPS + OUTSIDE_APPS)

    def test_the_component_list(self):
        self.measure('/components', {'outside'})

    def test_the_apps_on_the_deepest_component(self):
        listed = self.measure(f'/components/k{DEPTH - 1}/hosts', set())
        self.assertEqual(len(listed), DEEP_APPS)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, gw):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES, process=gw)
