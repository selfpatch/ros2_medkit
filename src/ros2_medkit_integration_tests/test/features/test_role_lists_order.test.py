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

"""Order and repetition of entries change nothing; the two entity wildcards agree.

Gateways here are run one after another as child processes, on a domain no other
gateway shares, with no demo nodes: a decision depends on the route, not on what
the fixture serves.
"""

import unittest

import launch
import launch_testing.actions
import pytest

from ros2_medkit_test_utils.constants import get_test_port
from ros2_medkit_test_utils.role_access import (
    is_rbac_denied,
    RoleClient,
    SERVER_ROUTES,
    sweep,
)
from ros2_medkit_test_utils.startup_probe import closed_params, running_gateway

PORT = get_test_port()

ENTITY_TYPES = ('areas', 'components', 'apps', 'functions')
SINGULAR = {'areas': 'area', 'components': 'component', 'apps': 'app', 'functions': 'function'}

# The data family on every entity, and the docs of a data item that follow it.
EXPECTED_DATA_ONLY = SERVER_ROUTES | {
    f'GET /{etype}/{{{SINGULAR[etype]}_id}}{suffix}'
    for etype in ENTITY_TYPES for suffix in ('/data', '/data/{data_id}')
} | {'GET /apps/{app_id}/data/{data_id}/docs'}


@pytest.mark.launch_test
def generate_test_description():
    # launch_testing ends the run when no process under test is left. Every
    # gateway here is a child of the test itself, so a placeholder keeps it open.
    keepalive = launch.actions.ExecuteProcess(cmd=['sleep', '3600'], name='keepalive')
    return launch.LaunchDescription([keepalive, launch_testing.actions.ReadyToTest()]), {}


def viewer_allowed(entries):
    """Return the routes a viewer with ``viewer.GET = entries`` is let through on."""
    params = closed_params(PORT, **{'auth.roles.viewer.GET': entries})
    with running_gateway(params, PORT):
        c = RoleClient(PORT, prefix='probe', fixture='order')
        try:
            return {k for k, allowed in sweep(c, 'viewer', c.route_list()).items() if allowed}
        finally:
            c.close()


class TestEntityWildcards(unittest.TestCase):

    def test_both_spellings_of_a_family_allow_the_same_routes(self):
        double_star = viewer_allowed(['/**/data'])
        per_type_wildcard = viewer_allowed(['/*/*/data'])
        self.assertEqual(double_star, EXPECTED_DATA_ONLY)
        self.assertEqual(per_type_wildcard, EXPECTED_DATA_ONLY)


class TestEntryOrderAndScale(unittest.TestCase):
    """Order and repetition of entries change nothing; a key removed restores access."""

    DISTINCT = ['/**/data', '/*/*/faults', '/faults', '/**/logs', '/**/status']

    def test_thirty_entries_decide_as_the_distinct_ones_in_any_order(self):
        many = (self.DISTINCT * 7)[:35]
        self.assertGreaterEqual(len(many), 30)
        reference = viewer_allowed(self.DISTINCT)
        self.assertGreater(len(reference), len(SERVER_ROUTES))
        self.assertEqual(viewer_allowed(many), reference)
        self.assertEqual(viewer_allowed(list(reversed(self.DISTINCT))), reference)

    def test_removing_the_key_restores_access(self):
        with running_gateway(closed_params(PORT, **{'auth.roles.viewer.GET': ['']}), PORT):
            c = RoleClient(PORT, prefix='probe')
            self.assertEqual(c.request('admin', 'GET', '/apps').status_code, 200)
            self.assertTrue(is_rbac_denied(c.request('viewer', 'GET', '/apps')))
            c.close()
        with running_gateway(closed_params(PORT), PORT):
            c = RoleClient(PORT, prefix='probe')
            self.assertEqual(c.request('viewer', 'GET', '/apps').status_code, 200)
            c.close()
