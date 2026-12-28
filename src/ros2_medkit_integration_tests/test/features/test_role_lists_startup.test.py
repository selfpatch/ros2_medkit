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

"""A role-list configuration the gateway cannot honour ends the process at startup.

Every refusal is a configuration that starts plus exactly one defect. The
assertion is exit code 1, the phrase of the rule that fired, one FATAL line, no
sanitizer report and a bounded wall time. Configurations that must start are
run beside them, so a refusal cannot come from the base configuration.
"""

import unittest

import launch
import launch_testing.actions
import pytest
import requests

from ros2_medkit_test_utils.constants import API_BASE_PATH, get_test_port, get_time_scale
from ros2_medkit_test_utils.role_fixtures import TREE_MANIFEST, write_manifest
from ros2_medkit_test_utils.startup_probe import (
    assert_refused,
    closed_params,
    run_must_exit,
    run_must_start,
    running_gateway,
)

PORT = get_test_port()

# A refusal takes well under a second; a gateway still running after this is a case that started.
REFUSAL_SECONDS = 10.0

ROLES = ('viewer', 'operator', 'configurator')
METHODS = ('GET', 'POST', 'PUT', 'DELETE')

# The configuration every refusal below is derived from. It starts.
BASE = {'auth.roles.viewer.GET': ['/faults']}

# operator reads what the viewer reads and may not write: its writes are closed.
OPERATOR_READS_VIEWERS = {
    'auth.roles.viewer.GET': ['/faults'],
    'auth.roles.operator.GET': [''],
    'auth.roles.operator.POST': [''],
    'auth.roles.operator.PUT': [''],
    'auth.roles.operator.DELETE': [''],
}

RULE1 = 'unknown key under auth.roles'
RULE2 = 'role lists need authentication on every request'
RULE3 = 'entry does not parse'
RULE4 = "entry is above the role's level"
RULE5 = 'write is wider than read'
RULE6 = 'list has no effect'
RULE7 = 'entry names a family closed to role lists'
RULE8 = 'hybrid discovery fell back to runtime_only'
RULE9 = 'public route bypasses the role lists'

OPERATOR_READS_DATA = {
    'auth.roles.operator.GET': ['/**/data'],
    'auth.roles.operator.POST': [''],
    'auth.roles.operator.PUT': [''],
    'auth.roles.operator.DELETE': [''],
}

VG = 'auth.roles.viewer.GET'
OG = 'auth.roles.operator.GET'
OPOST = 'auth.roles.operator.POST'
OPUT = 'auth.roles.operator.PUT'
ODEL = 'auth.roles.operator.DELETE'
CG = 'auth.roles.configurator.GET'
CPUT = 'auth.roles.configurator.PUT'
PUBLIC = 'auth.public_routes'
FLAG = 'auth.hide_inaccessible'

HYBRID_BROKEN = {'discovery.mode': 'hybrid', 'discovery.manifest_path': '/nonexistent/m.yaml'}
HYBRID_GARBAGE = {'discovery.mode': 'hybrid',
                  'discovery.manifest_path': write_manifest('manifest_version: [unclosed')}


def case(name, overrides, phrase, named, env=None, entry=None):
    """One refusal: BASE plus ``overrides``, the rule's phrase and a text the message names.

    ``entry`` is the offending entry the FATAL line must quote.
    """
    return (name, overrides, env, phrase, named, entry)


def viewer_get(entry, name, phrase):
    return case(name, {VG: [entry]}, phrase, entry, entry=entry)


# (name, overrides to BASE, environment, phrase, text the message must name)
REFUSED = [
    # rule 1
    case('unknown role', {'auth.roles.guest.GET': ['/faults']}, RULE1, 'auth.roles.guest.GET'),
    case('key under admin', {'auth.roles.admin.GET': ['/faults']}, RULE1, 'auth.roles.admin.GET'),
    case('method in lower case', {'auth.roles.viewer.get': ['/faults']}, RULE1,
         'auth.roles.viewer.get'),
    case('PATCH key', {'auth.roles.viewer.PATCH': ['/faults']}, RULE1, 'auth.roles.viewer.PATCH'),
    case('role without a method', {'auth.roles.operator': ['/faults']}, RULE1,
         'auth.roles.operator'),
    # rule 2
    case('auth off', {'auth.enabled': False}, RULE2, VG),
    case('require_auth_for write', {'auth.require_auth_for': 'write'}, RULE2, VG),
    case('require_auth_for none', {'auth.require_auth_for': 'none'}, RULE2, VG),
    case('environment turns auth off', {}, RULE2, VG, env={'MEDKIT_AUTH_DISABLED': '1'}),
    case('flag with auth off', {VG: None, 'auth.enabled': False, FLAG: True}, RULE2, FLAG),
    case('flag with require_auth_for write',
         {VG: None, 'auth.require_auth_for': 'write', FLAG: True}, RULE2, FLAG),
    case('flag with require_auth_for none',
         {VG: None, 'auth.require_auth_for': 'none', FLAG: True}, RULE2, FLAG),
    case('flag with the environment turning auth off', {VG: None, FLAG: True}, RULE2, FLAG,
         env={'MEDKIT_AUTH_DISABLED': '1'}),
    # rule 3
    viewer_get('/robots/x/data', 'unknown entity type', RULE3),
    viewer_get('/**/telemetry', 'unknown family', RULE3),
    viewer_get('/telemetry', 'unknown global', RULE3),
    viewer_get('/health', 'server route health', RULE3),
    viewer_get('/docs', 'server route docs', RULE3),
    viewer_get('/auth/token', 'server route auth', RULE3),
    case('slash alone', {VG: ['/']}, RULE3, VG, entry='/'),
    viewer_get('/apps', 'entity list without id', RULE3),
    viewer_get('/**//data', 'empty segment', RULE3),
    viewer_get('/faults/', 'trailing slash', RULE3),
    viewer_get('/api/v1/faults', 'api prefix', RULE3),
    viewer_get('/apps/x%20y', 'entity id with a bad character', RULE3),
    viewer_get('/apps/x/', 'entity entry with a trailing slash', RULE3),
    viewer_get('/areas//data', 'empty id', RULE3),
    viewer_get('faults', 'no leading slash', RULE3),
    viewer_get('/**/**', 'wildcard family', RULE3),
    viewer_get('/apps/x/data//battery', 'empty segment inside a resource id', RULE3),
    viewer_get('/apps/x/data/battery/', 'trailing slash after a resource id', RULE3),
    viewer_get('/faults//stream', 'empty segment in a global resource', RULE3),
    # rule 4
    case('viewer POST', {'auth.roles.viewer.POST': ['/**/operations']}, RULE4,
         'auth.roles.viewer.POST', entry='/**/operations'),
    case('viewer PUT', {'auth.roles.viewer.PUT': ['/**/data']}, RULE4, 'auth.roles.viewer.PUT',
         entry='/**/data'),
    case('viewer DELETE', {'auth.roles.viewer.DELETE': ['/faults']}, RULE4,
         'auth.roles.viewer.DELETE', entry='/faults'),
    case('operator PUT above its level', {OPUT: ['/**/configurations']}, RULE4, OPUT,
         entry='/**/configurations'),
    case('operator DELETE above its level', {ODEL: ['/**/logs']}, RULE4, ODEL, entry='/**/logs'),
    case('viewer POST on a whole entity', {'auth.roles.viewer.POST': ['/apps/x']}, RULE4,
         'auth.roles.viewer.POST', entry='/apps/x'),
    case('operator PUT on an entity configurations', {OPUT: ['/apps/x/configurations']}, RULE4,
         OPUT, entry='/apps/x/configurations'),
    case('GET entry on a lifecycle action', {VG: ['/apps/x/status/start']}, RULE4, VG,
         entry='/apps/x/status/start'),
    case('GET entry on a PUT-only action next to a status read', {VG: ['/apps/x/status/restart']},
         RULE4, VG, entry='/apps/x/status/restart'),
    case('operator PUT entry on one configuration',
         {OG: ['/apps/x/configurations/foo'], OPUT: ['/apps/x/configurations/foo'], OPOST: [''],
          ODEL: ['']}, RULE4, OPUT, entry='/apps/x/configurations/foo'),
    case('operator PUT entry on a configurator action', {OPUT: ['/apps/x/status/shutdown']},
         RULE4, OPUT, entry='/apps/x/status/shutdown'),
    case('operator PUT entry on an action that does not exist', {OPUT: ['/apps/x/status/nothing']},
         RULE4, OPUT, entry='/apps/x/status/nothing'),
    case('configurator PUT entry on a log resource that does not exist',
         {'auth.roles.configurator.PUT': ['/apps/x/logs/nothing']}, RULE4,
         'auth.roles.configurator.PUT', entry='/apps/x/logs/nothing'),
    case('GET entry on a global resource that does not exist', {VG: ['/faults/nothing']}, RULE4,
         VG, entry='/faults/nothing'),
    case('DELETE entry on the global fault stream',
         {'auth.roles.configurator.DELETE': ['/faults/stream']}, RULE4,
         'auth.roles.configurator.DELETE', entry='/faults/stream'),
    case('GET entry on a resource of a family without resources', {VG: ['/apps/x/data-groups/g']},
         RULE4, VG, entry='/apps/x/data-groups/g'),
    case('GET entry on the resource of a docs entry', {VG: ['/apps/x/docs/data']}, RULE4, VG,
         entry='/apps/x/docs/data'),
    case('POST entry on an operation of a viewer',
         {'auth.roles.viewer.POST': ['/apps/x/operations/o']}, RULE4, 'auth.roles.viewer.POST',
         entry='/apps/x/operations/o'),
    case('slash in a single-segment resource position', {VG: ['/apps/x/faults/F1/sub']}, RULE4, VG,
         entry='/apps/x/faults/F1/sub'),
    case('wildcard and slash in a single-segment resource position', {VG: ['/apps/x/faults/F*/*']},
         RULE4, VG, entry='/apps/x/faults/F*/*'),
    case('slash in the single-segment resource of an area', {VG: ['/areas/a/faults/a/b']}, RULE4,
         VG, entry='/areas/a/faults/a/b'),
    # rule 5
    case('write of another resource than the read',
         {OG: ['/apps/x/data/a'], OPUT: ['/apps/x/data/b'], OPOST: [''], ODEL: ['']}, RULE5, OPUT,
         entry='/apps/x/data/b'),
    case('write by a wider pattern than the read',
         {OG: ['/apps/x/data/ab*'], OPUT: ['/apps/x/data/a*'], OPOST: [''], ODEL: ['']}, RULE5,
         OPUT, entry='/apps/x/data/a*'),
    case('write of a family when the read names one resource',
         {OG: ['/apps/x/operations/calibrate'], OPOST: ['/apps/x/operations'], OPUT: [''],
          ODEL: ['']}, RULE5, OPOST, entry='/apps/x/operations'),
    case('write of one resource when the read names another family of the entity',
         {OG: ['/apps/x/configurations/foo'], OPOST: ['/apps/x/operations/calibrate'], OPUT: [''],
          ODEL: ['']}, RULE5, OPOST, entry='/apps/x/operations/calibrate'),
    case('configurator restart without a status read',
         {VG: ['/faults'], OG: [''], OPOST: [''], OPUT: [''], ODEL: [''], CG: ['/apps/x/data/a'],
          'auth.roles.configurator.POST': [''], CPUT: ['/apps/x/status/restart'],
          'auth.roles.configurator.DELETE': ['']}, RULE5, CPUT, entry='/apps/x/status/restart'),
    case('default write list wider than a narrowed read',
         {OG: ['/**/data'], OPUT: [''], ODEL: ['']}, RULE5, OPOST, entry='/**'),
    case('explicit write list wider than a narrowed read',
         {OG: ['/**/data'], OPOST: ['/**/operations'], OPUT: [''], ODEL: ['']}, RULE5, OPOST,
         entry='/**/operations'),
    case('configurator write list wider than the read it inherits',
         {**OPERATOR_READS_DATA, CG: ['/**/logs'], 'auth.roles.configurator.POST': [''],
          CPUT: ['/**/configurations'], 'auth.roles.configurator.DELETE': ['']}, RULE5, CPUT,
         entry='/**/configurations'),
    case('write list of another app than the read list',
         {OG: ['/apps/x/operations'], OPOST: ['/apps/y/operations'], OPUT: [''], ODEL: ['']},
         RULE5, OPOST, entry='/apps/y/operations'),
    case('default write list wider than a read of one area',
         {OG: ['/areas/a'], OPOST: [''], ODEL: ['']}, RULE5, OPUT, entry='/**'),
    # rule 6
    case('narrowed list with nothing to narrow', {VG: None, OG: ['/**/data']}, RULE6, OG,
         entry='/**/data'),
    case('empty list with nothing to narrow', {VG: None, OG: ['']}, RULE6, OG, entry=''),
    case('configurator list with nothing to narrow', {CG: ['/**/data']}, RULE6, CG,
         entry='/**/data'),
    # rule 7
    viewer_get('/**/bulk-data', 'non-landed family', RULE7),
    viewer_get('/*/*/triggers', 'non-landed family triggers', RULE7),
    viewer_get('/updates', 'non-landed global', RULE7),
    viewer_get('/apps/x/bulk-data', 'entity non-landed family', RULE7),
    viewer_get('/areas/*/triggers', 'area non-landed family', RULE7),
    viewer_get('/apps/x/bulk-data/rosbags', 'resource of a non-landed family', RULE7),
    viewer_get('/updates/u1', 'resource of a non-landed global', RULE7),
    # rule 8
    case('hybrid with a manifest that does not exist', HYBRID_BROKEN, RULE8, VG),
    case('hybrid with a manifest that does not parse', HYBRID_GARBAGE, RULE8, VG),
    case('hybrid without a manifest path', {'discovery.mode': 'hybrid'}, RULE8, VG),
    # rule 9
    case('public entity list', {PUBLIC: ['GET /api/v1/apps']}, RULE9, 'GET /api/v1/apps',
         entry='GET /api/v1/apps'),
    case('public main docs', {PUBLIC: ['GET /api/v1/docs']}, RULE9, 'GET /api/v1/docs',
         entry='GET /api/v1/docs'),
    case('public health with another method', {PUBLIC: ['POST /api/v1/health']}, RULE9,
         'POST /api/v1/health', entry='POST /api/v1/health'),
    case('public entity list with the flag alone',
         {VG: None, FLAG: True, PUBLIC: ['GET /api/v1/apps']}, RULE9, 'GET /api/v1/apps',
         entry='GET /api/v1/apps'),
    case('public health next to a fault list',
         {PUBLIC: ['GET /api/v1/health', 'GET /api/v1/faults']}, RULE9, 'GET /api/v1/faults',
         entry='GET /api/v1/faults'),
    # A docs address of a server route is answered by the docs route, not by the server route.
    case('public docs address of the root', {PUBLIC: ['GET /api/v1//docs']}, RULE9,
         'GET /api/v1//docs', entry='GET /api/v1//docs'),
    case('public docs address of health', {PUBLIC: ['GET /api/v1/health/docs']}, RULE9,
         'GET /api/v1/health/docs', entry='GET /api/v1/health/docs'),
    case('public docs address of the root with the flag alone',
         {VG: None, FLAG: True, PUBLIC: ['GET /api/v1//docs']}, RULE9, 'GET /api/v1//docs',
         entry='GET /api/v1//docs'),
]

ENV_CLOSING = {
    'MEDKIT_JWT_SECRET': 'startup_probe_env_secret_of_32_chars_x',
    'MEDKIT_CLIENTS': 'envadmin:envsecret:admin',
}

# Configurations that start, each with a reason.
STARTS = [
    ('one narrowed list', {}, None),
    ('every list closed',
     {f'auth.roles.{role}.{method}': [''] for role in ROLES for method in METHODS}, None),
    ('operator reads what viewer reads', OPERATOR_READS_VIEWERS, None),
    ('every list set to the default',
     {f'auth.roles.{role}.{method}': ['/**'] for role in ROLES for method in METHODS}, None),
    ('family entries in both spellings',
     {VG: ['/**/data', '/*/*/faults', '/faults', '/**/docs']}, None),
    ('write list covered by the read list',
     {'auth.roles.viewer.GET': ['/faults'], 'auth.roles.operator.GET': ['/**/operations'],
      'auth.roles.operator.POST': ['/**/operations'], 'auth.roles.operator.PUT': [''],
      'auth.roles.operator.DELETE': ['']}, None),
    ('whole-entity, family and pattern entries',
     {VG: ['/apps/x/data', '/areas/navigation', '/components/c*', '/*/y', '/apps/*/status']},
     None),
    ('operator reads one app and calls its operations',
     {VG: ['/faults'], OG: ['/apps/diag/operations'], OPOST: ['/apps/diag/operations'],
      OPUT: [''], ODEL: ['']}, None),
    ('write of a pattern inside the read of an area',
     {OG: ['/areas/a'], OPOST: ['/apps/b/operations'], OPUT: [''], ODEL: ['']}, None),
    ('resource entries in every landed family',
     {VG: ['/apps/x/data/battery', '/**/data/battery', '/apps/x/configurations/min_temp',
           '/apps/x/operations/calibrate', '/apps/x/faults/F1', '/areas/a/faults/*',
           '/apps/x/logs/configuration', '/faults/stream', '/faults/*', '/apps/*/data/battery*']},
     None),
    ('resource ids with characters a pattern could read as special',
     {VG: ['/apps/x/configurations/gain.p', '/apps/x/configurations/gain+(p)',
           '/apps/x/configurations/gain[0]', '/apps/x/data/a:b/c']}, None),
    ('writes of the resources the read lists name',
     {VG: ['/faults'],
      OG: ['/apps/x/data/a*', '/apps/x/operations/calibrate', '/areas/a/faults/*'],
      OPOST: ['/apps/x/operations/calibrate'], OPUT: ['/apps/x/data/ab', '/apps/x/data/a*'],
      ODEL: ['/areas/a/faults/F*', '/apps/x/operations/calibrate']}, None),
    ('single-segment resource with a wildcard',
     {VG: ['/apps/x/faults/F*', '/areas/a/faults/*']}, None),
    ('slash in multi-segment resource positions',
     {VG: ['/apps/x/operations/p/q', '/apps/x/data/a/b', '/apps/x/configurations/a/b',
           '/apps/x/operations/p/*']}, None),
    ('configurator restart with a status read',
     {VG: ['/faults'], OG: [''], OPOST: [''], OPUT: [''], ODEL: [''],
      CG: ['/apps/x/status'], 'auth.roles.configurator.POST': [''],
      CPUT: ['/apps/x/status/restart'], 'auth.roles.configurator.DELETE': ['']}, None),
    # The configuration routes are above operator's level, so the inherited default does not
    # already cover what this list narrows.
    ('configurator PUT on one app with operator PUT at its default',
     {VG: None, CPUT: ['/apps/x/configurations']}, None),
    ('entry naming an entity that does not exist', {VG: ['/apps/nobody', '/areas/nowhere']}, None),
    ('hybrid with a manifest that loads and a narrowed list',
     {'discovery.mode': 'hybrid', 'discovery.manifest_path': write_manifest(TREE_MANIFEST),
      'discovery.manifest_strict_validation': False}, None),
    ('hybrid with a broken manifest and no narrowed list', {**HYBRID_BROKEN, VG: None}, None),
    ('hybrid with a broken manifest and every list at the default',
     {**HYBRID_BROKEN, VG: ['/**']}, None),
    ('public health', {PUBLIC: ['GET /api/v1/health']}, None),
    ('public version-info', {PUBLIC: ['GET /api/v1/version-info']}, None),
    ('environment forces all over write',
     {'auth.enabled': False, 'auth.require_auth_for': 'write', 'auth.clients': ['']},
     ENV_CLOSING),
    ('flag alone with every request authenticated', {VG: None, FLAG: True}, None),
    ('flag next to a narrowed list', {FLAG: True}, None),
    ('flag with a closed list and public health',
     {VG: [''], FLAG: True, PUBLIC: ['GET /api/v1/health']}, None),
    ('no lists with auth off', {VG: None, 'auth.enabled': False}, None),
    ('no lists with require_auth_for write', {VG: None, 'auth.require_auth_for': 'write'}, None),
]


@pytest.mark.launch_test
def generate_test_description():
    # launch_testing ends the run when no process under test is left. Every
    # gateway here is a child of the test itself, so a placeholder keeps it open.
    keepalive = launch.actions.ExecuteProcess(cmd=['sleep', '3600'], name='keepalive')
    return launch.LaunchDescription([keepalive, launch_testing.actions.ReadyToTest()]), {}


def params_for(overrides):
    params = {**BASE, **overrides}
    return closed_params(PORT, **{k: v for k, v in params.items() if v is not None})


class TestStartupRules(unittest.TestCase):

    def test_each_refusal_names_its_rule(self):
        for name, overrides, env, phrase, named, entry in REFUSED:
            with self.subTest(case=name):
                result = run_must_exit(params_for(overrides), env=env, timeout=REFUSAL_SECONDS)
                assert_refused(self, result, phrase, parameter=named)
                if entry is not None:
                    # A list that has no effect is reported with its entries.
                    quoted = f'entries [{entry}]' if phrase == RULE6 else f'entry "{entry}"'
                    self.assertIn(quoted, result.fatal_lines[0])

    def test_wrong_value_type_names_the_parameter(self):
        for key, value in (('auth.roles.viewer.GET', '/faults'), ('auth.roles.operator.POST', 7),
                           ('auth.hide_inaccessible', 'yes')):
            with self.subTest(parameter=key):
                result = run_must_exit(params_for({key: value}), timeout=REFUSAL_SECONDS)
                assert_refused(self, result, 'invalid type', parameter=key, fatal=None)

    def test_configurations_that_must_start_do_start(self):
        for name, overrides, env in STARTS:
            with self.subTest(case=name):
                result = run_must_start(params_for(overrides), PORT, env=env)
                self.assertTrue(result.started, result.output)
                self.assertEqual(result.fatal_lines, [])
                self.assertEqual(result.sanitizer_reports, [])
                self.assertEqual(result.exit_code, 0, result.output)

    def test_every_list_key_is_set_by_a_case_that_starts(self):
        keys = {f'auth.roles.{role}.{method}' for role in ROLES for method in METHODS}
        set_by_a_start = set()
        for _, overrides, _ in STARTS:
            set_by_a_start |= {k for k, v in overrides.items() if v is not None and k in keys}
        self.assertEqual(keys - set_by_a_start, set())

    def test_the_refusal_comes_from_the_defect_not_from_the_base(self):
        result = run_must_start(params_for({}), PORT)
        self.assertTrue(result.started, result.output)

    def test_narrowed_list_with_the_environment_forcing_all_is_closed(self):
        overrides = {'auth.enabled': False, 'auth.require_auth_for': 'write', 'auth.clients': ['']}
        with running_gateway(params_for(overrides), PORT, env=ENV_CLOSING):
            for path in ('/apps', '/health', '/faults'):
                response = requests.get(
                    f'http://127.0.0.1:{PORT}{API_BASE_PATH}{path}', timeout=5 * get_time_scale())
                self.assertEqual(response.status_code, 401, path)

    def test_public_health_answers_without_a_credential_and_nothing_else_does(self):
        health = f'http://127.0.0.1:{PORT}{API_BASE_PATH}/health'
        with running_gateway(params_for({PUBLIC: ['GET /api/v1/health']}), PORT):
            self.assertEqual(requests.get(health, timeout=5 * get_time_scale()).status_code, 200)
            apps = requests.get(f'http://127.0.0.1:{PORT}{API_BASE_PATH}/apps',
                                timeout=5 * get_time_scale())
            self.assertEqual(apps.status_code, 401)
