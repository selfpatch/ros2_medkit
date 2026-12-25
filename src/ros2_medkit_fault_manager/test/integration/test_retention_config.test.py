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

"""
Rosbag retention rules read from parameters, against a real fault_manager_node.

Each test starts the fault manager as its own process with a parameters file, reads its output
and its fault list over the ROS services, and ends it with SIGTERM and an exit code of 0. The
one exception is a shifted key, which stops the process with exit code 1.
"""

import contextlib
import os
import pathlib
import re
import signal
import sqlite3
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import (
    DescribeParameters, GetParameters, SetParameters, SetParametersAtomically,
)
import rclpy

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    base_params, EVENT_TIMEOUT_SEC, FaultManager, PAYLOAD_TOPIC, poll, RetentionCase, rules,
    running_fault_manager, sqlite_exec, sqlite_rows, Ticker,
)
import yaml  # noqa: E402

OWN_CODE = 'ROSBAG_RETENTION_CONFIG_INVALID'
FM_FQN = '/fault_manager'
ALL_STATUSES = ('PREFAILED', 'PREPASSED', 'CONFIRMED', 'HEALED', 'CLEARED')
POLICY_LINE = r'Rosbag retention rules: (.*)'
PASS_LINE = r'Retention config fault pass: startup='
IDLE_LINE = r'Retention config fault pass: nothing pending'
ARM_LINE = r'Retention config fault timer armed'
CANCEL_LINE = r'Retention config fault timer cancelled'
PASS_FAILED_LINE = r'Retention config fault pass failed'
RETRY_LINE = r'Retention config fault pass: retrying'
OUTAGE_LINE = r'Fault storage unavailable, \d+ report\(s\) wait and are retried'
START_FAILED_LINE = (f'Own fault {OWN_CODE}: the clear was not applied, the next pass retries it: '
                     r'.*clear refused')
# A pass writes about a second after the confirmation that arms it; the lock is taken before that.
LOCK_ATTEMPTS = 3
OWN_QUEUED = rf'Report {OWN_CODE} queued behind \d+ job\(s\)'
QUEUE_FULL = r'ReportFault queue full'
RESUMED_LINE = r'Fault storage writes resumed'
# Above the time the tests hold the write lock with a clear queued: two sends and one log line.
CLEAR_TIMEOUT_SEC = 10.0
OWN_CONFIRMED = f'Published fault event: fault_confirmed for fault_code={OWN_CODE}'
CORRELATION_OWN = """correlation:
  enabled: true
  default_window_ms: 500
  patterns:
    own:
      codes: ["ROSBAG_RETENTION_*"]
  rules:
    - id: root_cascade
      name: "Root cascade"
      mode: hierarchical
      root_cause:
        codes: ["ROOT"]
      symptoms:
        - pattern: own
      window_ms: 60000
      mute_symptoms: true
      auto_clear_with_root: true
"""
CORRELATION = """correlation:
  enabled: true
  default_window_ms: 500
  patterns:
    symptoms:
      codes: ["SYMPTOM_*"]
  rules:
    - id: root_cascade
      name: "Root cascade"
      mode: hierarchical
      root_cause:
        codes: ["ROOT"]
      symptoms:
        - pattern: symptoms
      window_ms: 60000
      mute_symptoms: true
"""
DISABLED_WARN = r'\[WARN\].*Rosbag retention parameters are set'
COOLDOWN_WARN = (r'\[WARN\].*snapshots\.rosbag\.retention\.defaults\.max_bags is 3 but '
                 r'snapshots\.recapture_cooldown_sec is 5\.0s')
HEAD = 'fault_manager:\n  ros__parameters:\n'
SEVERITY_CRITICAL = 3
CHANGE_APPLIED = r'\[INFO\].*Rosbag retention change applied: .*'
REPAIR_COUNTS = (r'caps lowered for 2 fault code\(s\), 2 recording\(s\) removed; '
                 r'status actions for 1 fault\(s\), 1 recording\(s\) removed')

# One configuration per error class; each lists texts the own fault's description must hold.
INVALID_CASES = {
    'wrong type': ({'defaults': {'priority': 'high'}}, ['defaults.priority', 'string']),
    'double is not an integer': ({'defaults': {'priority': 5.0}},
                                 ['defaults.priority', 'double']),
    'priority below range': ({'defaults': {'priority': -1}}, ['defaults.priority', '-1']),
    'priority above range': ({'defaults': {'priority': 1001}}, ['defaults.priority', '1001']),
    'over_quota not keep or drop': ({'defaults': {'over_quota': 'maybe'}},
                                    ['defaults.over_quota', 'maybe']),
    'unknown severity': ({'severity': {'FATAL': {'priority': 1}}}, ['FATAL']),
    'unknown field': ({'defaults': {'max_count': 3}}, ['defaults.max_count', 'unknown field']),
    'unknown key': ({'reserve_disk_mb': 100}, ['reserve_disk_mb', 'unknown key']),
    'match outside patterns': ({'defaults': {'match': 'A.*'}}, ['defaults.match', 'patterns']),
    'pattern without match': ({'patterns': {'p': {'priority': 1}}, 'pattern_order': ['p']},
                              ['patterns.p', 'no match']),
    'pattern missing from pattern_order': ({'patterns': {'p': {'match': 'A.*'}}},
                                           ['patterns.p', 'missing from pattern_order']),
    'unknown label in pattern_order': ({'pattern_order': ['ghost']},
                                       ['ghost', 'names no pattern']),
    'label twice in pattern_order': ({'patterns': {'p': {'match': 'A.*'}},
                                      'pattern_order': ['p', 'p']}, ['appears twice']),
    'bad regex': ({'patterns': {'p': {'match': '('}}, 'pattern_order': ['p']},
                  ['patterns.p.match', 'regular expression']),
    'array where scalar expected': ({'defaults': {'priority': [1, 2]}},
                                    ['defaults.priority', 'integer array']),
    'scalar where list expected': ({'pattern_order': 'gnss'}, ['pattern_order', 'string']),
}

VALID_CASES = {
    'priority 0': ({'defaults': {'priority': 0}}, ['priority=0']),
    'priority 1000': ({'defaults': {'priority': 1000}}, ['priority=1000']),
    'over_quota keep': ({'defaults': {'over_quota': 'keep'}}, ['over_quota=keep']),
    'over_quota drop': ({'defaults': {'over_quota': 'drop'}}, ['over_quota=drop']),
    'no pattern_order and no patterns': ({'defaults': {'priority': 1}}, ['pattern_order=[]']),
}


# Files rcl reads wrongly: it moves the keys after an empty or a dotted mapping key. Each is
# (file text, the parameter rcl moved, the key as written that caused it, namespace of the node).
RETENTION_GNSS = """    snapshots:
      rosbag:
        retention:
          fault_codes.GNSS_LOST:
            priority: 900
          defaults:
            priority: 10
"""
GNSS_MOVED = 'snapshots.rosbag.retention.fault_codes.defaults.priority'


def indented(text, spaces):
    return ''.join(' ' * spaces + line + '\n' for line in text.splitlines())


MOVED_CASES = {
    'dotted code with a mapping value, defaults after it': (
        HEAD + RETENTION_GNSS, GNSS_MOVED, 'fault_codes.GNSS_LOST', None),
    'empty mapping, defaults after it': (HEAD + """    snapshots:
      rosbag:
        retention:
          fault_codes: {}
          defaults:
            priority: 10
""", GNSS_MOVED, 'fault_codes', None),
    'dotted key at the rosbag level before max_bags_per_fault': (HEAD + """    snapshots:
      rosbag:
        retention.defaults:
          priority: 1
        max_bags_per_fault: 3
""", 'snapshots.rosbag.retention.max_bags_per_fault', 'retention.defaults', None),
    'enabled written after a retention block with a dotted key': (HEAD + """    snapshots:
      rosbag:
        retention:
          fault_codes:
            A.B:
              priority: 5
        enabled: true
""", 'snapshots.rosbag.retention.enabled', 'A.B', None),
    'dotted key with an empty mapping': (HEAD + """    snapshots:
      rosbag:
        a.b: {}
        enabled: true
""", 'snapshots.rosbag.a.b.enabled', 'a.b', None),
    'dotted key one level below the top, outer sibling after it': (HEAD + """    snapshots:
      rosbag.retention:
        defaults:
          priority: 4
      timeout_sec: 2.0
""", 'snapshots.rosbag.timeout_sec', 'rosbag.retention', None),
    'wildcard section': (
        '/**:\n  ros__parameters:\n' + RETENTION_GNSS, GNSS_MOVED, 'fault_codes.GNSS_LOST', None),
    'section with the node name and a slash': (
        '/fault_manager:\n  ros__parameters:\n' + RETENTION_GNSS, GNSS_MOVED,
        'fault_codes.GNSS_LOST', None),
    'wildcard before the node name': (
        '/**/fault_manager:\n  ros__parameters:\n' + RETENTION_GNSS, GNSS_MOVED,
        'fault_codes.GNSS_LOST', None),
    'nested wildcard and node name': (
        '/**:\n  fault_manager:\n    ros__parameters:\n' + indented(RETENTION_GNSS, 2), GNSS_MOVED,
        'fault_codes.GNSS_LOST', None),
    'second document of the file': (
        'other:\n  ros__parameters:\n    b: 2\n---\n' + HEAD + RETENTION_GNSS, GNSS_MOVED,
        'fault_codes.GNSS_LOST', None),
    'moved key landing on a name its section already has': (HEAD + """    snapshots:
      rosbag:
        enabled: true
        retention.defaults:
          priority: 1
      enabled: false
""", 'snapshots.rosbag.enabled', 'retention.defaults', None),
    'moved key masked by the same name in another document': (HEAD + """    snapshots:
      rosbag:
        retention:
          fault_codes:
            defaults:
              priority: 10
---
""" + HEAD + """    snapshots:
      rosbag:
        retention:
          fault_codes: {}
          defaults:
            priority: 10
""", GNSS_MOVED, 'fault_codes', None),
    'nested namespace and node name': (
        'robot1:\n  fault_manager:\n    ros__parameters:\n' + indented(RETENTION_GNSS, 2),
        GNSS_MOVED, 'fault_codes.GNSS_LOST', '/robot1'),
}


@contextlib.contextmanager
def write_locked(db_path):
    """
    Hold the write lock of a SQLite file from another connection until the block ends.

    The file is in WAL mode, so reads go on. A write waits for the fault manager's busy timeout,
    then fails.
    """
    conn = sqlite3.connect(db_path, isolation_level=None)
    try:
        conn.execute('BEGIN EXCLUSIVE')
        yield conn
    finally:
        conn.close()


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class TestRetentionConfig(RetentionCase):

    def write_params(self, retention, name='retention.yaml'):
        """Write a parameters file holding `retention` under snapshots.rosbag.retention."""
        path = os.path.join(os.path.dirname(self.db), name)
        tree = {'fault_manager': {'ros__parameters': {'snapshots': {'rosbag': {
            'retention': retention}}}}}
        with open(path, 'w') as handle:
            yaml.safe_dump(tree, handle)
        return path

    def own_faults(self):
        return [fault for fault in self.client.list_faults(ALL_STATUSES, include_muted=True)
                if fault.fault_code == OWN_CODE]

    def wait_own_fault(self, status='CONFIRMED'):
        """Return the own fault once it has `status`, or fail at the deadline."""
        found = []

        def reached():
            found[:] = [fault for fault in self.own_faults() if fault.status == status]
            return bool(found)

        self.assertTrue(poll(reached), f'{OWN_CODE} never became {status}')
        return found[0]

    def write_text(self, text):
        path = os.path.join(os.path.dirname(self.db), 'params.yaml')
        with open(path, 'w') as handle:
            handle.write(text)
        return path

    def test_dotted_key_exits(self):
        retention = {'fault_codes': {'A.B': {'priority': 5}, 'C': {'priority': 3},
                                     'D': {'priority': 4}, 'E': {'priority': 6},
                                     'F': {'priority': 7}}}
        params = base_params(self.db, self.storage)
        fm = FaultManager(params, params_file=self.write_params(retention))
        try:
            self.assertEqual(fm.wait_exit(), 1, fm.output()[-3000:])
        finally:
            fm.kill()
        output = fm.output()
        prefix = 'snapshots.rosbag.retention.fault_codes.'
        self.assertIn(prefix + 'A.B.priority', output)
        # The loader moves every key after the dotted one under it as well.
        for moved in ('C', 'D', 'E', 'F'):
            self.assertIn(f'{prefix}A.{moved}.priority', output)
        self.assertIn('pattern', output)
        self.assertNotIn('FaultManager node started', output)

    def test_moved_key_exits(self):
        for name, (text, moved, key, namespace) in MOVED_CASES.items():
            with self.subTest(name):
                self.new_scratch()
                path = self.write_text(text)
                line = max(number for number, content in enumerate(text.splitlines(), 1)
                           if content.strip().startswith(key + ':'))
                params = {'storage_type': 'sqlite', 'database_path': self.db}
                fm = FaultManager(params, params_file=path, namespace=namespace)
                try:
                    self.assertEqual(fm.wait_exit(), 1, fm.output()[-3000:])
                finally:
                    fm.kill()
                output = fm.output()
                self.assertIn(path, output)
                self.assertIn(moved, output)
                self.assertIn(f"'{key}' at line {line}", output)
                self.assertIn('pattern', output)
                self.assertNotIn('FaultManager node started', output)

    def test_flattened_top_level_keys_start(self):
        text = HEAD + (
            f'    snapshots.rosbag.enabled: true\n'
            f'    snapshots.rosbag.topics: {PAYLOAD_TOPIC}\n'
            f'    snapshots.rosbag.storage_path: {self.storage}\n'
            f'    snapshots.rosbag.retention.defaults.priority: 5\n'
            f'    snapshots.rosbag.retention.patterns.gnss.match: "GNSS\\\\.FIX_LOST"\n'
            f'    snapshots.rosbag.retention.pattern_order: [gnss]\n'
            'other_node:\n  ros__parameters:\n'
            '    snapshots:\n      rosbag:\n        retention:\n          fault_codes.X:\n'
            '            priority: 1\n')
        params = {'storage_type': 'sqlite', 'database_path': self.db,
                  'confirmation_threshold': -1}
        with running_fault_manager(params, params_file=self.write_text(text)) as fm:
            line = fm.wait_line(POLICY_LINE)
            self.assertIsNotNone(line, fm.output()[-3000:])
            self.assertIn('priority=5', line.group(1))
            self.assertIn('patterns.gnss{match=GNSS\\.FIX_LOST', line.group(1))
            self.client.reset_clients()
            self.client.wait_for_services()
            self.assertEqual(self.own_faults(), [])

    def start_and_read_policy(self, text, namespace=None):
        """Start a fault manager on `text`, return its policy line and check it ends with 0."""
        params = {'storage_type': 'sqlite', 'database_path': self.db, 'confirmation_threshold': -1}
        fm = FaultManager(params, params_file=self.write_text(text), namespace=namespace)
        try:
            line = fm.wait_line(POLICY_LINE)
            self.assertIsNotNone(line, fm.output()[-3000:])
            self.assertIsNotNone(fm.wait_line(r'FaultManager node started'), fm.output()[-3000:])
            self.assertEqual(fm.terminate(), 0, fm.output()[-3000:])
        finally:
            fm.kill()
        return line.group(1)

    def test_correct_files_start(self):
        rosbag = (f'        enabled: true\n        storage_path: {self.storage}\n'
                  f'        topics: {PAYLOAD_TOPIC}\n')
        with self.subTest('dotted mapping key as the last key of its block'):
            text = HEAD + '    snapshots:\n      rosbag:\n' + rosbag + (
                '        retention.defaults:\n          priority: 5\n')
            self.assertIn('priority=5', self.start_and_read_policy(text))

        with self.subTest('correct section in the second document'):
            self.new_scratch()
            text = ('other:\n  ros__parameters:\n    b: 2\n---\n' + HEAD + '    snapshots:\n'
                    '      rosbag:\n' + rosbag + '        retention:\n          defaults:\n'
                    '            priority: 7\n')
            self.assertIn('priority=7', self.start_and_read_policy(text))

        params = '        retention:\n          defaults:\n            priority: 8\n'
        node = ('    snapshots:\n      rosbag:\n' + rosbag + params)
        shapes = {
            'node section beside ros__parameters under /**': (
                '/**:\n  ros__parameters:\n    confirmation_threshold: -1\n  fault_manager:\n'
                '    ros__parameters:\n' + indented(node, 2), None),
            'node section beside ros__parameters under a namespace': (
                'robot1:\n  ros__parameters:\n    confirmation_threshold: -1\n  fault_manager:\n'
                '    ros__parameters:\n' + indented(node, 2), '/robot1'),
            'namespace key with a trailing slash': (
                'robot1/:\n  fault_manager:\n    ros__parameters:\n' + indented(node, 2),
                '/robot1'),
        }
        for name, (text, namespace) in shapes.items():
            with self.subTest(name):
                self.new_scratch()
                self.assertIn('priority=8', self.start_and_read_policy(text, namespace=namespace))

        with self.subTest('bare section moved name also set by the applying section'):
            self.new_scratch()
            text = (HEAD + '    snapshots:\n      rosbag.retention:\n        defaults:\n'
                    '          priority: 1\n      enabled: true\n'
                    '/robot1/fault_manager:\n  ros__parameters:\n    snapshots:\n      rosbag:\n'
                    + rosbag + '        retention:\n          defaults:\n'
                    '            priority: 9\n')
            self.assertIn('priority=9', self.start_and_read_policy(text, namespace='/robot1'))

        with self.subTest('same parameter in two documents'):
            self.new_scratch()
            text = (HEAD + '    confirmation_threshold: -1\n    snapshots:\n      rosbag:\n'
                    + rosbag + '---\n' + HEAD + '    confirmation_threshold: -1\n    snapshots:\n'
                    '      rosbag:\n        retention:\n          defaults:\n'
                    '            priority: 4\n')
            self.assertIn('priority=4', self.start_and_read_policy(text))

        with self.subTest('same parameter under two spellings'):
            self.new_scratch()
            text = (HEAD + '    snapshots:\n      rosbag:\n' + rosbag + '        retention:\n'
                    '          defaults:\n            priority: 3\n'
                    f'    snapshots.rosbag.topics: {PAYLOAD_TOPIC}\n')
            self.assertIn('priority=3', self.start_and_read_policy(text))

        with self.subTest('moved shape in a section of another node'):
            self.new_scratch()
            correct = ('/robot1/fault_manager:\n  ros__parameters:\n    snapshots:\n'
                       '      rosbag:\n' + rosbag + '        retention:\n          defaults:\n'
                       '            priority: 6\n')
            text = HEAD + RETENTION_GNSS + correct
            self.assertIn('priority=6', self.start_and_read_policy(text, namespace='/robot1'))

    def test_invalid_config_degrades(self):
        for name, (retention, expected) in INVALID_CASES.items():
            with self.subTest(name):
                self.new_scratch()
                with self.fm_run(params_file=self.write_params(retention)) as fm:
                    fault = self.wait_own_fault()
                    self.assertEqual(fault.severity, SEVERITY_CRITICAL)
                    self.assertEqual(list(fault.reporting_sources), [FM_FQN])
                    for text in expected:
                        self.assertIn(text, fault.description)
                    self.record(fm, 'ORDINARY', 1)

    def test_valid_endpoints_start(self):
        example = os.path.join(get_package_share_directory('ros2_medkit_fault_manager'), 'config',
                               'rosbag_retention.example.yaml')
        cases = dict(VALID_CASES)
        cases['example file'] = (None, ['defaults{', 'severity.ERROR{', 'fault_codes.',
                                        'patterns.', 'pattern_order=[', 'priority=',
                                        'over_quota='])
        for name, (retention, expected) in cases.items():
            with self.subTest(name):
                self.new_scratch()
                params_file = example if retention is None else self.write_params(retention)
                with self.fm_run(params_file=params_file) as fm:
                    line = fm.wait_line(POLICY_LINE)
                    self.assertIsNotNone(line, 'no policy line:\n' + fm.output()[-3000:])
                    for text in expected:
                        self.assertIn(text, line.group(1))
                    self.assertEqual(fm.count_lines(POLICY_LINE), 1)
                    self.assertEqual(self.own_faults(), [])
                    self.assertNotIn('Invalid rosbag retention configuration', fm.output())
        with self.subTest('no retention parameter'):
            self.new_scratch()
            with self.fm_run() as fm:
                self.assertEqual(self.own_faults(), [])
                self.assertEqual(fm.count_lines(POLICY_LINE), 0)
        # The warning is logged before the node reports that it started.
        for retention, warned in (({'defaults': {'max_bags': 3}}, 1),
                                  ({'defaults': {'priority': 1}}, 0)):
            with self.subTest('recapture cooldown with the rules', rules=retention):
                self.new_scratch()
                with self.fm_run(params_file=self.write_params(retention),
                                 **{'snapshots.recapture_cooldown_sec': 5.0}) as fm:
                    self.assertEqual(fm.count_lines(COOLDOWN_WARN), warned, fm.output()[-3000:])
                    self.assertEqual(fm.count_lines(r'recapture_cooldown_sec is'), warned)

    def test_fixed_config_clears_self_fault(self):
        invalid = self.write_params({'defaults': {'priority': -1}}, 'invalid.yaml')
        with self.fm_run(params_file=invalid):
            self.wait_own_fault()
        with self.fm_run(params_file=self.write_params({'defaults': {'priority': 1}})):
            self.assertEqual([fault.status for fault in self.own_faults()], ['CLEARED'])
        with self.fm_run(params_file=invalid):
            self.wait_own_fault()
        with self.fm_run():
            self.assertEqual([fault.status for fault in self.own_faults()], ['CLEARED'])

    def test_self_fault_reported_again(self):
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.subTest('after another fault confirms'):
            with self.fm_run(params_file=invalid) as fm:
                self.wait_own_fault()
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                mark = fm.mark()
                self.assertTrue(self.client.report('ORDINARY').accepted)
                self.wait_own_fault('CONFIRMED')
                self.assertIsNotNone(fm.wait_line(CANCEL_LINE, since=mark), fm.output()[-3000:])
                lines = fm.output().splitlines()[mark:]
                armed = next(i for i, text in enumerate(lines) if re.search(ARM_LINE, text))
                reraised = next(i for i, text in enumerate(lines) if OWN_CONFIRMED in text)
                cancelled = next(i for i, text in enumerate(lines) if re.search(CANCEL_LINE, text))
                self.assertLess(armed, reraised)
                self.assertLess(reraised, cancelled)
                # Idle: nothing arms the timer until the next confirmation.
                self.assertEqual(fm.count_lines(ARM_LINE, since=mark + cancelled), 0)
                mark = fm.mark()
                self.assertTrue(self.client.report('ORDINARY_2').accepted)
                self.assertIsNotNone(fm.wait_line(ARM_LINE, since=mark), fm.output()[-3000:])

        with self.subTest('inside the recapture cooldown'):
            self.new_scratch()
            overrides = {'snapshots.recapture_cooldown_sec': 60.0, 'healing_enabled': True,
                         'healing_threshold': 0}
            with self.fm_run(params_file=invalid, **overrides) as fm:
                self.wait_own_fault()
                self.assertTrue(self.client.report('ORDINARY').accepted)
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                self.assertTrue(self.client.report_passed('ORDINARY').accepted)
                self.assertTrue(poll(lambda: [f.fault_code for f in self.client.list_faults(
                    ['HEALED'])] == ['ORDINARY']), 'ORDINARY never healed')
                mark = fm.mark()
                self.assertTrue(self.client.report('ORDINARY').accepted)
                self.assertIsNotNone(fm.wait_line(r"Skipping capture for 'ORDINARY'", since=mark))
                self.wait_own_fault('CONFIRMED')

        with self.subTest('muted symptom'):
            self.new_scratch()
            correlation = self.write_text(CORRELATION)
            overrides = {'correlation.config_file': correlation}
            with self.fm_run(params_file=invalid, **overrides) as fm:
                self.wait_own_fault()
                self.assertTrue(self.client.report('ROOT').accepted)
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                mark = fm.mark()
                self.assertTrue(self.client.report('SYMPTOM_1').accepted)
                self.assertIsNotNone(fm.wait_line(r'Fault SYMPTOM_1 muted as symptom', since=mark),
                                     fm.output()[-3000:])
                self.wait_own_fault('CONFIRMED')

        with self.subTest('confirmed and cleared before the next pass'):
            self.new_scratch()
            with self.fm_run(params_file=invalid) as fm:
                self.wait_own_fault()
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                self.assertTrue(self.client.report('ORDINARY').accepted)
                self.assertTrue(self.client.clear('ORDINARY').success)
                self.wait_own_fault('CONFIRMED')

        with self.subTest('time-based confirmation'):
            self.new_scratch()
            overrides = {'confirmation_threshold': 3, 'auto_confirm_after_sec': 3.0}
            with self.fm_run(params_file=invalid, **overrides) as fm:
                self.wait_own_fault()
                mark = fm.mark()
                self.assertTrue(self.client.report('ORDINARY').accepted)
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                self.assertIsNotNone(fm.wait_line(r'Auto-confirmed 1 PREFAILED', since=mark),
                                     fm.output()[-3000:])
                self.wait_own_fault('CONFIRMED')

        with self.subTest('auto-cleared with its root cause'):
            self.new_scratch()
            correlation = self.write_text(CORRELATION_OWN)
            overrides = {'correlation.config_file': correlation}
            with self.fm_run(params_file=invalid, **overrides) as fm:
                self.wait_own_fault()
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                self.assertTrue(self.client.report('ROOT').accepted)
                self.assertTrue(self.client.report('ORDINARY').accepted)
                self.wait_own_fault('CONFIRMED')
                mark = fm.mark()
                self.assertTrue(self.client.report('ORDINARY_2').accepted)
                self.assertTrue(self.client.clear('ROOT').success)
                self.assertIsNotNone(fm.wait_line(CANCEL_LINE, since=mark), fm.output()[-3000:])
                self.assertEqual([f.status for f in self.own_faults()], ['CLEARED'])
                self.assertTrue(self.client.report('ORDINARY_3').accepted)
                self.wait_own_fault('CONFIRMED')

    def test_shared_record_of_a_code_with_another_owner_reraises(self):
        # A per_source record left from an earlier configuration and the shared record of the
        # same code: the announced confirmation of the shared record raises the own fault again.
        # test_report_commit_in_doubt_pg drives the candidate look-up of an unannounced one.
        per_source = self.write_text('MIXED:\n  per_source: true\n')
        with self.fm_run(**{'fault_thresholds.config_file': per_source}):
            self.assertTrue(self.client.report('MIXED', source_id='/other').accepted)
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=invalid) as fm:
            self.wait_own_fault()
            self.assertTrue(self.client.clear(OWN_CODE).success)
            self.wait_own_fault('CLEARED')
            mark = fm.mark()
            self.assertTrue(self.client.report('MIXED').accepted)
            self.wait_own_fault('CONFIRMED')
            self.assertIsNotNone(fm.wait_line(CANCEL_LINE, since=mark), fm.output()[-3000:])

    def test_confirmation_before_clear_does_not_reraise(self):
        with self.fm_run(params_file=self.write_params({'defaults': {'priority': -1}})) as fm:
            self.wait_own_fault()
            mark = fm.mark()
            self.assertTrue(self.client.report('ORDINARY').accepted)
            self.assertTrue(self.client.clear(OWN_CODE).success)
            self.assertIsNotNone(fm.wait_line(IDLE_LINE, since=mark), fm.output()[-3000:])
            self.assertEqual([fault.status for fault in self.own_faults()], ['CLEARED'])

    def test_pass_survives_a_storage_error(self):
        """A report the storage cannot write now waits in the writer, the timer stays armed."""
        with self.fm_run(params_file=self.write_params({'defaults': {'priority': -1}})) as fm:
            self.wait_own_fault()
            for attempt in range(LOCK_ATTEMPTS):
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                mark = fm.mark()
                self.assertTrue(self.client.report(f'ORDINARY_{attempt}').accepted)
                with write_locked(self.db) as conn:
                    own = conn.execute('SELECT status FROM faults WHERE fault_code = ?',
                                       (OWN_CODE,)).fetchall()
                    if own != [('CLEARED',)]:
                        continue  # The pass wrote before the lock was taken.
                    self.assertIsNotNone(fm.wait_line(OUTAGE_LINE, since=mark),
                                         fm.output()[-3000:])
                    # Two passes while the report waits: the timer stays armed and no pass fails.
                    retry = fm.wait_line_at(RETRY_LINE, since=mark)[1]
                    self.assertIsNotNone(retry, fm.output()[-3000:])
                    self.assertIsNotNone(fm.wait_line(RETRY_LINE, since=retry + 1),
                                         fm.output()[-3000:])
                    self.assertEqual(fm.count_lines(PASS_FAILED_LINE, since=mark), 0,
                                     fm.output()[-3000:])
                    self.assertEqual([fault.status for fault in self.own_faults()], ['CLEARED'])
                break
            else:
                self.fail(f'each of {LOCK_ATTEMPTS} passes wrote before the lock was taken')
            self.wait_own_fault('CONFIRMED')
            self.assertIsNotNone(fm.wait_line(CANCEL_LINE, since=mark), fm.output()[-3000:])

    def test_own_report_waits_in_the_report_queue(self):
        """
        An own report the storage cannot write waits in the report queue, like any other report.

        The test takes the write lock right after a confirmation that raises the own fault again,
        so the pass queues the own report behind the lock. Other reports fill the queue to its
        bound. Each pass keeps the own report pending and none fails. After the release the own
        report is written once and every queued report is accepted.
        """
        depth = 3
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=invalid, report_fault_queue_depth=depth) as fm:
            self.wait_own_fault()
            for attempt in range(LOCK_ATTEMPTS):
                self.assertTrue(self.client.clear(OWN_CODE).success)
                before = self.wait_own_fault('CLEARED').occurrence_count
                mark = fm.mark()
                self.assertTrue(self.client.report(f'ORDINARY_{attempt}').accepted)
                with write_locked(self.db) as conn:
                    own = conn.execute('SELECT status FROM faults WHERE fault_code = ?',
                                       (OWN_CODE,)).fetchall()
                    if own != [('CLEARED',)]:
                        continue  # The pass wrote before the lock was taken.
                    self.assertIsNotNone(fm.wait_line(OWN_QUEUED, since=mark), fm.output()[-3000:])
                    self.assertIsNotNone(fm.wait_line(OUTAGE_LINE, since=mark),
                                         fm.output()[-3000:])
                    # The own report holds one place: others fill the rest, one more is refused.
                    queued = [self.client.report_async(f'QUEUED_{attempt}_{i}')
                              for i in range(depth - 1)]
                    self.client.report_async(f'OVERFLOW_{attempt}')
                    self.assertIsNotNone(fm.wait_line(QUEUE_FULL, since=mark), fm.output()[-3000:])
                    full = fm.mark()
                    retry = fm.wait_line_at(RETRY_LINE, since=full)[1]
                    self.assertIsNotNone(retry, fm.output()[-3000:])
                    self.assertIsNotNone(fm.wait_line(RETRY_LINE, since=retry + 1),
                                         fm.output()[-3000:])
                    self.assertEqual(fm.count_lines(PASS_FAILED_LINE, since=mark), 0,
                                     fm.output()[-3000:])
                    self.assertEqual([fault.status for fault in self.own_faults()], ['CLEARED'])
                self.assertIsNotNone(fm.wait_line(RESUMED_LINE, since=mark), fm.output()[-3000:])
                for future in queued:
                    rclpy.spin_until_future_complete(self.client.node, future,
                                                     timeout_sec=EVENT_TIMEOUT_SEC)
                    self.assertTrue(future.done(), 'a queued report got no answer')
                    self.assertTrue(future.result().accepted, 'a queued report was refused')
                own = self.wait_own_fault()
                self.assertIsNotNone(fm.wait_line(IDLE_LINE, since=mark), fm.output()[-3000:])
                self.assertEqual(own.occurrence_count, before + 1)
                self.assertEqual(fm.count_lines(OWN_CONFIRMED, since=mark), 1, fm.output()[-3000:])
                break
            else:
                self.fail(f'every pass wrote before the lock was taken: {fm.output()[-3000:]}')

    def answered(self, future):
        rclpy.spin_until_future_complete(self.client.node, future, timeout_sec=EVENT_TIMEOUT_SEC)
        self.assertTrue(future.done(), 'a request got no answer')
        return future.result()

    def test_clear_time_is_its_commit(self):
        """
        A confirmation committed right after a clear of the own fault raises it again.

        One committed right before the clear does not.

        The test holds the write lock while it sends both requests, so the writer commits them back
        to back once it releases the lock, with no executor turn needed between them.
        """
        invalid = self.write_params({'defaults': {'priority': -1}})
        with self.subTest('clear, then a confirmation'):
            with self.fm_run(params_file=invalid, clear_timeout_sec=CLEAR_TIMEOUT_SEC) as fm:
                before = self.wait_own_fault().occurrence_count
                self.assertIsNotNone(fm.wait_line(IDLE_LINE), fm.output()[-3000:])
                mark = fm.mark()
                with write_locked(self.db):
                    # Each request is in the writer before the next is sent: the writer keeps
                    # their order, the executor need not.
                    clear = self.client.clear_async(OWN_CODE)
                    self.assertIsNotNone(fm.wait_line(OUTAGE_LINE, since=mark),
                                         fm.output()[-3000:])
                    report = self.client.report_async('AFTER_CLEAR', SEVERITY_CRITICAL)
                    self.assertIsNotNone(fm.wait_line(r'Report AFTER_CLEAR queued behind \d+ job',
                                                      since=mark), fm.output()[-3000:])
                self.assertTrue(self.answered(clear).success)
                self.assertTrue(self.answered(report).accepted)
                own = self.wait_own_fault()
                self.assertEqual(own.occurrence_count, before + 1)
                self.assertEqual(fm.count_lines(OWN_CONFIRMED, since=mark), 1, fm.output()[-3000:])

        with self.subTest('confirmation, then a clear'):
            self.new_scratch()
            with self.fm_run(params_file=invalid, clear_timeout_sec=CLEAR_TIMEOUT_SEC) as fm:
                self.wait_own_fault()
                self.assertIsNotNone(fm.wait_line(IDLE_LINE), fm.output()[-3000:])
                mark = fm.mark()
                with write_locked(self.db):
                    report = self.client.report_async('BEFORE_CLEAR', SEVERITY_CRITICAL)
                    self.assertIsNotNone(fm.wait_line(OUTAGE_LINE, since=mark),
                                         fm.output()[-3000:])
                    clear = self.client.clear_async(OWN_CODE)
                    queued = rf'ClearFault of {OWN_CODE} queued behind \d+ job'
                    self.assertIsNotNone(fm.wait_line(queued, since=mark), fm.output()[-3000:])
                released = fm.mark()
                self.assertTrue(self.answered(report).accepted)
                self.assertTrue(self.answered(clear).success)
                self.assertIsNotNone(fm.wait_line(IDLE_LINE, since=released), fm.output()[-3000:])
                self.assertEqual([fault.status for fault in self.own_faults()], ['CLEARED'])

    def test_start_retries_a_clear_the_storage_refuses(self):
        """A clear the storage refuses at start does not stop the node; the timer retries it."""
        invalid = self.write_params({'defaults': {'priority': -1}}, 'invalid.yaml')
        with self.fm_run(params_file=invalid):
            self.wait_own_fault()
        sqlite_exec(self.db, 'CREATE TRIGGER refuse_clear BEFORE UPDATE OF status ON faults '
                    "WHEN NEW.status = 'CLEARED' BEGIN SELECT RAISE(ABORT, 'clear refused'); END")
        valid = self.write_params({'defaults': {'priority': 1}})
        with self.fm_run(params_file=valid) as fm:
            self.assertIsNotNone(fm.wait_line(START_FAILED_LINE), fm.output()[-3000:])
            self.assertEqual([fault.status for fault in self.own_faults()], ['CONFIRMED'])
            sqlite_exec(self.db, 'DROP TRIGGER refuse_clear')
            self.wait_own_fault('CLEARED')

    def test_stop_during_startup_is_clean(self):
        # SIGTERM at a line inside the constructor, then at the line that ends it.
        lines = ('Using SQLite fault storage', 'FaultManager node started')
        params = {'storage_type': 'sqlite', 'database_path': self.db}
        for run in range(20):
            line = lines[run % 2]
            with self.subTest(f'run {run}: stop at "{line}"'):
                fm = FaultManager(params)
                try:
                    self.assertIsNotNone(fm.wait_line(line), fm.output()[-3000:])
                    fm.proc.send_signal(signal.SIGTERM)
                    self.assertEqual(fm.wait_exit(), 0, fm.output()[-3000:])
                finally:
                    fm.kill()
                self.assertNotIn('did not start', fm.output())

    def test_clean_start_leaves_nothing_pending(self):
        retention = self.write_params({'defaults': {'priority': 1}})
        with self.fm_run(params_file=retention) as fm:
            idle = fm.wait_line(IDLE_LINE)
            self.assertIsNotNone(idle, fm.output()[-3000:])
            mark = fm.mark()
            self.assertTrue(self.client.report('ORDINARY').accepted)
            self.assertIsNotNone(
                fm.wait_line('Published fault event: fault_confirmed for fault_code=ORDINARY',
                             since=mark))
            # The arm line is logged inside on_confirmed, before the fault event is published.
            self.assertEqual(fm.count_lines(ARM_LINE, since=mark), 0)
            self.assertEqual(fm.count_lines(PASS_LINE, since=mark), 0)
            self.assertEqual(fm.count_lines(PASS_LINE), 1)

    def test_self_fault_records_nothing(self):
        overrides = {'snapshots.enabled': True, 'snapshots.default_topics': [PAYLOAD_TOPIC]}
        params_file = self.write_params({'defaults': {'priority': -1}})
        with self.fm_run(params_file=params_file, **overrides) as fm:
            # The Ticker overlaps record(), against publish_bytes' precondition. At 10 Hz each
            # 64 B message is taken long before the next, so no backlog forms ahead of the fence.
            with Ticker(self.client, period_sec=0.1, size=64):
                self.wait_own_fault()
                self.assertTrue(self.client.clear(OWN_CODE).success)
                self.wait_own_fault('CLEARED')
                self.record(fm, 'ORDINARY', 1)
                self.wait_own_fault('CONFIRMED')
            self.assertEqual([row for row in sqlite_rows(self.db) if row[0] == OWN_CODE], [])
            self.assertEqual(
                [name for name in os.listdir(self.storage) if OWN_CODE in name], [])
            detail = self.client.get_fault(OWN_CODE)
            self.assertTrue(detail.success, detail.error_message)
            self.assertEqual(list(detail.environment_data.snapshots), [])
            self.assertNotIn(f'fault_{OWN_CODE}', fm.output())

    def test_undeclared_override_warns(self):
        params = {
            'storage_type': 'sqlite',
            'database_path': self.db,
            'confirmaton_threshold': 3,
            'snapshots.recapure_cooldown_sec': 1.0,
            'snapshots.rosbag.duration_sec': 5.0,
            'snapshots.rosbag.retention.defaults.priority': 5,
        }
        with running_fault_manager(params) as fm:
            self.assertIsNotNone(fm.wait_line(r'Rosbag retention parameters are set'))
            self.assertEqual(fm.count_lines(r'\[WARN\].*not used by any declaration'), 1)
            line = fm.wait_line(r'not used by any declaration.*').group(0)
        listed = line.split(': ', 1)[1].strip()
        self.assertEqual(listed, 'confirmaton_threshold, snapshots.recapure_cooldown_sec, '
                                 'snapshots.rosbag.duration_sec')

    def test_rosbag_disabled_warns(self):
        params = {
            'storage_type': 'sqlite',
            'database_path': self.db,
            'snapshots.rosbag.retention.defaults.priority': -5,
        }
        with running_fault_manager(params) as fm:
            warned = fm.wait_line(DISABLED_WARN)
            self.assertIsNotNone(warned, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(DISABLED_WARN), 1)
            self.client.reset_clients()
            self.client.wait_for_services()
            self.assertEqual(self.own_faults(), [])
            self.assertEqual(fm.count_lines(POLICY_LINE), 0)

    def test_retention_params_writable(self):
        """Retention parameters are dynamically typed and writable; an invalid value is refused."""
        retention = {'patterns': {'p': {'match': 'A.*'}}, 'pattern_order': ['p']}
        scalar = 'snapshots.rosbag.retention.defaults.priority'
        order = 'snapshots.rosbag.retention.pattern_order'
        params = {'storage_type': 'sqlite', 'database_path': self.db, scalar: 7}
        with running_fault_manager(params, params_file=self.write_params(retention)):
            self.client.reset_clients()
            self.client.wait_for_services()
            request = DescribeParameters.Request()
            request.names = [scalar, order]
            described = self.client.call_node_service(
                DescribeParameters, 'describe_parameters', request).descriptors
            self.assertEqual([d.name for d in described], [scalar, order])
            for descriptor in described:
                self.assertFalse(descriptor.read_only, descriptor.name)
                self.assertTrue(descriptor.dynamic_typing, descriptor.name)
            self.assertEqual(described[0].type, ParameterType.PARAMETER_INTEGER)
            self.assertEqual(described[1].type, ParameterType.PARAMETER_STRING_ARRAY)

            get = GetParameters.Request()
            get.names = [scalar, order]
            values = self.client.call_node_service(GetParameters, 'get_parameters', get).values
            self.assertEqual(values[0].integer_value, 7)
            self.assertEqual(list(values[1].string_array_value), ['p'])

            put = SetParameters.Request()
            put.parameters = [Parameter(name=scalar, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=8))]
            result = self.client.call_node_service(SetParameters, 'set_parameters', put)
            self.assertTrue(result.results[0].successful, result.results[0].reason)

            put.parameters = [Parameter(name=scalar, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=-1))]
            result = self.client.call_node_service(SetParameters, 'set_parameters', put)
            self.assertFalse(result.results[0].successful)
            self.assertIn(scalar, result.results[0].reason)
            values = self.client.call_node_service(GetParameters, 'get_parameters', get).values
            self.assertEqual(values[0].integer_value, 8)

    def test_mixed_set_is_refused(self):
        """An atomic set mixing retention and other names is refused; a retention set applies."""
        priority = 'snapshots.rosbag.retention.defaults.priority'
        interval = 'snapshots.rosbag.retention.sweep_interval_sec'

        def integer(name, value):
            return Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=value))

        get = GetParameters.Request()
        get.names = [priority, interval]
        with self.fm_run(**rules({'defaults.priority': 7, 'sweep_interval_sec': 60})) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            mixed = SetParametersAtomically.Request()
            mixed.parameters = [
                Parameter(name='use_sim_time', value=ParameterValue(
                    type=ParameterType.PARAMETER_BOOL, bool_value=False)),
                integer(priority, 9)]
            result = self.client.call_node_service(
                SetParametersAtomically, 'set_parameters_atomically', mixed).result
            self.assertFalse(result.successful, 'a mixed set was applied')
            self.assertIn('set the retention parameters on their own', result.reason)
            self.assertNotIn('read-only', result.reason)
            self.assertNotIn('read only', result.reason)
            values = self.client.call_node_service(GetParameters, 'get_parameters', get).values
            self.assertEqual([values[0].integer_value, values[1].integer_value], [7, 60])

            alone = SetParametersAtomically.Request()
            alone.parameters = [integer(priority, 9), integer(interval, 30)]
            result = self.client.call_node_service(
                SetParametersAtomically, 'set_parameters_atomically', alone).result
            self.assertTrue(result.successful, result.reason)
            values = self.client.call_node_service(GetParameters, 'get_parameters', get).values
            self.assertEqual([values[0].integer_value, values[1].integer_value], [9, 30])
            changed = fm.wait_line(r'Rosbag retention rules changed \(configured\)', since=mark)
            self.assertIsNotNone(changed, fm.output()[-3000:])
            self.assertEqual(fm.count_lines(r'Rosbag retention rules changed', since=mark), 1,
                             fm.output()[-3000:])

    def test_repair_that_ends_degrade_applies_caps_and_clear_deletes(self):
        """Degrade skips the cap and the delete on clear; the repair that ends it applies both."""
        invalid = self.write_params({'defaults': {'priority': -1}})
        # max_bags_per_fault 1 with auto_cleanup: once configured, a cap of 1 and a deleting clear.
        with self.fm_run(params_file=invalid) as fm:
            self.wait_own_fault()
            capped = self.record_cycle(fm, 'CAPPED', 3)
            gone = self.record(fm, 'GONE', 0.25)
            self.assertTrue(self.client.clear('GONE').success)
            self.assertEqual(sorted(self.row_paths('CAPPED')), sorted(capped))
            self.assertEqual(self.row_paths('GONE'), [gone])

            mark = fm.mark()
            request = SetParameters.Request()
            request.parameters = [Parameter(
                name='snapshots.rosbag.retention.defaults.priority',
                value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=1))]
            result = self.client.call_node_service(SetParameters, 'set_parameters',
                                                   request).results[0]
            self.assertTrue(result.successful, result.reason)
            applied = fm.wait_line(CHANGE_APPLIED, since=mark)
            self.assertIsNotNone(applied, fm.output()[-3000:])
            self.assertRegex(applied.group(0), REPAIR_COUNTS)
            self.assertEqual(sorted(self.row_paths('CAPPED')), [capped[-1]])
            self.assertEqual(self.row_paths('GONE'), [])
            removed = capped[:-1] + [gone]
            self.assertTrue(poll(lambda: not any(os.path.exists(path) for path in removed)),
                            f'{removed} are still on disk')
            self.assertTrue(os.path.isdir(capped[-1]), capped[-1])
