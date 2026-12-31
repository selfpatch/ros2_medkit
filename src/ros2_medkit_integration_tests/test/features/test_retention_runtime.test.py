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

"""Rosbag retention parameters changed through the gateway while the fault manager runs.

The launch holds the gateway alone. Each test class starts its own fault_manager_node at
/fault_manager with its own startup parameters, so one gateway serves a configured, a degraded, an
unconfigured and a rosbag-off fault manager one after another. The test's own node reports the
faults, so their recordings are listed under its app and no other node records anything. Every
change is a PUT or a DELETE on /apps/fault_manager/configurations; the effect is read from the
gateway's bulk-data list, from the recording directories and from the fault manager's DEBUG lines
after a cursor taken before the change.
"""

import calendar
import os
import re
import shutil
import stat
import tempfile
import threading
import time
import unittest

import launch_testing
from rcl_interfaces.msg import Parameter, ParameterType
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
import requests
from ros2_medkit_msgs.msg import Fault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES
from ros2_medkit_test_utils.fault_manager_process import (
    EVENT_TIMEOUT_SEC, FaultManagerProcess, MIB, RecordingClient, SCALE, STARTUP_TIMEOUT_SEC,
)
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

PAYLOAD_TOPIC = '/e2e/retention_runtime_payload'
DRIVER = 'retention_runtime_driver'
APP = f'/apps/{DRIVER}'
FM_APP = '/apps/fault_manager'
SOURCE_FQN = f'/{DRIVER}'
PREFIX = 'snapshots.rosbag.retention.'
OWN_CODE = 'ROSBAG_RETENTION_CONFIG_INVALID'
REMOVAL = r'Recording removed: (\S+) \({}\)'
APPLIED = r'\[INFO\].*Rosbag retention change applied'
PERIODIC = r'retention job done: periodic'
POLICY_CHANGED = r'\[INFO\].*Rosbag retention rules changed \((\w+)\)'
PASSES_RUN = r'passes run: ([^;]+); periodic job (.+)$'
PASS_LINE = r'retention sweep: |floor pass: '
CHANGE_DONE = r'retention job done: retention change'
FLOOR_PASS = (r'floor pass: removed=(\d+) free=(\d+|unknown) floor=(\d+) met=(true|false) '
              r'source=(filesystem|test-capacity)')
# A change applies at once: this bounds the wait, well under the 60 s sweep interval.
AT_ONCE_SEC = 15.0 * SCALE
CAPACITY_ENV = 'ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE'
CAPACITY_WARN = (r'Free space is computed from (\S+) \(ROS2_MEDKIT_TEST_STORAGE_CAPACITY_FILE\), '
                 r'not measured\.')
FLOOR_MB = 64

MAIN_RULES = {
    'fault_codes.MOTOR_OVERHEAT.priority': 10,
    'fault_codes.CAPPED.max_bags': 4,
    'fault_codes.KEPT.on_cleared': 'keep',
    'fault_codes.AGED.on_cleared': 'keep',
    'fault_codes.AGED.max_age_sec.cleared': 0,
    'fault_codes.FAMILY.over_quota': 'keep',
    'fault_codes.FAMILY.keep_first': False,
    'fault_codes.FAMILY.on_healed': 'keep',
    'fault_codes.FAMILY.max_age_sec.active': 0,
    'fault_codes.FAMILY.max_age_sec.healed': 0,
    'fault_codes.SENSOR_read-only.priority': 5,
    'fault_codes.BAD.priority': 20,
    'defaults.priority': 0,
    # A max age above 0 makes the periodic job run, every sweep_interval_sec.
    'defaults.max_age_sec.active': 86400,
    'severity.WARN.priority': 1,
    'patterns.motors.match': 'MOTOR_.*',
    'patterns.motors.priority': 3,
    'patterns.remap.match': 'NOTHING_MATCHES_YET',
    'patterns.remap.max_bags': 1,
    'pattern_order': ['motors', 'remap'],
    'sweep_interval_sec': 60,
}


def generate_test_description():
    # The reporting node and each fault manager are started by the test classes.
    return create_test_launch(demo_nodes=[], fault_manager=False)


def poll(predicate, timeout=None, interval=0.1):
    """Return True once `predicate()` is true, False at the deadline."""
    deadline = time.monotonic() + (EVENT_TIMEOUT_SEC if timeout is None else timeout)
    waiter = threading.Event()
    while True:
        if predicate():
            return True
        if time.monotonic() >= deadline:
            return False
        waiter.wait(interval)


def regular_bytes(path):
    """Return the sizes of the regular files under `path`, symlinks not followed."""
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            info = os.lstat(os.path.join(root, name))
            if stat.S_ISREG(info.st_mode):
                total += info.st_size
    return total


class CapacityGate:
    """
    Holds each read of the test capacity file while closed.

    Closed, the file is a pipe this side holds open for reading and writing: a read opens it at
    once and waits for data. open_with() puts a regular file back for later reads, then gives the
    waiting read its capacity and its end of file.
    """

    def __init__(self, path):
        self.path = path
        self.pipe = path + '.pipe'
        self.descriptor = None

    def close(self):
        os.mkfifo(self.pipe)
        self.descriptor = os.open(self.pipe, os.O_RDWR)
        os.link(self.pipe, self.path + '.link')
        os.replace(self.path + '.link', self.path)

    def waiting_in(self, pid):
        """Return True while process `pid` has the pipe open: one of its reads waits."""
        pipe = os.stat(self.pipe)
        fds = f'/proc/{pid}/fd'
        for name in os.listdir(fds):
            try:
                info = os.stat(os.path.join(fds, name))
            except OSError:
                continue
            if (info.st_dev, info.st_ino) == (pipe.st_dev, pipe.st_ino):
                return True
        return False

    def open_with(self, capacity):
        text = f'{capacity}\n'
        with open(self.path + '.new', 'w') as handle:
            handle.write(text)
        os.replace(self.path + '.new', self.path)
        os.write(self.descriptor, text.encode())
        self.release()

    def release(self):
        if self.descriptor is not None:
            os.close(self.descriptor)
            self.descriptor = None
        if os.path.lexists(self.pipe):
            os.unlink(self.pipe)


def iso_to_epoch(text):
    """Return the seconds since the epoch of a gateway timestamp, `YYYY-MM-DDTHH:MM:SS.fffZ`."""
    whole, _, fraction = text.rstrip('Z').partition('.')
    seconds = calendar.timegm(time.strptime(whole, '%Y-%m-%dT%H:%M:%S'))
    return seconds + (float('0.' + fraction) if fraction else 0.0)


class RuntimeCase(GatewayTestCase):
    """Starts one fault manager for the class and drives it through the gateway."""

    RULES = {}
    ROSBAG = True

    @classmethod
    def fm_env(cls):
        """Return extra environment variables of the fault manager process."""
        return {}

    @classmethod
    def fm_params(cls):
        params = {
            'storage_type': 'sqlite',
            'database_path': os.path.join(cls.tmp, 'faults.db'),
            'confirmation_threshold': -1,
            'snapshots.recapture_cooldown_sec': 0.0,
            'snapshots.rosbag.enabled': cls.ROSBAG,
        }
        if cls.ROSBAG:
            params.update({
                'snapshots.rosbag.topics': 'explicit',
                'snapshots.rosbag.include_topics': [PAYLOAD_TOPIC],
                'snapshots.rosbag.format': 'mcap',
                'snapshots.rosbag.storage_path': cls.storage,
                'snapshots.rosbag.duration_sec': 60.0,
                'snapshots.rosbag.duration_after_sec': 0.0,
                'snapshots.rosbag.lazy_start': False,
                'snapshots.rosbag.max_bag_size_mb': 50,
                'snapshots.rosbag.max_total_storage_mb': 4000,
                'snapshots.rosbag.max_bags_per_fault': 0,
                'snapshots.rosbag.auto_cleanup': False,
            })
        params.update({PREFIX + key: value for key, value in cls.RULES.items()})
        return params

    @classmethod
    def setUpClass(cls):
        super().setUpClass()

        # The classes reuse both node names: an app still served from the class before would
        # satisfy served() and then vanish. This class starts once the gateway serves neither name.
        def gone():
            try:
                return all(requests.get(f'{cls.BASE_URL}{path}', timeout=5).status_code == 404
                           for path in (APP, FM_APP))
            except requests.exceptions.RequestException:
                return False
        if not poll(gone, timeout=STARTUP_TIMEOUT_SEC, interval=0.5):
            raise AssertionError('the gateway still serves a node of an earlier class')
        # Class cleanups release what this class starts, also when setUpClass fails, so a failed
        # class leaves nothing for the next one to wait out in gone().
        cls.tmp = tempfile.mkdtemp(prefix='retention_runtime_')
        cls.addClassCleanup(shutil.rmtree, cls.tmp, ignore_errors=True)
        cls.storage = os.path.join(cls.tmp, 'bags')
        rclpy.init()
        cls.addClassCleanup(rclpy.shutdown)
        cls.node = Node(DRIVER)
        cls.addClassCleanup(cls.node.destroy_node)
        # The publisher exists before the fault manager: the explicit-topic capture resolves the
        # type at startup.
        cls.client = RecordingClient(cls.node, PAYLOAD_TOPIC)
        params = cls.fm_params()
        cls.fm = FaultManagerProcess(params, cls.tmp, env_extra=cls.fm_env())
        cls.addClassCleanup(cls.fm.terminate)
        if cls.fm.wait_line(r'FaultManager node started', timeout=STARTUP_TIMEOUT_SEC) is None:
            cls.fm.terminate()
            raise AssertionError('the fault manager never started:\n' + cls.fm.output())
        if cls.ROSBAG:
            cls.client.wait_for_capture_subscriber()
        # The gateway serves this process once it reads this run's database path.
        url = f'{cls.BASE_URL}{FM_APP}/configurations/database_path'

        def served():
            try:
                response = requests.get(url, timeout=5)
                driver = requests.get(f'{cls.BASE_URL}{APP}', timeout=5)
            except requests.exceptions.RequestException:
                return False
            return (driver.status_code == 200 and response.status_code == 200 and
                    response.json()['x-medkit']['parameter']['value'] == params['database_path'])
        if not poll(served, timeout=STARTUP_TIMEOUT_SEC, interval=0.5):
            cls.fm.terminate()
            raise AssertionError('the gateway never served the parameters of this fault manager')

    @classmethod
    def tearDownClass(cls):
        code = cls.fm.terminate()
        if cls.ROSBAG:
            cls.client.wait_for_capture_subscriber(present=False)
        super().tearDownClass()
        if code != 0:
            raise AssertionError(f'the fault manager exited with {code}:\n' + cls.fm.output())

    # -- gateway calls --------------------------------------------------------------------

    def config_url(self, key, prefixed=True):
        return f'{self.BASE_URL}{FM_APP}/configurations/{PREFIX if prefixed else ""}{key}'

    def put(self, key, value, prefixed=True):
        return requests.put(self.config_url(key, prefixed), json={'data': value}, timeout=30)

    def value(self, key, prefixed=True):
        response = requests.get(self.config_url(key, prefixed), timeout=30)
        self.assertEqual(response.status_code, 200, response.text)
        return response.json()['x-medkit']['parameter']['value']

    def assert_put(self, key, value, status=200):
        response = self.put(key, value)
        self.assertEqual(response.status_code, status, response.text)
        return response

    def details(self, response):
        return str(response.json().get('parameters', {}).get('details', ''))

    def assert_refused(self, key, value):
        """PUT `value`: 400, the reason names the key and never says read-only; return it."""
        response = self.assert_put(key, value, 400)
        reason = self.details(response)
        self.assertIn(PREFIX + key, reason)
        self.assertNotIn('read only', reason)
        if 'read-only' not in key:
            self.assertNotIn('read-only', reason)
        return reason

    def listing(self):
        return self.get_json(f'{APP}/bulk-data/rosbags').get('items', [])

    def recordings_of(self, code):
        """Return {recording id: priority} of the listed recordings that hold `code`."""
        return {item['id']: item['x-medkit']['priority'] for item in self.listing()
                if code in item['x-medkit']['fault_codes']}

    def wait_recordings(self, code, predicate, what):
        found = {}

        def reached():
            found.clear()
            found.update(self.recordings_of(code))
            return predicate(found)
        self.assertTrue(poll(reached), f'{what}: {found}')
        return found

    def fault_detail(self, code, app=APP):
        return self.get_json(f'{app}/faults/{code}')

    def failed_age(self, code):
        """Return the seconds since the last FAILED report of `code`, 0.0 before it is listed."""
        records = self.fault_detail(code)['environment_data']['extended_data_records']
        stamp = records.get('last_occurrence', '')
        return time.time() - iso_to_epoch(stamp) if stamp else 0.0

    def clear(self, code):
        response = requests.delete(f'{self.BASE_URL}{APP}/faults/{code}', timeout=30)
        self.assertIn(response.status_code, (200, 204), response.text)

    # -- recordings -----------------------------------------------------------------------

    def record(self, code, mib=0.25, severity=Fault.SEVERITY_ERROR):
        """Publish `mib` MiB, confirm `code` and return its stored recording's directory."""
        mark = self.fm.mark()
        self.client.publish(mib)
        self.client.report(code, severity, SOURCE_FQN)
        done = self.fm.wait_line(rf'Bag file created: (\S*fault_{code}_\d+)', since=mark)
        self.assertIsNotNone(done, f'no recording for {code}:\n' + self.fm.output())
        path = done.group(1)
        self.assertTrue(os.path.isdir(path), path)
        return path

    def record_cycle(self, code, count):
        """Record `code` `count` times, cleared in between; return the paths, oldest first."""
        paths = []
        for index in range(count):
            if index:
                self.clear(code)
            paths.append(self.record(code))
        return paths

    def removals(self, reason, since, count):
        """Wait for `count` removal lines with `reason` from `since` on; return their ids."""
        ids = []
        index = since
        for _ in range(count):
            line, at = self.fm.wait_line_at(REMOVAL.format(re.escape(reason)), since=index,
                                            timeout=AT_ONCE_SEC)
            self.assertIsNotNone(line, f'{len(ids)} of {count} removals ({reason}):\n' +
                                 self.fm.output())
            ids.append(line.group(1))
            index = at + 1
        return ids, index


class TestRetentionRuntime1Configured(RuntimeCase):
    """A configured fault manager: every field family changes, and each change applies at once."""

    RULES = MAIN_RULES

    def test_01_listing_shows_the_retention_parameters(self):
        """One GET of the configurations lists every retention parameter, the two scalars too."""
        names = {param['name'] for param in
                 self.get_json(f'{FM_APP}/configurations')['x-medkit']['parameters']}
        for key in list(MAIN_RULES) + ['min_free_disk_mb', 'sweep_interval_sec']:
            self.assertIn(PREFIX + key, names)

    def test_02_priority_applies_to_the_listed_recording(self):
        """PUT priority 10 -> 900: the next list shows 900 for the recording."""
        self.record('MOTOR_OVERHEAT')
        listed = self.wait_recordings('MOTOR_OVERHEAT', lambda found: len(found) == 1,
                                      'MOTOR_OVERHEAT was not listed')
        self.assertEqual(list(listed.values()), [10])
        self.assert_put('fault_codes.MOTOR_OVERHEAT.priority', 900)
        self.assertEqual(list(self.recordings_of('MOTOR_OVERHEAT').values()), [900])

    def test_03_delete_restores_the_startup_value(self):
        """A DELETE of the configuration sets the startup value again, and the list follows."""
        self.assert_put('fault_codes.MOTOR_OVERHEAT.priority', 700)
        self.assertEqual(list(self.recordings_of('MOTOR_OVERHEAT').values()), [700])
        response = requests.delete(self.config_url('fault_codes.MOTOR_OVERHEAT.priority'),
                                   timeout=30)
        self.assertEqual(response.status_code, 204, response.text)
        self.assertEqual(self.value('fault_codes.MOTOR_OVERHEAT.priority'), 10)
        self.assertEqual(list(self.recordings_of('MOTOR_OVERHEAT').values()), [10])

    def test_04_bad_values_are_rejected_and_change_nothing(self):
        """Out of range, a string and a fraction answer 400 naming the key; the values stay."""
        self.assertEqual(self.value('fault_codes.BAD.priority'), 20)
        self.assertEqual(self.value('fault_codes.CAPPED.max_bags'), 4)
        self.assertIn('1001', self.assert_refused('fault_codes.BAD.priority', 1001))
        for bad in ('many', 1.5):
            self.assert_refused('fault_codes.CAPPED.max_bags', bad)
        self.assertEqual(self.value('fault_codes.BAD.priority'), 20)
        self.assertEqual(self.value('fault_codes.CAPPED.max_bags'), 4)

    def test_05_lower_max_bags_trims_at_once(self):
        """Four recordings under max_bags 4; PUT 2: the two oldest go at once."""
        paths = self.record_cycle('CAPPED', 4)
        ids = [os.path.basename(path) for path in paths]
        self.wait_recordings('CAPPED', lambda found: sorted(found) == sorted(ids),
                             'the four recordings were not listed')
        mark = self.fm.mark()
        self.assert_put('fault_codes.CAPPED.max_bags', 2)
        removed, after = self.removals('its max_bags', mark, 2)
        self.assertEqual(sorted(removed), sorted(ids[:2]))
        self.assertIsNotNone(self.fm.wait_line(APPLIED, since=after), self.fm.output())
        self.assertEqual(sorted(self.recordings_of('CAPPED')), sorted(ids[2:]))
        for path in paths[:2]:
            self.assertFalse(os.path.exists(path), path)
        for path in paths[2:]:
            self.assertTrue(os.path.isdir(path), path)

    def test_06_status_action_applies_to_a_cleared_fault(self):
        """A cleared fault keeps its recording (on_cleared: keep); PUT delete: it goes."""
        path = self.record('KEPT')
        self.clear('KEPT')
        self.assertEqual(self.fault_detail('KEPT')['item']['status']['aggregatedStatus'],
                         'cleared')
        self.assertEqual(list(self.recordings_of('KEPT')), [os.path.basename(path)])
        mark = self.fm.mark()
        self.assert_put('fault_codes.KEPT.on_cleared', 'delete')
        removed, _ = self.removals('fault cleared', mark, 1)
        self.assertEqual(removed, [os.path.basename(path)])
        self.assertEqual(self.recordings_of('KEPT'), {})
        self.assertFalse(os.path.exists(path), path)

    def test_07_max_age_applies_at_once(self):
        """A cleared recording older than the new max_age_sec.cleared goes at once, not in 60 s."""
        path = self.record('AGED')
        self.clear('AGED')
        self.assertEqual(list(self.recordings_of('AGED')), [os.path.basename(path)])
        self.assertEqual(self.value('fault_codes.AGED.max_age_sec.cleared'), 0)
        self.assertTrue(poll(lambda: self.failed_age('AGED') > 2.0),
                        'the last FAILED time never aged')
        mark = self.fm.mark()
        self.assert_put('fault_codes.AGED.max_age_sec.cleared', 1)
        line, at = self.fm.wait_line_at(REMOVAL.format(r'max_age_sec\.cleared'), since=mark,
                                        timeout=AT_ONCE_SEC)
        self.assertIsNotNone(line, self.fm.output())
        self.assertEqual(line.group(1), os.path.basename(path))
        self.assertEqual(self.fm.count_lines(PERIODIC, since=mark, until=at), 0,
                         'a periodic pass ran between the PUT and the removal')
        self.assertEqual(self.recordings_of('AGED'), {})
        self.assertFalse(os.path.exists(path), path)

    def test_08_interval_change_moves_the_periodic_pass(self):
        """sweep_interval_sec 60 -> 1: two periodic passes come within 15 s of the PUT."""
        self.assertEqual(self.value('sweep_interval_sec'), 60)
        mark = self.fm.mark()
        deadline = time.monotonic() + AT_ONCE_SEC
        self.assert_put('sweep_interval_sec', 1)
        _, first = self.fm.wait_line_at(PERIODIC, since=mark,
                                        timeout=deadline - time.monotonic())
        self.assertIsNotNone(first, 'no periodic pass after the PUT:\n' + self.fm.output())
        second, _ = self.fm.wait_line_at(PERIODIC, since=first + 1,
                                         timeout=max(0.0, deadline - time.monotonic()))
        self.assertIsNotNone(second, 'no second periodic pass:\n' + self.fm.output())

    def test_09_every_field_family_changes(self):
        """A valid value of each field family answers 200 and is read back."""
        changes = {
            'fault_codes.FAMILY.over_quota': 'drop',
            'fault_codes.FAMILY.keep_first': True,
            'fault_codes.FAMILY.on_healed': 'delete',
            'fault_codes.FAMILY.max_age_sec.active': 3600,
            'fault_codes.FAMILY.max_age_sec.healed': 7200,
            'defaults.priority': 2,
            'severity.WARN.priority': 4,
            'patterns.motors.match': 'MOTOR_[A-Z_]+',
            'pattern_order': ['remap', 'motors'],
        }
        failures = []
        for key, value in changes.items():
            before = self.value(key)
            if before != MAIN_RULES[key]:
                failures.append(f'{key}: starts at {before!r}')
                continue
            response = self.put(key, value)
            if response.status_code != 200:
                failures.append(f'{key}: PUT {value!r} answered {response.status_code} '
                                f'{response.text}')
            elif self.value(key) != value:
                failures.append(f'{key}: reads {self.value(key)!r} after PUT {value!r}')
        self.assertEqual(failures, [])

    def test_10_pattern_order_omitting_a_pattern_is_rejected(self):
        """A pattern_order without an existing pattern answers 400 naming the pattern."""
        before = self.value('pattern_order')
        response = self.assert_put('pattern_order', ['motors'], 400)
        self.assertIn('patterns.remap', self.details(response))
        self.assertIn('missing from pattern_order', self.details(response))
        self.assertEqual(self.value('pattern_order'), before)

    def test_11_match_change_moves_a_fault_to_a_lower_cap(self):
        """REMAP_ME has no cap; its pattern starts to match a rule with max_bags 1: two go."""
        paths = self.record_cycle('REMAP_ME', 3)
        ids = [os.path.basename(path) for path in paths]
        self.wait_recordings('REMAP_ME', lambda found: sorted(found) == sorted(ids),
                             'the three recordings were not listed')
        self.assertEqual(self.value('patterns.remap.match'), 'NOTHING_MATCHES_YET')
        mark = self.fm.mark()
        self.assert_put('patterns.remap.match', 'REMAP_.*')
        removed, _ = self.removals('its max_bags', mark, 2)
        self.assertEqual(sorted(removed), sorted(ids[:2]))
        self.assertEqual(list(self.recordings_of('REMAP_ME')), ids[2:])

    def test_12_a_key_naming_read_only_is_not_read_only(self):
        """A rule of fault code SENSOR_read-only: an invalid priority is a 400 naming the key."""
        self.assert_refused('fault_codes.SENSOR_read-only.priority', 1001)
        self.assertEqual(self.value('fault_codes.SENSOR_read-only.priority'), 5)
        self.assert_put('fault_codes.SENSOR_read-only.priority', 6)
        self.assertEqual(self.value('fault_codes.SENSOR_read-only.priority'), 6)

    def test_13_other_parameters_behave_as_before(self):
        """A read-only parameter still answers 403; a writable one is no retention key."""
        response = requests.put(self.config_url('report_fault_queue_depth', prefixed=False),
                                json={'data': 5}, timeout=30)
        self.assertEqual(response.status_code, 403, response.text)
        response = requests.put(self.config_url('healing_threshold', prefixed=False),
                                json={'data': 5}, timeout=30)
        self.assertEqual(response.status_code, 200, response.text)
        self.assertEqual(self.value('healing_threshold', prefixed=False), 5)

    def test_14_a_rule_key_not_given_at_startup_is_not_declared(self):
        """Only the parameters given at startup exist: another rule key answers 400."""
        response = self.assert_put('fault_codes.NOT_GIVEN.priority', 5, 400)
        self.assertIn('not declared', self.details(response))

    def test_15_unset_is_refused(self):
        """A JSON null and a NOT_SET value are refused; the parameter stays declared."""
        # The gateway refuses a JSON null itself; "null" would be a valid regex for a match.
        for key in ('fault_codes.BAD.priority', 'patterns.motors.match'):
            with self.subTest(key):
                before = self.value(key)
                mark = self.fm.mark()
                self.assertIn('null', self.assert_refused(key, None))
                self.assertEqual(self.value(key), before)
                self.assertEqual(self.fm.count_lines(POLICY_CHANGED, since=mark), 0)
        client = self.node.create_client(SetParameters, '/fault_manager/set_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=EVENT_TIMEOUT_SEC))
        request = SetParameters.Request()
        unset = Parameter()
        unset.name = PREFIX + 'fault_codes.BAD.priority'
        unset.value.type = ParameterType.PARAMETER_NOT_SET
        request.parameters = [unset]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=EVENT_TIMEOUT_SEC)
        self.assertIsNotNone(future.result(), 'set_parameters did not answer')
        result = future.result().results[0]
        self.assertFalse(result.successful, 'the NOT_SET value was accepted')
        self.assertNotIn('read-only', result.reason)
        self.assertNotIn('read only', result.reason)
        self.assertIn(PREFIX + 'fault_codes.BAD.priority', result.reason)
        self.node.destroy_client(client)
        self.assertEqual(self.value('fault_codes.BAD.priority'), 20)


class TestRetentionRuntime2Degraded(RuntimeCase):
    """Two invalid values at startup: each is repaired alone, the second repair ends degrade."""

    RULES = {
        'fault_codes.MOTOR_OVERHEAT.priority': 5000,
        'fault_codes.MOTOR_OVERHEAT.max_bags': 'bad',
    }

    def own_status(self):
        response = requests.get(f'{self.BASE_URL}{FM_APP}/faults/{OWN_CODE}', timeout=30)
        if response.status_code != 200:
            return None
        return response.json()['item']['status']['aggregatedStatus']

    def test_01_each_repair_is_accepted_and_the_last_ends_degrade(self):
        self.assertTrue(poll(lambda: self.own_status() == 'active'),
                        f'{OWN_CODE} never became active: {self.own_status()}')
        self.record('MOTOR_OVERHEAT')
        listed = self.wait_recordings('MOTOR_OVERHEAT', lambda found: len(found) == 1,
                                      'MOTOR_OVERHEAT was not listed')
        self.assertEqual(list(listed.values()), [0])

        mark = self.fm.mark()
        self.assert_put('fault_codes.MOTOR_OVERHEAT.priority', 900)
        changed = self.fm.wait_line(POLICY_CHANGED, since=mark, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(changed, self.fm.output())
        self.assertEqual(changed.group(1), 'degraded')
        self.assertEqual(self.own_status(), 'active')
        self.assertEqual(list(self.recordings_of('MOTOR_OVERHEAT').values()), [0])

        mark = self.fm.mark()
        self.assert_put('fault_codes.MOTOR_OVERHEAT.max_bags', 5)
        changed = self.fm.wait_line(POLICY_CHANGED, since=mark, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(changed, self.fm.output())
        self.assertEqual(changed.group(1), 'configured')
        self.assertTrue(poll(lambda: self.own_status() == 'cleared'),
                        f'{OWN_CODE} was not cleared: {self.own_status()}')
        self.assertEqual(list(self.recordings_of('MOTOR_OVERHEAT').values()), [900])
        self.assertEqual(self.value('fault_codes.MOTOR_OVERHEAT.max_bags'), 5)


class TestRetentionRuntime3Unconfigured(RuntimeCase):
    """No retention parameter at startup: the two scalars exist, a change configures the rules.

    The free space comes from a test capacity file: the capacity less the regular files under the
    storage path, so the floor case sets exactly how many removals meet it.
    """

    @classmethod
    def fm_env(cls):
        return {CAPACITY_ENV: os.path.join(cls.tmp, 'capacity')}

    def set_capacity(self, capacity):
        """Replace the capacity file in one step, so the fault manager never reads half of it."""
        path = self.fm_env()[CAPACITY_ENV]
        with open(path + '.new', 'w') as handle:
            handle.write(f'{capacity}\n')
        os.replace(path + '.new', path)
        return capacity

    def test_01_a_scalar_change_configures_the_rules(self):
        self.assertEqual(self.fm.count_lines(r'Rosbag retention rules'), 0, self.fm.output())
        self.assertEqual(self.value('sweep_interval_sec'), 60)
        self.assertEqual(self.value('min_free_disk_mb'), 0)
        mark = self.fm.mark()
        self.assert_put('sweep_interval_sec', 5)
        changed = self.fm.wait_line(POLICY_CHANGED, since=mark, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(changed, self.fm.output())
        self.assertEqual(changed.group(1), 'configured')

    def test_02_a_rule_key_not_given_is_not_declared(self):
        response = self.assert_put('fault_codes.NOT_GIVEN.priority', 5, 400)
        self.assertIn('not declared', self.details(response))

    def test_03_a_floor_set_at_runtime_applies_at_once(self):
        """min_free_disk_mb set at runtime: one pass removes the two oldest and meets the floor."""
        warned = self.fm.wait_line(CAPACITY_WARN, timeout=0)
        self.assertIsNotNone(warned, self.fm.output())
        self.assertEqual(warned.group(1), self.fm_env()[CAPACITY_ENV])
        paths = [self.record(code, 8) for code in ('FLOOR_1', 'FLOOR_2', 'FLOOR_3')]
        sizes = [regular_bytes(path) for path in paths]
        self.assertGreaterEqual(min(sizes), 8 * MIB, f'{sizes}:\n' + self.fm.output())
        used = regular_bytes(self.storage)
        floor = FLOOR_MB * MIB
        capacity = self.set_capacity(used + floor - sizes[0] - sizes[1] // 2)
        # The state the pass starts from: one removal is not enough, two are.
        self.assertLess(capacity - used, floor)
        self.assertLess(capacity - used + sizes[0], floor)
        self.assertGreaterEqual(capacity - used + sizes[0] + sizes[1], floor)
        mark = self.fm.mark()
        self.assert_put('min_free_disk_mb', FLOOR_MB)
        line, at = self.fm.wait_line_at(FLOOR_PASS, since=mark, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(line, 'no floor pass after the PUT:\n' + self.fm.output())
        self.assertEqual((line.group(1), line.group(4), line.group(5)),
                         ('2', 'true', 'test-capacity'), line.string)
        self.assertEqual(int(line.group(2)), capacity - regular_bytes(self.storage), line.string)
        self.assertEqual(int(line.group(3)), floor, line.string)
        removed = [match.group(1) for match in
                   (re.search(REMOVAL.format('min_free_disk_mb'), text)
                    for text in self.fm.lines_between(mark, at)) if match]
        self.assertEqual(removed, [os.path.basename(path) for path in paths[:2]])
        for path in paths[:2]:
            self.assertFalse(os.path.exists(path), path)
        self.assertTrue(os.path.isdir(paths[2]), paths[2])
        listed = self.listing()
        self.assertEqual([item['id'] for item in listed
                          if item['id'].startswith('fault_FLOOR_')], [os.path.basename(paths[2])])

    def test_04_a_floor_lowered_during_a_pass_applies_at_its_next_step(self):
        """min_free_disk_mb set to 0 while a pass waits to measure: the pass removes nothing."""
        floor = FLOOR_MB * MIB
        self.set_capacity(regular_bytes(self.storage) + 2 * floor)
        mark = self.fm.mark()
        self.assert_put('min_free_disk_mb', FLOOR_MB)
        self.assertIsNotNone(self.fm.wait_line(APPLIED, since=mark, timeout=AT_ONCE_SEC),
                             self.fm.output())
        paths = [self.record(code) for code in ('LOWER_1', 'LOWER_2')]
        gate = CapacityGate(self.fm_env()[CAPACITY_ENV])
        # Last cleanup first: the waiting read ends, then later reads find a regular file.
        self.addCleanup(self.set_capacity, regular_bytes(self.storage) + 2 * floor)
        self.addCleanup(gate.release)
        gate.close()
        # A floor change runs a pass at once; it waits in its first measurement.
        mark = self.fm.mark()
        self.assert_put('min_free_disk_mb', FLOOR_MB + 1)
        self.assertTrue(poll(lambda: gate.waiting_in(self.fm.proc.pid)),
                        'no pass measured:\n' + self.fm.output())
        lowered = self.fm.mark()
        self.assert_put('min_free_disk_mb', 0)
        changed = self.fm.wait_line(POLICY_CHANGED, since=lowered, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(changed, self.fm.output())
        self.assertIn('floor: off', changed.string)
        # No free space: the floor the pass started with would delete every recording.
        released = self.fm.mark()
        gate.open_with(regular_bytes(self.storage))
        line = self.fm.wait_line(FLOOR_PASS, since=released, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(line, 'no floor pass after the release:\n' + self.fm.output())
        self.assertEqual((line.group(1), line.group(3), line.group(4)), ('0', '0', 'true'),
                         line.string)
        # The worker runs its jobs in order: both changes are applied after the pass.
        self.assertTrue(poll(lambda: self.fm.count_lines(CHANGE_DONE, since=mark) >= 2,
                             timeout=AT_ONCE_SEC), self.fm.output())
        self.assertEqual(self.fm.count_lines(REMOVAL.format('min_free_disk_mb'), since=mark), 0,
                         self.fm.output())
        for path in paths:
            self.assertTrue(os.path.isdir(path), path)


class TestRetentionRuntime4RosbagOff(RuntimeCase):
    """Rosbag capture off: a change is validated, then not used."""

    ROSBAG = False
    RULES = {'fault_codes.ANY.priority': 1}

    def test_01_a_valid_change_is_kept_and_not_used(self):
        self.assertEqual(self.value('fault_codes.ANY.priority'), 1)
        mark = self.fm.mark()
        self.assert_put('fault_codes.ANY.priority', 2)
        self.assertIsNotNone(
            self.fm.wait_line(r'snapshots\.rosbag\.enabled is false\. The rules are not used',
                              since=mark, timeout=AT_ONCE_SEC), self.fm.output())
        self.assertEqual(self.value('fault_codes.ANY.priority'), 2)
        self.assert_refused('fault_codes.ANY.priority', 1001)


class TestRetentionRuntime5PassesOnlyOnAgeChanges(RuntimeCase):
    """Only a change of a max age, the floor or the interval runs the age and floor passes.

    The periodic job runs every 3600 s from the start: the case is done before its first pass.
    """

    RULES = {
        'fault_codes.STALE.priority': 1,
        'fault_codes.STALE.on_cleared': 'keep',
        'fault_codes.STALE.max_age_sec.cleared': 1,
        'sweep_interval_sec': 3600,
    }

    def test_01_a_priority_change_runs_no_pass(self):
        """An expired recording stays after a priority PUT; a max age PUT removes it at once."""
        path = self.record('STALE')
        recording = os.path.basename(path)
        self.clear('STALE')
        self.assertEqual(list(self.recordings_of('STALE')), [recording])
        # Above 2 whole seconds, so max_age_sec.cleared 2 below expires it.
        self.assertTrue(poll(lambda: self.failed_age('STALE') > 3.0),
                        'the last FAILED time never aged')

        mark = self.fm.mark()
        self.assert_put('fault_codes.STALE.priority', 2)
        applied, at = self.fm.wait_line_at(APPLIED, since=mark, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(applied, self.fm.output())
        self.assertIsNotNone(self.fm.wait_line(CHANGE_DONE, since=at, timeout=AT_ONCE_SEC),
                             self.fm.output())
        self.assertEqual(self.fm.count_lines(PERIODIC), 0,
                         'the first periodic pass ran before the check:\n' + self.fm.output())
        self.assertEqual(self.fm.count_lines(PASS_LINE, since=mark), 0, self.fm.output())
        self.assertEqual(self.recordings_of('STALE'), {recording: 2})
        self.assertTrue(os.path.isdir(path), path)
        passes = re.search(PASSES_RUN, applied.string)
        self.assertIsNotNone(passes, applied.string)
        self.assertEqual(passes.groups(), ('none', 'unchanged'), applied.string)

        mark = self.fm.mark()
        self.assert_put('fault_codes.STALE.max_age_sec.cleared', 2)
        applied = self.fm.wait_line(APPLIED, since=mark, timeout=AT_ONCE_SEC)
        self.assertIsNotNone(applied, self.fm.output())
        passes = re.search(PASSES_RUN, applied.string)
        self.assertIsNotNone(passes, applied.string)
        self.assertEqual(passes.groups(), ('age sweep', 'every 3600 s'), applied.string)
        line, at = self.fm.wait_line_at(REMOVAL.format(r'max_age_sec\.cleared'), since=mark,
                                        timeout=AT_ONCE_SEC)
        self.assertIsNotNone(line, self.fm.output())
        self.assertEqual(line.group(1), recording)
        self.assertEqual(self.fm.count_lines(PERIODIC, since=mark, until=at), 0,
                         'a periodic pass ran between the PUT and the removal')
        self.assertEqual(self.recordings_of('STALE'), {})
        self.assertFalse(os.path.exists(path), path)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
