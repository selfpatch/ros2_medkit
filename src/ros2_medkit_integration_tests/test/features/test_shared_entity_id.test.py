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

"""An App and a Component that share an id: fault triggers and id-keyed stores.

Hybrid discovery. The manifest declares the external Components ``s7-plc``
and ``temp_sensor``. The demo node ``temp_sensor`` is not declared, so it is
served as the runtime App ``temp_sensor``: one id, two entity types. The
manifest also declares the Component ``plc_unit``, and the test data provider
plugin introspects an App ``plc_unit`` that sits on it.

- A fault reported under an id fires the triggers of the entities that hold
  the id, each once, and no trigger of an entity that does not hold it.
- A plugin's notifier filter without a type gets every fault once, and a
  filter of a type gets a fault once when its type holds the fault's id.
- Bulk data and log configuration are stored by id, so the App and the
  Component share them: a lock on either guards them, and meets the lock
  requirement of the other for them.
- A fault reported under the id of the external App ``plc_unit`` is listed on
  the App and on the Component: a faults lock on either guards its clear.
- The Apps' lock requirement does not apply to the Component ``s7-plc``, whose
  id no App holds.
- Scripts are stored by id, so a script uploaded to the Component is listed
  on the App.
"""

import os
import shutil
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch_testing
import rclpy
from rclpy.node import Node
import requests
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, API_BASE_PATH, FAULT_TIMEOUT
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

SHARED = 'temp_sensor'
PLC = 's7-plc'
NODE_FQN = '/powertrain/engine/temp_sensor'
UNIT = 'plc_unit'
# An id no entity of the fixture holds.
UNHELD = 'no_such_entity'
# Registered by the test data provider plugin: fires on every evaluation, also
# of an unchanged value, so a trigger gets one event per change it matches.
EVERY_CHANGE = 'x-test-every-change'
# Served by the test data provider plugin: the "faults" changes its notifier
# filters got, one filter without a type and one per App, Component, Function.
FAULT_CHANGES = '/x-test/fault-changes'

MANIFEST = """
manifest_version: "1.0"
metadata:
  name: "shared-entity-id"
  version: "1.0.0"
config:
  unmanifested_nodes: warn
  inherit_runtime_resources: true
areas:
  - id: cell
    name: "Cell"
    namespace: /cell
components:
  - id: s7-plc
    name: "PLC"
    area: cell
    external: true
  - id: temp_sensor
    name: "Temp sensor housing"
    area: cell
    external: true
  - id: plc_unit
    name: "PLC unit"
    area: cell
"""

WORKDIR = tempfile.mkdtemp(prefix='medkit_shared_entity_id_')
MANIFEST_PATH = os.path.join(WORKDIR, 'manifest.yaml')
with open(MANIFEST_PATH, 'w', encoding='utf-8') as manifest_file:
    manifest_file.write(MANIFEST)


def _plugin_path(so_name):
    prefix = get_package_prefix('ros2_medkit_gateway')
    return os.path.join(prefix, 'lib', 'ros2_medkit_gateway', so_name)


def _error_code(response):
    """Return the error_code of an error body, or None for a body without one."""
    try:
        return response.json().get('error_code')
    except ValueError:
        return None


def generate_test_description():
    return create_test_launch(
        demo_nodes=['temp_sensor'],
        fault_manager=True,
        fault_manager_params={'confirmation_threshold': -2},
        gateway_params={
            'discovery.mode': 'hybrid',
            'discovery.manifest_path': MANIFEST_PATH,
            'discovery.manifest_strict_validation': False,
            'bulk_data.storage_dir': os.path.join(WORKDIR, 'bulk'),
            'bulk_data.categories': ['calibration'],
            'scripts.scripts_dir': os.path.join(WORKDIR, 'scripts'),
            # A write of a Component's logs, and of an App's bulk data, needs a
            # lock: the Component and the App share both, so a lock on either
            # meets it.
            'locking.defaults.components.lock_required_scopes': ['logs'],
            'locking.defaults.apps.lock_required_scopes': ['bulk-data'],
            # A trigger stream the test has closed holds its SSE slot until the
            # gateway's next write to it, and one case reads three streams.
            'sse.max_clients': 6,
            'server.http_thread_pool_size': 16,
            'plugins': ['test_data_provider'],
            'plugins.test_data_provider.path': _plugin_path('libtest_data_provider_plugin.so'),
            'plugins.test_data_provider.app_id': UNIT,
            'plugins.test_data_provider.app_component_id': UNIT,
            'plugins.test_data_provider.record_fault_changes': True,
        },
    )


class TestSharedEntityId(GatewayTestCase):
    """One id, an App and a Component."""

    MIN_EXPECTED_APPS = 2
    REQUIRED_APPS = {SHARED, UNIT}
    REQUIRED_AREAS = {'cell'}

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        comps = [c['id'] for c in
                 requests.get(f'{cls.BASE_URL}/components', timeout=5).json().get('items', [])]
        assert SHARED in comps and PLC in comps, f'manifest components missing: {comps}'
        rclpy.init()
        cls._node = Node('shared_entity_id_fault_reporter')
        cls._report = cls._node.create_client(ReportFault, '/fault_manager/report_fault')
        assert cls._report.wait_for_service(timeout_sec=15.0), 'report_fault not available'
        cls._prime_trigger_faults()

    @classmethod
    def _prime_trigger_faults(cls):
        """Block until a reported fault demonstrably reaches a trigger.

        /fault_manager/events is reliable but volatile: an event published
        before the gateway's subscription has matched the fault manager's
        publisher is lost, and under sanitizer load that match can come after
        the first report. A sacrificial fault is reported again until a trigger
        stream carries it.
        """
        r = requests.post(f'{cls.BASE_URL}/components/{PLC}/triggers', json={
            'resource': f'{API_BASE_PATH}/components/{PLC}/faults',
            'trigger_condition': {'condition_type': 'OnChange'},
            'multishot': True,
            'lifetime': 300,
        }, timeout=5)
        assert r.status_code == 201, f'priming trigger: {r.text}'
        trig = r.json()
        url = f'{cls.BASE_URL}{trig["event_source"].removeprefix(API_BASE_PATH)}'
        primed = threading.Event()

        def read():
            try:
                with requests.get(url, stream=True, timeout=FAULT_TIMEOUT) as resp:
                    for line in resp.iter_lines(decode_unicode=True):
                        if line and line.startswith('data: ') and 'TRIGGER_FEED_PRIME' in line:
                            primed.set()
                            return
            except requests.exceptions.RequestException:
                pass

        threading.Thread(target=read, daemon=True).start()
        deadline = time.monotonic() + FAULT_TIMEOUT
        while not primed.is_set() and time.monotonic() < deadline:
            req = ReportFault.Request()
            req.fault_code = 'TRIGGER_FEED_PRIME'
            req.event_type = ReportFault.Request.EVENT_FAILED
            req.severity = Fault.SEVERITY_ERROR
            req.source_id = PLC
            future = cls._report.call_async(req)
            rclpy.spin_until_future_complete(cls._node, future, timeout_sec=10.0)
            primed.wait(timeout=1.0)
        # Ends the stream and frees its SSE slot.
        requests.delete(f'{cls.BASE_URL}/components/{PLC}/triggers/{trig["id"]}', timeout=5)
        assert primed.is_set(), (
            f'no fault reached a trigger within {FAULT_TIMEOUT}s: fault events never went live')

    @classmethod
    def tearDownClass(cls):
        cls._node.destroy_node()
        rclpy.shutdown()
        shutil.rmtree(WORKDIR, ignore_errors=True)

    # -- helpers --------------------------------------------------------

    def _report_fault(self, source_id, code, times=4):
        for _ in range(times):
            req = ReportFault.Request()
            req.fault_code = code
            req.event_type = ReportFault.Request.EVENT_FAILED
            req.severity = Fault.SEVERITY_ERROR
            req.source_id = source_id
            future = self._report.call_async(req)
            rclpy.spin_until_future_complete(self._node, future, timeout_sec=10.0)
            self.assertTrue(future.done(), f'report_fault {code} under {source_id}: no answer')
            self.assertTrue(
                future.result().accepted, f'report_fault {code} under {source_id}: refused')

    def _fault_trigger(self, collection, entity_id, condition_type='OnChange'):
        body = {
            'resource': f'{API_BASE_PATH}/{collection}/{entity_id}/faults',
            'trigger_condition': {'condition_type': condition_type},
            'multishot': True,
            'lifetime': 300,
        }
        r = requests.post(
            f'{self.BASE_URL}/{collection}/{entity_id}/triggers', json=body, timeout=5)
        self.assertEqual(r.status_code, 201, f'trigger on {collection}/{entity_id}: {r.text}')
        trig = r.json()
        self.addCleanup(
            requests.delete,
            f'{self.BASE_URL}/{collection}/{entity_id}/triggers/{trig["id"]}', timeout=5)
        return trig

    def _frames(self, trig, stop_on_code, deadline_s=40.0):
        """Return the data frames of a trigger stream up to `stop_on_code`, and why the read ended.

        The read ends with 'code' when a frame carries `stop_on_code`, and with
        'keepalive' when the stream found nothing pending for 15 s.
        """
        url = f'{self.BASE_URL}{trig["event_source"].removeprefix(API_BASE_PATH)}'
        frames = []
        ended_by = 'deadline'
        done = threading.Event()

        def read():
            nonlocal ended_by
            try:
                with requests.get(url, stream=True, timeout=deadline_s) as resp:
                    if resp.status_code != 200:
                        ended_by = f'status {resp.status_code}: {resp.text}'
                        return
                    for line in resp.iter_lines(decode_unicode=True):
                        if not line:
                            continue
                        if line.startswith(':'):
                            ended_by = 'keepalive'
                            break
                        if line.startswith('data: '):
                            frames.append(line[6:])
                            if stop_on_code in line:
                                ended_by = 'code'
                                break
                    else:
                        ended_by = 'end of stream'
            except requests.exceptions.RequestException as exc:
                ended_by = f'error: {exc}'
            finally:
                done.set()

        threading.Thread(target=read, daemon=True).start()
        done.wait(timeout=deadline_s + 5)
        return frames, ended_by

    def _lock(self, collection, entity_id, client, scopes):
        r = requests.post(
            f'{self.BASE_URL}/{collection}/{entity_id}/locks',
            json={'lock_expiration': 300, 'scopes': scopes},
            headers={'X-Client-Id': client}, timeout=5)
        self.assertEqual(r.status_code, 201, f'lock {collection}/{entity_id}: {r.text}')
        lock_id = r.json()['id']
        self.addCleanup(
            requests.delete, f'{self.BASE_URL}/{collection}/{entity_id}/locks/{lock_id}',
            headers={'X-Client-Id': client}, timeout=5)
        return lock_id

    # -- fault triggers -------------------------------------------------

    def test_fault_under_component_id_fires_component_trigger(self):
        """A fault reported under a Component's own id fires that Component's trigger."""
        comp_trig = self._fault_trigger('components', PLC)

        self._report_fault(PLC, 'PLC_JAM')
        self.wait_for_fault(f'/components/{PLC}', 'PLC_JAM')

        comp_frames, comp_end = self._frames(comp_trig, 'PLC_JAM')
        self.assertEqual(
            comp_end, 'code',
            f'trigger on /components/{PLC}/faults did not fire for a fault reported under {PLC} '
            f'(frames {comp_frames})')

    def test_fault_under_shared_id_fires_every_holder_trigger(self):
        """A fault under the shared id fires the App's and the Component's triggers, no other."""
        comp_trig = self._fault_trigger('components', SHARED)
        app_trig = self._fault_trigger('apps', SHARED)
        plc_trig = self._fault_trigger('components', PLC)

        # The external Component serves this child source. The App with
        # the same id reports under its own ROS path.
        self._report_fault(f'{SHARED}/sub', 'COMPONENT_CHILD')
        self.wait_for_fault(f'/components/{SHARED}', 'COMPONENT_CHILD')
        self._report_fault(SHARED, 'SHARED_ID_FAULT')
        self.wait_for_fault(f'/components/{SHARED}', 'SHARED_ID_FAULT')
        # A later fault on each stream marks the end of what the shared-id fault could have fired.
        self._report_fault(NODE_FQN, 'NODE_FAULT_B')
        self._report_fault(PLC, 'PLC_MARKER')

        comp_frames, comp_end = self._frames(comp_trig, 'SHARED_ID_FAULT')
        self.assertEqual(
            comp_end, 'code',
            f'trigger on /components/{SHARED}/faults did not fire (frames {comp_frames})')

        self.assertTrue(any('COMPONENT_CHILD' in f for f in comp_frames), comp_frames)
        app_frames, app_end = self._frames(app_trig, 'NODE_FAULT_B')
        self.assertFalse(any('COMPONENT_CHILD' in f for f in app_frames), app_frames)
        self.assertEqual(app_end, 'code', 'the App trigger never got the node fault')
        self.assertTrue(
            any('SHARED_ID_FAULT' in f for f in app_frames),
            f'trigger on /apps/{SHARED}/faults did not fire for a fault under its id '
            f'(frames {app_frames})')

        plc_frames, plc_end = self._frames(plc_trig, 'PLC_MARKER')
        self.assertEqual(
            plc_end, 'code', f'the trigger on /components/{PLC}/faults never got its own fault')
        self.assertFalse(
            any('SHARED_ID_FAULT' in f for f in plc_frames),
            f'the trigger on /components/{PLC}/faults fired for a fault under {SHARED}: '
            f'{plc_frames}')

    def test_fault_under_app_and_its_component_id_fires_each_trigger_once(self):
        """A fault under the id of an App and the Component it sits on fires each trigger once."""
        app = self.get_json(f'/apps/{UNIT}')
        located_on = app.get('is-located-on') or app.get('_links', {}).get('is-located-on', '')
        self.assertTrue(located_on.endswith(f'/components/{UNIT}'),
                        f'the App {UNIT} does not sit on the Component {UNIT}: {app}')
        comp_trig = self._fault_trigger('components', UNIT, EVERY_CHANGE)
        app_trig = self._fault_trigger('apps', UNIT, EVERY_CHANGE)

        self._report_fault(UNIT, 'UNIT_FAULT')
        self.wait_for_fault('', 'UNIT_FAULT')
        # A later fault on both streams marks the end of the first one's events.
        self._report_fault(UNIT, 'UNIT_MARKER')

        app_frames, app_end = self._frames(app_trig, 'UNIT_MARKER')
        comp_frames, comp_end = self._frames(comp_trig, 'UNIT_MARKER')
        self.assertEqual(app_end, 'code', f'the App trigger never got the marker: {app_frames}')
        self.assertEqual(
            comp_end, 'code', f'the Component trigger never got the marker: {comp_frames}')
        app_events = [f for f in app_frames if 'UNIT_FAULT' in f]
        comp_events = [f for f in comp_frames if 'UNIT_FAULT' in f]
        self.assertGreaterEqual(
            len(app_events), 1, f'the App trigger got no fault event: {app_frames}')
        self.assertEqual(
            len(comp_events), len(app_events),
            f'the Component trigger got {len(comp_events)} frames for the {len(app_events)} '
            f'fault events the App trigger got: {comp_events}')

    def test_plugin_filters_get_a_fault_by_the_types_that_hold_its_id(self):
        """A plugin filter gets each fault once: untyped, or of a type holding the fault's id."""
        self.poll_endpoint_until(FAULT_CHANGES, lambda d: d.get('subscribed'), timeout=30.0)

        self._report_fault(SHARED, 'PLUGIN_SHARED_FAULT')
        self._report_fault(UNHELD, 'PLUGIN_UNHELD_FAULT')
        # An external App's source is its bare id, which a Component shares here.
        self._report_fault(UNIT, 'PLUGIN_UNIT_FAULT')
        self._report_fault(f'{SHARED}/sub', 'PLUGIN_COMPONENT_CHILD')
        # The changes reach the filters in report order: a later fault under the
        # Component-only id ends what the earlier faults could have sent.
        self._report_fault(PLC, 'PLUGIN_MARKER')
        # The plugin records each filter's call on its own, so a read can fall
        # between the filters of one change: wait until every change that
        # reached one filter reached all filters that get it.
        last = {}

        def settled(d):
            last['changes'] = d['changes']

            def count(name, code):
                return sum(c['code'] == code for c in d['changes'][name])

            untyped_marker = count('untyped', 'PLUGIN_MARKER')
            if untyped_marker == 0 or count('component', 'PLUGIN_MARKER') != untyped_marker:
                return None
            even = all(
                len({count(name, code) for name in ('untyped', 'app', 'component')}) == 1
                for code in ('PLUGIN_SHARED_FAULT', 'PLUGIN_UNIT_FAULT'))
            return d['changes'] if even else None

        try:
            changes = self.poll_endpoint_until(FAULT_CHANGES, settled, timeout=30.0)
        except AssertionError:
            # Never settled: check the last read, so the failure shows it.
            if 'changes' not in last:
                raise
            changes = last['changes']

        def got(code):
            return {name: [(c['entity_type'], tuple(c['entity_types'])) for c in items
                           if c['code'] == code]
                    for name, items in changes.items()}

        # Two entities hold the shared id: the filter without a type gets one
        # change of no type that lists both, each holder's filter one of its type.
        shared = got('PLUGIN_SHARED_FAULT')
        events = len(shared['app'])
        self.assertGreaterEqual(events, 1, f'the App filter got no change: {changes}')
        self.assertEqual(shared, {
            'untyped': [('Unknown', ('Component', 'App'))] * events,
            'app': [('App', ('Component', 'App'))] * events,
            'component': [('Component', ('Component', 'App'))] * events,
            'function': [],
        }, f'the fault under {SHARED!r}, held by a Component and an App')

        # The external App plc_unit and the Component plc_unit hold one id: the App's
        # source resolves to the App, and the Component's filter still gets the change.
        unit = got('PLUGIN_UNIT_FAULT')
        unit_events = len(unit['app'])
        self.assertGreaterEqual(unit_events, 1, f'the App filter got no change: {changes}')
        self.assertEqual(unit, {
            'untyped': [('Unknown', ('Component', 'App'))] * unit_events,
            'app': [('App', ('Component', 'App'))] * unit_events,
            'component': [('Component', ('Component', 'App'))] * unit_events,
            'function': [],
        }, f'the fault under {UNIT!r}, held by a Component and an external App')

        # A child of the external Component is not a bare id shared with
        # the runtime App. Only the Component filter gets the typed change.
        child = got('PLUGIN_COMPONENT_CHILD')
        child_events = len(child['untyped'])
        self.assertGreaterEqual(child_events, 1, changes)
        self.assertEqual(child, {
            'untyped': [('Component', ())] * child_events,
            'app': [],
            'component': [('Component', ())] * child_events,
            'function': [],
        })
        self.assertEqual({c['entity_id'] for c in changes['component']
                          if c['code'] == 'PLUGIN_COMPONENT_CHILD'}, {SHARED})

        # One entity holds the marker's id: a change of its type, listing none.
        marker = got('PLUGIN_MARKER')
        self.assertGreaterEqual(
            len(marker['untyped']), 1, f'the untyped filter got no marker change: {changes}')
        self.assertEqual(marker, {
            'untyped': [('Component', ())] * len(marker['untyped']),
            'app': [],
            'component': [('Component', ())] * len(marker['untyped']),
            'function': [],
        }, f'the fault under {PLC!r}, held by one Component')

        # No entity holds the id: a change of no type listing none, which only
        # the filter without a type gets.
        unheld = got('PLUGIN_UNHELD_FAULT')
        self.assertGreaterEqual(
            len(unheld['untyped']), 1, f'the untyped filter got no unheld-id change: {changes}')
        self.assertEqual(unheld, {
            'untyped': [('Unknown', ())] * len(unheld['untyped']),
            'app': [],
            'component': [],
            'function': [],
        }, f'the fault under {UNHELD!r}, which no entity holds')

    # -- id-keyed stores --------------------------------------------------

    def test_app_logs_lock_guards_component_log_configuration(self):
        """A logs lock on the App blocks the Component's log configuration, which it shares."""
        before = self.get_json(f'/apps/{SHARED}/logs/configuration')
        self._lock('apps', SHARED, 'client-a', ['logs'])
        # client-b's own lock meets the Component's lock requirement, so only
        # client-a's lock can refuse its writes.
        self._lock('components', SHARED, 'client-b', ['logs'])
        own = requests.put(
            f'{self.BASE_URL}/apps/{SHARED}/logs/configuration',
            json={'severity_filter': 'fatal'}, headers={'X-Client-Id': 'client-b'}, timeout=5)
        via_comp = requests.put(
            f'{self.BASE_URL}/components/{SHARED}/logs/configuration',
            json={'severity_filter': 'error', 'max_entries': 7},
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        after = self.get_json(f'/apps/{SHARED}/logs/configuration')

        self.assertEqual(
            (own.status_code, _error_code(own)), (409, 'lock-broken'),
            f'PUT /apps/{SHARED}/logs/configuration by client-b: {own.text}')
        self.assertEqual(
            (via_comp.status_code, _error_code(via_comp)), (409, 'lock-broken'),
            f'PUT /components/{SHARED}/logs/configuration by client-b: {via_comp.text}')
        self.assertEqual(
            after, before,
            f'PUT /components/{SHARED}/logs/configuration by client-b changed the configuration '
            f'client-a holds a logs lock on')

    def test_logs_lock_on_app_meets_component_lock_requirement(self):
        """A logs lock on the App meets the Component's logs lock requirement."""
        self._lock('apps', SHARED, 'client-r', ['logs'])
        writes = {
            route: requests.put(
                f'{self.BASE_URL}/{route}/{SHARED}/logs/configuration',
                json={'severity_filter': 'warning'}, headers={'X-Client-Id': 'client-r'},
                timeout=5)
            for route in ('apps', 'components')
        }
        unlocked = requests.put(
            f'{self.BASE_URL}/apps/{SHARED}/logs/configuration',
            json={'severity_filter': 'fatal'}, headers={'X-Client-Id': 'client-x'}, timeout=5)

        for route, r in writes.items():
            self.assertEqual(
                r.status_code, 204,
                f'PUT /{route}/{SHARED}/logs/configuration by client-r, which holds the logs lock '
                f'on /apps/{SHARED}: {r.text}')
        self.assertEqual(
            unlocked.status_code, 409,
            f'PUT /apps/{SHARED}/logs/configuration by client-x, which holds no lock: '
            f'{unlocked.text}')

    def test_component_bulk_data_lock_guards_app_route(self):
        """A bulk-data lock on the Component blocks a DELETE of its file through the App."""
        self._lock('components', SHARED, 'client-a', ['bulk-data'])
        up = requests.post(
            f'{self.BASE_URL}/components/{SHARED}/bulk-data/calibration',
            files={'file': ('cal.bin', b'\x01\x02\x03', 'application/octet-stream')},
            headers={'X-Client-Id': 'client-a'}, timeout=5)
        self.assertEqual(up.status_code, 201, up.text)
        item = up.json()['id']
        app_list = [i['id'] for i in
                    self.get_json(f'/apps/{SHARED}/bulk-data/calibration').get('items', [])]
        # client-b's own lock meets the App's lock requirement, so only
        # client-a's lock can refuse its writes.
        self._lock('apps', SHARED, 'client-b', ['bulk-data'])
        own = requests.delete(
            f'{self.BASE_URL}/components/{SHARED}/bulk-data/calibration/{item}',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        via_app = requests.delete(
            f'{self.BASE_URL}/apps/{SHARED}/bulk-data/calibration/{item}',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        comp_list = [i['id'] for i in
                     self.get_json(f'/components/{SHARED}/bulk-data/calibration').get('items', [])]

        self.assertIn(item, app_list, "the Component's upload is not listed on the App")
        self.assertEqual(
            (own.status_code, _error_code(own)), (409, 'lock-broken'),
            f'DELETE /components/{SHARED}/bulk-data/calibration/{item} by client-b: {own.text}')
        self.assertEqual(
            (via_app.status_code, _error_code(via_app)), (409, 'lock-broken'),
            f'DELETE /apps/{SHARED}/bulk-data/calibration/{item} by client-b: {via_app.text}')
        self.assertIn(
            item, comp_list,
            f'DELETE through /apps/{SHARED} removed the file client-a uploaded under its lock')

    def test_bulk_data_lock_on_component_meets_app_lock_requirement(self):
        """A bulk-data lock on the Component meets the App's bulk-data lock requirement."""
        self._lock('components', SHARED, 'client-r', ['bulk-data'])
        uploads = {}
        for route in ('components', 'apps'):
            r = requests.post(
                f'{self.BASE_URL}/{route}/{SHARED}/bulk-data/calibration',
                files={'file': (f'{route}.bin', b'\x04\x05', 'application/octet-stream')},
                headers={'X-Client-Id': 'client-r'}, timeout=5)
            uploads[route] = r
            if r.status_code == 201:
                self.addCleanup(
                    requests.delete,
                    f'{self.BASE_URL}/{route}/{SHARED}/bulk-data/calibration/{r.json()["id"]}',
                    headers={'X-Client-Id': 'client-r'}, timeout=5)
        unlocked = requests.post(
            f'{self.BASE_URL}/components/{SHARED}/bulk-data/calibration',
            files={'file': ('x.bin', b'\x06', 'application/octet-stream')},
            headers={'X-Client-Id': 'client-x'}, timeout=5)

        for route, r in uploads.items():
            self.assertEqual(
                r.status_code, 201,
                f'POST /{route}/{SHARED}/bulk-data/calibration by client-r, which holds the '
                f'bulk-data lock on /components/{SHARED}: {r.text}')
        self.assertEqual(
            unlocked.status_code, 409,
            f'POST /components/{SHARED}/bulk-data/calibration by client-x, which holds no lock: '
            f'{unlocked.text}')

    def test_app_lock_requirement_leaves_a_component_only_id_free(self):
        """The Apps' bulk-data lock requirement does not reach a Component no App shares."""
        apps = [a['id'] for a in self.get_json('/apps').get('items', [])]
        self.assertNotIn(PLC, apps, f'an App holds the id {PLC}')
        up = requests.post(
            f'{self.BASE_URL}/components/{PLC}/bulk-data/calibration',
            files={'file': ('cal.bin', b'\x05', 'application/octet-stream')},
            headers={'X-Client-Id': 'client-x'}, timeout=5)
        self.assertEqual(
            up.status_code, 201,
            f'POST /components/{PLC}/bulk-data/calibration by client-x, which holds no lock: '
            f'{up.text}')
        self.addCleanup(
            requests.delete,
            f'{self.BASE_URL}/components/{PLC}/bulk-data/calibration/{up.json()["id"]}',
            headers={'X-Client-Id': 'client-x'}, timeout=5)

    def test_component_faults_lock_guards_clear_through_app_on_it(self):
        """A faults lock on the Component blocks a clear through the App on it."""
        self._report_fault(UNIT, 'UNIT_COMP_LOCKED_FAULT')
        self.wait_for_fault(f'/components/{UNIT}', 'UNIT_COMP_LOCKED_FAULT')
        self._lock('components', UNIT, 'client-a', ['faults'])
        via_app = requests.delete(
            f'{self.BASE_URL}/apps/{UNIT}/faults/UNIT_COMP_LOCKED_FAULT',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        self.assertEqual(
            (via_app.status_code, _error_code(via_app)), (409, 'lock-broken'),
            f'DELETE /apps/{UNIT}/faults by client-b: {via_app.status_code} {via_app.text}')

    def test_app_faults_lock_guards_clear_through_its_component(self):
        """A faults lock on the App blocks a clear of its fault through the Component it is on."""
        self._report_fault(UNIT, 'UNIT_APP_LOCKED_FAULT')
        self.wait_for_fault(f'/components/{UNIT}', 'UNIT_APP_LOCKED_FAULT')
        self._lock('apps', UNIT, 'client-a', ['faults'])
        via_comp = requests.delete(
            f'{self.BASE_URL}/components/{UNIT}/faults/UNIT_APP_LOCKED_FAULT',
            headers={'X-Client-Id': 'client-b'}, timeout=5)
        self.assertEqual(
            (via_comp.status_code, _error_code(via_comp)), (409, 'lock-broken'),
            f'DELETE /components/{UNIT}/faults by client-b: {via_comp.status_code} '
            f'{via_comp.text}')

    def test_component_script_is_listed_on_app(self):
        """A script uploaded to the Component is listed on the App: scripts are stored by id."""
        up = requests.post(
            f'{self.BASE_URL}/components/{SHARED}/scripts',
            files={'file': ('probe.py', b'print(1)\n', 'application/octet-stream')},
            timeout=5)
        self.assertEqual(up.status_code, 201, f'upload: {up.text}')
        script_id = up.json()['id']
        self.addCleanup(
            requests.delete, f'{self.BASE_URL}/components/{SHARED}/scripts/{script_id}', timeout=5)
        listed = [s['id'] for s in self.get_json(f'/apps/{SHARED}/scripts').get('items', [])]
        self.assertIn(script_id, listed,
                      f'a script uploaded to /components/{SHARED} is not listed on /apps/{SHARED}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(
                info.returncode, ALLOWED_EXIT_CODES,
                f'{info.process_name} exited with code {info.returncode}')
