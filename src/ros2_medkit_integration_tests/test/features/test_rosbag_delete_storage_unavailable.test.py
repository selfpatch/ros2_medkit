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

"""DELETE of a recording whose storage path is unavailable.

A real gateway and two runs of a real fault manager on one SQLite file. The first run records
and clears a fault. The storage directory is renamed away before the second run, so the second
run starts with the storage path unavailable. The fault manager names the recording unavailable
then, and the gateway answers 503 and deletes nothing. Once the directory is back and a listing
finds it, the same DELETE answers 204.
"""

import ctypes
import os
import signal
import sqlite3
import subprocess
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
import launch_testing
import rclpy
from rclpy.node import Node
import requests
from ros2_medkit_msgs.srv import ClearFault, ReportFault

from ros2_medkit_test_utils.constants import ALLOWED_EXIT_CODES, get_time_scale
from ros2_medkit_test_utils.coverage import get_coverage_env
from ros2_medkit_test_utils.gateway_test_case import GatewayTestCase
from ros2_medkit_test_utils.launch_helpers import create_test_launch

APP = 'temp_sensor'
FQN = '/powertrain/engine/temp_sensor'
TOPIC = '/powertrain/engine/temperature'
CODE = 'DEL_UNMOUNTED'
SEVERITY_ERROR = 2

SCALE = get_time_scale()
WAIT_SEC = 60.0 * SCALE
SERVICE_SEC = 30.0 * SCALE
HTTP_SEC = 30.0 * SCALE

ROOT = tempfile.mkdtemp(prefix='rosbag_e2e_delete_unmounted_')
STORAGE = os.path.join(ROOT, 'bags')
UNMOUNTED = STORAGE + '.unmounted'
DB = os.path.join(ROOT, 'faults.db')

FM_PARAMS = {
    'storage_type': 'sqlite',
    'database_path': DB,
    'confirmation_threshold': -1,
    'snapshots.rosbag.enabled': True,
    'snapshots.rosbag.topics': TOPIC,
    'snapshots.rosbag.format': 'mcap',
    'snapshots.rosbag.storage_path': STORAGE,
    'snapshots.rosbag.duration_sec': 3.0,
    # The sensor publishes at 2 Hz: the window holds messages whatever the buffer had.
    'snapshots.rosbag.duration_after_sec': 1.0,
    'snapshots.rosbag.lazy_start': False,
    'snapshots.rosbag.auto_cleanup': False,
}
STARTED = 'FaultManager node started'
SUBSCRIBED = f"Subscribed to '{TOPIC}'"
UNAVAILABLE = f"Rosbag storage path '{STORAGE}' is unavailable"

# prctl option: the kernel sends the child this signal when the test process dies.
PR_SET_PDEATHSIG = 1


def generate_test_description():
    return create_test_launch(demo_nodes=[APP], fault_manager=False, lidar_faulty=False)


def _die_with_parent():
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGKILL)


def _poll(predicate, timeout=WAIT_SEC, interval=0.1):
    """Return True once `predicate()` is true, False at the deadline."""
    deadline = time.monotonic() + timeout
    waiter = threading.Event()
    while True:
        if predicate():
            return True
        if time.monotonic() >= deadline:
            return False
        waiter.wait(interval)


def _stored_recordings():
    """Return (fault_code, recording_id) of every stored rosbag row."""
    conn = sqlite3.connect(DB, timeout=30)
    try:
        return conn.execute(
            'SELECT fault_code, recording_id FROM rosbag_files ORDER BY id').fetchall()
    finally:
        conn.close()


class FaultManagerRun:
    """One fault_manager_node process on the shared database; its output goes to a file."""

    def __init__(self, log_path):
        self.log_path = log_path
        env = os.environ.copy()
        env.update(get_coverage_env('ros2_medkit_fault_manager'))
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        args = [os.path.join(get_package_prefix('ros2_medkit_fault_manager'), 'lib',
                             'ros2_medkit_fault_manager', 'fault_manager_node'), '--ros-args']
        for key, value in FM_PARAMS.items():
            text = ('true' if value else 'false') if isinstance(value, bool) else str(value)
            args += ['-p', f'{key}:={text}']
        self._log = open(log_path, 'w')
        self.proc = subprocess.Popen(args, stdout=self._log, stderr=subprocess.STDOUT, env=env,
                                     preexec_fn=_die_with_parent)

    def output(self):
        with open(self.log_path) as handle:
            return handle.read()

    def wait_text(self, text):
        return _poll(lambda: text in self.output())

    def stop(self):
        """SIGTERM the process and return its exit code."""
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
        try:
            return self.proc.wait(timeout=WAIT_SEC)
        finally:
            self._log.close()


class TestRosbagDeleteStorageUnavailable(GatewayTestCase):
    """A protected recording answers 503 over HTTP until a listing finds its directory again."""

    MIN_EXPECTED_APPS = 1
    REQUIRED_APPS = {APP}

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('_rosbag_delete_unmounted_driver')
        cls.report_client = cls.node.create_client(ReportFault, '/fault_manager/report_fault')
        cls.clear_client = cls.node.create_client(ClearFault, '/fault_manager/clear_fault')
        super().setUpClass()

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        super().tearDownClass()

    def _start(self, name):
        run = FaultManagerRun(os.path.join(ROOT, f'{name}.log'))
        self.addCleanup(lambda: run.proc.poll() is None and run.proc.kill())
        self.assertTrue(run.wait_text(STARTED), run.output()[-3000:])
        return run

    def _stop(self, run):
        self.assertEqual(run.stop(), 0, run.output()[-3000:])

    def _call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=SERVICE_SEC), client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SERVICE_SEC)
        self.assertIsNotNone(future.result(), f'{client.srv_name} did not answer')
        return future.result()

    def _listing(self):
        """Return the app's first complete listing (a 200)."""
        return self.poll_endpoint(f'/apps/{APP}/bulk-data/rosbags', timeout=WAIT_SEC)

    def _listed(self):
        return [item['id'] for item in self._listing().get('items', [])]

    def _delete(self, recording_id):
        return requests.delete(f'{self.BASE_URL}/apps/{APP}/bulk-data/rosbags/{recording_id}',
                               timeout=HTTP_SEC)

    def test_protected_recording_is_unavailable_until_a_listing_finds_it(self):
        """503 while the storage path is unavailable, the row kept; 204 once it is back.

        @verifies REQ_INTEROP_075
        """
        first = self._start('first')
        self.assertTrue(first.wait_text(SUBSCRIBED), first.output()[-3000:])
        report = ReportFault.Request()
        report.fault_code = CODE
        report.event_type = ReportFault.Request.EVENT_FAILED
        report.severity = SEVERITY_ERROR
        report.description = 'rosbag delete with the storage path unavailable'
        report.source_id = FQN
        self.assertTrue(self._call(self.report_client, report).accepted)
        recording_id = self.poll_endpoint_until(
            f'/apps/{APP}/bulk-data/rosbags',
            lambda listing: next((item['id'] for item in listing.get('items', [])
                                  if CODE in item.get('x-medkit', {}).get('fault_codes', [])),
                                 None),
            timeout=WAIT_SEC)
        clear = ClearFault.Request()
        clear.fault_code = CODE
        self.assertTrue(self._call(self.clear_client, clear).success)
        self._stop(first)
        rows = [(CODE, recording_id)]
        self.assertEqual(_stored_recordings(), rows)

        os.rename(STORAGE, UNMOUNTED)
        second = self._start('second')
        self.assertIn(UNAVAILABLE, second.output())
        listing = self._listing()
        self.assertNotIn(recording_id, [item['id'] for item in listing.get('items', [])])
        errors = listing.get('x-medkit', {}).get('errors', [])
        self.assertEqual([error['error']['parameters'] for error in errors],
                         [{'recording_id': recording_id}], listing)
        response = self._delete(recording_id)
        self.assertEqual(response.status_code, 503, response.text)
        self.assertNotEqual(response.json().get('vendor_code'), 'x-medkit-recording-not-found',
                            response.text)
        self.assertEqual(_stored_recordings(), rows)
        self.assertTrue(os.path.isdir(os.path.join(UNMOUNTED, recording_id)))

        os.rename(UNMOUNTED, STORAGE)
        self.assertIn(recording_id, self._listed())
        response = self._delete(recording_id)
        self.assertEqual(response.status_code, 204, response.text)
        self.assertNotIn(recording_id, self._listed())
        path = os.path.join(STORAGE, recording_id)
        self.assertTrue(_poll(lambda: not os.path.exists(path) and not _stored_recordings()),
                        f'{path} or its pending row still exists')
        self._stop(second)


@launch_testing.post_shutdown_test()
class TestRosbagDeleteStorageUnavailableShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        """Check that the launched processes exited cleanly."""
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=ALLOWED_EXIT_CODES)
