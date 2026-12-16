#!/usr/bin/env python3
# Copyright 2026 ahmedsleem109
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

"""A fault stream client resuming across a real gateway restart.

The gateway process is killed and started again while the fault manager
keeps running. A fault confirmed during the downtime never reaches the
restarted gateway's buffer, so a client that reconnects with the
Last-Event-ID it had must be told its view is stale: the first frame is
``stream_reset`` (``id_unknown``), the events since the restart follow, and
GET /faults has the fault the stream never carried. Before the fix ids
restarted at 1, so the old id was taken as a valid cursor and the client
was silently left behind.
"""

import ctypes
import json
import os
import signal
import subprocess
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.node import Node
import requests
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

from ros2_medkit_test_utils.constants import (
    ALLOWED_EXIT_CODES, API_BASE_PATH, FAULT_TIMEOUT, get_test_port,
)
from ros2_medkit_test_utils.coverage import get_coverage_env
from ros2_medkit_test_utils.launch_helpers import create_fault_manager_node


PORT = get_test_port(0)
BASE_URL = f'http://localhost:{PORT}{API_BASE_PATH}'
BEFORE_CODE = 'SSE_RESTART_BEFORE'
DOWNTIME_CODE = 'SSE_RESTART_DURING_DOWNTIME'
AFTER_CODE = 'SSE_RESTART_AFTER'
QUIET_DOWNTIME_CODE = 'SSE_RESTART_QUIET_DOWNTIME'
SOURCE_ID = '/sse_restart/reporter'
# prctl option: the kernel sends the child this signal when the test process dies.
PR_SET_PDEATHSIG = 1


def generate_test_description():
    # The test starts and kills its own gateways; the fault manager outlives them.
    return LaunchDescription([
        create_fault_manager_node(
            rosbag_enabled=False,
            extra_params={'confirmation_threshold': -1},
        ),
        launch_testing.actions.ReadyToTest(),
    ]), {}


def _die_with_parent():
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGKILL)


class _Gateway:
    """A gateway_node process on PORT, killed outright to model a crash."""

    def __init__(self):
        env = os.environ.copy()
        env.update(get_coverage_env())
        binary = os.path.join(get_package_prefix('ros2_medkit_gateway'), 'lib',
                              'ros2_medkit_gateway', 'gateway_node')
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        self.log = tempfile.TemporaryFile(mode='w+')
        self.proc = subprocess.Popen(
            [binary, '--ros-args', '-p', f'server.port:={PORT}',
             '-p', 'refresh_interval_ms:=1000'],
            stdout=self.log, stderr=subprocess.STDOUT, env=env,
            preexec_fn=_die_with_parent)

    def output(self):
        self.log.flush()
        self.log.seek(0)
        return self.log.read()

    def wait_healthy(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and self.proc.poll() is None:
            try:
                if requests.get(f'{BASE_URL}/health', timeout=2).status_code == 200:
                    return True
            except requests.RequestException:
                pass
            time.sleep(0.2)
        return False

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait(timeout=30)


class _Stream:
    """An open /faults/stream connection whose frames are collected on a thread."""

    def __init__(self, last_event_id=None):
        headers = {'Last-Event-ID': last_event_id} if last_event_id else {}
        self.response = requests.get(f'{BASE_URL}/faults/stream', headers=headers,
                                     stream=True, timeout=(5, 60))
        self.frames = []
        self._stop = threading.Event()
        self._pump = threading.Thread(target=self._read, daemon=True)
        self._pump.start()

    def _read(self):
        current = {}
        try:
            for line in self.response.iter_lines(decode_unicode=True):
                if self._stop.is_set():
                    break
                if line is None or line.startswith(':'):
                    continue
                if line == '':
                    if current:
                        self.frames.append(current)
                        current = {}
                    continue
                key, _, value = line.partition(':')
                current[key.strip()] = value.strip()
        except Exception:  # noqa: BLE001 - socket closed by close() or a killed gateway
            pass

    def find(self, fault_code):
        for frame in list(self.frames):
            if 'data' not in frame:
                continue
            if json.loads(frame['data'])['fault'].get('fault_code') == fault_code:
                return frame
        return None

    def close(self):
        self._stop.set()
        self.response.close()
        self._pump.join(timeout=5)


class TestSseFaultStreamRestart(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.reporter = Node('sse_restart_reporter')
        cls.report_client = cls.reporter.create_client(ReportFault, '/fault_manager/report_fault')
        assert cls.report_client.wait_for_service(timeout_sec=15.0), \
            'report_fault service not available'

    @classmethod
    def tearDownClass(cls):
        cls.reporter.destroy_node()
        rclpy.shutdown()

    def _report(self, fault_code):
        req = ReportFault.Request()
        req.fault_code = fault_code
        req.event_type = ReportFault.Request.EVENT_FAILED
        req.severity = Fault.SEVERITY_ERROR
        req.description = 'SSE restart test fault'
        req.source_id = SOURCE_ID
        future = self.report_client.call_async(req)
        rclpy.spin_until_future_complete(self.reporter, future, timeout_sec=5.0)
        self.assertTrue(future.done(), 'report_fault call timed out')
        self.assertTrue(future.result().accepted)

    def _report_until_streamed(self, stream, fault_code):
        """Report until the fault's frame arrives; return that frame.

        The events topic is volatile, so a report sent before a fresh
        gateway's subscription has matched is lost; a repeat FAILED on a
        confirmed fault still publishes an event.
        """
        deadline = time.monotonic() + FAULT_TIMEOUT
        while time.monotonic() < deadline:
            self._report(fault_code)
            settle = time.monotonic() + 1.0
            while time.monotonic() < settle:
                frame = stream.find(fault_code)
                if frame is not None:
                    return frame
                time.sleep(0.1)
        self.fail(f'no frame for {fault_code} within {FAULT_TIMEOUT}s: {stream.frames}')

    def test_reconnect_after_restart_gets_stream_reset_then_new_events(self):
        first = _Gateway()
        try:
            self.assertTrue(first.wait_healthy(FAULT_TIMEOUT * 2), 'first gateway never healthy')
            stream = _Stream()
            try:
                old_id = self._report_until_streamed(stream, BEFORE_CODE)['id']
            finally:
                stream.close()
        finally:
            first.kill()

        # Confirmed while no gateway runs: no stream will ever carry it.
        self._report(DOWNTIME_CODE)

        second = _Gateway()
        try:
            self.assertTrue(second.wait_healthy(FAULT_TIMEOUT * 2),
                            'restarted gateway never healthy')
            # A fresh connection proves the restarted pipeline is live and puts
            # an event in the new run's buffer.
            primer = _Stream()
            try:
                self._report_until_streamed(primer, AFTER_CODE)
            finally:
                primer.close()

            resumed = _Stream(last_event_id=old_id)
            try:
                deadline = time.monotonic() + FAULT_TIMEOUT
                while time.monotonic() < deadline and resumed.find(AFTER_CODE) is None:
                    time.sleep(0.1)
                frames = list(resumed.frames)
            finally:
                resumed.close()

            self.assertTrue(frames, 'the resumed stream sent nothing')
            self.assertEqual(frames[0].get('event'), 'stream_reset', frames)
            reset = json.loads(frames[0]['data'])
            self.assertEqual(reset['reason'], 'id_unknown', reset)
            self.assertIsNotNone(resumed.find(AFTER_CODE), frames)

            # What the reset tells the client to do recovers the downtime fault.
            faults = requests.get(f'{BASE_URL}/faults', timeout=10).json()['items']
            self.assertIn(DOWNTIME_CODE, [f['fault_code'] for f in faults])

            # The gateway says why it reset, once, for that reconnect.
            log = second.output()
            self.assertIn(f'cannot resume from Last-Event-ID {old_id}', log, log[-2000:])
        finally:
            second.kill()

    def test_quiet_client_reconnect_after_restart_gets_stream_reset(self):
        """A client that never got an event still has a cursor.

        It connects without Last-Event-ID and gets only the id-only block, the
        gateway restarts and a fault confirms while it is down. Reconnecting
        with the block's id gets the reset; without the block it would have
        reconnected with no header and replayed an empty buffer, unwarned.
        """
        first = _Gateway()
        try:
            self.assertTrue(first.wait_healthy(FAULT_TIMEOUT * 2),
                            'first gateway never healthy')
            stream = _Stream()
            try:
                deadline = time.monotonic() + FAULT_TIMEOUT
                while time.monotonic() < deadline and not stream.frames:
                    time.sleep(0.1)
                frames = list(stream.frames)
            finally:
                stream.close()
        finally:
            first.kill()

        self.assertTrue(frames, 'a stream without Last-Event-ID sent no id-only block')
        self.assertEqual(set(frames[0]), {'id'},
                         f'the opening block must hold only an id: {frames}')
        cursor = frames[0]['id']

        self._report(QUIET_DOWNTIME_CODE)

        second = _Gateway()
        try:
            self.assertTrue(second.wait_healthy(FAULT_TIMEOUT * 2),
                            'restarted gateway never healthy')
            resumed = _Stream(last_event_id=cursor)
            try:
                deadline = time.monotonic() + FAULT_TIMEOUT
                while time.monotonic() < deadline and not resumed.frames:
                    time.sleep(0.1)
                frames = list(resumed.frames)
            finally:
                resumed.close()

            self.assertTrue(frames, 'the reconnect sent nothing')
            self.assertEqual(frames[0].get('event'), 'stream_reset', frames)
            self.assertEqual(json.loads(frames[0]['data'])['reason'], 'id_unknown', frames)
            faults = requests.get(f'{BASE_URL}/faults', timeout=10).json()['items']
            self.assertIn(QUIET_DOWNTIME_CODE, [f['fault_code'] for f in faults])
        finally:
            second.kill()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with {info.returncode}')
