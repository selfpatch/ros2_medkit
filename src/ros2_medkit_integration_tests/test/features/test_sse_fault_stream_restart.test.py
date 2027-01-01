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

"""A fault stream client resuming across gateway and fault manager restarts.

The gateway process is killed and started again while the fault manager
keeps running. ``~/events_history`` is ``transient_local``, so faults confirmed during
the downtime reach the restarted gateway's buffer. A client that reconnects
with the Last-Event-ID it had still receives ``stream_reset`` (``id_unknown``)
because event ids start at a random point per gateway run, followed by the
buffered downtime and post-restart events, and GET /faults has the full state.
A live gateway also receives the first event published by a restarted fault
manager without losing it to volatile DDS discovery matching.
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
from ros2_medkit_test_utils.ros_graph import wait_until


PORT = get_test_port(0)
PORT_FM = get_test_port(1)
BASE_URL = f'http://localhost:{PORT}{API_BASE_PATH}'
FM_RESTART_NS = 'fm_restart_test'
FM_RESTART_BASE_URL = f'http://localhost:{PORT_FM}{API_BASE_PATH}'
# Unscaled budget for wait_until, which applies the sanitizer time scale itself.
WAIT_SEC = 30.0
BEFORE_CODE = 'SSE_RESTART_BEFORE'
DOWNTIME_CODE = 'SSE_RESTART_DURING_DOWNTIME'
AFTER_CODE = 'SSE_RESTART_AFTER'
QUIET_DOWNTIME_CODE = 'SSE_RESTART_QUIET_DOWNTIME'
BEFORE_FM_RESTART_CODE = 'SSE_FM_RESTART_BEFORE'
AFTER_FM_RESTART_CODE = 'SSE_FM_RESTART_AFTER'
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
    """A gateway_node process, killed outright to model a crash."""

    def __init__(self, port=PORT, fault_manager_namespace=None):
        self.base_url = f'http://localhost:{port}{API_BASE_PATH}'
        env = os.environ.copy()
        env.update(get_coverage_env())
        binary = os.path.join(get_package_prefix('ros2_medkit_gateway'), 'lib',
                              'ros2_medkit_gateway', 'gateway_node')
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        args = [binary, '--ros-args', '-p', f'server.port:={port}',
                '-p', 'refresh_interval_ms:=1000']
        if fault_manager_namespace:
            args.extend(['-p', f'fault_manager.namespace:={fault_manager_namespace}'])
        self.log = tempfile.TemporaryFile(mode='w+')
        self.proc = subprocess.Popen(
            args, stdout=self.log, stderr=subprocess.STDOUT, env=env,
            preexec_fn=_die_with_parent)

    def output(self):
        self.log.flush()
        self.log.seek(0)
        return self.log.read()

    def wait_healthy(self, timeout):
        """Wait for /health to answer 200; False if the process exits first or `timeout` passes."""
        def state():
            if self.proc.poll() is not None:
                return 'exited'
            try:
                if requests.get(f'{self.base_url}/health', timeout=2).status_code == 200:
                    return 'healthy'
            except requests.RequestException:
                pass
            return None
        return wait_until(state, timeout=timeout, interval=0.2) == 'healthy'

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait(timeout=30)


class _FaultManager:
    """An isolated fault_manager_node subprocess, killed outright to model a restart."""

    def __init__(self, namespace):
        env = os.environ.copy()
        env.update(get_coverage_env('ros2_medkit_fault_manager'))
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        binary = os.path.join(get_package_prefix('ros2_medkit_fault_manager'), 'lib',
                              'ros2_medkit_fault_manager', 'fault_manager_node')
        args = [
            binary, '--ros-args',
            '-r', f'__ns:=/{namespace}',
            '-r', '__node:=fault_manager',
            '-p', 'storage_type:=memory',
            '-p', 'snapshots.rosbag.enabled:=false',
            '-p', 'confirmation_threshold:=-1',
        ]
        self.log = tempfile.TemporaryFile(mode='w+')
        self.proc = subprocess.Popen(
            args, stdout=self.log, stderr=subprocess.STDOUT, env=env,
            preexec_fn=_die_with_parent)

    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.kill()

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
        self.proc.wait(timeout=30)


class _Stream:
    """An open /faults/stream connection whose frames are collected on a thread."""

    def __init__(self, last_event_id=None, base_url=BASE_URL):
        headers = {'Last-Event-ID': last_event_id} if last_event_id else {}
        self.response = requests.get(f'{base_url}/faults/stream', headers=headers,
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

    def _report(self, fault_code, client=None):
        target = client if client is not None else self.report_client
        req = ReportFault.Request()
        req.fault_code = fault_code
        req.event_type = ReportFault.Request.EVENT_FAILED
        req.severity = Fault.SEVERITY_ERROR
        req.description = 'SSE restart test fault'
        req.source_id = SOURCE_ID
        future = target.call_async(req)
        rclpy.spin_until_future_complete(self.reporter, future, timeout_sec=5.0)
        self.assertTrue(future.done(), 'report_fault call timed out')
        self.assertTrue(future.result().accepted)

    def _report_until_streamed(self, stream, fault_code):
        """Report until the fault's frame arrives; return that frame.

        Retries bound startup races between service discovery, DDS matching,
        and the HTTP stream; a repeat FAILED on a confirmed fault still
        publishes an event.
        """
        deadline = time.monotonic() + FAULT_TIMEOUT
        while time.monotonic() < deadline:
            self._report(fault_code)
            frame = wait_until(lambda: stream.find(fault_code), timeout=1.0)
            if frame is not None:
                return frame
        self.fail(f'no frame for {fault_code} within {FAULT_TIMEOUT}s: {stream.frames}')

    def test_reconnect_after_restart_gets_stream_reset_then_new_events(self):
        first = _Gateway()
        try:
            self.assertTrue(first.wait_healthy(WAIT_SEC * 2), 'first gateway never healthy')
            stream = _Stream()
            try:
                old_id = self._report_until_streamed(stream, BEFORE_CODE)['id']
            finally:
                stream.close()
        finally:
            first.kill()

        # Confirmed while no gateway runs: ~/events_history (transient_local) replays it
        # once the gateway restarts.
        self._report(DOWNTIME_CODE)

        second = _Gateway()
        try:
            self.assertTrue(second.wait_healthy(WAIT_SEC * 2),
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
                wait_until(
                    lambda: resumed.find(DOWNTIME_CODE) is not None
                    and resumed.find(AFTER_CODE) is not None,
                    timeout=WAIT_SEC)
                frames = list(resumed.frames)
            finally:
                resumed.close()

            self.assertTrue(frames, 'the resumed stream sent nothing')
            self.assertEqual(frames[0].get('event'), 'stream_reset', frames)
            reset = json.loads(frames[0]['data'])
            self.assertEqual(reset['reason'], 'id_unknown', reset)
            self.assertIsNotNone(resumed.find(DOWNTIME_CODE), frames)
            self.assertIsNotNone(resumed.find(AFTER_CODE), frames)

            # What the reset tells the client to do also has the downtime fault.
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
        with the block's id gets the reset followed by the replayed downtime
        event; without the block it would have reconnected with no header.
        """
        first = _Gateway()
        try:
            self.assertTrue(first.wait_healthy(WAIT_SEC * 2),
                            'first gateway never healthy')
            stream = _Stream()
            try:
                wait_until(lambda: stream.frames, timeout=WAIT_SEC)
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
            self.assertTrue(second.wait_healthy(WAIT_SEC * 2),
                            'restarted gateway never healthy')
            resumed = _Stream(last_event_id=cursor)
            try:
                wait_until(
                    lambda: resumed.find(QUIET_DOWNTIME_CODE) is not None,
                    timeout=WAIT_SEC)
                frames = list(resumed.frames)
            finally:
                resumed.close()

            self.assertTrue(frames, 'the reconnect sent nothing')
            self.assertEqual(frames[0].get('event'), 'stream_reset', frames)
            self.assertEqual(json.loads(frames[0]['data'])['reason'], 'id_unknown', frames)
            self.assertIsNotNone(resumed.find(QUIET_DOWNTIME_CODE), frames)
            faults = requests.get(f'{BASE_URL}/faults', timeout=10).json()['items']
            self.assertIn(QUIET_DOWNTIME_CODE, [f['fault_code'] for f in faults])
        finally:
            second.kill()

    def test_fault_manager_restart_delivers_early_events_to_live_stream(self):
        """A live gateway receives the first event from a restarted fault manager."""
        service_name = f'/{FM_RESTART_NS}/fault_manager/report_fault'
        fm1 = _FaultManager(FM_RESTART_NS)
        fm2 = None
        gw = None
        stream = None
        client1 = self.reporter.create_client(ReportFault, service_name)
        client2 = None
        try:
            self.assertTrue(client1.wait_for_service(timeout_sec=15.0),
                            f'{service_name} not available')
            gw = _Gateway(port=PORT_FM, fault_manager_namespace=FM_RESTART_NS)
            self.assertTrue(gw.wait_healthy(WAIT_SEC * 2), 'isolated gateway never healthy')

            stream = _Stream(base_url=FM_RESTART_BASE_URL)
            wait_until(lambda: stream.frames, timeout=WAIT_SEC)
            self.assertTrue(stream.frames, 'stream did not open with id-only block')

            self._report(BEFORE_FM_RESTART_CODE, client=client1)
            self.assertIsNotNone(
                wait_until(lambda: stream.find(BEFORE_FM_RESTART_CODE), timeout=WAIT_SEC),
                f'initial event missing before fault manager restart: {stream.frames}',
            )

            fm1.stop()
            fm1 = None
            self.assertTrue(
                wait_until(lambda: not client1.service_is_ready(), timeout=WAIT_SEC),
                f'{service_name} stayed ready after stopping first fault manager',
            )

            fm2 = _FaultManager(FM_RESTART_NS)
            client2 = self.reporter.create_client(ReportFault, service_name)
            self.assertTrue(client2.wait_for_service(timeout_sec=15.0),
                            f'{service_name} not available after restart')

            # Report once without retrying: transient_local must carry the
            # first event even if DDS matching finishes after publication.
            self._report(AFTER_FM_RESTART_CODE, client=client2)
            self.assertIsNotNone(
                wait_until(lambda: stream.find(AFTER_FM_RESTART_CODE), timeout=WAIT_SEC),
                f'early event lost after fault manager restart: {stream.frames}',
            )
        finally:
            if gw is not None:
                gw.kill()
            if stream is not None:
                stream.close()
            if client2 is not None:
                self.reporter.destroy_client(client2)
            self.reporter.destroy_client(client1)
            if fm2 is not None:
                fm2.kill()
            if fm1 is not None:
                fm1.kill()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        for info in proc_info:
            self.assertIn(info.returncode, ALLOWED_EXIT_CODES,
                          f'{info.process_name} exited with {info.returncode}')
