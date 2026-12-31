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
The capture queue by retention priority, against a real fault_manager_node on PostgreSQL.

A TCP proxy owned by the test sits between the fault manager and the server and keeps the client
bytes of one report. One capture worker: a blocker capture holds it, as in
test_capture_queue_priority. ROS2_MEDKIT_TEST_PG_CONN names the server, as
`postgresql://user:password@host:port/database`. Each run creates its own database on it.
"""

import os
import pathlib
import re
import socket
import sys
import threading
import urllib.parse
import uuid

from launch import LaunchDescription
import launch_testing
import launch_testing.actions
import launch_testing.util
import psycopg2
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from rosbag_fm_harness import (  # noqa: E402
    EVENT_TIMEOUT_SEC, poll, RetentionCase, rules, SEVERITY_ERROR, SEVERITY_INFO,
)
from std_msgs.msg import UInt8MultiArray  # noqa: E402
import yaml  # noqa: E402

# Only the blocker's snapshot samples this topic; the other captures have no snapshot topic.
GATE_TOPIC = '/pin/gate'
BLOCKER = 'BLOCKER'
INCOMING = 'INCOMING'
# Fixed width, so no queued code is a part of another one.
QUEUED = 'QUEUED_{:05d}'
QUEUED_BYTES = b'QUEUED_'
DEPTHS = (16, 1024)
CAPTURE = "RosbagCapture: fault '{}' confirmed, flushing buffer to bag"
NEXT_CAPTURE = re.compile(CAPTURE.format(rf'((?!{BLOCKER}\b)\w+)'))
DROP = (r'\[WARN\].*Capture queue full \(reject_newest\): dropped the pending capture of '
        r"'{}' \(priority 5\) for '" + INCOMING + "'")
PRIORITIES = {'severity.ERROR.priority': 600, 'severity.INFO.priority': 5}


def generate_test_description():
    return LaunchDescription([launch_testing.util.KeepAliveProc(),
                              launch_testing.actions.ReadyToTest()]), {}


class RecordingProxy:
    """Forward connections to a server; keep the client bytes between two calls."""

    def __init__(self, target_host, target_port):
        self._target = (target_host, target_port)
        self._lock = threading.Lock()
        self._recorded = None
        self._sockets = []
        self._listener = socket.socket()
        self._listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._listener.bind(('127.0.0.1', 0))
        self._listener.listen()
        self.port = self._listener.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def start_recording(self):
        with self._lock:
            self._recorded = {}

    def stop_recording(self):
        """Return the client bytes since start_recording(), one bytes object per connection."""
        with self._lock:
            recorded, self._recorded = self._recorded, None
        return [bytes(data) for data in recorded.values()]

    def close(self):
        with self._lock:
            sockets, self._sockets = self._sockets, []
        # A shutdown wakes the thread blocked in accept(); a close alone keeps listening.
        for sock in [self._listener, *sockets]:
            for call in (lambda s=sock: s.shutdown(socket.SHUT_RDWR), sock.close):
                try:
                    call()
                except OSError:
                    pass

    def _accept(self):
        link = 0
        while True:
            try:
                client, _ = self._listener.accept()
                upstream = socket.create_connection(self._target)
            except OSError:
                return
            with self._lock:
                self._sockets += [client, upstream]
            threading.Thread(target=self._pipe, args=(client, upstream, link), daemon=True).start()
            threading.Thread(target=self._pipe, args=(upstream, client, None), daemon=True).start()
            link += 1

    def _pipe(self, source, sink, link):
        """Forward one direction; `link` names the connection of client data, else None."""
        try:
            while True:
                data = source.recv(65536)
                if not data:
                    break
                if link is not None:
                    # Kept before it is forwarded: a reply means its statement is recorded.
                    with self._lock:
                        if self._recorded is not None:
                            self._recorded.setdefault(link, bytearray()).extend(data)
                sink.sendall(data)
        except OSError:
            pass
        for sock in (source, sink):
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


class TestCaptureQueuePriorityPostgres(RetentionCase):

    def setUp(self):
        super().setUp()
        self.base_url = os.environ.get('ROS2_MEDKIT_TEST_PG_CONN')
        self.assertTrue(self.base_url, 'ROS2_MEDKIT_TEST_PG_CONN is not set')
        parts = urllib.parse.urlsplit(self.base_url)
        self.proxy = RecordingProxy(parts.hostname, parts.port or 5432)
        self.addCleanup(self.proxy.close)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=10)
        self.gate = self.client.node.create_publisher(UInt8MultiArray, GATE_TOPIC, qos)
        self.addCleanup(self.client.node.destroy_publisher, self.gate)

    @staticmethod
    def _admin(url, statement):
        conn = psycopg2.connect(url)
        try:
            conn.autocommit = True
            with conn.cursor() as cur:
                cur.execute(statement)
        finally:
            conn.close()

    def new_database(self):
        """Create a database for the next run; storage_params() reaches it through the proxy."""
        database = 'capture_queue_pin_' + uuid.uuid4().hex[:12]
        self._admin(self.base_url, 'CREATE DATABASE ' + database)
        self.addCleanup(self._admin, self.base_url,
                        f'DROP DATABASE IF EXISTS {database} WITH (FORCE)')
        parts = urllib.parse.urlsplit(self.base_url)
        netloc = f'{parts.username}:{parts.password}@127.0.0.1:{self.proxy.port}'
        self.url = urllib.parse.urlunsplit(parts._replace(netloc=netloc, path='/' + database))

    def storage_params(self):
        return {'storage_type': 'postgres', 'database_url': self.url}

    def queue_run(self, depth):
        """Start a fault manager with one capture worker and `depth` queue slots."""
        snapshots = os.path.join(os.path.dirname(self.db), 'snapshots.yaml')
        with open(snapshots, 'w') as handle:
            yaml.safe_dump({'fault_specific': {BLOCKER: [GATE_TOPIC]}}, handle)
        return self.fm_run(**{
            'snapshots.capture_pool_size': 1,
            'snapshots.capture_queue_depth': depth,
            'snapshots.capture_queue_full_policy': 'reject_newest',
            'snapshots.background_capture': False,
            'snapshots.entity_default': False,
            # The blocker holds the worker until the gate message; the deepest fill ends first.
            'snapshots.timeout_sec': 5 * EVENT_TIMEOUT_SEC,
            'snapshots.config_file': snapshots,
            **rules(PRIORITIES)})

    def hold_worker(self, fm):
        """Start the blocker capture; return the log index once it waits on the gate topic."""
        self.assertTrue(poll(lambda: self.gate.get_subscription_count() == 0),
                        'a subscriber stayed on ' + GATE_TOPIC)
        mark = fm.mark()
        self.assertTrue(self.client.report(BLOCKER).accepted)
        self.assertIsNotNone(
            fm.wait_line(f"Capturing snapshots for fault '{BLOCKER}'", since=mark),
            fm.output()[-3000:])
        self.assertTrue(poll(lambda: self.gate.get_subscription_count() > 0),
                        'the blocker capture never subscribed to ' + GATE_TOPIC)
        return mark

    def test_full_queue_drop_reads_no_queued_fault(self):
        """A report at a full queue sends no statement that names a queued fault, at any depth."""
        for depth in DEPTHS:
            with self.subTest(depth=depth):
                self.new_scratch()
                self.new_database()
                with self.queue_run(depth) as fm:
                    self.assert_rules_valid(fm)
                    mark = self.hold_worker(fm)
                    for index in range(depth):
                        self.assertTrue(
                            self.client.report(QUEUED.format(index), SEVERITY_INFO).accepted)
                    self.assertEqual(fm.count_lines('Capture queue full', since=mark), 0,
                                     fm.output()[-3000:])

                    self.proxy.start_recording()
                    self.assertTrue(self.client.report(INCOMING, SEVERITY_ERROR).accepted)
                    recorded = self.proxy.stop_recording()
                    named = sum(data.count(QUEUED_BYTES) for data in recorded)
                    print(f'MEASURED depth={depth} statements_naming_a_queued_fault={named}',
                          flush=True)
                    self.assertEqual(named, 0, f'one report at queue depth {depth}')
                    # The drop used the priorities: the newest of the lowest goes for the ERROR.
                    self.assertIsNotNone(fm.wait_line(DROP.format(QUEUED.format(depth - 1)),
                                                      since=mark), fm.output()[-3000:])

                    self.gate.publish(UInt8MultiArray(data=[1]))
                    self.assertIsNotNone(fm.wait_line(re.escape(CAPTURE.format(BLOCKER)),
                                                      since=mark), fm.output()[-3000:])
                    picked = fm.wait_line(NEXT_CAPTURE.pattern, since=mark)
                    self.assertIsNotNone(picked, fm.output()[-3000:])
                    self.assertEqual(picked.group(1), INCOMING)
