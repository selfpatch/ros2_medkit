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

"""A fault_manager_node process a test starts itself, and a ROS client that records faults on it.

The test starts each fault manager with its own parameters file, so one launch test can run several
startup configurations one after another behind the same gateway. The process logs at DEBUG and its
output is read on a thread; a test waits on output lines after a cursor, each wait with a deadline.
"""

import ctypes
import os
import re
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.duration import Duration
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros2_medkit_msgs.srv import ReportFault
from ros2_medkit_test_utils.constants import get_time_scale
from ros2_medkit_test_utils.coverage import get_coverage_env
from std_msgs.msg import UInt8MultiArray
import yaml

MIB = 1024 * 1024
MESSAGE_BYTES = 128 * 1024
SCALE = get_time_scale()
STARTUP_TIMEOUT_SEC = 60.0 * SCALE
EVENT_TIMEOUT_SEC = 30.0 * SCALE
SERVICE_TIMEOUT_SEC = 20.0 * SCALE
# prctl option: the kernel sends the child this signal when the test process dies.
PR_SET_PDEATHSIG = 1


def _die_with_parent():
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGKILL)


def nested(flat):
    """Return the ROS parameters YAML tree of `flat`, whose keys are dotted parameter names."""
    tree = {}
    for name, value in flat.items():
        node = tree
        parts = name.split('.')
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        node[parts[-1]] = value
    return tree


class FaultManagerProcess:
    """A fault_manager_node at the root namespace, logging at DEBUG, its lines read on a thread."""

    def __init__(self, params, workdir, name='fault_manager', env_extra=None):
        params_file = os.path.join(workdir, f'{name}_params.yaml')
        with open(params_file, 'w') as handle:
            yaml.safe_dump({name: {'ros__parameters': nested(params)}}, handle)
        env = os.environ.copy()
        env.update(get_coverage_env('ros2_medkit_fault_manager'))
        env.update(env_extra or {})
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        env['RCUTILS_CONSOLE_OUTPUT_FORMAT'] = '[{severity}] [{time}] [{name}]: {message}'
        binary = os.path.join(get_package_prefix('ros2_medkit_fault_manager'), 'lib',
                              'ros2_medkit_fault_manager', 'fault_manager_node')
        args = [binary, '--ros-args', '-r', f'__node:={name}', '--params-file', params_file,
                '--log-level', f'{name}:=debug']
        self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, env=env, preexec_fn=_die_with_parent)
        self.lines = []
        self._eof = False
        self._seen = threading.Condition()
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        for line in self.proc.stdout:
            with self._seen:
                self.lines.append(line)
                self._seen.notify_all()
        with self._seen:
            self._eof = True
            self._seen.notify_all()

    def mark(self):
        """Return the index after the last line read, to search from later."""
        with self._seen:
            return len(self.lines)

    def wait_line(self, pattern, since=0, timeout=None):
        """Return the match of the first line from index `since` on, or None at the deadline."""
        return self.wait_line_at(pattern, since, timeout)[0]

    def wait_line_at(self, pattern, since=0, timeout=None):
        """Return the match and the index of the first line from `since` on, or (None, None)."""
        regex = re.compile(pattern)
        deadline = time.monotonic() + (EVENT_TIMEOUT_SEC if timeout is None else timeout)
        index = since
        with self._seen:
            while True:
                while index < len(self.lines):
                    match = regex.search(self.lines[index])
                    index += 1
                    if match:
                        return match, index - 1
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self._eof:
                    return None, None
                self._seen.wait(remaining)

    def count_lines(self, pattern, since=0, until=None):
        regex = re.compile(pattern)
        with self._seen:
            return sum(1 for line in self.lines[since:until] if regex.search(line))

    def lines_between(self, since, until):
        """Return a copy of the lines from index `since` up to `until`, excluded."""
        with self._seen:
            return list(self.lines[since:until])

    def output(self, tail=4000):
        with self._seen:
            return ''.join(self.lines)[-tail:]

    def terminate(self):
        """SIGTERM the process and return its exit code."""
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
        try:
            code = self.proc.wait(timeout=STARTUP_TIMEOUT_SEC)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            code = self.proc.wait()
        self._reader.join(timeout=10)
        return code


class RecordingClient:
    """A payload publisher on the capture topic and a report_fault client of the fault manager."""

    def __init__(self, node, topic, fm_name='fault_manager'):
        self.node = node
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=500)
        self.publisher = node.create_publisher(UInt8MultiArray, topic, qos)
        self.report_client = node.create_client(ReportFault, f'/{fm_name}/report_fault')
        self.params_client = node.create_client(GetParameters, f'/{fm_name}/get_parameters')

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SEC):
            raise AssertionError(f'service {client.srv_name} never appeared')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=SERVICE_TIMEOUT_SEC)
        if future.result() is None:
            raise AssertionError(f'{client.srv_name} did not answer')
        return future.result()

    def wait_for_capture_subscriber(self, present=True):
        """Block until the fault manager's capture subscription is matched, or gone."""
        deadline = time.monotonic() + STARTUP_TIMEOUT_SEC
        while (self.publisher.get_subscription_count() > 0) != present:
            if time.monotonic() > deadline:
                raise AssertionError('the capture subscription never ' +
                                     ('appeared' if present else 'went away'))
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def sync(self):
        """Return after one service round trip through the fault manager's executor."""
        request = GetParameters.Request()
        request.names = ['snapshots.rosbag.enabled']
        self._call(self.params_client, request)

    def publish(self, mib):
        """
        Publish `mib` MiB; return once the fault manager took each message.

        An acknowledged message is ready on the fault manager before the round trip that follows
        it, and its single-threaded executor serves ready subscriptions before services.
        """
        for _ in range(max(1, int(mib * MIB) // MESSAGE_BYTES)):
            msg = UInt8MultiArray()
            msg.data = list(os.urandom(MESSAGE_BYTES))
            self.publisher.publish(msg)
            if not self.publisher.wait_for_all_acked(Duration(seconds=SERVICE_TIMEOUT_SEC)):
                raise AssertionError('the payload was not acknowledged by the fault manager')
            self.sync()

    def report(self, code, severity, source_id, failed=True):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = (ReportFault.Request.EVENT_FAILED if failed
                              else ReportFault.Request.EVENT_PASSED)
        request.severity = severity
        request.description = 'retention runtime e2e'
        request.source_id = source_id
        if not self._call(self.report_client, request).accepted:
            raise AssertionError(f'report of {code} was not accepted')
