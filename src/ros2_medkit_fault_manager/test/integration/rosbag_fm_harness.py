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
Harness for the rosbag retention tests: a real fault_manager_node and a ROS client for it.

The fault manager runs as its own process, started with debug logging, and its output is read on a
thread. A test waits on output lines or on polled service state, each with a deadline.
"""

import contextlib
import ctypes
import os
import re
import shutil
import signal
import sqlite3
import subprocess
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_prefix
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import (
    DescribeParameters, GetParameters, SetParameters, SetParametersAtomically,
)
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros2_medkit_msgs.srv import (
    ClearFault, DeleteRosbag, GetFault, GetRosbag, ListFaults, ListFaultsForEntity, ListRosbags,
    ReportFault,
)
from std_msgs.msg import UInt8MultiArray

MIB = 1024 * 1024
KIB = 1024
PAYLOAD_TOPIC = '/pin/payload'
SEVERITY_INFO = 0
SEVERITY_WARN = 1
SEVERITY_ERROR = 2
SEVERITY_CRITICAL = 3
SOURCE_ID = '/pin_node'
FM_NODE = 'fault_manager'
QOS_MATCH_PARAM = 'snapshots.rosbag.qos_match'
OWN_CODE = 'ROSBAG_RETENTION_CONFIG_INVALID'
STORAGE_CODE = 'ROSBAG_STORAGE_UNAVAILABLE'
ALL_STATUSES = ('PREFAILED', 'PREPASSED', 'CONFIRMED', 'HEALED', 'CLEARED')
# prctl option: the kernel sends the child this signal when the test process dies.
PR_SET_PDEATHSIG = 1
PR_CAPBSET_DROP = 24
_LINUX_CAPABILITY_VERSION_3 = 0x20080522
# The capabilities that let root search, read or write where file permissions forbid it.
PERMISSION_OVERRIDE_CAPS = (1, 2, 3)  # CAP_DAC_OVERRIDE, CAP_DAC_READ_SEARCH, CAP_FOWNER


def time_scale():
    """Return MEDKIT_TEST_TIME_SCALE, or 1.0 when unset, unparseable or below 1."""
    try:
        return max(1.0, float(os.environ.get('MEDKIT_TEST_TIME_SCALE', '1')))
    except ValueError:
        return 1.0


SCALE = time_scale()
STARTUP_TIMEOUT_SEC = 60.0 * SCALE
EVENT_TIMEOUT_SEC = 60.0 * SCALE
EXIT_TIMEOUT_SEC = 60.0 * SCALE
SERVICE_TIMEOUT_SEC = 30.0 * SCALE
# A read-only call is sent again after this long without an answer.
CALL_TRY_SEC = 5.0 * SCALE
# The probe after a start is sent again after this long without an answer.
PROBE_TRY_SEC = 2.0 * SCALE
# Lines of fault manager output a failed call's message carries.
FAILURE_TAIL_LINES = 60
# Services whose handler changes no state: a call is sent again until answered. Any other request
# is sent once.
READ_ONLY_SERVICES = frozenset((
    'list_faults', 'get_fault',
    'get_parameters', 'describe_parameters', 'list_parameters', 'get_parameter_types',
))


def _die_with_parent():
    ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGKILL)


def _die_with_parent_without_permission_override():
    """As _die_with_parent(); as root, also exec without PERMISSION_OVERRIDE_CAPS."""
    _die_with_parent()
    if os.geteuid() != 0:
        return
    libc = ctypes.CDLL('libc.so.6', use_errno=True)
    # Root takes its bounding set and its inheritable set into the exec.
    for cap in PERMISSION_OVERRIDE_CAPS:
        if libc.prctl(PR_CAPBSET_DROP, ctypes.c_ulong(cap), ctypes.c_ulong(0),
                      ctypes.c_ulong(0), ctypes.c_ulong(0)) != 0:
            raise OSError(ctypes.get_errno(), 'PR_CAPBSET_DROP failed')
    header = (ctypes.c_uint32 * 2)(_LINUX_CAPABILITY_VERSION_3, 0)
    data = (ctypes.c_uint32 * 6)()
    if libc.capget(header, data) != 0:
        raise OSError(ctypes.get_errno(), 'capget failed')
    for cap in PERMISSION_OVERRIDE_CAPS:
        data[2] &= 0xFFFFFFFF ^ (1 << cap)  # the inheritable word of capabilities 0-31
    if libc.capset(header, data) != 0:
        raise OSError(ctypes.get_errno(), 'capset failed')


def has_permission_override(pid):
    """Return True when process `pid` has one of PERMISSION_OVERRIDE_CAPS in its effective set."""
    with open(f'/proc/{pid}/status') as status:
        for line in status:
            if line.startswith('CapEff:'):
                effective = int(line.split()[1], 16)
                return any(effective & (1 << cap) for cap in PERMISSION_OVERRIDE_CAPS)
    raise AssertionError(f'no CapEff line for process {pid}')


def _fm_binary():
    return os.path.join(get_package_prefix('ros2_medkit_fault_manager'), 'lib',
                        'ros2_medkit_fault_manager', 'fault_manager_node')


def _ros_value(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


class FaultManager:
    """A fault_manager_node process whose output lines are read on a thread."""

    # The newest process, named in a failed call's message.
    latest = None

    def __init__(self, params, params_file=None, namespace=None, env_extra=None,
                 without_permission_override=False):
        env = os.environ.copy()
        env.update(env_extra or {})
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        # Each line carries the wall-clock time it was logged at (line_stamp_ns).
        env['RCUTILS_CONSOLE_OUTPUT_FORMAT'] = '[{severity}] [{time}] [{name}]: {message}'
        env['ROS_LOCALHOST_ONLY'] = '1'
        try:
            from ros2_medkit_test_utils.coverage import get_coverage_env
            env.update(get_coverage_env())
        except ImportError:
            pass
        args = [_fm_binary(), '--ros-args', '--log-level', f'{FM_NODE}:=debug']
        if params_file is not None:
            args += ['--params-file', params_file]
        if namespace is not None:
            args += ['-r', f'__ns:={namespace}']
        for key, value in params.items():
            args += ['-p', f'{key}:={_ros_value(value)}']
        preexec = (_die_with_parent_without_permission_override if without_permission_override
                   else _die_with_parent)
        self.proc = subprocess.Popen(
            args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env,
            preexec_fn=preexec)
        FaultManager.latest = self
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

    def count_lines(self, pattern, since=0):
        regex = re.compile(pattern)
        with self._seen:
            return sum(1 for line in self.lines[since:] if regex.search(line))

    def tail(self, count):
        with self._seen:
            return ''.join(self.lines[-count:])

    def lines_between(self, since, until):
        """Return a copy of the lines from index `since` up to `until`, excluded."""
        with self._seen:
            return list(self.lines[since:until])

    def output(self):
        with self._seen:
            return ''.join(self.lines)

    def wait_exit(self, timeout=None):
        return self.proc.wait(timeout=EXIT_TIMEOUT_SEC if timeout is None else timeout)

    def terminate(self):
        """SIGTERM the process and return its exit code."""
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
        code = self.wait_exit()
        self._reader.join(timeout=10)
        return code

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self._reader.join(timeout=10)


@contextlib.contextmanager
def running_fault_manager(params, wait_for_subscription=True, params_file=None, env_extra=None,
                          without_permission_override=False):
    """
    Start a fault manager, yield it once ready, end it with SIGTERM and assert exit code 0.

    A sanitizer report inside the process shows as a non-zero exit code. The body may end the
    process itself (a SIGTERM inside it); the exit code is checked either way. `env_extra` adds
    environment variables to the process. `without_permission_override` starts it, as root, without
    the capabilities that bypass file permissions.
    """
    fm = FaultManager(params, params_file=params_file, env_extra=env_extra,
                      without_permission_override=without_permission_override)
    try:
        if fm.wait_line(r'FaultManager node started', timeout=STARTUP_TIMEOUT_SEC) is None:
            raise AssertionError('the fault manager never started:\n' + fm.output()[-4000:])
        if wait_for_subscription and params.get('snapshots.rosbag.enabled'):
            subscribed = f"Subscribed to '{PAYLOAD_TOPIC}'"
            if fm.wait_line(subscribed, timeout=STARTUP_TIMEOUT_SEC) is None:
                raise AssertionError('rosbag capture never subscribed:\n' + fm.output()[-4000:])
        yield fm
    except BaseException:
        fm.kill()
        raise
    code = fm.terminate()
    if code != 0:
        raise AssertionError(f'the fault manager exited with {code}:\n' + fm.output()[-4000:])


class FaultManagerClient:
    """The ROS side of a test: a payload publisher and clients of the fault manager services."""

    def __init__(self, node_name):
        self.node = Node(node_name)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST,
                         depth=500)
        self.publisher = self.node.create_publisher(UInt8MultiArray, PAYLOAD_TOPIC, qos)
        self._clients = {}

    def reset_clients(self):
        """Drop the service clients so the next calls match a freshly started fault manager."""
        for client in self._clients.values():
            self.node.destroy_client(client)
        self._clients = {}

    def destroy(self):
        self.node.destroy_node()

    def _client(self, srv_type, name):
        key = (srv_type, name)
        if key not in self._clients:
            self._clients[key] = self.node.create_client(srv_type, f'/{FM_NODE}/{name}')
        return self._clients[key]

    def wait_for_services(self):
        """
        Create a client for every service the tests call, then wait until the probe answers.

        Each side announces its endpoints in creation order and creates list_faults_for_entity
        last. Once it answers, the fault manager matched each client and each client its server.
        """
        for srv_type, name in ((ReportFault, 'report_fault'), (ClearFault, 'clear_fault'),
                               (GetRosbag, 'get_rosbag'), (ListRosbags, 'list_rosbags'),
                               (GetFault, 'get_fault'), (DeleteRosbag, 'delete_rosbag'),
                               (ListFaults, 'list_faults'),
                               (GetParameters, 'get_parameters'),
                               (DescribeParameters, 'describe_parameters'),
                               (SetParameters, 'set_parameters'),
                               (SetParametersAtomically, 'set_parameters_atomically'),
                               (ListFaultsForEntity, 'list_faults_for_entity')):
            client = self._client(srv_type, name)
            if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SEC):
                raise AssertionError(f'service {name} never appeared\n' + self.failure_context())
        # An empty entity_id is refused at once, with no storage read.
        answer = self._send_until_answered(
            self._client(ListFaultsForEntity, 'list_faults_for_entity'),
            ListFaultsForEntity.Request(), PROBE_TRY_SEC, STARTUP_TIMEOUT_SEC)
        if answer is None:
            raise AssertionError('list_faults_for_entity never answered after the start\n'
                                 + self.failure_context())

    def failure_context(self):
        """Describe the newest fault manager: its state, its output tail and the nodes seen."""
        nodes = sorted(ns.rstrip('/') + '/' + name
                       for name, ns in self.node.get_node_names_and_namespaces())
        fm = FaultManager.latest
        if fm is None:
            return f'no fault manager was started; nodes seen: {nodes}'
        code = fm.proc.poll()
        state = 'running' if code is None else f'exited with {code}'
        return (f'fault manager pid {fm.proc.pid} {state}; nodes seen: {nodes}\n'
                f'its last {FAILURE_TAIL_LINES} output lines:\n{fm.tail(FAILURE_TAIL_LINES)}')

    def _send_until_answered(self, client, request, try_sec, timeout_sec):
        """Send `request` every `try_sec` until one send is answered; None at the deadline."""
        deadline = time.monotonic() + timeout_sec
        resend_at = time.monotonic()
        sent = []
        while True:
            for future in sent:
                if future.done():
                    return future.result()
            now = time.monotonic()
            if now >= deadline:
                return None
            if now >= resend_at:
                sent.append(client.call_async(request))
                resend_at = now + try_sec
            rclpy.spin_once(self.node, timeout_sec=min(resend_at, deadline) - now)

    def _call(self, srv_type, name, request):
        try_sec = CALL_TRY_SEC if name in READ_ONLY_SERVICES else SERVICE_TIMEOUT_SEC
        answer = self._send_until_answered(self._client(srv_type, name), request, try_sec,
                                           SERVICE_TIMEOUT_SEC)
        if answer is None:
            raise AssertionError(f'{name} did not answer\n' + self.failure_context())
        return answer

    def report(self, code, severity=SEVERITY_ERROR, source_id=SOURCE_ID):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = severity
        request.description = 'pin'
        request.source_id = source_id
        return self._call(ReportFault, 'report_fault', request)

    def report_async(self, code, severity=SEVERITY_ERROR, source_id=SOURCE_ID):
        """Send one FAILED report for `code` and return its future."""
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_FAILED
        request.severity = severity
        request.description = 'pin'
        request.source_id = source_id
        return self._client(ReportFault, 'report_fault').call_async(request)

    def report_passed(self, code, source_id=SOURCE_ID):
        return self._call(ReportFault, 'report_fault', self._passed_request(code, source_id))

    def report_passed_async(self, code):
        """Send one PASSED report for `code` and return its future."""
        return self._client(ReportFault, 'report_fault').call_async(self._passed_request(code))

    @staticmethod
    def _passed_request(code, source_id=SOURCE_ID):
        request = ReportFault.Request()
        request.fault_code = code
        request.event_type = ReportFault.Request.EVENT_PASSED
        request.severity = 2
        request.description = 'pin'
        request.source_id = source_id
        return request

    def clear(self, code, source_id=''):
        request = ClearFault.Request()
        request.fault_code = code
        request.source_id = source_id
        return self._call(ClearFault, 'clear_fault', request)

    def clear_async(self, code):
        """Send one ClearFault for `code` and return its future."""
        request = ClearFault.Request()
        request.fault_code = code
        return self._client(ClearFault, 'clear_fault').call_async(request)

    def list_faults(self, statuses=(), include_muted=False):
        request = ListFaults.Request()
        request.statuses = list(statuses)
        request.include_muted = include_muted
        return self._call(ListFaults, 'list_faults', request).faults

    def get_fault(self, code, source_id=''):
        request = GetFault.Request()
        request.fault_code = code
        request.source_id = source_id
        return self._call(GetFault, 'get_fault', request)

    def call_node_service(self, srv_type, name, request):
        """Call a service of the fault manager node itself, for example `describe_parameters`."""
        return self._call(srv_type, name, request)

    def get_rosbag(self, code='', recording_id=''):
        request = GetRosbag.Request()
        request.fault_code = code
        request.recording_id = recording_id
        return self._call(GetRosbag, 'get_rosbag', request)

    def list_rosbags(self, entity=SOURCE_ID, all_recordings=False):
        request = ListRosbags.Request()
        request.entity_fqn = entity
        request.all_recordings = all_recordings
        return self._call(ListRosbags, 'list_rosbags', request)

    def delete_rosbag(self, recording_id, scope_fault_codes):
        request = DeleteRosbag.Request()
        request.recording_id = recording_id
        request.scope_fault_codes = list(scope_fault_codes)
        return self._call(DeleteRosbag, 'delete_rosbag', request)

    def delete_rosbag_async(self, recording_id, scope_fault_codes):
        """Send one DeleteRosbag and return its future."""
        request = DeleteRosbag.Request()
        request.recording_id = recording_id
        request.scope_fault_codes = list(scope_fault_codes)
        return self._client(DeleteRosbag, 'delete_rosbag').call_async(request)

    def _wait_for_subscription_count(self, reached, what):
        deadline = time.monotonic() + STARTUP_TIMEOUT_SEC
        while not reached(self.publisher.get_subscription_count()):
            if time.monotonic() > deadline:
                raise AssertionError(what + PAYLOAD_TOPIC)
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def wait_for_payload_subscriber(self):
        """Block until the fault manager's subscription on the payload topic is matched."""
        self._wait_for_subscription_count(lambda n: n > 0,
                                          'the fault manager never subscribed to ')

    def wait_for_no_payload_subscriber(self):
        """
        Block until the subscription of an earlier fault manager is gone.

        A new fault manager is matched only once the old reader is unmatched, so a stale reader
        cannot stand in for it and let messages go out before it is listening.
        """
        self._wait_for_subscription_count(lambda n: n == 0, 'a subscriber stayed on ')

    def publish_bytes(self, count, size):
        """
        Publish `count` messages of `size` random bytes; return once the fault manager took each.

        Each message is acknowledged, then followed by a service round trip to the fault manager.
        Its single-threaded executor serves ready subscriptions before ready services of one wait
        result and takes one message per subscription: rclcpp 28.1.22, src/rclcpp/executor.cpp,
        Executor::get_next_ready_executable and Executor::execute_subscription. An acknowledged
        message is ready before the request arrives, so its callback runs first. Without the round
        trip a report can be served while two or more payload messages still wait.

        Holds while the capture's reader is reliable. With snapshots.rosbag.qos_match false the
        capture subscribes best effort, the acknowledgement does not cover it, and the helper
        refuses.
        """
        # The fence assumes no concurrent publisher on the topic, a Ticker of this client included.
        if not self.sync_with_fault_manager():
            raise AssertionError('publish_bytes() needs snapshots.rosbag.qos_match true: the '
                                 'acknowledgement does not cover a best-effort capture reader')
        wait = getattr(self.publisher, 'wait_for_all_acked', None)
        for _ in range(count):
            msg = UInt8MultiArray()
            msg.data = list(os.urandom(size))
            self.publisher.publish(msg)
            if wait is not None and not wait(Duration(seconds=SERVICE_TIMEOUT_SEC)):
                raise AssertionError('the payload was not acknowledged by every reader')
            self.sync_with_fault_manager()

    def sync_with_fault_manager(self):
        """
        Return after one service round trip through the fault manager's executor.

        The round trip reads snapshots.rosbag.qos_match. False only when the parameter is false.
        """
        client = self._client(GetParameters, 'get_parameters')
        if not client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SEC):
            raise AssertionError('service get_parameters never appeared')
        request = GetParameters.Request()
        request.names = [QOS_MATCH_PARAM]
        values = self._call(GetParameters, 'get_parameters', request).values
        return not (values and values[0].type == ParameterType.PARAMETER_BOOL
                    and not values[0].bool_value)


class Ticker:
    """Publishes small messages on the payload topic from a thread until stopped."""

    def __init__(self, client, period_sec=0.01, size=1024):
        self._client = client
        self._period = period_sec
        self._size = size
        self.published = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        msg = UInt8MultiArray()
        msg.data = list(os.urandom(self._size))
        while not self._stop.wait(self._period):
            self._client.publisher.publish(msg)
            self.published += 1

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(timeout=10)


def rules(flat):
    """Return the retention parameters of `flat`, which are relative to the retention prefix."""
    return {f'snapshots.rosbag.retention.{key}': value for key, value in flat.items()}


def poll(predicate, timeout=None, interval=0.05):
    """Return True once `predicate()` is true, False at the deadline."""
    deadline = time.monotonic() + (EVENT_TIMEOUT_SEC if timeout is None else timeout)
    waiter = threading.Event()
    while True:
        if predicate():
            return True
        if time.monotonic() >= deadline:
            return False
        waiter.wait(interval)


NS_PER_SEC = 1_000_000_000
_STAMP = re.compile(r'^\[\w+\] \[(\d+)\.(\d{9})\] ')


def line_stamp_ns(line):
    """Return the wall-clock ns a fault manager line was logged at."""
    stamp = _STAMP.match(line)
    if stamp is None:
        raise AssertionError(f'no time stamp in line: {line!r}')
    return int(stamp.group(1)) * NS_PER_SEC + int(stamp.group(2))


def time_ns(stamp):
    """Return a builtin_interfaces/Time as ns."""
    return stamp.sec * NS_PER_SEC + stamp.nanosec


def dir_size(path):
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            total += os.path.getsize(os.path.join(root, name))
    return total


def bag_dirs(storage_path):
    """Return the recording directories under the storage path, sorted by name."""
    if not os.path.isdir(storage_path):
        return []
    return sorted(name for name in os.listdir(storage_path)
                  if os.path.isdir(os.path.join(storage_path, name)))


def storage_bytes(storage_path):
    return sum(dir_size(os.path.join(storage_path, name)) for name in bag_dirs(storage_path))


def sqlite_rows(db_path):
    """Return (fault_code, file_path, size_bytes, created_at_ns) of every rosbag_files row."""
    conn = sqlite3.connect(db_path, timeout=30)
    try:
        return conn.execute(
            'SELECT fault_code, file_path, size_bytes, created_at_ns FROM rosbag_files '
            'ORDER BY id').fetchall()
    finally:
        conn.close()


def sqlite_store_ids(db_path):
    """Return the saved store ids of a SQLite database."""
    conn = sqlite3.connect(db_path, timeout=30)
    try:
        return [row[0] for row in conn.execute('SELECT store_id FROM rosbag_store')]
    finally:
        conn.close()


def store_markers(storage_path):
    """Return the store ids of the store markers in `storage_path`, sorted."""
    if not os.path.isdir(storage_path):
        return []
    return sorted(name[len(STORE_MARKER_PREFIX):] for name in os.listdir(storage_path)
                  if name.startswith(STORE_MARKER_PREFIX))


def create_store_marker(storage_path, store_id):
    """Create the store marker of `store_id` in `storage_path`."""
    open(os.path.join(storage_path, STORE_MARKER_PREFIX + store_id), 'w').close()


def sqlite_exec(db_path, sql, *args):
    conn = sqlite3.connect(db_path, timeout=30)
    try:
        conn.execute(sql, args)
        conn.commit()
    finally:
        conn.close()


def base_params(db_path, storage_path, **overrides):
    """Parameters for a fault manager with rosbag capture on a SQLite file."""
    params = {
        'storage_type': 'sqlite',
        'database_path': db_path,
        'confirmation_threshold': -1,
        'snapshots.recapture_cooldown_sec': 0.0,
        'snapshots.rosbag.enabled': True,
        'snapshots.rosbag.topics': PAYLOAD_TOPIC,
        'snapshots.rosbag.format': 'mcap',
        'snapshots.rosbag.storage_path': storage_path,
        'snapshots.rosbag.duration_sec': 60.0,
        'snapshots.rosbag.duration_after_sec': 0.0,
        'snapshots.rosbag.lazy_start': False,
        'snapshots.rosbag.max_bag_size_mb': 50,
        'snapshots.rosbag.max_total_storage_mb': 500,
        'snapshots.rosbag.max_bags_per_fault': 1,
        'snapshots.rosbag.auto_cleanup': True,
    }
    params.update(overrides)
    return params


MESSAGE_SIZE = 128 * KIB
# Payload bytes plus the mcap and metadata overhead a recording may carry.
SIZE_SLACK = 0.1 * MIB
# One PASSED report heals a confirmed fault.
HEALING = {'healing_enabled': True, 'healing_threshold': 0}
HEALED_REMOVAL = r'Recording removed: (\S+) \(fault healed\)'
HEAL_CLEANUP = "Heal cleanup: deleted the recordings of fault '{}'"
# The max_age_sec limit of the age tests; they sweep every second.
AGE_SEC = 5
SWEEP_EVERY_SECOND = {'sweep_interval_sec': 1}
# A pass logs this after its removal lines; `now` is the time it decided with.
SWEEP_LINE = r'retention sweep: now=(\d+) removed=(\d+)'
AGE_REMOVAL = r'Recording removed: (\S+) \(max_age_sec\.{}\)'
# The DEBUG line that ends every min_free_disk_mb pass: removed, free, floor, met, source.
FLOOR_PASS = (r'floor pass: removed=(\d+) free=(\d+|unknown) floor=(\d+) met=(true|false) '
              r'source=(filesystem|test-capacity)')
# The DEBUG line of the startup storage check: rows, recordings, recordings missing, available.
STORAGE_CHECK = (r'rosbag storage check: rows=(\d+) recordings=(\d+) missing=(\d+) '
                 r'available=(true|false)')
# The ERROR of an unavailable storage path: the path, the reason and the row count.
STORAGE_UNAVAILABLE = (r"\[ERROR\].*Rosbag storage path '([^']*)' is unavailable: (.*); "
                       r'(\d+) stored rosbag rows are kept')
# The store marker of the check line: unchecked, match, missing, other or unreadable.
STORE_MARKER_STATE = r'rosbag storage check: .* marker=(\w+)'
# The store marker is an empty file named this prefix plus the store id.
STORE_MARKER_PREFIX = '.ros2_medkit_rosbag_store.'
# The WARN that lists the parameter overrides no declaration uses.
UNUSED_OVERRIDES = r'Parameter overrides not used by any declaration, ignored: (.*)'
# The WARN of a startup storage check that could not read the rows.
STORAGE_CHECK_SKIPPED = (r'\[WARN\].*Rosbag storage check skipped: the rosbag rows could not '
                         r'be read')


def expired_at(last_failed_ns, limit_sec=AGE_SEC):
    """Return the first wall-clock ns at which the age from `last_failed_ns` exceeds the limit."""
    return last_failed_ns + (limit_sec + 1) * NS_PER_SEC


class RetentionCase(unittest.TestCase):
    """Base of the retention tests: ROS context, scratch directories and recording helpers."""

    @classmethod
    def setUpClass(cls):
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        rclpy.init()
        cls.client = FaultManagerClient('rosbag_pin_client')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def setUp(self):
        self.new_scratch()

    def new_scratch(self):
        """Start a fresh database file and bag directory, removed at the end of the test."""
        tmp = tempfile.mkdtemp(prefix='rosbag_pin_')
        self.addCleanup(shutil.rmtree, tmp, True)
        self.storage = os.path.join(tmp, 'bags')
        self.db = os.path.join(tmp, 'faults.db')

    def storage_params(self):
        return {'storage_type': 'sqlite', 'database_path': self.db}

    def stored_rows(self):
        """Return (fault_code, file_path) of every stored rosbag row."""
        return [(code, path) for code, path, _, _ in sqlite_rows(self.db)]

    def row_paths(self, code):
        return [path for row_code, path in self.stored_rows() if row_code == code]

    @contextlib.contextmanager
    def fm_run(self, params_file=None, env_extra=None, without_permission_override=False,
               **overrides):
        """Start a fault manager on this case's storage and yield it ready for faults."""
        params = base_params(self.db, self.storage, **overrides)
        params.update(self.storage_params())
        self.client.reset_clients()
        self.client.wait_for_no_payload_subscriber()
        with running_fault_manager(params, params_file=params_file, env_extra=env_extra,
                                   without_permission_override=without_permission_override) as fm:
            self.client.wait_for_services()
            if params.get('snapshots.rosbag.enabled'):
                self.client.wait_for_payload_subscriber()
            yield fm

    def check_size(self, path, mib):
        payload = int(mib * MIB)
        actual = dir_size(path)
        self.assertTrue(payload <= actual <= payload + SIZE_SLACK,
                        f'{path} holds {actual} bytes, expected {payload}'
                        f' plus at most {SIZE_SLACK}')

    def record(self, fm, code, mib, burst=(), severities=None, reports=1, source_id=SOURCE_ID):
        """
        Publish `mib` MiB, confirm `code` and `burst`, and return the bag path.

        The `burst` faults confirm inside the post-fault window of `code`. `severities` maps a
        fault code to its severity; the others report ERROR. `code` is reported `reports` times,
        from `source_id`.
        """
        severities = severities or {}
        mark = fm.mark()
        self.client.publish_bytes(int(mib * MIB) // MESSAGE_SIZE, MESSAGE_SIZE)
        for _ in range(reports):
            self.assertTrue(self.client.report(code, severities.get(code, SEVERITY_ERROR),
                                               source_id=source_id).accepted)
        if burst:
            self.assertIsNotNone(
                fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
                'the post-fault window never opened:\n' + fm.output()[-3000:])
            for other in burst:
                self.assertTrue(
                    self.client.report(other, severities.get(other, SEVERITY_ERROR)).accepted)
                self.assertIsNotNone(
                    fm.wait_line(f"Fault '{other}' confirmed during post-fault recording",
                                 since=mark),
                    f'{other} did not land inside the window:\n' + fm.output()[-3000:])
        done = fm.wait_line(rf'Bag file (?:created|completed): (\S*fault_{code}_\d+)', since=mark)
        self.assertIsNotNone(done, f'no recording for {code}:\n' + fm.output()[-3000:])
        path = done.group(1)
        self.assertTrue(os.path.isdir(path), f'{path} is not on disk')
        self.check_size(path, mib)
        return path

    def record_growing(self, fm, code, post_mib, others=(), severities=None, buffer_kib=128,
                       during_window=None):
        """
        Confirm `code` on a small ring buffer, then publish `post_mib` MiB in its post-roll.

        The buffer passes the open-time check; the recording grows past it afterwards. The `others`
        confirm inside the window. `during_window(path)` runs with the recording's directory once
        the window is open. Return (path, stored): stored is False when the store dropped the
        recording.
        """
        severities = severities or {}
        known = set(bag_dirs(self.storage))
        mark = fm.mark()
        self.client.publish_bytes(max(1, buffer_kib * KIB // MESSAGE_SIZE), MESSAGE_SIZE)
        self.assertTrue(self.client.report(code, severities.get(code, SEVERITY_ERROR)).accepted)
        self.assertIsNotNone(
            fm.wait_line(r'Recording [\d.]+s more after fault confirmation', since=mark),
            'the post-fault window never opened:\n' + fm.output()[-3000:])
        if during_window is not None:
            fresh = [name for name in bag_dirs(self.storage)
                     if name not in known and f'fault_{code}_' in name]
            self.assertEqual(len(fresh), 1, fresh)
            during_window(os.path.join(self.storage, fresh[0]))
        for other in others:
            self.assertTrue(
                self.client.report(other, severities.get(other, SEVERITY_ERROR)).accepted)
            self.assertIsNotNone(
                fm.wait_line(f"Fault '{other}' confirmed during post-fault recording", since=mark),
                f'{other} did not land inside the window:\n' + fm.output()[-3000:])
        self.client.publish_bytes(int(post_mib * MIB) // MESSAGE_SIZE, MESSAGE_SIZE)
        outcome = fm.wait_line(
            rf"Bag file completed: (\S*fault_{code}_\d+)|Recording '(\S*fault_{code}_\d+)' "
            rf'\(\d+ bytes\) dropped', since=mark)
        self.assertIsNotNone(outcome, f'no outcome for {code}:\n' + fm.output()[-3000:])
        return outcome.group(1) or outcome.group(2), outcome.group(1) is not None

    def assert_recording_present(self, code, path):
        self.assertTrue(os.path.isdir(path), f'{path} is gone')
        self.assertIn(path, self.row_paths(code), f'{code} has no row for {path}')
        served = self.client.get_rosbag(code)
        self.assertTrue(served.success, f'GetRosbag({code}) failed: {served.error_message}')

    def assert_recording_gone(self, code, path):
        self.assertFalse(os.path.exists(path), f'{path} is still on disk')
        self.assertNotIn(path, self.row_paths(code), f'{code} still has a row for {path}')

    def own_faults(self):
        return [fault for fault in self.client.list_faults(ALL_STATUSES, include_muted=True)
                if fault.fault_code == OWN_CODE]

    def assert_rules_valid(self, fm):
        """
        Fail unless the fault manager took the retention rules: a policy line, no own fault.

        The node logs the policy line before it logs that it started, so it has been read here.
        """
        self.assertEqual(fm.count_lines(r'Rosbag retention rules: '), 1, fm.output()[-3000:])
        self.assertNotIn('Invalid rosbag retention configuration', fm.output())
        self.assertEqual(self.own_faults(), [])

    def record_cycle(self, fm, code, count, severity=SEVERITY_ERROR, mib=0.25):
        """
        Record `code` `count` times and return the paths, oldest first.

        A new recording needs a new confirmation, so the fault is cleared before each one after the
        first. Each recording is stored before the next one starts.
        """
        paths = []
        for index in range(count):
            if index:
                self.assertTrue(self.client.clear(code).success)
            paths.append(self.record(fm, code, mib, severities={code: severity}))
        return paths

    def assert_kept(self, code, kept, recorded):
        """Check that of the `recorded` paths of `code` only `kept` have a row and a directory."""
        self.assertEqual(sorted(self.row_paths(code)), sorted(kept), self.stored_rows())
        for path in recorded:
            self.assertEqual(os.path.isdir(path), path in kept, path)

    def check_keep_first_plus_newest(self):
        """max_bags 4 with keep_first: of seven recordings the first and the three newest stay."""
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 1,
                            'snapshots.rosbag.auto_cleanup': False,
                            **rules({'fault_codes.KEEP_FIRST.max_bags': 4,
                                     'fault_codes.KEEP_FIRST.keep_first': True})}) as fm:
            self.assert_rules_valid(fm)
            paths = self.record_cycle(fm, 'KEEP_FIRST', 7)
            self.assert_kept('KEEP_FIRST', [paths[0]] + paths[4:], paths)
            self.assertTrue(self.client.get_rosbag('KEEP_FIRST').success)

    def heal(self, code, source_id=SOURCE_ID):
        """Report `code` PASSED from `source_id` and poll until its record reads HEALED."""
        self.assertTrue(self.client.report_passed(code, source_id).accepted)
        self.assertTrue(
            poll(lambda: self.client.get_fault(code, source_id).fault.status == 'HEALED'),
            f'{code} never read HEALED')

    def check_heal_deletes(self):
        """on_healed: delete removes the rows and the directory of a fault that heals."""
        with self.fm_run(**HEALING, **rules({'defaults.on_healed': 'delete'})) as fm:
            self.assert_rules_valid(fm)
            path = self.record(fm, 'HEALS', 0.25)
            mark = fm.mark()
            self.heal('HEALS')
            self.assertEqual(self.row_paths('HEALS'), [])
            self.assertIsNotNone(fm.wait_line(HEAL_CLEANUP.format('HEALS'), since=mark),
                                 fm.output()[-3000:])
            self.assertFalse(os.path.exists(path), f'{path} is still on disk')
            self.assertEqual(fm.count_lines(HEALED_REMOVAL, since=mark), 1, fm.output()[-3000:])
            self.assertEqual(bag_dirs(self.storage), [])

    def wait_floor_pass(self, fm, since=0):
        """
        Wait for the end of a min_free_disk_mb pass from index `since` on; return match and index.

        The pass runs on the retention worker, after the store's own lines.
        """
        line, at = fm.wait_line_at(FLOOR_PASS, since=since)
        self.assertIsNotNone(line, 'no floor pass:\n' + fm.output()[-3000:])
        return line, at

    def last_failed_ns(self, code):
        """Return the time of the last FAILED report of `code`."""
        return time_ns(self.client.get_fault(code).fault.last_occurred)

    def removing_pass(self, fm, index):
        """Return the pass line that ends the pass whose removal line is at `index`."""
        swept = fm.wait_line(SWEEP_LINE, since=index + 1)
        self.assertIsNotNone(swept, 'no pass line after the removal:\n' + fm.output()[-3000:])
        self.assertGreaterEqual(int(swept.group(2)), 1, swept.string)
        return swept

    def check_active_ages_out(self):
        """max_age_sec.active: a fault reported once loses its recording once the age passed."""
        with self.fm_run(**rules({'defaults.max_age_sec.active': AGE_SEC,
                                  **SWEEP_EVERY_SECOND})) as fm:
            self.assert_rules_valid(fm)
            mark = fm.mark()
            path = self.record(fm, 'AGES', 0.25)
            expiry = expired_at(self.last_failed_ns('AGES'))
            removed, index = fm.wait_line_at(AGE_REMOVAL.format('active'), since=mark)
            self.assertIsNotNone(removed, fm.output()[-3000:])
            self.assertEqual(removed.group(1), os.path.basename(path))
            swept = self.removing_pass(fm, index)
            self.assertGreaterEqual(int(swept.group(1)), expiry, swept.string)
            self.assert_recording_gone('AGES', path)
            self.assertEqual(self.client.get_fault('AGES').fault.status, 'CONFIRMED')

    def check_quota_evicts_oldest_first(self):
        """Five recordings fit a quota for three: the two oldest go, by time and not by name."""
        quota_mib = 7
        order = ['FAULT_E', 'FAULT_A', 'FAULT_D', 'FAULT_B', 'FAULT_C']
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': quota_mib}) as fm:
            paths = {code: self.record(fm, code, 2) for code in order}
            for code in order[:2]:
                self.assert_recording_gone(code, paths[code])
                self.assertFalse(self.client.get_rosbag(code).success)
            for code in order[2:]:
                self.assert_recording_present(code, paths[code])
            self.assertLessEqual(storage_bytes(self.storage), quota_mib * MIB)
            self.assertEqual(sorted(bag_dirs(self.storage)),
                             sorted(os.path.basename(paths[code]) for code in order[2:]))

    def check_critical_evicts_lower_priority(self):
        """Check that a CRITICAL recording evicts the WARN ones before an older ERROR one."""
        severities = {'ERR_OLD': SEVERITY_ERROR, 'WARN_A': SEVERITY_WARN, 'WARN_B': SEVERITY_WARN,
                      'CRIT_A': SEVERITY_CRITICAL}
        with self.fm_run(**{'snapshots.rosbag.max_bags_per_fault': 0,
                            'snapshots.rosbag.max_total_storage_mb': 7,
                            **rules({'severity.WARN.priority': 10, 'severity.ERROR.priority': 50,
                                     'severity.CRITICAL.priority': 100})}) as fm:
            paths = {code: self.record(fm, code, 2, severities=severities)
                     for code in ('ERR_OLD', 'WARN_A', 'WARN_B')}
            critical = self.record(fm, 'CRIT_A', 4, severities=severities)
            for code in ('WARN_A', 'WARN_B'):
                self.assert_recording_gone(code, paths[code])
            self.assert_recording_present('ERR_OLD', paths['ERR_OLD'])
            self.assert_recording_present('CRIT_A', critical)
            self.assertLessEqual(storage_bytes(self.storage), 7 * MIB)

    def storage_fault_statuses(self):
        return [fault.status for fault in self.client.list_faults(ALL_STATUSES, include_muted=True)
                if fault.fault_code == STORAGE_CODE]

    def wait_storage_fault(self, status):
        """Poll until the storage fault is stored once, with `status`."""
        seen = []

        def reached():
            seen[:] = self.storage_fault_statuses()
            return seen == [status]
        self.assertTrue(poll(reached), f'{STORAGE_CODE} is {seen}, never [{status!r}]')

    def startup_check(self, fm):
        """Return the line of the startup storage check, logged before the node said it started."""
        check = fm.wait_line(STORAGE_CHECK, timeout=0)
        self.assertIsNotNone(check, 'no startup storage check:\n' + fm.output()[-3000:])
        self.assertEqual(fm.count_lines(STORAGE_CHECK), 1, fm.output()[-3000:])
        return check

    def marker_state(self, fm):
        """Return the store marker state of the startup storage check."""
        state = fm.wait_line(STORE_MARKER_STATE, timeout=0)
        self.assertIsNotNone(state, 'no startup storage check:\n' + fm.output()[-3000:])
        return state.group(1)

    def record_then_unmount(self, codes):
        """Record one recording per code in one run, then rename the storage directory away."""
        with self.fm_run() as fm:
            paths = [self.record(fm, code, 0.25) for code in codes]
        self.unmount()
        return paths

    def unmount(self):
        self.unmounted = self.storage + '.unmounted'
        os.rename(self.storage, self.unmounted)

    def mount(self):
        os.rename(self.unmounted, self.storage)

    def assert_started_unavailable(self, fm, rows):
        """Check a start that found no directory of `rows`: rows kept, one ERROR, the own fault."""
        self.assertEqual(sorted(self.stored_rows()), sorted(rows))
        # Logged before the node logs that it started.
        unavailable = fm.wait_line(STORAGE_UNAVAILABLE, timeout=0)
        self.assertIsNotNone(unavailable, fm.output()[-3000:])
        self.assertEqual(unavailable.group(1), self.storage)
        self.assertEqual(int(unavailable.group(3)), len(rows))
        self.assertEqual(fm.count_lines(r'\[ERROR\]'), 1, fm.output()[-3000:])
        self.wait_storage_fault('CONFIRMED')
        check = self.startup_check(fm)
        self.assertEqual(check.group(1), str(len(rows)), check.string)
        self.assertEqual(check.group(4), 'false', check.string)

    def check_unavailable_at_startup(self):
        """Check that a start with no recorded directory keeps the rows, also on a listing."""
        self.record_then_unmount(('FIRST', 'SECOND'))
        rows = self.stored_rows()
        self.assertEqual(len(rows), 2, rows)
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            for listing in (self.client.list_rosbags(all_recordings=True),
                            self.client.list_rosbags()):
                self.assertTrue(listing.success, listing.error_message)
                self.assertEqual(list(listing.recording_ids), [])
            self.assertEqual(sorted(self.stored_rows()), sorted(rows))
            self.assertEqual(fm.count_lines(r'\[ERROR\]'), 1, fm.output()[-3000:])
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])

    def check_bare_mount_point_is_not_the_disk(self):
        """Check that a recording on the bare mount point does not make a start available."""
        first, _ = self.record_then_unmount(('FIRST', 'SECOND'))
        rows = self.stored_rows()
        with self.fm_run() as fm:
            self.assert_started_unavailable(fm, rows)
            # Written onto the bare mount point while the disk is not mounted.
            fresh = self.record(fm, 'FRESH', 0.25)
        all_rows = sorted(rows + [('FRESH', fresh)])
        # Restarted with the disk still not mounted: the only directory found is on the mount
        # point.
        with self.fm_run() as fm:
            check = self.startup_check(fm)
            self.assertEqual(sorted(self.stored_rows()), all_rows)
            self.assertEqual(check.group(4), 'false', check.string)
            self.assertEqual(self.marker_state(fm), 'missing')
            self.assertEqual(self.storage_fault_statuses(), ['CONFIRMED'])
        # No marker is written while the storage is unavailable.
        self.assertEqual(store_markers(self.storage), [])
        self.assertFalse(os.path.exists(first))
        self.assertTrue(os.path.isdir(os.path.join(self.unmounted, os.path.basename(first))))
