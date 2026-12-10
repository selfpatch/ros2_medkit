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

"""Helpers the fault manager launch tests share."""

import ctypes
import ctypes.util
import os
import re
import signal
import sqlite3
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import qos_profile_services_default, QoSProfile
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault

# The FaultReporter's ack_timeout_sec default.
RESEND_AFTER_SEC = 0.5

# Resend wait once a held lock is released. Longer than one commit, so a resend never races its
# own answer: a resend that arrives after its report committed counts again (a known limit).
RESEND_AFTER_RELEASE_SEC = 5.0

ALL_STATUSES = ['PREFAILED', 'PREPASSED', 'CONFIRMED', 'HEALED', 'CLEARED']

# The writer's log lines when a write is refused and when writes commit again.
STORAGE_UNAVAILABLE = re.compile(r'\[ERROR\].*storage unavailable')
WRITES_RESUMED = re.compile(r'storage writes resumed')

PG_DEFAULT_CONN = 'postgresql://user:password@localhost:5432/ros2_medkit_faults_database'

# The FaultReporter's client queue depth. Answers past the depth are dropped unread.
REPORT_CLIENT_DEPTH = 100


def report_client(node):
    """Return a ReportFault client with the FaultReporter's queue depth."""
    default = qos_profile_services_default
    qos = QoSProfile(depth=REPORT_CLIENT_DEPTH, reliability=default.reliability,
                     history=default.history, durability=default.durability)
    return node.create_client(ReportFault, '/fault_manager/report_fault', qos_profile=qos)


def failed_request(code, severity=Fault.SEVERITY_ERROR, description='launch test',
                   source_id='/launch_test'):
    """Return a FAILED report for `code`."""
    request = ReportFault.Request()
    request.fault_code = code
    request.event_type = ReportFault.Request.EVENT_FAILED
    request.severity = severity
    request.description = description
    request.source_id = source_id
    return request


class WriteLock:
    """The write lock of a SQLite database in WAL mode, held from the test's own connection."""

    def __init__(self, path):
        self._conn = sqlite3.connect(path, isolation_level=None, timeout=30.0)
        # WAL mode: other connections keep reading, every writer is refused.
        self._conn.execute('BEGIN EXCLUSIVE')
        self.held = True

    def execute(self, sql, params=()):
        """Run `sql` inside the held transaction; it is seen by others only after commit()."""
        return self._conn.execute(sql, params)

    def commit(self):
        """Release the lock and keep what execute() changed."""
        if self.held:
            self._conn.execute('COMMIT')
            self._conn.close()
            self.held = False

    def release(self):
        if self.held:
            self._conn.execute('ROLLBACK')
            self._conn.close()
            self.held = False


class Reporter:
    """
    ReportFault client that resends like the FaultReporter.

    One request per fault code at a time. A code without an answer after `resend_after_sec`
    is sent again. Every answer is recorded with the number of the send it answers. With
    `latest_only`, as the FaultReporter does, only the answer to the latest send counts: an
    answer to an earlier send is dropped, and the code is sent again until the latest is answered.
    """

    def __init__(self, node, client, resend_after_sec=RESEND_AFTER_SEC, latest_only=False):
        self.node = node
        self.client = client
        self.resend_after_sec = resend_after_sec
        self.latest_only = latest_only
        self._codes = {}

    def send(self, request):
        self._codes[request.fault_code] = {
            'request': request, 'futures': [], 'last_send': 0.0, 'sends': 0, 'answers': [],
            'first_answer_at': None}
        self._send(request.fault_code)

    def _send(self, code):
        entry = self._codes[code]
        entry['futures'].append((entry['sends'], self.client.call_async(entry['request'])))
        entry['last_send'] = time.monotonic()
        entry['sends'] += 1

    def spin(self, timeout_sec=0.05):
        """Spin once, record answers and resend the codes that are due."""
        rclpy.spin_once(self.node, timeout_sec=timeout_sec)
        now = time.monotonic()
        for code, entry in self._codes.items():
            pending = []
            for index, future in entry['futures']:
                if not future.done():
                    pending.append((index, future))
                elif not self.latest_only or index == entry['sends'] - 1:
                    entry['answers'].append((index, future.result().accepted))
                    if entry['first_answer_at'] is None:
                        entry['first_answer_at'] = now
            entry['futures'] = pending
            if not entry['answers'] and now - entry['last_send'] >= self.resend_after_sec:
                self._send(code)

    def spin_until(self, predicate, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            self.spin()
            if predicate():
                return True
        return predicate()

    def codes(self):
        return list(self._codes)

    def sends(self, code):
        return self._codes[code]['sends']

    def answers(self, code):
        return [accepted for _, accepted in self._codes[code]['answers']]

    def latest_answer(self, code):
        """Return the answer to the latest send of `code`, or None while it has none."""
        entry = self._codes[code]
        for index, accepted in entry['answers']:
            if index == entry['sends'] - 1:
                return accepted
        return None

    def answered(self, code):
        return bool(self._codes[code]['answers'])

    def all_answered(self):
        return all(self.answered(code) for code in self._codes)

    def first_answer_at(self, code):
        return self._codes[code]['first_answer_at']

    def refused(self):
        """Codes with at least one answer accepted=false."""
        return [code for code in self._codes if False in self.answers(code)]


def call(node, client, request, timeout_sec=30.0):
    """Call once and return the answer, or None when none came."""
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
    return future.result() if future.done() else None


def call_until_answered(node, client, request, timeout_sec=30.0):
    """Call until one is answered: a reply sent before the reply reader matched is lost."""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if future.done():
            return future.result()
    return None


def count_lines(proc_output, process, pattern):
    """Lines of `process`'s output that match `pattern`."""
    text = ''.join(io.text.decode(errors='replace') for io in proc_output[process])
    return sum(1 for line in text.splitlines() if pattern.search(line))


class FaultManagerProcess:
    """A fault manager the test starts and stops itself; its output is read line by line."""

    def __init__(self, params_file, ros_args=()):
        self._exe = os.path.join(
            get_package_prefix('ros2_medkit_fault_manager'),
            'lib', 'ros2_medkit_fault_manager', 'fault_manager_node')
        env = dict(os.environ)
        env['RCUTILS_LOGGING_BUFFERED_STREAM'] = '0'
        env['RCUTILS_COLORIZED_OUTPUT'] = '0'
        self.proc = subprocess.Popen(
            [self._exe, '--ros-args', '-r', '__node:=fault_manager', '--params-file', params_file,
             *ros_args],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
        self._lines = []
        self._cond = threading.Condition()
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()

    def _read(self):
        for raw in self.proc.stdout:
            with self._cond:
                self._lines.append(raw.decode(errors='replace').rstrip('\n'))
                self._cond.notify_all()
        with self._cond:
            self._cond.notify_all()

    def wait_for_line(self, pattern, timeout_sec):
        """Block until a line matches `pattern`; False when the deadline passes first."""
        def found():
            return any(pattern.search(line) for line in self._lines)
        with self._cond:
            return self._cond.wait_for(found, timeout=timeout_sec)

    def count_lines(self, pattern):
        with self._cond:
            return sum(1 for line in self._lines if pattern.search(line))

    def output(self):
        with self._cond:
            return '\n'.join(self._lines)

    def interrupt(self, timeout_sec):
        """SIGINT; return the exit code, or None when the process outlived `timeout_sec`."""
        self.proc.send_signal(signal.SIGINT)
        try:
            return self.proc.wait(timeout=timeout_sec)
        except subprocess.TimeoutExpired:
            return None

    def kill(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.wait()
        self._reader.join(timeout=10.0)


def write_params(path, params):
    """Write a ROS parameter file for the node named fault_manager."""
    lines = ['fault_manager:', '  ros__parameters:']
    for key, value in params.items():
        lines.append(f'    {key}: {value}')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path


def slow_commit(path, code):
    """Make every insert of `code` into the faults table of `path` take about two seconds."""
    conn = sqlite3.connect(path, isolation_level=None, timeout=30.0)
    try:
        conn.execute('CREATE TABLE IF NOT EXISTS slow_rows(x INTEGER)')
        if conn.execute('SELECT count(*) FROM slow_rows').fetchone()[0] == 0:
            conn.execute('BEGIN')
            conn.executemany('INSERT INTO slow_rows VALUES (?)', [(i,) for i in range(16000)])
            conn.execute('COMMIT')
        conn.execute(f'CREATE TRIGGER IF NOT EXISTS slow_{code} BEFORE INSERT ON faults '
                     f"WHEN NEW.fault_code = '{code}' "
                     'BEGIN SELECT count(*) FROM slow_rows a, slow_rows b; END')
    finally:
        conn.close()


def wait_write_locked(path, timeout_sec):
    """Poll until another connection holds the write lock of `path`; False at the deadline."""
    conn = sqlite3.connect(path, isolation_level=None, timeout=0.0)
    deadline = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < deadline:
            try:
                conn.execute('BEGIN IMMEDIATE')
                conn.execute('ROLLBACK')
            except sqlite3.OperationalError as e:
                if 'locked' in str(e):
                    return True
                raise
            time.sleep(0.005)
        return False
    finally:
        conn.close()


class Postgres:
    """A libpq connection through ctypes: the test image has libpq, not a Python driver."""

    _PGRES_COMMAND_OK = 1
    _PGRES_TUPLES_OK = 2
    _CONNECTION_OK = 0

    def __init__(self, conninfo):
        name = ctypes.util.find_library('pq') or 'libpq.so.5'
        self._lib = ctypes.CDLL(name)
        lib = self._lib
        lib.PQconnectdb.restype = ctypes.c_void_p
        lib.PQconnectdb.argtypes = [ctypes.c_char_p]
        lib.PQstatus.restype = ctypes.c_int
        lib.PQstatus.argtypes = [ctypes.c_void_p]
        lib.PQerrorMessage.restype = ctypes.c_char_p
        lib.PQerrorMessage.argtypes = [ctypes.c_void_p]
        lib.PQexec.restype = ctypes.c_void_p
        lib.PQexec.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        lib.PQresultStatus.restype = ctypes.c_int
        lib.PQresultStatus.argtypes = [ctypes.c_void_p]
        lib.PQresultErrorMessage.restype = ctypes.c_char_p
        lib.PQresultErrorMessage.argtypes = [ctypes.c_void_p]
        lib.PQntuples.restype = ctypes.c_int
        lib.PQntuples.argtypes = [ctypes.c_void_p]
        lib.PQnfields.restype = ctypes.c_int
        lib.PQnfields.argtypes = [ctypes.c_void_p]
        lib.PQgetvalue.restype = ctypes.c_char_p
        lib.PQgetvalue.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        lib.PQclear.argtypes = [ctypes.c_void_p]
        lib.PQfinish.argtypes = [ctypes.c_void_p]
        self._conn = lib.PQconnectdb(conninfo.encode())
        if lib.PQstatus(self._conn) != self._CONNECTION_OK:
            message = lib.PQerrorMessage(self._conn).decode(errors='replace')
            lib.PQfinish(self._conn)
            self._conn = None
            raise RuntimeError(
                f'No PostgreSQL server reachable (set ROS2_MEDKIT_TEST_PG_CONN): {message}')

    def execute(self, sql):
        """Run `sql` and return the rows as lists of strings."""
        result = self._lib.PQexec(self._conn, sql.encode())
        try:
            status = self._lib.PQresultStatus(result)
            if status not in (self._PGRES_COMMAND_OK, self._PGRES_TUPLES_OK):
                message = self._lib.PQresultErrorMessage(result).decode(errors='replace')
                raise RuntimeError(f'{sql}: {message}')
            rows = []
            for row in range(self._lib.PQntuples(result)):
                rows.append([self._lib.PQgetvalue(result, row, col).decode()
                             for col in range(self._lib.PQnfields(result))])
            return rows
        finally:
            self._lib.PQclear(result)

    def close(self):
        if self._conn is not None:
            self._lib.PQfinish(self._conn)
            self._conn = None


def pg_base_conn():
    return os.environ.get('ROS2_MEDKIT_TEST_PG_CONN', PG_DEFAULT_CONN)


def pg_schema_url(schema):
    """database_url that puts the fault manager in `schema` and names its session after it."""
    return f'{pg_base_conn()}?options=-csearch_path%3D{schema}&application_name={schema}'
