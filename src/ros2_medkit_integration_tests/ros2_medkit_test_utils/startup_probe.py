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

"""Run ``gateway_node`` as a child process to see whether it starts or refuses to.

A configuration the gateway cannot honour ends the process at startup with exit
code 1 and one FATAL line. ``launch_testing`` is built around processes that stay
up, so these cases run the executable directly under the test's own ROS domain,
one after the other.
"""

import contextlib
import json
import os
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import requests

from ros2_medkit_test_utils.constants import API_BASE_PATH, get_time_scale
from ros2_medkit_test_utils.ros_graph import wait_until

READY_LINE = 'Medkit Gateway ready on'
SANITIZER_MARKERS = ('AddressSanitizer', 'ThreadSanitizer', 'runtime error:', 'LeakSanitizer')

_AUTH_ENV = ('MEDKIT_AUTH_DISABLED', 'MEDKIT_JWT_SECRET', 'MEDKIT_CLIENTS')

JWT_SECRET = 'startup_probe_secret_key_of_at_least_32_characters'


class StartupResult:
    """What one gateway process did."""

    def __init__(self, exit_code, output, elapsed, started=False, hung=False):
        self.exit_code = exit_code
        self.output = output
        self.elapsed = elapsed
        self.started = started
        self.hung = hung

    @property
    def fatal_lines(self):
        return [line for line in self.output.splitlines() if '[FATAL]' in line]

    @property
    def sanitizer_reports(self):
        return [m for m in SANITIZER_MARKERS if m in self.output]


def closed_params(port, **overrides):
    """Parameters of a gateway that starts: auth on for every request, four clients."""
    from ros2_medkit_test_utils.role_access import client_entries
    params = {
        'server.host': '127.0.0.1',
        'server.port': port,
        'refresh_interval_ms': 1000,
        'server.http_thread_pool_size': 24,
        'sse.max_clients': 16,
        'auth.enabled': True,
        'auth.require_auth_for': 'all',
        'auth.jwt_secret': JWT_SECRET,
        'auth.clients': client_entries('probe'),
    }
    params.update(overrides)
    return params


def _nest(dotted):
    nested = {}
    for key, value in dotted.items():
        node = nested
        parts = key.split('.')
        for part in parts[:-1]:
            node = node.setdefault(part, {})
        node[parts[-1]] = value
    return nested


def _executable():
    prefix = get_package_prefix('ros2_medkit_gateway')
    return os.path.join(prefix, 'lib', 'ros2_medkit_gateway', 'gateway_node')


def _health_status(port):
    url = f'http://127.0.0.1:{port}{API_BASE_PATH}/health'
    return requests.get(url, timeout=2 * get_time_scale()).status_code


def _spawn(params, env):
    handle = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    # JSON is YAML, and writes a list holding one empty string as [""].
    json.dump({'/**': {'ros__parameters': _nest(params)}}, handle)
    handle.close()
    child_env = {k: v for k, v in os.environ.items() if k not in _AUTH_ENV}
    child_env.update(env or {})
    # A file, not a pipe: a gateway that logs more than a pipe holds would block.
    log = tempfile.TemporaryFile('w+')
    process = subprocess.Popen(
        [_executable(), '--ros-args', '--params-file', handle.name],
        stdout=log, stderr=subprocess.STDOUT, text=True, env=child_env,
    )
    return process, handle.name, log


def _finish(process, params_file, log, wait_s):
    """Wait for the process to end, killing it after ``wait_s``; return (output, hung)."""
    hung = False
    try:
        process.wait(timeout=wait_s)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
        hung = True
    log.seek(0)
    output = log.read()
    log.close()
    os.unlink(params_file)
    return output, hung


def run_must_exit(params, env=None, timeout=45.0):
    """Start the gateway and wait for it to end on its own."""
    started = time.monotonic()
    process, params_file, log = _spawn(params, env)
    output, hung = _finish(process, params_file, log, timeout * get_time_scale())
    elapsed = time.monotonic() - started
    return StartupResult(None if hung else process.returncode, output, elapsed, hung=hung)


def _output(log):
    """Read the log so far; the child shares its file offset, so no seek."""
    return os.pread(log.fileno(), os.fstat(log.fileno()).st_size, 0).decode(errors='replace')


def _answers(port):
    try:
        return _health_status(port) in (200, 401, 403)
    except requests.RequestException:
        return False


def run_must_start(params, port, env=None, timeout=45.0):
    """Start the gateway, wait until it is ready and answers HTTP, then stop it.

    ``started`` is true when the process logged its ready line, answered (any of
    200, 401, 403) and was still alive after both.
    """
    started = time.monotonic()
    process, params_file, log = _spawn(params, env)
    wait_until(
        lambda: process.poll() is not None or (READY_LINE in _output(log) and _answers(port)),
        timeout=timeout, interval=0.25)
    ready = process.poll() is None and READY_LINE in _output(log) and _answers(port)
    elapsed = time.monotonic() - started
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    output, hung = _finish(process, params_file, log, 30 * get_time_scale())
    return StartupResult(process.returncode, output, elapsed, started=ready, hung=hung)


def _stop(process, params_file, log):
    """Interrupt the process if it still runs and wait for it; return (output, hung)."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    return _finish(process, params_file, log, 30 * get_time_scale())


@contextlib.contextmanager
def running_gateway(params, port, env=None, timeout=45.0):
    """Run a gateway for the length of the ``with`` block and stop it afterwards.

    Raises ``AssertionError`` when the process exits or never answers, and, after a
    block that passed, when the stop is not clean: an exit code other than 0, a kill
    after the stop timeout or a sanitizer report.
    """
    process, params_file, log = _spawn(params, env)
    try:
        answered = wait_until(lambda: process.poll() is not None or _answers(port),
                              timeout=timeout, interval=0.25)
        if process.poll() is not None:
            raise AssertionError(f'gateway exited with {process.returncode}:\n{_output(log)}')
        if not answered:
            raise AssertionError(f'gateway did not answer in {timeout}s')
        process.medkit_log = log
        yield process
    except BaseException:
        _stop(process, params_file, log)
        raise
    output, hung = _stop(process, params_file, log)
    result = StartupResult(None if hung else process.returncode, output, 0.0, hung=hung)
    problems = []
    if result.hung:
        problems.append('killed after the stop timeout')
    elif result.exit_code != 0:
        problems.append(f'exit code {result.exit_code}')
    if result.sanitizer_reports:
        problems.append(f'sanitizer report {result.sanitizer_reports}')
    if problems:
        raise AssertionError(
            f'gateway did not stop cleanly ({", ".join(problems)}):\n{result.output[-4000:]}')


def output_so_far(process):
    """Return what a process started by ``running_gateway`` has logged up to now."""
    log = process.medkit_log
    log.flush()
    position = log.tell()
    log.seek(0)
    text = log.read()
    log.seek(position)
    return text


def assert_refused(case, result, phrase, parameter=None, fatal=1, max_seconds=40.0):
    """Assert the gateway ended with exit code 1, ``phrase`` and ``fatal`` FATAL lines.

    ``parameter`` is a text the message must name. ``fatal=None`` skips the FATAL
    count, for a refusal rclcpp raises before the gateway can log.
    """
    case.assertFalse(result.hung, f'gateway did not exit:\n{result.output}')
    case.assertEqual(result.exit_code, 1, f'exit code {result.exit_code}:\n{result.output}')
    case.assertIn(phrase, result.output)
    if parameter is not None:
        case.assertIn(parameter, result.output)
    if fatal is not None:
        case.assertEqual(
            len(result.fatal_lines), fatal,
            f'expected {fatal} FATAL line(s):\n' + '\n'.join(result.fatal_lines))
        case.assertIn(phrase, result.fatal_lines[0] if result.fatal_lines else '')
    case.assertEqual(result.sanitizer_reports, [], result.output)
    case.assertLess(result.elapsed, max_seconds * get_time_scale())
