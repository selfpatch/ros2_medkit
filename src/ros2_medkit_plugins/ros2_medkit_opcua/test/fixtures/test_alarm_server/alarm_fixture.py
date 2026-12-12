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
Start test_alarm_server and wait until it listens.

The fixture prints READY once its listen socket is bound, and exits non-zero
when the bind fails. A port from reserve_port() is released before the fixture
binds it, so another process can take it first.
"""

import socket
import subprocess
import sys

from medkit_test_harness import ManagedProcess

# Starts on newly reserved ports before start_fixture gives up.
ATTEMPTS = 3


def reserve_port():
    """Return a free loopback TCP port. It is released, not held."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def read_log(path):
    """Return the text of a log file, or '' when it cannot be read."""
    try:
        with open(path, errors='replace') as f:
            return f.read()
    except OSError:
        return ''


def spawn(command, log_path, *, env=None, stdin=False, name=None, stop_timeout=10):
    """
    Start command in its own process group, its output written to log_path.

    Return the started ManagedProcess; its stop() ends the whole group. With
    stdin, the child's stdin is a pipe for write_stdin(), closed by stop().
    """
    return ManagedProcess(
        command, env=env, name=name, echo=False, stop_timeout=stop_timeout, log_path=log_path,
        stdin=subprocess.PIPE if stdin else subprocess.DEVNULL).start()


def stop(proc):
    """Stop a process from spawn() and its group; None (a start that failed) is skipped."""
    if proc is not None:
        proc.stop()


def _launch(server_bin, port, log_path, args, deadline):
    """Start one fixture. Return it once READY is logged, or None once it is stopped."""
    # The fixture's stdin reader ends only on EOF, which stop() gives it.
    proc = spawn([str(server_bin), '--port', str(port), *args], log_path, stdin=True,
                 name=f'test_alarm_server:{port}')
    seen, rc = proc.wait_for_line_or_exit('READY ', deadline)
    if seen is not None:
        return proc
    stopped_rc = proc.stop()
    rc = stopped_rc if rc is None else rc
    print(f'test_alarm_server on port {port} printed no READY (rc={rc}):\n'
          + read_log(log_path), file=sys.stderr)
    return None


def start_fixture(server_bin, log_path, *args, port=None, deadline=25,
                  reserve=reserve_port, attempts=ATTEMPTS):
    """
    Start the fixture and return (proc, port) once it listens, or (None, port).

    Without port, each attempt runs on a port from reserve(). With port, one
    attempt runs on that port, so a restart that must keep it fails when the
    port was taken. Every failed attempt's output goes to stderr. The log file
    holds the output of the last attempt.
    """
    if port is not None:
        return _launch(server_bin, port, log_path, args, deadline), port
    for _ in range(attempts):
        port = reserve()
        proc = _launch(server_bin, port, log_path, args, deadline)
        if proc is not None:
            return proc, port
    return None, port
