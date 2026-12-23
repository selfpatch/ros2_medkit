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
"""A child process of a test that can neither block on its output nor outlive the test.

Two hangs this removes, both of which look like a product hang in a test log:

* A child whose output pipe nobody reads blocks for good once it has written
  64 KB. Here a thread reads stdout and stderr (merged) from start to end.
* `ros2 run` starts the node as a child of its own. Waiting for the wrapper's
  pid and then reading the pipe to its end waits on the node, which may ignore
  SIGTERM. Here the child gets a session of its own, and stop() signals the
  whole group and waits until no process of the group is left.

wait_until is the shared poll for a state nothing signals.
"""

import collections
import ctypes
import errno
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

# One output line: when the reader got it (time.monotonic()), the text, the match.
Seen = collections.namedtuple('Seen', 'at line match')

_POLL_SEC = 0.05
# After SIGKILL the group is gone within milliseconds; this only bounds a stuck kernel.
_KILL_WAIT_SEC = 5.0
# After its stdin pipe is closed, a child gets this long to end on EOF before the signal.
_STDIN_EOF_WAIT_SEC = 1.0
_READER_JOIN_SEC = 5.0
_PR_SET_PDEATHSIG = 1
_LIBC = ctypes.CDLL(None, use_errno=True)
# Same number on every architecture that has the syscall (the unified table, Linux 5.3).
_SYS_PIDFD_OPEN = 434


def pidfd_open(pid):
    """
    Return a pidfd for pid; it becomes readable when the process exits.

    os.pidfd_open is missing from a CPython built against old kernel headers (the
    conda-forge builds), so the syscall is made directly then. Raises
    ProcessLookupError when pid does not exist.
    """
    if hasattr(os, 'pidfd_open'):
        return os.pidfd_open(pid)
    fd = _LIBC.syscall(_SYS_PIDFD_OPEN, ctypes.c_int(pid), ctypes.c_uint(0))
    if fd < 0:
        err = ctypes.get_errno()
        if err == errno.ESRCH:
            raise ProcessLookupError(err, os.strerror(err))
        raise OSError(err, os.strerror(err))
    return fd


def time_scale():
    """
    Return the factor the sanitizer jobs set in MEDKIT_TEST_TIME_SCALE.

    Unset, unparseable, not finite or below 1 means 1, as in medkit_test/wait_until.hpp.
    """
    try:
        scale = float(os.environ.get('MEDKIT_TEST_TIME_SCALE', '1'))
    except ValueError:
        return 1.0
    return scale if math.isfinite(scale) and scale >= 1.0 else 1.0


def wait_until(condition, timeout, interval=0.01):
    """
    Call condition until it returns a true value or timeout seconds, scaled by time_scale(), pass.

    Return True as soon as the condition holds, False if it never did. The condition is checked
    once more at the deadline. An interval below 1 ms is taken as 1 ms. The twin of
    medkit_test/wait_until.hpp, for tests that cannot import ros2_medkit_test_utils.
    """
    deadline = time.monotonic() + timeout * time_scale()
    step = max(interval, 0.001)
    while True:
        if condition():
            return True
        now = time.monotonic()
        if now >= deadline:
            return False
        # nosemgrep: medkit-test-sleep -- the interval of the shared poll
        time.sleep(min(step, deadline - now))


def _write_stderr(text):
    # sys.__stderr__, not sys.stderr: a test that replaces sys.stderr (capsys,
    # --capture=sys) would hide these lines. Under pytest's default --capture=fd
    # fd 2 itself is redirected, so they are captured too, and lost when the
    # runner kills a hung pytest.
    stream = sys.__stderr__
    if stream is None:
        return
    try:
        stream.write(text)
        stream.flush()
    except (OSError, ValueError):
        pass


def _live_members(pgid):
    """Return the pids of the processes of group pgid that are not zombies."""
    live = []
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        try:
            with open(f'/proc/{entry}/stat') as f:
                # The command name may hold spaces and parentheses: fields follow the last ')'.
                fields = f.read().rsplit(')', 1)[1].split()
        except (OSError, IndexError):
            continue
        state, pgrp = fields[0], int(fields[2])
        if pgrp == pgid and state not in ('Z', 'X'):
            live.append(int(entry))
    return live


class ManagedProcess:
    """A child process in a session of its own, with its merged output read on a thread.

    Use it as a context manager: leaving the block stops the process group, and
    an exception leaving the block also prints the last output lines.
    """

    def __init__(self, command, *, env=None, name=None, echo=True, stop_timeout=20.0,
                 stop_signal=signal.SIGTERM, tail_lines=60, die_with_parent=True,
                 stdin=subprocess.DEVNULL, log_path=None):
        self.command = [str(part) for part in command]
        self.env = env
        self.name = name or os.path.basename(self.command[0])
        self.echo = echo
        self.stop_timeout = stop_timeout
        self.stop_signal = stop_signal
        self.tail_lines = tail_lines
        self.die_with_parent = die_with_parent
        self.stdin = stdin  # subprocess.PIPE: write with write_stdin(), stop() closes it
        self.log_path = log_path  # the output is also written there, line by line
        self._log = None
        self.eof_at = None  # time.monotonic() when the output reached its end
        self._proc = None
        self._lines = []
        self._seen = threading.Condition()
        self._reader = None

    # -- lifetime ---------------------------------------------------------------

    def start(self):
        parent = os.getpid()

        def die_with_parent():
            # SIGKILL the child when the thread that started it dies, so a test
            # killed by its runner leaves no child behind. Only the child gets
            # it: a grandchild (the node under `ros2 run`) is left to stop().
            _LIBC.prctl(_PR_SET_PDEATHSIG, signal.SIGKILL)
            if os.getppid() != parent:  # the parent died before prctl
                os.kill(os.getpid(), signal.SIGKILL)

        if self.log_path is not None:
            self._log = open(self.log_path, 'w', errors='replace')
        try:
            self._proc = subprocess.Popen(
                self.command, stdin=self.stdin, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, env=self.env, start_new_session=True,
                preexec_fn=die_with_parent if self.die_with_parent else None)
        except BaseException:
            if self._log is not None:
                self._log.close()
            raise
        self._reader = threading.Thread(
            target=self._read, name=f'output of {self.name}', daemon=True)
        self._reader.start()
        return self

    def __enter__(self):
        self.start()
        try:
            self.on_started()
        except BaseException:
            # __exit__ does not run when __enter__ raises: stop the group here.
            self.stop()
            _write_stderr(self.tail_report())
            raise
        return self

    def on_started(self):
        """Run by __enter__ after start(), for a subclass's start-up checks.

        When it raises, the process group is stopped before the error leaves
        the with statement.
        """

    def __exit__(self, exc_type, exc, tb):
        self.stop()
        if exc_type is not None:
            _write_stderr(self.tail_report())
        return False

    def _read(self):
        try:
            for raw in iter(self._proc.stdout.readline, b''):
                at = time.monotonic()
                line = raw.decode(errors='replace')
                if self.echo:
                    _write_stderr(f'[{self.name}] {line.rstrip()}\n')
                if self._log is not None:
                    self._log.write(line)
                    self._log.flush()
                with self._seen:
                    self._lines.append((at, line))
                    self._seen.notify_all()
        finally:
            if self._log is not None:
                self._log.close()
            with self._seen:
                self.eof_at = time.monotonic()
                self._seen.notify_all()

    def stop(self):
        """End the whole process group and return the child's exit code.

        stop_signal (SIGTERM unless set) to the group; then wait until no process
        of the group is left, not only the child, because the child may be a
        wrapper whose own child still runs; SIGKILL to the group once
        stop_timeout has passed. A stdin pipe is closed first and the group gets
        up to 1 s to end on that EOF before the signal.
        """
        if self._proc is None:
            return None
        if self.stdin == subprocess.PIPE:
            self.close_stdin()
            if self._wait_group_gone(_STDIN_EOF_WAIT_SEC):
                return self._reap()
        self._signal_group(self.stop_signal)
        if not self._wait_group_gone(self.stop_timeout):
            _write_stderr(f'[{self.name}] still running {self.stop_timeout:.0f} s after '
                          f'{signal.Signals(self.stop_signal).name}; sending SIGKILL to its '
                          f'process group\n')
            self._signal_group(signal.SIGKILL)
            self._wait_group_gone(_KILL_WAIT_SEC)
        return self._reap()

    def kill(self):
        """SIGKILL the group (this also ends a stopped process); return the exit code."""
        if self._proc is None:
            return None
        self._signal_group(signal.SIGKILL)
        self._wait_group_gone(_KILL_WAIT_SEC)
        return self._reap()

    def _reap(self):
        try:
            rc = self._proc.wait(timeout=_KILL_WAIT_SEC)
        except subprocess.TimeoutExpired:
            rc = None
        self.close_stdin()
        self._reader.join(timeout=_READER_JOIN_SEC)
        if self._reader.is_alive():
            # Only a process that left the group (setsid, a daemon) can still hold the pipe.
            _write_stderr(f'[{self.name}] a process outside its group still holds the '
                          f'output pipe; its reader thread is left running\n')
        return rc

    def _signal_group(self, signum):
        # A session of its own makes the child the group leader: pgid == pid. Linux does
        # not reuse a pid while it is still the id of a group with a member. Once the
        # child is reaped and no member is left, the number may belong to a new
        # process, so do not signal it.
        if self._proc.poll() is not None and not _live_members(self._proc.pid):
            return
        try:
            os.killpg(self._proc.pid, signum)
        except ProcessLookupError:
            pass

    def _group_gone(self):
        self._proc.poll()  # reap the leader, or it stays in the group as a zombie
        try:
            os.killpg(self._proc.pid, 0)
        except ProcessLookupError:
            return True
        except PermissionError:
            return False
        # killpg counts zombies too. A grandchild that died after its parent is
        # reparented to PID 1, and a container's PID 1 often never reaps it: dead,
        # but in the group for good. Only a live member makes the group running.
        return not _live_members(self._proc.pid)

    def _wait_group_gone(self, timeout):
        deadline = time.monotonic() + timeout
        while not self._group_gone():
            if time.monotonic() >= deadline:
                return False
            time.sleep(_POLL_SEC)
        return True

    # -- the child --------------------------------------------------------------

    @property
    def pid(self):
        return self._proc.pid

    @property
    def returncode(self):
        """Return the child's exit code, or None while it runs."""
        return self._proc.poll()

    def write_stdin(self, text):
        """Write text to the child's stdin; needs stdin=subprocess.PIPE."""
        self._proc.stdin.write(text.encode())
        self._proc.stdin.flush()

    def close_stdin(self):
        """Close the child's stdin pipe, so a child that reads it sees its end."""
        if self._proc.stdin is not None and not self._proc.stdin.closed:
            try:
                self._proc.stdin.close()
            except OSError:  # BrokenPipeError when the child has gone
                pass

    def send_signal(self, signum):
        """Signal the child alone (not its group), as a supervisor would."""
        self._proc.send_signal(signum)

    def wait_exit(self, timeout):
        """Wait for the child to exit and its output to end; return the exit code, or None."""
        return self._wait_exit(timeout)

    def _wait_exit(self, timeout):
        deadline = time.monotonic() + timeout
        try:
            rc = self._proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            return None
        # A process the child left behind may still hold the pipe: do not wait past the deadline.
        with self._seen:
            while self.eof_at is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._seen.wait(remaining)
        return rc

    # -- output -----------------------------------------------------------------

    def wait_for_line(self, pattern, timeout):
        """Return Seen for the first output line that matches pattern, or None.

        pattern is a regex, or a callable that gets the line without its line end
        and returns a true value (then Seen.match) for a match. Lines already read
        count. None comes at the deadline, or as soon as the output has ended
        without a match, so a child that died is not waited for.
        """
        if callable(pattern):
            search = (lambda line: pattern(line.rstrip('\r\n')))
        else:
            search = re.compile(pattern).search
        deadline = time.monotonic() + timeout
        index = 0
        with self._seen:
            while True:
                while index < len(self._lines):
                    at, line = self._lines[index]
                    index += 1
                    match = search(line)
                    if match:
                        return Seen(at, line, match)
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self.eof_at is not None:
                    return None
                self._seen.wait(remaining)

    def wait_for_line_or_exit(self, pattern, timeout, exit_timeout=15.0):
        """Wait for a start-up line; return (Seen, None), (None, exit code) or (None, None).

        The exit code comes when the output ended before the line, as with a
        child that refused to start; (None, None) is the deadline.
        """
        seen = self.wait_for_line(pattern, timeout)
        if seen is None and self.eof_at is not None:
            return None, self._wait_exit(exit_timeout)
        return seen, None

    @property
    def output(self):
        """Return all output read so far, as one string."""
        with self._seen:
            return ''.join(line for _, line in self._lines)

    def tail(self, count=None):
        with self._seen:
            if count is None:
                count = self.tail_lines
            lines = self._lines[-count:] if count > 0 else []
        return ''.join(line for _, line in lines)

    def tail_report(self):
        rc = None if self._proc is None else self._proc.poll()
        return (f'--- last {self.tail_lines} output lines of {self.name} '
                f'(exit code {rc}) ---\n{self.tail()}--- end of {self.name} ---\n')
