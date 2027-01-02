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

"""A deadline and a process-tree keeper for the test the runner supervises.

ctest ends a test that overruns its TIMEOUT with SIGKILL to the process it
started. That leaves no trace of where the test hung, and every process the test
started outside that one keeps running: a node a launch test did not stop, or a
child holding the output pipe, which keeps the runner reading until ctest kills
it. The next test on the machine then shares the CPU, the ports and the shared
memory with what is left.

The watchdog closes both holes from inside the runner:

* It makes the runner a child subreaper, so a process whose parent exits is
  re-parented to the runner instead of to init, and stays in the test's tree.
  Those adopted processes are reaped here, or they would stay zombies.
* At the test's own deadline (``MEDKIT_TEST_DEADLINE``, set from the test's
  TIMEOUT by ROS2MedkitTestDomain.cmake, which raises ctest's TIMEOUT by
  ``KILL_GRACE`` so ctest only acts if the runner itself hangs) it prints the
  process tree and a stack of each process, each dump time-limited, then kills
  the tree. One code path for every distro: ctest's TIMEOUT_SIGNAL_NAME needs
  CMake 3.27, Humble has 3.22.
* Once the test command has exited, anything of its tree still running after
  ``LINGER`` seconds is reported by pid and command line and killed. That is a
  test bug to fix at its cause; the report names it, and killing it means it can
  neither hold the output pipe open nor reach into the next test.
"""

import ctypes
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

DEADLINE_ENV = 'MEDKIT_TEST_DEADLINE'

#: Seconds ctest's TIMEOUT is raised above the deadline. The stack dumps, the
#: kill and the result file all have to fit in it. Mirrored in
#: ROS2MedkitTestDomain.cmake and check_test_domains.py.
KILL_GRACE = 30

#: All stack dumps together stop after this many seconds; each one after
#: ``DUMP_TIMEOUT``. A debugger on a TSan binary can be slow, and a dump that
#: hangs must not become the new timeout.
DUMP_BUDGET = 20
DUMP_TIMEOUT = 10

#: Seconds the test's processes may outlive the test command before they are
#: reported and killed.
LINGER = 5

#: How often the watchdog looks at the tree.
POLL = 0.5

_PR_SET_CHILD_SUBREAPER = 36
_PREFIX = '[medkit-watchdog]'


def deadline_from_environ(environ=None):
    """Return the deadline in seconds from the environment, or None."""
    value = (os.environ if environ is None else environ).get(DEADLINE_ENV, '').strip()
    if not value:
        return None
    try:
        seconds = float(value)
    except ValueError:
        print(f'{_PREFIX} ignoring {DEADLINE_ENV}={value!r}: not a number',
              file=sys.stderr, flush=True)
        return None
    return seconds if seconds > 0 else None


def become_subreaper():
    """Adopt the orphans of the tree below this process. False where unsupported."""
    if not sys.platform.startswith('linux'):
        return False
    try:
        libc = ctypes.CDLL(None, use_errno=True)
        return libc.prctl(_PR_SET_CHILD_SUBREAPER, 1, 0, 0, 0) == 0
    except (OSError, AttributeError):
        return False


def _read_stat(pid):
    """Return (ppid, state) of *pid* from /proc, or None if it is gone."""
    try:
        with open(f'/proc/{pid}/stat', 'rb') as handle:
            data = handle.read()
    except OSError:
        return None
    # The command name sits in parentheses and may itself hold spaces or ')'.
    fields = data[data.rfind(b')') + 2:].split()
    try:
        return int(fields[1]), fields[0].decode()
    except (IndexError, ValueError):
        return None


def process_table():
    """Return {pid: (ppid, state)} for every process this one can see."""
    table = {}
    for entry in os.listdir('/proc'):
        if entry.isdigit():
            stat = _read_stat(int(entry))
            if stat is not None:
                table[int(entry)] = stat
    return table


def descendants(root, table=None):
    """Return the pids below *root*, parents before their children."""
    table = process_table() if table is None else table
    children = {}
    for pid, (ppid, _state) in table.items():
        children.setdefault(ppid, []).append(pid)
    found = []
    queue = list(children.get(root, []))
    while queue:
        pid = queue.pop(0)
        found.append(pid)
        queue.extend(children.get(pid, []))
    return found


def command_line(pid, limit=300):
    """Return the command line of *pid*, cut to *limit* characters."""
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as handle:
            raw = handle.read()
    except OSError:
        return '<gone>'
    text = raw.replace(b'\0', b' ').decode(errors='replace').strip()
    if not text:
        try:
            with open(f'/proc/{pid}/comm') as handle:
                text = f'[{handle.read().strip()}]'
        except OSError:
            text = '<gone>'
    return text if len(text) <= limit else text[:limit] + '...'


def _wait_channel(pid):
    try:
        with open(f'/proc/{pid}/wchan') as handle:
            return handle.read().strip() or '-'
    except OSError:
        return '?'


def _is_python(pid):
    try:
        return os.path.basename(os.readlink(f'/proc/{pid}/exe')).startswith('python')
    except OSError:
        return False


class Watchdog:
    """Keep the tree below this process: reap, enforce a deadline, kill leftovers.

    Use around the code that starts the test command, on the main thread::

        with Watchdog(deadline, started=start_time):
            run_the_test()

    The test command is recognised as the processes started with
    ``subprocess.Popen`` from the main thread while the watchdog runs.
    """

    def __init__(self, deadline, started=None, out=None):
        self.deadline = deadline
        self.started = time.monotonic() if started is None else started
        self.out = out
        self.fired = False
        self._commands = []
        self._helpers = set()
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = None
        self._original_popen = None
        self._exited_at = None
        self.subreaper = False

    # -- output ---------------------------------------------------------------

    def _say(self, text):
        print(f'{_PREFIX} {text}', file=self.out or sys.stdout, flush=True)

    # -- setup ----------------------------------------------------------------

    def __enter__(self):
        self.subreaper = become_subreaper()
        watchdog = self
        original = subprocess.Popen
        self._original_popen = original

        class _TrackedPopen(original):

            def __init__(self, *args, **kwargs):
                if threading.current_thread() is not threading.main_thread():
                    super().__init__(*args, **kwargs)
                    return
                # Held from the fork until the pid is recorded: a command that
                # exits at once would otherwise be a zombie the reaper does not
                # yet know to leave alone.
                with watchdog._lock:
                    super().__init__(*args, **kwargs)
                    watchdog._commands.append(self)

        subprocess.Popen = _TrackedPopen
        self._thread = threading.Thread(target=self._run, name='medkit-watchdog', daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *_exc):
        self._stop.set()
        self._thread.join()
        subprocess.Popen = self._original_popen
        # The command has exited (the code that started it waited for it). A
        # child still stopping on its own gets LINGER seconds from that exit,
        # as while the loop ran; only what still runs after that is killed.
        if not self.fired:
            self._wait_for_leftovers()
        self.kill_leftovers(f'{LINGER:.0f} s after the test command exited')
        self._reap()
        return False

    def _leftovers(self, table=None):
        table = process_table() if table is None else table
        command_pids = self._command_pids()
        return [pid for pid in descendants(os.getpid(), table)
                if pid not in self._helpers and pid not in command_pids
                and table[pid][1] != 'Z']

    def _wait_for_leftovers(self):
        """Wait up to LINGER s from the command's exit for its leftovers to end."""
        exited_at = self._exited_at if self._exited_at is not None else time.monotonic()
        while self._leftovers() and time.monotonic() - exited_at < LINGER:
            self._reap()
            time.sleep(POLL)

    # -- the loop -------------------------------------------------------------

    def _run(self):
        while not self._stop.wait(POLL):
            self._reap()
            if self.fired:
                continue
            if self.deadline is not None and time.monotonic() - self.started >= self.deadline:
                self._fire()
                continue
            self._check_linger()

    def _command_pids(self):
        with self._lock:
            return {proc.pid for proc in self._commands}

    def _reap(self):
        """Reap adopted processes that have exited, never the test command itself.

        The test command is waited for by the code that started it; reaping it
        here would hand that code ECHILD, which subprocess reads as exit code 0.
        """
        if not self.subreaper:
            return
        me = os.getpid()
        with self._lock:
            keep = {proc.pid for proc in self._commands} | self._helpers
            for pid, (ppid, state) in process_table().items():
                if ppid == me and state == 'Z' and pid not in keep:
                    try:
                        os.waitpid(pid, os.WNOHANG)
                    except ChildProcessError:
                        pass

    def _check_linger(self):
        with self._lock:
            commands = list(self._commands)
        if not commands or any(proc.poll() is None for proc in commands):
            self._exited_at = None
            return
        if self._exited_at is None:
            self._exited_at = time.monotonic()
            return
        if time.monotonic() - self._exited_at >= LINGER:
            self.kill_leftovers(f'{LINGER:.0f} s after the test command exited')
            self._exited_at = None

    # -- actions --------------------------------------------------------------

    def _tree(self):
        keep = self._helpers
        return [pid for pid in descendants(os.getpid()) if pid not in keep]

    def describe(self, pids, table):
        for pid in pids:
            ppid, state = table.get(pid, ('?', '?'))
            self._say(f'  pid {pid} ppid {ppid} state {state} '
                      f'wchan {_wait_channel(pid)}: {command_line(pid)}')

    def _fire(self):
        self.fired = True
        table = process_table()
        pids = [pid for pid in descendants(os.getpid(), table) if pid not in self._helpers]
        self._say(
            f'the test ran past its deadline of {self.deadline:.0f} s (its ctest TIMEOUT); '
            f'{len(pids)} process(es) are still running. Their stacks follow, then they '
            'are killed.')
        self.describe(pids, table)
        self.dump_stacks(pids)
        killed = self.kill(pids)
        self._say(f'killed {killed} process(es) at the deadline.')

    def dump_stacks(self, pids):
        """Print a stack of each pid: py-spy for Python, eu-stack or gdb otherwise."""
        py_spy = shutil.which('py-spy')
        eu_stack = shutil.which('eu-stack')
        gdb = shutil.which('gdb')
        if not (py_spy or eu_stack or gdb):
            self._say('no stacks: none of py-spy, eu-stack or gdb is installed.')
            return
        budget_end = time.monotonic() + DUMP_BUDGET
        for index, pid in enumerate(pids):
            remaining = budget_end - time.monotonic()
            if remaining <= 1:
                self._say(f'no stacks for the last {len(pids) - index} process(es): '
                          f'the {DUMP_BUDGET} s budget for stacks is used up.')
                return
            if py_spy and _is_python(pid):
                command = [py_spy, 'dump', '--pid', str(pid)]
            elif eu_stack:
                command = [eu_stack, '-p', str(pid)]
            elif gdb:
                command = [gdb, '-p', str(pid), '-batch', '-nx',
                           '-ex', 'thread apply all bt']
            else:
                continue
            self._say(f'stack of pid {pid} ({os.path.basename(command[0])}):')
            self._run_helper(command, min(DUMP_TIMEOUT, remaining))

    def _run_helper(self, command, timeout):
        try:
            helper = self._original_popen(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL)
        except OSError as error:
            self._say(f'  could not run {command[0]}: {error}')
            return
        self._helpers.add(helper.pid)
        try:
            output, _ = helper.communicate(timeout=timeout)
        except subprocess.TimeoutExpired:
            helper.kill()
            output, _ = helper.communicate()
            self._say(f'  {os.path.basename(command[0])} did not finish in {timeout:.0f} s.')
        finally:
            self._helpers.discard(helper.pid)
        text = output.decode(errors='replace').rstrip()
        for line in text.splitlines():
            print(f'    {line}', file=self.out or sys.stdout)
        sys.stdout.flush()

    def kill(self, pids):
        """SIGKILL *pids*, then whatever the tree grows until it is empty or 5 s pass."""
        killed = 0
        deadline = time.monotonic() + 5
        targets = list(pids)
        while targets:
            for pid in targets:
                try:
                    os.kill(pid, signal.SIGKILL)
                    killed += 1
                except ProcessLookupError:
                    pass
            if time.monotonic() >= deadline:
                break
            time.sleep(0.1)
            self._reap()
            table = process_table()
            targets = [pid for pid in descendants(os.getpid(), table)
                       if pid not in self._helpers and table[pid][1] != 'Z']
        return killed

    def kill_leftovers(self, when):
        """Report and kill the tree, if anything of it is still running."""
        table = process_table()
        pids = self._leftovers(table)
        if not pids:
            return 0
        self._say(
            f'{len(pids)} process(es) the test started were still running {when}. '
            'A test must stop what it starts; they are killed now:')
        self.describe(pids, table)
        return self.kill(pids)
