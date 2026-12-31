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

"""The runners' deadline and process-tree keeping, driven over real fake tests.

Each fake test is a command that hangs, leaves a process behind or holds the
output pipe. The runner is started the way ctest starts it, and what is checked
is what a developer reading the log, or the next test on the machine, sees: the
report, the exit status, how long it took, and whether the processes are gone.
"""

import os
import select
import shutil
import subprocess
import sys
import textwrap
import time

import medkit_domain
from medkit_test_harness import pidfd_open
import medkit_test_watchdog
import pytest

RUNNER = os.path.join(medkit_domain.SCRIPT_DIR, 'medkit_domain_runner.py')
EXEC_WRAPPER = os.path.join(medkit_domain.SCRIPT_DIR, 'medkit_run_with_domain.py')

# A fake test's own pids go to this file, one per line, so the test can check
# afterwards that each of them is gone.
PIDS_FILE = 'pids.txt'


def ament_runner(tmp_path, command, deadline=None, timeout=120):
    env = dict(os.environ)
    env.pop(medkit_test_watchdog.DEADLINE_ENV, None)
    if deadline is not None:
        env[medkit_test_watchdog.DEADLINE_ENV] = str(deadline)
    started = time.monotonic()
    completed = subprocess.run(
        [
            sys.executable, '-u', RUNNER, str(tmp_path / 'result.xml'),
            '--package-name', 'ros2_medkit_cmake',
            '--generate-result-on-success',
            '--command',
        ] + command,
        capture_output=True, text=True, env=env, timeout=timeout, check=False,
    )
    return completed, time.monotonic() - started


def fake_test(tmp_path, body):
    """Return the command of a Python fake test; ``record(pid)`` saves a pid."""
    script = tmp_path / 'fake_test.py'
    script.write_text(textwrap.dedent(f"""\
        import os, signal, subprocess, sys, time

        PIDS = {str(tmp_path / PIDS_FILE)!r}

        def record(pid):
            with open(PIDS, 'a') as handle:
                handle.write(f'{{pid}}\\n')

        record(os.getpid())
    """) + textwrap.dedent(body))
    return [sys.executable, str(script)]


def recorded_pids(tmp_path):
    path = tmp_path / PIDS_FILE
    return [int(line) for line in path.read_text().split()] if path.exists() else []


def wait_until_gone(pids, timeout=10):
    """
    Block until every pid in *pids* exits, and return those still running.

    A pidfd becomes readable when its process exits, also when it is not a
    child of this test; a zombie counts as gone. One deadline covers all pids.
    """
    deadline = time.monotonic() + timeout
    left = []
    for pid in pids:
        try:
            fd = pidfd_open(pid)
        except ProcessLookupError:
            continue
        try:
            if not select.select([fd], [], [], max(0.0, deadline - time.monotonic()))[0]:
                left.append(pid)
        finally:
            os.close(fd)
    return left


def output_of(completed):
    return completed.stdout + completed.stderr


# -- the deadline -------------------------------------------------------------


def test_a_hanging_test_is_stopped_at_its_deadline_and_its_tree_described(tmp_path):
    command = fake_test(tmp_path, """
        print('fake test started', flush=True)
        time.sleep(600)
    """)
    completed, took = ament_runner(tmp_path, command, deadline=3)
    out = output_of(completed)
    assert completed.returncode != 0, out
    assert 'ran past its deadline of 3 s' in out, out
    assert 'fake_test.py' in out, 'the process table must name the hanging command'
    assert 'killed 1 process(es) at the deadline' in out, out
    # 3 s of test, the stacks (at most DUMP_BUDGET), the kill: well before ctest's
    # backstop at deadline + KILL_GRACE.
    assert took < 3 + medkit_test_watchdog.KILL_GRACE, took
    assert wait_until_gone(recorded_pids(tmp_path)) == []
    result = (tmp_path / 'result.xml').read_text()
    assert 'failure' in result or 'error' in result, result


def test_the_deadline_kills_a_child_that_ignores_sigterm_and_its_orphans(tmp_path):
    # The child ignores SIGTERM and starts a grandchild that it orphans, the
    # shape of a node that will not stop. Both must be gone after the deadline.
    command = fake_test(tmp_path, """
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        middle = subprocess.Popen(
            [sys.executable, '-c',
             'import os, subprocess, sys; '
             'g = subprocess.Popen(["sleep", "600"]); '
             'open(sys.argv[1], "a").write(str(g.pid) + chr(10)); '
             'os._exit(0)', PIDS])
        middle.wait()
        print('grandchild orphaned', flush=True)
        time.sleep(600)
    """)
    completed, _ = ament_runner(tmp_path, command, deadline=3)
    out = output_of(completed)
    assert 'ran past its deadline' in out, out
    pids = recorded_pids(tmp_path)
    assert len(pids) == 2, pids
    assert wait_until_gone(pids) == [], f'still running: {out}'


def stack_section(out):
    """Return the dump tools' output only: the process table above it names wchan too."""
    return out.split('stack of pid', 1)[1] if 'stack of pid' in out else ''


def skip_if_ptrace_is_refused(section):
    # Under Yama ptrace_scope 1 a tool may only attach to its own descendants,
    # unless it holds CAP_SYS_PTRACE, which CI gives the test containers.
    if 'not permitted' in section or 'Permission denied' in section:
        pytest.skip('ptrace is refused here (needs CAP_SYS_PTRACE)')


@pytest.mark.skipif(not (shutil.which('eu-stack') or shutil.which('gdb')),
                    reason='needs eu-stack or gdb')
def test_the_stack_of_a_native_process_is_printed_at_the_deadline(tmp_path):
    completed, _ = ament_runner(tmp_path, ['sleep', '600'], deadline=2)
    section = stack_section(output_of(completed))
    assert section, output_of(completed)
    skip_if_ptrace_is_refused(section)
    assert 'nanosleep' in section, section


@pytest.mark.skipif(shutil.which('py-spy') is None, reason='needs py-spy')
def test_the_stack_of_a_python_process_names_the_function_it_hangs_in(tmp_path):
    command = fake_test(tmp_path, """
        def hang_here_forever():
            time.sleep(600)
        hang_here_forever()
    """)
    completed, _ = ament_runner(tmp_path, command, deadline=2)
    section = stack_section(output_of(completed))
    assert section, output_of(completed)
    skip_if_ptrace_is_refused(section)
    assert 'hang_here_forever' in section, section


def test_without_a_deadline_the_runner_does_not_stop_the_test(tmp_path):
    command = fake_test(tmp_path, """
        time.sleep(4)
        print('finished on its own', flush=True)
    """)
    completed, _ = ament_runner(tmp_path, command)
    out = output_of(completed)
    assert completed.returncode == 0, out
    assert 'finished on its own' in out
    assert 'ran past its deadline' not in out


def test_a_test_that_ends_before_its_deadline_keeps_its_exit_status(tmp_path):
    command = fake_test(tmp_path, 'sys.exit(3)\n')
    completed, _ = ament_runner(tmp_path, command, deadline=60)
    out = output_of(completed)
    assert completed.returncode != 0, out
    assert 'return code 3' in out, out
    assert 'ran past its deadline' not in out, out


def test_the_exec_wrapper_stops_a_hanging_command_at_its_deadline(tmp_path):
    env = dict(os.environ)
    env[medkit_test_watchdog.DEADLINE_ENV] = '3'
    command = fake_test(tmp_path, 'time.sleep(600)\n')
    completed = subprocess.run(
        [sys.executable, EXEC_WRAPPER, '--'] + command,
        capture_output=True, text=True, env=env, timeout=120, check=False,
    )
    out = output_of(completed)
    assert completed.returncode == 128 + 9, out
    assert 'ran past its deadline of 3 s' in out, out
    assert wait_until_gone(recorded_pids(tmp_path)) == []


# -- what a test leaves behind ------------------------------------------------


def test_a_process_left_running_by_a_passing_test_is_reported_and_killed(tmp_path):
    # A daemon in the classic shape: forked twice, its parent gone, its output
    # away from the pipe. Without the subreaper it would belong to init, outside
    # the runner's sight, and outlive the test.
    command = fake_test(tmp_path, """
        if os.fork() == 0:
            os.setsid()
            if os.fork() == 0:
                devnull = os.open(os.devnull, os.O_RDWR)
                for fd in (0, 1, 2):
                    os.dup2(devnull, fd)
                record(os.getpid())
                time.sleep(600)
            os._exit(0)
        os.wait()
        # Wait for the grandchild's record() with a deadline, not a fixed time:
        # a slow machine must not end the command before the pid is written.
        give_up = time.monotonic() + 30
        while time.monotonic() < give_up:
            with open(PIDS) as handle:
                if len(handle.read().split()) >= 2:
                    break
            time.sleep(0.05)
    """)
    completed, _ = ament_runner(tmp_path, command, deadline=60)
    out = output_of(completed)
    assert completed.returncode == 0, 'leftovers are reported, they do not fail the test'
    pids = recorded_pids(tmp_path)
    assert len(pids) == 2, pids
    assert 'still running 5 s after the test command exited' in out, out
    assert wait_until_gone(pids) == [], out


def test_a_leftover_that_stops_on_its_own_within_linger_is_not_killed(tmp_path):
    # A child still stopping when the command exits gets LINGER seconds: here
    # it ends 1 s later by itself, writes its marker, and is not reported.
    done = tmp_path / 'done'
    command = fake_test(tmp_path, f"""
        if os.fork() == 0:
            os.setsid()
            devnull = os.open(os.devnull, os.O_RDWR)
            for fd in (0, 1, 2):
                os.dup2(devnull, fd)
            record(os.getpid())
            time.sleep(1)
            open({str(done)!r}, 'w').close()
            os._exit(0)
        give_up = time.monotonic() + 30
        while time.monotonic() < give_up:
            with open(PIDS) as handle:
                if len(handle.read().split()) >= 2:
                    break
            time.sleep(0.05)
    """)
    completed, _ = ament_runner(tmp_path, command, deadline=60)
    out = output_of(completed)
    assert completed.returncode == 0, out
    assert done.exists(), 'the child was killed before it could stop on its own: ' + out
    assert 'still running' not in out, out


def test_a_process_holding_the_output_pipe_no_longer_hangs_the_runner(tmp_path):
    # The command exits, but a child it started still holds stdout. ament reads
    # until the pipe closes, so before the watchdog the runner sat there until
    # ctest killed it at TIMEOUT. No deadline here: this is not the deadline's job.
    command = fake_test(tmp_path, """
        child = subprocess.Popen(['sleep', '600'])
        record(child.pid)
        print('command done', flush=True)
    """)
    completed, took = ament_runner(tmp_path, command, timeout=60)
    out = output_of(completed)
    assert completed.returncode == 0, out
    assert 'command done' in out
    assert f'{medkit_test_watchdog.LINGER} s after the test command exited' in out, out
    assert took < medkit_test_watchdog.LINGER + 15, took
    assert wait_until_gone(recorded_pids(tmp_path)) == []


def test_orphans_that_exit_are_reaped_not_left_as_zombies(tmp_path):
    # The runner adopts orphans; one that exits must be reaped, or it stays a
    # zombie under the runner for the rest of the test.
    probe = textwrap.dedent(f"""\
        import os, subprocess, sys, time
        sys.path.insert(0, {medkit_domain.SCRIPT_DIR!r})
        import medkit_test_watchdog
        with medkit_test_watchdog.Watchdog(None) as watchdog:
            assert watchdog.subreaper, 'not a subreaper'
            for _ in range(5):
                if os.fork() == 0:
                    if os.fork() == 0:
                        os._exit(0)
                    os._exit(0)
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                me = os.getpid()
                zombies = [p for p, (pp, st) in medkit_test_watchdog.process_table().items()
                           if pp == me and st == 'Z']
                if not zombies:
                    break
                time.sleep(0.2)
            print('zombies', len(zombies))
    """)
    completed = subprocess.run([sys.executable, '-c', probe], capture_output=True,
                               text=True, timeout=60, check=False)
    assert completed.returncode == 0, output_of(completed)
    assert 'zombies 0' in completed.stdout, output_of(completed)


def test_the_test_command_itself_is_never_reaped_behind_its_parents_back(tmp_path):
    # If the watchdog reaped the command, subprocess would read ECHILD as exit
    # code 0 and a failing test would pass. Many short failing runs make the
    # race visible if it exists.
    command = fake_test(tmp_path, 'sys.exit(7)\n')
    for _ in range(5):
        completed, _ = ament_runner(tmp_path, command, deadline=60)
        assert 'return code 7' in output_of(completed), output_of(completed)
