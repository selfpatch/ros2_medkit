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
"""ManagedProcess over fake children that would hang the copies it replaces.

Each child is a few lines of Python. What is checked is what a test using the
harness relies on: it returns in bounded time, no process of the child's group
is left, and the output is all there.
"""

import os
import signal
import sys
import textwrap
import time

from medkit_test_harness import ManagedProcess
import pytest

# Far above what each step needs on an idle machine, far below the ctest TIMEOUT.
BOUND_SEC = 20.0


def _child(code, **kwargs):
    return ManagedProcess([sys.executable, '-c', textwrap.dedent(code)], **kwargs)


def _alive(pid):
    """Return True while pid runs; a zombie waiting for its reaper counts as gone."""
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except FileNotFoundError:
        return False


def _wait_file(path, timeout=BOUND_SEC):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if os.path.exists(path) and os.path.getsize(path):
            with open(path) as f:
                return f.read().strip()
        time.sleep(0.05)
    raise AssertionError(f'{path} was never written')


def test_a_child_that_floods_its_output_after_the_ready_line_is_not_blocked():
    # 1 MB after the line the test waits for: the copies stopped reading there.
    with _child("""
        import sys
        print('READY', flush=True)
        for _ in range(16384):
            sys.stdout.write('x' * 63 + '\\n')
        sys.stdout.flush()
        print('DONE', flush=True)
    """, echo=False) as child:
        assert child.wait_for_line('^READY$', BOUND_SEC)
        assert child.wait_exit(BOUND_SEC) == 0
        assert child.wait_for_line('^DONE$', 0)
        assert child.output.count('x' * 63) == 16384


def test_stop_kills_a_child_that_ignores_sigterm():
    child = _child("""
        import signal, time
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        print('READY', flush=True)
        time.sleep(600)
    """, echo=False, stop_timeout=1.0)
    with child:
        assert child.wait_for_line('READY', BOUND_SEC)
        started = time.monotonic()
    assert time.monotonic() - started < 1.0 + BOUND_SEC
    assert child.returncode == -signal.SIGKILL
    assert not _alive(child.pid)


def test_stop_waits_for_a_grandchild_that_holds_the_pipe(tmp_path):
    # The `ros2 run` shape: the child is a wrapper that exits on SIGTERM; its child,
    # the node, ignores SIGTERM and holds the output pipe. Waiting for the wrapper's
    # pid and then reading the pipe to its end, as the copies did, never returns.
    pid_file = tmp_path / 'grandchild.pid'
    node = tmp_path / 'node.py'
    node.write_text(textwrap.dedent(f"""
        import os, signal, time
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        with open({str(pid_file)!r}, 'w') as f:
            f.write(str(os.getpid()))
        print('NODE UP', flush=True)
        time.sleep(600)
    """))
    child = _child(f"""
        import subprocess, sys, time
        subprocess.Popen([sys.executable, {str(node)!r}])
        time.sleep(600)
    """, echo=False, stop_timeout=1.0)
    with child:
        assert child.wait_for_line('NODE UP', BOUND_SEC)
        grandchild = int(_wait_file(pid_file))
        started = time.monotonic()
    assert time.monotonic() - started < 1.0 + BOUND_SEC
    assert not _alive(grandchild)
    assert child.eof_at is not None


def test_stop_is_quick_when_the_group_ends_on_sigterm():
    with _child('import time; print("READY", flush=True); time.sleep(600)',
                echo=False, stop_timeout=BOUND_SEC) as child:
        assert child.wait_for_line('READY', BOUND_SEC)
        started = time.monotonic()
    assert time.monotonic() - started < 5.0
    assert child.returncode == -signal.SIGTERM


def test_wait_for_line_returns_at_the_exit_not_at_the_deadline():
    with _child('print("bye")', echo=False) as child:
        started = time.monotonic()
        assert child.wait_for_line('never printed', 600) is None
        assert time.monotonic() - started < BOUND_SEC
        assert child.wait_exit(BOUND_SEC) == 0
        # The lines before the exit are all searched.
        assert child.wait_for_line('^bye$', 0)


def test_wait_for_line_gives_the_read_time_and_the_match():
    with _child('print("port 8123 bound", flush=True)', echo=False) as child:
        before = time.monotonic()
        seen = child.wait_for_line(r'port (\d+)', BOUND_SEC)
        assert seen.match.group(1) == '8123'
        assert seen.line == 'port 8123 bound\n'
        assert before - BOUND_SEC < seen.at <= time.monotonic()


def test_wait_exit_gives_none_while_the_child_runs():
    with _child('import time; time.sleep(600)', echo=False) as child:
        assert child.wait_exit(0.2) is None
        assert child.returncode is None


def test_output_is_echoed_with_the_name_and_the_tail_printed_on_failure(capfd):
    with pytest.raises(RuntimeError):
        with _child('print("hello from the child")', name='fakenode') as child:
            child.wait_exit(BOUND_SEC)
            raise RuntimeError('the test failed')
    err = capfd.readouterr().err
    assert '[fakenode] hello from the child' in err
    assert 'last 60 output lines of fakenode (exit code 0)' in err
    assert err.count('hello from the child') == 2


def test_the_tail_is_not_printed_when_the_block_succeeds(capfd):
    with _child('print("quiet")', echo=False) as child:
        child.wait_exit(BOUND_SEC)
    assert 'quiet' not in capfd.readouterr().err


def test_kill_ends_a_stopped_child_at_once():
    with _child('import time; print("READY", flush=True); time.sleep(600)',
                echo=False, stop_timeout=BOUND_SEC) as child:
        assert child.wait_for_line('READY', BOUND_SEC)
        os.kill(child.pid, signal.SIGSTOP)
        started = time.monotonic()
        assert child.kill() == -signal.SIGKILL
        assert time.monotonic() - started < 5.0


def test_stop_sends_the_stop_signal_it_was_given():
    with _child("""
        import signal, sys, time
        signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        print('READY', flush=True)
        time.sleep(600)
    """, echo=False, stop_signal=signal.SIGINT, stop_timeout=BOUND_SEC) as child:
        assert child.wait_for_line('READY', BOUND_SEC)
    assert child.returncode == 0


def test_a_callable_pattern_gets_the_line_without_its_end():
    with _child('print("REPORTED pending=3")', echo=False) as child:
        seen = child.wait_for_line(lambda line: line == 'REPORTED pending=3', BOUND_SEC)
        assert seen.match is True


def test_wait_for_line_or_exit_gives_the_exit_code_of_a_refused_start():
    with _child('import sys; print("refusing to start"); sys.exit(3)', echo=False) as child:
        assert child.wait_for_line_or_exit('READY', BOUND_SEC) == (None, 3)


def test_a_dead_grandchild_nobody_reaps_does_not_hold_up_stop(tmp_path):
    # The container shape: the wrapper exits, its child dies after it and becomes a
    # zombie under a PID 1 that never reaps. It stays in the group, but it is dead.
    # A subreaper that does not reap stands in for that PID 1.
    import ctypes
    pr_set_child_subreaper = 36
    assert ctypes.CDLL(None, use_errno=True).prctl(pr_set_child_subreaper, 1) == 0
    try:
        child = _child("""
            import subprocess, sys
            subprocess.Popen([sys.executable, '-c',
                              'import time; time.sleep(1); print("NODE DONE", flush=True)'])
            print('READY', flush=True)
        """, echo=False, stop_timeout=BOUND_SEC)
        with child:
            assert child.wait_for_line('NODE DONE', BOUND_SEC)
            time.sleep(0.5)  # the grandchild is a zombie now, under this test process
            started = time.monotonic()
        assert time.monotonic() - started < 5.0
    finally:
        ctypes.CDLL(None, use_errno=True).prctl(pr_set_child_subreaper, 0)
        try:
            while os.waitpid(-1, os.WNOHANG)[0]:
                pass
        except ChildProcessError:
            pass
