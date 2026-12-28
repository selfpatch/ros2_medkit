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

# Fixtures for test-waits.yml: each `ruleid:` line must match, each `ok:` must not.
# The rules include test paths only; --test runs them on this file regardless.
import asyncio
import os
import signal
import subprocess
import threading
import time
from time import sleep

import launch
import launch.actions
from launch.actions import TimerAction
from ros2_medkit_test_utils.ros_graph import wait_until


def fixed_wait():
    # ruleid: medkit-test-sleep
    time.sleep(2.0)
    # ruleid: medkit-test-sleep
    sleep(2.0)


async def fixed_async_wait():
    # ruleid: medkit-test-sleep
    await asyncio.sleep(1.0)


# Every sleep fails, whatever the loop around it: a poll goes through wait_until.
def polls_by_hand(ready, procs, deadline):
    while not ready():
        # ruleid: medkit-test-sleep
        time.sleep(0.1)
    for _ in procs:
        while not ready():
            # ruleid: medkit-test-sleep
            time.sleep(0.1)
    while time.monotonic() < deadline:
        try:
            if ready():
                return True
        except OSError:
            pass
        # ruleid: medkit-test-sleep
        time.sleep(0.1)
    return False


def fixed_loops(n=0):
    end = time.monotonic() + 5
    while time.monotonic() < end and n < 3:
        # ruleid: medkit-test-sleep
        time.sleep(1)
        n += 1


def event_waits(stop, done, connected, processed):
    # ruleid: medkit-test-sleep
    stop.wait(0.02)
    # ruleid: medkit-test-sleep
    stop.wait(timeout=0.02)
    # ruleid: medkit-test-sleep
    threading.Event().wait(1)
    # ruleid: medkit-test-sleep
    threading.Event().wait(timeout=1)
    # ok: medkit-test-sleep
    done.wait(timeout=deadline_left())
    # ok: medkit-test-sleep
    assert connected.wait(timeout=5)
    # ok: medkit-test-sleep
    if not connected.wait(5):
        raise AssertionError('never connected')
    # ok: medkit-test-sleep
    was_set = connected.wait(timeout=5)
    # ok: medkit-test-sleep
    return was_set and connected.wait(5)
    if stop is not None:
        # ruleid: medkit-test-sleep
        stop.wait(timeout=1)
    # ruleid: medkit-test-sleep
    processed.wait(1)


def event_waits_in_loops(stop, keep_going):
    # Only a wait in the condition is read; one in the body is a sleep.
    while keep_going():
        # ruleid: medkit-test-sleep
        stop.wait(1)
    # ok: medkit-test-sleep
    while not stop.wait(0.5):
        keep_going()


def process_waits(running, server_proc, launcher):
    # ok: medkit-test-sleep
    server_proc.wait(5)
    # ok: medkit-test-sleep
    launcher.gateway_process.wait(timeout=5)
    proc = subprocess.Popen(['true'])
    # ok: medkit-test-sleep
    proc.wait(5)
    # ok: medkit-test-sleep
    proc.wait(timeout=5)
    running.terminate()
    # ok: medkit-test-sleep
    running.wait(timeout=5)
    running.kill()
    # ok: medkit-test-sleep
    running.wait(5)
    running.send_signal(2)
    # ok: medkit-test-sleep
    running.wait(timeout=5)
    try:
        # ok: medkit-test-sleep
        running.wait(timeout=5)
    except subprocess.TimeoutExpired:
        pass


def deadline_left():
    return 1.0


def polls(ready):
    # ok: medkit-test-sleep
    return wait_until(lambda: ready(), timeout=10.0)


def pacing():
    # nosemgrep: medkit-test-sleep -- paces the fake publisher at 10 Hz
    time.sleep(0.1)


def unbounded(proc, cmd):
    # ruleid: medkit-test-wait-without-timeout
    proc.communicate()
    # ruleid: medkit-test-wait-without-timeout
    proc.wait()
    # ruleid: medkit-test-wait-without-timeout
    subprocess.run(cmd, check=True)
    # ruleid: medkit-test-wait-without-timeout
    proc.communicate(b'x')
    # ruleid: medkit-test-wait-without-timeout
    subprocess.run(cmd, timeout=None)
    # ruleid: medkit-test-wait-without-timeout
    proc.wait(None)
    # ruleid: medkit-test-wait-without-timeout
    proc.wait(timeout=None)
    # ruleid: medkit-test-wait-without-timeout
    proc.communicate(timeout=None)
    # ok: medkit-test-wait-without-timeout
    proc.communicate(timeout=10)
    # ok: medkit-test-wait-without-timeout
    proc.wait(timeout=10)
    # ok: medkit-test-wait-without-timeout
    subprocess.run(cmd, check=True, timeout=30)


def killed(proc, process, gateway_proc):
    proc.kill()
    # ok: medkit-test-wait-without-timeout
    proc.wait()
    gateway_proc.kill()
    gateway_proc.stdout.close()
    # ok: medkit-test-wait-without-timeout
    gateway_proc.wait()
    os.killpg(process.pid, signal.SIGKILL)
    # ok: medkit-test-wait-without-timeout
    process.wait()
    # A grandchild holding the pipe open still blocks it.
    # ruleid: medkit-test-wait-without-timeout
    proc.communicate()


def killed_another(proc, gateway_proc):
    os.killpg(gateway_proc.pid, signal.SIGKILL)
    # A kill of another process does not reap this one.
    # ruleid: medkit-test-wait-without-timeout
    proc.wait()


def not_processes(listener, barrier, ready, cmd):
    # ok: medkit-test-wait-without-timeout
    listener.wait()
    # ok: medkit-test-wait-without-timeout
    barrier.wait()
    # ok: medkit-test-wait-without-timeout
    ready.wait()
    child = subprocess.Popen(cmd)
    # ruleid: medkit-test-wait-without-timeout
    child.wait()
    # ruleid: medkit-test-wait-without-timeout
    subprocess.Popen(cmd).wait()


def launch_nodes(nodes, gateway):
    # ruleid: medkit-test-timer-action-start-delay
    delayed = TimerAction(period=2.0, actions=nodes)
    # ruleid: medkit-test-timer-action-start-delay
    qualified = launch.actions.TimerAction(period=2.0, actions=nodes)
    # ok: medkit-test-timer-action-start-delay
    started = launch.LaunchDescription(nodes)
    return [gateway, delayed, qualified, started]
