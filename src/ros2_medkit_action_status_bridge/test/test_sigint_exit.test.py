#!/usr/bin/env python3
# Copyright 2026 mfaferek93, bburda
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

"""The bridge exits with code 0 on SIGINT, wherever the signal lands."""

import os
import random
import signal
import subprocess
import threading
import unittest

from ament_index_python.packages import get_package_prefix
import launch
import launch_testing.actions

RUNS = 40
STARTUP_RUNS = 80
STARTUP_TIMEOUT = 10 * float(os.environ.get('MEDKIT_TEST_TIME_SCALE', '1'))


def _read_output(proc, lines, started, settled):
    """Collect the output; ``settled`` is set at the 'started' line or at its end."""
    for line in proc.stdout:
        lines.append(line)
        if 'ActionStatusBridge started' in line:
            started.set()
            settled.set()
    # End of output: the process has exited (or closed its output), so it will
    # never log 'started'. A bridge that dies at startup ends the wait at once
    # instead of after STARTUP_TIMEOUT on every run.
    settled.set()


def generate_test_description():
    # The bridge runs are spawned by the test body; this idle process keeps the
    # launch alive while they do.
    idle = launch.actions.ExecuteProcess(cmd=['sleep', '600'])
    return launch.LaunchDescription([idle, launch_testing.actions.ReadyToTest()])


class TestSigintExit(unittest.TestCase):

    def test_sigint_during_rescan_exits_cleanly(self):
        """SIGINT lands in a rescan on every run; each run must exit 0."""
        exe = os.path.join(
            get_package_prefix('ros2_medkit_action_status_bridge'),
            'lib', 'ros2_medkit_action_status_bridge', 'action_status_bridge_node')
        rng = random.Random(7)
        failures = []
        for run in range(RUNS):
            # A 1 ms rescan period keeps the node inside rescan_actions() or
            # reconcile_pending() almost continuously.
            proc = subprocess.Popen(
                [exe, '--ros-args', '-p', 'rescan_period_sec:=0.001',
                 '-p', 'retry_period_sec:=0.001'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            lines = []
            started = threading.Event()
            settled = threading.Event()
            reader = threading.Thread(
                target=_read_output, args=(proc, lines, started, settled), daemon=True)
            reader.start()
            # The node logs 'started' from its constructor, while main() still holds
            # SIGINT, so a signal sent from here on cannot end the process before
            # the bridge's own handling runs. A fixed delay from spawn raced a slow
            # sanitizer start: the signal arrived before main() and the run exited -2.
            ended_first = settled.wait(timeout=STARTUP_TIMEOUT) and not started.is_set()
            if started.is_set():
                try:
                    proc.wait(timeout=0.6 + rng.random() * 0.4)
                except subprocess.TimeoutExpired:
                    pass
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=30)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            reader.join()
            out = ''.join(lines)
            if ended_first:
                failures.append((run, f'exited {proc.returncode} before it started'))
                print(f'--- run {run} exited {proc.returncode} before it started ---\n{out}')
            elif not started.is_set():
                failures.append((run, 'not started'))
                print(f'--- run {run} did not start in {STARTUP_TIMEOUT} s ---\n{out}')
            elif proc.returncode != 0:
                failures.append((run, proc.returncode))
                print(f'--- run {run} exited {proc.returncode} ---\n{out}')
        self.assertEqual(
            failures, [], f'{len(failures)} of {RUNS} runs did not exit 0 (run, code): {failures}')

    def test_sigint_during_startup_exits_cleanly(self):
        """SIGINT within the first milliseconds, while the constructor scans."""
        exe = os.path.join(
            get_package_prefix('ros2_medkit_action_status_bridge'),
            'lib', 'ros2_medkit_action_status_bridge', 'action_status_bridge_node')
        rng = random.Random(11)
        failures = []
        for run in range(STARTUP_RUNS):
            proc = subprocess.Popen(
                [exe], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            # Spread the signal over the whole startup, from before main() blocks
            # it to well after the first scan.
            delay = rng.random() * 0.25
            try:
                proc.wait(timeout=delay)
            except subprocess.TimeoutExpired:
                pass
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            try:
                out, _ = proc.communicate(timeout=30)
            except subprocess.TimeoutExpired:
                proc.kill()
                out, _ = proc.communicate()
            # -2: SIGINT before main() blocked it; the default action ends the
            # process and no bridge code runs.
            if proc.returncode not in (0, -signal.SIGINT):
                failures.append((run, round(delay, 3), proc.returncode))
                print(f'--- run {run}, signal at {delay:.3f} s, exit {proc.returncode} ---\n{out}')
        self.assertEqual(
            failures, [],
            f'{len(failures)} of {STARTUP_RUNS} runs aborted (run, delay, code): {failures}')
