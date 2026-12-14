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
# Startup can take seconds on a cold, sanitizer-instrumented first run.
STARTED_TIMEOUT_SEC = 30.0
STARTED_LINE = 'ActionStatusBridge started'
STARTUP_RUNS = 80


def _read_lines(proc, lines, started):
    """Collect the process output; set `started` at the node's start line."""
    for line in proc.stdout:
        lines.append(line)
        if STARTED_LINE in line:
            started.set()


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
            reader = threading.Thread(target=_read_lines, args=(proc, lines, started))
            reader.start()
            # A signal before the constructor ran would test the default SIGINT action,
            # not a rescan: count the delay from the node's start line.
            delay = 0.6 + rng.random() * 0.4
            if not started.wait(STARTED_TIMEOUT_SEC):
                proc.kill()
            try:
                proc.wait(timeout=delay)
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
            if not started.is_set():
                failures.append((run, f'no {STARTED_LINE!r} line in {STARTED_TIMEOUT_SEC} s'))
                print(f'--- run {run} never started ---\n{out}')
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
