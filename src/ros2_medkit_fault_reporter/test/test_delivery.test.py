#!/usr/bin/env python3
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

"""FaultReporter delivery against a real fault_manager_node."""

import itertools
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
import launch_ros.actions
import launch_testing.actions
from medkit_test_harness import ManagedProcess, time_scale, wait_until
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node, NodeNameNonExistentError
from rclpy.parameter import Parameter
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ListFaults

# Loopback UDP only: this test is about delivery, and a kill or a stop can break shared memory.
# FASTDDS_BUILTIN_TRANSPORTS has no effect with the LOCALHOST range that the domain wrapper sets.
if 'fastrtps' in rclpy.get_rmw_implementation_identifier():
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SYSTEM_DEFAULT'
    fast_dds_2 = os.environ.get('ROS_DISTRO') in ('humble', 'jazzy')
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE' if fast_dds_2 else
               'FASTDDS_DEFAULT_PROFILES_FILE'] = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'loopback_udp.xml')

ALL_STATUSES = [Fault.STATUS_PREFAILED, Fault.STATUS_CONFIRMED, Fault.STATUS_HEALED]
# Outlasts the probe's 60 s readiness limit plus its 60 s warm-up limit.
PROBE_START_WAIT = 150.0
MANAGER_PARAMS = {
    'storage_type': 'memory',
    'confirmation_threshold': -1,
    'healing_enabled': True,
    'healing_threshold': 0,
}
# One FAILED of a code leaves it PREFAILED, a second one confirms it. occurrence_count stays 1: a
# repeated FAILED of an active fault is the same occurrence.
TELLS_COPIES = {'confirmation_threshold': -2}
# A copy counts when it crosses the answer. A manager that just started answers well within this.
UNHURRIED_ACK = 1.0 * time_scale()
# How late a due timer can run in a process that waits for a CPU. Upper limits on a time add it.
LATE_TIMER = 5.0 * time_scale()

WAITING = 'service is not available, reports wait for it'
BACK = 'service is available, sending the reports that waited'
RESENT = re.compile(
    r"No response for the report for '(\w+)' after ([\d.]+) s, sending attempt (\d+)")


def generate_test_description():
    fault_manager = launch_ros.actions.Node(
        package='ros2_medkit_fault_manager',
        executable='fault_manager_node',
        name='fault_manager',
        output='screen',
        parameters=[MANAGER_PARAMS],
    )
    return LaunchDescription([fault_manager, launch_testing.actions.ReadyToTest()])


def node_path(name):
    return os.path.join(get_package_prefix('ros2_medkit_fault_reporter'),
                        'lib', 'ros2_medkit_fault_reporter', name)


class Output(ManagedProcess):
    """A started process in a session of its own, with its stdout and stderr read on a thread."""

    def __init__(self, args, **kwargs):
        super().__init__(args, stop_signal=signal.SIGINT, stop_timeout=30.0, **kwargs)
        self.start()

    def exit_message(self):
        """Name the exit code and the last output lines of the ended process."""
        self.wait_exit(5.0)  # the last lines are read at EOF, just after the exit
        return f'{self.name} exited with code {self.returncode}; last output: {self.tail(10)!r}'

    def wait_for(self, predicate, timeout=60.0):
        """Return the first output line (new or already seen) for which predicate is true."""
        seen = self.wait_for_line(predicate, timeout)
        if seen is not None:
            return seen.line.rstrip()
        if self.eof_at is not None:
            raise AssertionError(self.exit_message())
        raise AssertionError(f'no matching output; saw {self.tail(10)!r}')

    def lines(self):
        return [line.rstrip() for line in self.output.splitlines()]

    def count(self, text):
        return sum(1 for line in self.lines() if text in line)

    def count_lines(self, line):
        return self.lines().count(line)


class Manager(Output):
    """A fault_manager_node process named name, so its services are /<name>/..."""

    def __init__(self, name, log_level=None, **params):
        args = [os.path.join(get_package_prefix('ros2_medkit_fault_manager'),
                             'lib', 'ros2_medkit_fault_manager', 'fault_manager_node'),
                '--ros-args', '-r', f'__node:={name}']
        if log_level is not None:
            args += ['--log-level', log_level]
        for key, value in {**MANAGER_PARAMS, **params}.items():
            args += ['-p', f'{key}:={value}']
        super().__init__(args, name=name)

    def answers_lost(self):
        """Count the answers it could not send: it had not discovered the client's reader yet."""
        return self.count('failed to send response to')

    def requests_taken(self):
        """Count the requests of every service this process took; needs log_level rcl:=debug."""
        return self.count('Service take request succeeded: true')


class Silent(Output):
    """
    A silent_manager_node named name: takes /<name>/report_fault requests, answers no report.

    kill() is SIGKILL: the process ends with no goodbye to its peers. It accepts the warm-up
    reports of a probe. With answer it accepts every request answer_delay_sec after it took it,
    and stores nothing.
    """

    def __init__(self, name, answer=False, answer_delay_sec=0.0):
        super().__init__(
            [node_path('silent_manager_node'), '--ros-args', '-r', f'__node:={name}',
             '-p', f'answer:={str(answer).lower()}',
             '-p', f'answer_delay_sec:={answer_delay_sec}'])

    def taken(self, code):
        """Count the requests for code this server took."""
        return self.count_lines(f'TAKEN {code}')

    def events(self, code):
        """
        Return the events of code this server took, in order, as '<kind> <severity> <text>'.

        All of them only once stop() has read the output to its end. Equal events in a row are
        copies of one report, sent again when an answer was lost or late, and stand here once.
        """
        start = f'EVENT {code} '
        events = (line[len(start):] for line in self.lines() if line.startswith(start))
        return [event for event, _ in itertools.groupby(events)]

    def taken_at(self, code):
        """Return the steady clock time, in seconds, at which this server first took code."""
        return float(self.wait_for(lambda line: line.startswith(f'AT {code} ')).split()[2])

    def wait_taken(self, codes, attempts=1):
        """Wait until this server has taken at least attempts requests for each code."""
        for code in codes:
            hits = 0

            def nth(line, code=code):
                nonlocal hits
                hits += line == f'TAKEN {code}'
                return hits >= attempts

            self.wait_for(nth)


def resends(probe, prefix):
    """Count the requests for codes <prefix>_<n> the probe's reporter sent again (DEBUG log)."""
    return probe.count(f"No response for the report for '{prefix}_")


class Probe(Output):
    """A delivery_probe_node process."""

    def __init__(self, log_level=None, **params):
        args = [node_path('delivery_probe_node'), '--ros-args']
        if log_level is not None:
            args += ['--log-level', f'delivery_probe:={log_level}']
        for key, value in params.items():
            args += ['-p', f'{key.replace("__", ".")}:={value}']
        super().__init__(args, name='delivery_probe')

    def wait_for(self, predicate, timeout=60.0):
        """As Output.wait_for. A NOT_READY line, naming what the probe missed, fails the wait."""
        line = super().wait_for(
            lambda line: line.startswith('NOT_READY') or predicate(line), timeout)
        if line.startswith('NOT_READY'):
            raise AssertionError(f'delivery_probe_node: {line}')
        return line

    def wait_reported(self, pending):
        """Wait for REPORTED pending=<pending> past the probe's limits: NOT_READY comes first."""
        return self.wait_for(lambda line: line == f'REPORTED pending={pending}',
                             timeout=PROBE_START_WAIT)

    def stop(self, exits_alone=False):
        if exits_alone:
            self.wait_exit(30.0)
        return super().stop()


class TestDelivery(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = Node('delivery_test_client')
        cls.lister = cls.node.create_client(ListFaults, '/fault_manager/list_faults')
        cls.asked = 0  # requests sent by ask()
        assert cls.lister.wait_for_service(timeout_sec=20.0)
        # Go files of this run only: runs in other worktrees share /tmp.
        cls.tmp = tempfile.mkdtemp(prefix='delivery_')

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)
        cls.node.destroy_node()
        rclpy.shutdown()

    def ask(self, client, request):
        """
        Call client and return the answer. Asks again when none comes.

        A request or its answer is lost while a server or a client that just started is not known
        to the other side, also after wait_for_service.
        """
        answers = []

        def answered():
            self.asked += 1
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0 * time_scale())
            if future.done():
                answers.append(future.result())
            else:
                client.remove_pending_request(future)
            return bool(answers)

        self.assertTrue(wait_until(answered, 30.0), f'no answer from {client.srv_name}')
        return answers[0]

    def faults(self, prefix, lister=None):
        """Return the faults the manager lists now whose code starts with prefix, by code."""
        req = ListFaults.Request()
        req.filter_by_severity = False
        req.statuses = ALL_STATUSES
        return {f.fault_code: f for f in self.ask(lister or self.lister, req).faults
                if f.fault_code.startswith(prefix)}

    def wait_faults(self, prefix, predicate, timeout=30.0, lister=None):
        """Return the listed faults of prefix once predicate holds for them, or at the deadline."""
        found = {}

        def listed():
            nonlocal found
            found = self.faults(prefix, lister)
            return predicate(found)

        wait_until(listed, timeout, interval=0.2)
        return found

    def wait_codes(self, prefix, codes, lister=None):
        """Return the listed faults of prefix once their codes are exactly codes."""
        found = self.wait_faults(prefix, lambda f: set(f) == set(codes), lister=lister)
        self.assertEqual(sorted(found), sorted(codes))
        return found

    def assert_stored_once(self, found, codes, manager):
        """
        Each of codes is stored as one occurrence, from one FAILED unless its answer was lost.

        For found of a TELLS_COPIES manager that has ended, so its output is complete.
        """
        self.assertEqual({code: f.occurrence_count for code, f in found.items()},
                         dict.fromkeys(codes, 1))
        copied = [code for code, f in found.items() if f.status != Fault.STATUS_PREFAILED]
        self.assertLessEqual(len(copied), manager.answers_lost(), copied)

    def assert_probe_running(self, probe):
        """Fail with the exit code and last output of the probe if its process has ended."""
        if probe.returncode is not None:
            self.fail(probe.exit_message())

    def wait_clients_gone(self, service, probe, timeout=30.0):
        """
        Wait until this node sees the probe node, then until it has no client of service.

        Return the clients still listed at the deadline. A node not seen yet has unknown
        clients, so it never counts as a node without clients.
        """
        node_name = 'delivery_probe'
        deadline = time.time() + timeout
        seen = False
        left = []
        while time.time() < deadline:
            self.assert_probe_running(probe)
            try:
                clients = self.node.get_client_names_and_types_by_node(node_name, '/')
            except NodeNameNonExistentError:
                if seen:
                    # The node left the graph: name the probe's exit once its process ends.
                    if probe.wait_exit(max(0.0, deadline - time.time())) is None:
                        self.fail(f'{node_name} left the graph while its process runs')
                    self.fail(probe.exit_message())
                clients = None
            if clients is not None:
                seen = True
                left = [n for n, _ in clients if n == service]
                if not left:
                    return left
            time.sleep(0.2)
        if not seen:
            nodes = self.node.get_node_names_and_namespaces_with_enclaves()
            named = [(ns, enclave) for name, ns, enclave in nodes if name == node_name]
            self.fail(
                f'{node_name} never seen in the graph within {timeout} s; the graph lists '
                f'{len(nodes)} nodes, {node_name} as (namespace, enclave) {named}; last probe '
                f'lines {probe.lines()[-5:]}')
        return left

    def restart_case(self, prefix, name, count, **params):
        """
        Report to a server that never answers, kill it, start a manager: each report reaches it.

        The killed server took the first request of each code, so a report arrives only if it is
        sent again.
        """
        codes = [f'{prefix}_{i}' for i in range(count)]
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        first = Silent(name)
        second = None
        probe = None
        try:
            probe = Probe(
                mode='stalled', count=count, prefix=prefix, service=f'/{name}/report_fault',
                fault_reporter__delivery__ack_timeout_sec=0.3, **params)
            probe.wait_reported(count)
            if params.get('destroy') == 'true':
                probe.wait_for(lambda line: line == 'DESTROYED')
            first.wait_taken(codes)
            first.kill()
            second = Manager(name)
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            found = self.wait_faults(prefix + '_', lambda f: len(f) == count,
                                     timeout=60.0, lister=lister)
            # The probe sends the reports, so its exit is named before the missing faults.
            self.assert_probe_running(probe)
            self.assertEqual(sorted(found), sorted(codes))
            if params.get('destroy') == 'true':
                # Once confirmed, the reports of destroyed reporters free their clients.
                self.assertEqual(self.wait_clients_gone(f'/{name}/report_fault', probe), [])
            else:
                probe.wait_for(lambda line: line == 'PENDING 0')
            self.assertEqual(probe.count('dropping '), 0,
                             [line for line in probe.lines() if 'dropping' in line])
            self.assert_probe_running(probe)
        finally:
            if probe is not None:
                probe.stop()
            first.kill()
            if second is not None:
                second.stop()
            self.node.destroy_client(lister)

    def test_reports_reach_a_restarted_manager(self):
        """Reports pending when the manager dies reach the manager started after it."""
        self.restart_case('RESTART', 'fm_restart', count=6)

    def test_raw_interfaces_reporter_sends_a_lone_report_again(self):
        """A reporter built from node interfaces without timers sends its one report again."""
        self.restart_case('RAW', 'fm_raw', count=1, reporters=1, ctor='raw')

    def test_destroyed_reporters_deliver_their_pending_reports(self):
        """The pending reports of destroyed reporters are sent until the manager confirms them."""
        self.restart_case('GONE', 'fm_gone', count=6, destroy='true')

    def test_reports_pending_at_shutdown_are_dropped_with_a_warning(self):
        """At shutdown one warning per code names the reports that are dropped."""
        count = 3
        for destroy in ('false', 'true'):
            prefix = 'DOWN_GONE' if destroy == 'true' else 'DOWN_LIVE'
            name = f'fm_down_{destroy}'
            with self.subTest(destroy=destroy):
                silent = Silent(name)
                probe = None
                try:
                    probe = Probe(
                        mode='stalled', count=count, prefix=prefix, destroy=destroy,
                        service=f'/{name}/report_fault',
                        fault_reporter__delivery__ack_timeout_sec=60.0)
                    probe.wait_reported(count)
                    if destroy == 'true':
                        probe.wait_for(lambda line: line == 'DESTROYED')
                    silent.wait_taken(f'{prefix}_{i}' for i in range(count))
                    probe.send_signal(signal.SIGINT)
                    for i in range(count):
                        probe.wait_for(
                            lambda line, i=i:
                            f"dropping 1 report(s) for '{prefix}_{i}'" in line)
                    self.assertEqual(probe.stop(exits_alone=True), 0, probe.exit_message())
                finally:
                    if probe is not None:
                        probe.stop()
                    silent.stop()

    def test_shutdown_warns_once_per_code(self):
        """The reports of one code that wait at shutdown share one warning with their number."""
        probe = Probe(mode='stalled', script='MANY:2*5 SINGLE:2', wait_service='false',
                      service='/fm_never/report_fault')
        try:
            probe.wait_for(lambda line: line == 'REPORTED pending=6')
            probe.send_signal(signal.SIGINT)
            self.assertEqual(probe.stop(exits_alone=True), 0, probe.exit_message())
            dropped = sorted(line.split('dropping ')[1] for line in probe.lines()
                             if 'dropping ' in line)
            self.assertEqual(dropped, ["1 report(s) for 'SINGLE'", "5 report(s) for 'MANY'"])
        finally:
            probe.stop()

    def test_reports_made_without_a_manager_are_stored_once(self):
        """Reports made while no manager exists are stored once each after one starts."""
        count, name = 6, 'fm_late'
        codes = [f'LATE_{i}' for i in range(count)]
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        manager = None
        probe = Probe(mode='stalled', count=count, reporters=1, prefix='LATE',
                      wait_service='false', service=f'/{name}/report_fault',
                      fault_reporter__delivery__ack_timeout_sec=UNHURRIED_ACK)
        try:
            line = probe.wait_for(lambda line: line.startswith('REPORTED'),
                                  timeout=PROBE_START_WAIT)
            self.assertEqual(line, f'REPORTED pending={count}')
            manager = Manager(name, **TELLS_COPIES)
            probe.wait_for(lambda line: line == 'PENDING 0')
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            found = self.wait_codes('LATE_', codes, lister)
            manager.stop()
            self.assert_stored_once(found, codes, manager)
            # One line when the wait starts and one when it ends, however many reports wait.
            self.assertEqual((probe.count(WAITING), probe.count(BACK)), (1, 1), probe.lines())
            self.assertEqual(probe.count('dropping '), 0, probe.lines())
        finally:
            probe.stop()
            if manager is not None:
                manager.stop()
            self.node.destroy_client(lister)

    def test_reports_after_a_killed_manager_reach_the_next_one(self):
        """
        Reports of 10 processes made after a SIGKILL are stored once each by the next manager.

        The first requests go to the dead manager, which looks alive until its lease ends. The
        next manager takes one request per code, and a second one only when its answer is lost or
        comes later than ack_timeout_sec. The test checks the sum: at most twice the number of
        codes.
        """
        processes, count, name = 10, 3, 'fm_killed'
        codes = [f'KILLED_{p}_{i}' for p in range(processes) for i in range(count)]
        go_file = os.path.join(self.tmp, 'go_killed')
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        first = Manager(name)
        second = None
        probes = []
        try:
            for p in range(processes):
                probes.append(Probe(
                    mode='stalled', count=count, reporters=1, prefix=f'KILLED_{p}',
                    service=f'/{name}/report_fault', go_file=go_file,
                    fault_reporter__delivery__ack_timeout_sec=UNHURRIED_ACK))
            for probe in probes:
                probe.wait_for(lambda line: line == 'READY', timeout=PROBE_START_WAIT)
            first.kill()
            open(go_file, 'w').close()
            for probe in probes:
                probe.wait_reported(count)
            for probe in probes:
                probe.wait_for(lambda line: line == 'SERVICE down')
            self.assertEqual([line for probe in probes for line in probe.lines()
                              if 'dropping ' in line], [])
            for probe in probes:
                probe.wait_for(lambda line: WAITING in line)
            second = Manager(name, log_level='rcl:=debug', **TELLS_COPIES)
            for probe in probes:
                probe.wait_for(lambda line: line == 'PENDING 0')
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            self.asked = 0
            found = self.wait_codes('KILLED_', codes, lister)
            second.stop()
            self.assert_stored_once(found, codes, second)
            # The manager took at least one of the ListFaults requests too, at most all of them.
            taken = second.requests_taken()
            self.assertGreaterEqual(taken, len(codes) + 1)
            self.assertLessEqual(taken, 2 * len(codes) + self.asked)
        finally:
            for probe in probes:
                probe.stop()
            first.kill()
            if second is not None:
                second.stop()
            self.node.destroy_client(lister)

    def test_an_absent_manager_uses_no_attempt(self):
        """With max_attempts 3 a report outlives an absence in which 5 attempts would fit."""
        name = 'fm_absent'
        wait = 0.5 * time_scale()
        settings = {'fault_reporter__delivery__ack_timeout_sec': wait,
                    'fault_reporter__delivery__max_backoff_sec': wait}
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        silent = Silent('fm_absent_clock')
        clock = None
        manager = None
        probe = Probe(mode='stalled', count=1, prefix='ABSENT', wait_service='false',
                      service=f'/{name}/report_fault',
                      fault_reporter__delivery__max_attempts=3, **settings)
        try:
            probe.wait_for(lambda line: line == 'REPORTED pending=1')
            # Drops its report after 5 attempts at a visible manager that never answers.
            clock = Probe(mode='stalled', count=1, prefix='CLOCK',
                          service='/fm_absent_clock/report_fault',
                          fault_reporter__delivery__max_attempts=5, **settings)
            clock.wait_for(lambda line: 'after 5 attempts' in line, timeout=PROBE_START_WAIT)
            manager = Manager(name)
            probe.wait_for(lambda line: line == 'PENDING 0')
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            self.wait_codes('ABSENT_', ['ABSENT_0'], lister)
            self.assertEqual(probe.count('dropping '), 0, probe.lines())
        finally:
            probe.stop()
            if clock is not None:
                clock.stop()
            silent.stop()
            if manager is not None:
                manager.stop()
            self.node.destroy_client(lister)

    def test_an_attempt_cut_off_by_the_manager_is_not_counted(self):
        """With max_attempts 2 the reporter makes 2 more attempts after one the manager cut off."""
        name = 'fm_cut_off'
        wait = 2.0 * time_scale()  # outlasts the stop of the first server
        go_file = os.path.join(self.tmp, 'go_cut_off')
        first = Silent(name)
        second = None
        probe = Probe(mode='stalled', count=1, prefix='CUT', log_level='debug', warm_up='true',
                      go_file=go_file, service=f'/{name}/report_fault',
                      fault_reporter__delivery__ack_timeout_sec=wait,
                      fault_reporter__delivery__max_backoff_sec=wait,
                      fault_reporter__delivery__max_attempts=2)
        try:
            first.wait_taken(['WARM_CUT_0'])
            open(go_file, 'w').close()
            first.wait_taken(['CUT_0'])
            first.stop()
            probe.wait_for(lambda line: WAITING in line)
            self.assertEqual(first.taken('CUT_0'), 1)
            second = Silent(name)
            probe.wait_for(lambda line: 'after 2 attempts, dropping the report' in line
                           and 'CUT_0' in line and 'WARM' not in line)
            # Counted at the reporter: the second server can miss a request before it knows the
            # client. Attempt 1 went to it without such a line, so attempt 2 is its second.
            resent = [int(m.group(3)) for m in map(RESENT.search, probe.lines())
                      if m and m.group(1) == 'CUT_0']
            self.assertEqual(resent, [2])
        finally:
            probe.stop()
            first.stop()
            if second is not None:
                second.stop()

    def test_waiting_codes_are_spread_over_the_ack_timeout(self):
        """A manager that appears gets the waiting codes 1 to 2 ack_timeout_sec later, spread."""
        count, name, wait = 30, 'fm_spread', 2.0
        codes = [f'SPREAD_{i}' for i in range(count)]
        server = None
        probe = Probe(mode='stalled', count=count, reporters=1, prefix='SPREAD',
                      wait_service='false', log_level='debug', service=f'/{name}/report_fault',
                      fault_reporter__delivery__ack_timeout_sec=wait)
        try:
            probe.wait_for(lambda line: line == f'REPORTED pending={count}')
            started = time.monotonic()  # the steady clock of the server
            server = Silent(name, answer=True)
            at = {code: server.taken_at(code) for code in codes}
            # A code sent again shows the time of a resend: its first request was lost.
            resent = {m.group(1) for m in map(RESENT.search, probe.lines()) if m}
            taken = sorted(at[code] for code in codes if code not in resent)
            self.assertGreater(taken[0] - started, wait, (started, taken))
            # The timer of 0.5 s sends what is due: 30 random times do not fall into one period.
            self.assertGreater(taken[-1] - taken[0], 0.4, taken)
            self.assertLess(taken[-1] - taken[0], wait + 0.5 + LATE_TIMER, taken)
        finally:
            probe.stop()
            if server is not None:
                server.stop()

    def test_a_long_ack_timeout_does_not_hide_a_new_manager(self):
        """With ack_timeout_sec 60 the reporter still sees a new manager within seconds."""
        name = 'fm_seen'
        manager = None
        probe = Probe(mode='stalled', count=1, prefix='SEEN', wait_service='false',
                      service=f'/{name}/report_fault',
                      fault_reporter__delivery__ack_timeout_sec=60.0)
        try:
            probe.wait_for(lambda line: WAITING in line)
            manager = Manager(name)
            up = probe.wait_for_line(lambda line: line == 'SERVICE up', 30.0)
            self.assertIsNotNone(up, probe.lines())
            # A timer that follows ack_timeout_sec alone fires 30 s after the report.
            back = probe.wait_for_line(lambda line: BACK in line, 10.0)
            self.assertIsNotNone(back, probe.lines())
        finally:
            probe.stop()
            if manager is not None:
                manager.stop()

    def test_a_silent_manager_is_asked_less_and_less(self):
        """
        The waits between attempts at a stopped manager are random and grow up to the limit.

        Wait n is in [ack_timeout_sec, min(max_backoff_sec, ack_timeout_sec * 2^(n-1))], seen by a
        timer of period ack_timeout_sec / 2. Once the manager runs again it stores every report.
        """
        # Without max_backoff_sec the last wait is up to 25.6 s, far above the limit checked here.
        count, name, resends = 12, 'fm_stopped', 8
        ack, longest = 0.2, 1.6
        late = ack / 2 + LATE_TIMER
        codes = [f'STOPPED_{i}' for i in range(count)]
        go_file = os.path.join(self.tmp, 'go_stopped')
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        manager = Manager(name)
        probe = Probe(mode='stalled', count=count, prefix='STOPPED', log_level='debug',
                      service=f'/{name}/report_fault', go_file=go_file,
                      fault_reporter__delivery__ack_timeout_sec=ack,
                      fault_reporter__delivery__max_backoff_sec=longest)
        try:
            probe.wait_for(lambda line: line == 'READY', timeout=PROBE_START_WAIT)
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            manager.send_signal(signal.SIGSTOP)
            os.waitpid(manager.pid, os.WUNTRACED)  # returns once the process has stopped
            open(go_file, 'w').close()
            probe.wait_reported(count)
            for code in codes:
                probe.wait_for(lambda line, code=code:
                               f"for '{code}' after" in line
                               and line.endswith(f'sending attempt {resends + 1}'))
            waits = [(int(m.group(3)) - 1, float(m.group(2)))
                     for m in map(RESENT.search, probe.lines()) if m]
            manager.send_signal(signal.SIGCONT)
            probe.wait_for(lambda line: line == 'PENDING 0')
            self.wait_codes('STOPPED_', codes, lister)
            self.assertEqual(probe.count('dropping '), 0, probe.lines())
            wrong = [(n, wait) for n, wait in waits
                     if not ack <= wait <= max(ack, min(longest, ack * 2 ** (n - 1))) + late]
            self.assertEqual(wrong, [], '(resend, wait) outside its range')
            # 60 waits or more are drawn from up to 1.6 s: some are longer than twice the first.
            self.assertTrue([wait for n, wait in waits if n >= 4 and wait > 2 * ack + ack / 2],
                            waits)
        finally:
            manager.send_signal(signal.SIGCONT)
            probe.stop()
            manager.stop()
            self.node.destroy_client(lister)

    def test_a_late_answer_counts(self):
        """An answer to an attempt counts after the next attempt was sent: 100 ms against 50 ms."""
        name = 'fm_late_answer'
        recorder = Silent(name, answer=True, answer_delay_sec=0.1)
        probe = Probe(mode='stalled', script='SLOW:2 SLOW-', service=f'/{name}/report_fault',
                      fault_reporter__local_filtering__enabled='false',
                      fault_reporter__delivery__ack_timeout_sec=0.05,
                      fault_reporter__delivery__max_backoff_sec=0.05)
        try:
            probe.wait_reported(2)
            probe.wait_for(lambda line: line == 'PENDING 0', timeout=20.0)
            recorder.stop()
            self.assertEqual(recorder.events('SLOW'), ['FAILED 2 #1', 'PASSED 0'])
        finally:
            probe.stop()
            recorder.stop()

    def test_an_unfiltered_passed_is_queued_without_a_manager(self):
        """report_passed_unfiltered is true while no manager runs, false once the queue is full."""
        name = 'fm_unfiltered'
        recorder = None
        probe = Probe(mode='stalled', wait_service='false', service=f'/{name}/report_fault',
                      script='HEAL_A! HEAL_B! HEAL_C!', fault_reporter__delivery__max_pending=2)
        try:
            probe.wait_for(lambda line: line == 'REPORTED pending=2')
            self.assertEqual(
                [line for line in probe.lines() if line.startswith('UNFILTERED')],
                ['UNFILTERED HEAL_A queued', 'UNFILTERED HEAL_B queued',
                 'UNFILTERED HEAL_C dropped'])
            recorder = Silent(name, answer=True)
            probe.wait_for(lambda line: line == 'PENDING 0')
            recorder.stop()
            self.assertEqual({code: recorder.events(code)
                              for code in ('HEAL_A', 'HEAL_B', 'HEAL_C')},
                             {'HEAL_A': ['PASSED 0'], 'HEAL_B': ['PASSED 0'], 'HEAL_C': []})
        finally:
            probe.stop()
            if recorder is not None:
                recorder.stop()

    def test_a_refused_report_is_not_sent_again(self):
        """A report the manager refuses leaves the queue with one warning, the next is stored."""
        name = 'fm_refuses'
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        manager = Manager(name)
        # Severity 99 is no severity: the manager answers accepted=false. After the warm-up no
        # answer is lost, so a second request of it could only be a resend after the answer.
        probe = Probe(mode='stalled', script='REFUSED:99 REFUSED:2', warm_up='true',
                      service=f'/{name}/report_fault',
                      fault_reporter__delivery__ack_timeout_sec=UNHURRIED_ACK)
        try:
            probe.wait_for(lambda line: line == 'PENDING 0', timeout=PROBE_START_WAIT)
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            found = self.wait_codes('REFUSED', ['REFUSED'], lister)
            self.assertEqual(found['REFUSED'].severity, 2)
            self.assertEqual(probe.count("refused the report for 'REFUSED'"), 1, probe.lines())
            manager.stop()  # its output is read to the end
            self.assertEqual(manager.count('ReportFault rejected: invalid severity 99'), 1)
        finally:
            probe.stop()
            manager.stop()
            self.node.destroy_client(lister)

    def test_burst_of_fresh_reporters_loses_nothing(self):
        """Fresh reporters that report the moment their client is ready lose no report."""
        rounds, count = 12, 24
        # Busy processes crowd the host so a request can overtake the server's match.
        load = [subprocess.Popen([sys.executable, '-c', 'while True: pass'])
                for _ in range((os.cpu_count() or 4) * 2)]
        try:
            probe = Probe(mode='burst', count=count, rounds=rounds, prefix='BURST')
            probe.wait_for(lambda line: line == 'DONE', timeout=200)
            self.assertEqual(probe.stop(exits_alone=True), 0, probe.exit_message())
        finally:
            for p in load:
                p.kill()
                p.wait()
        found = self.wait_faults('BURST_', lambda f: len(f) == rounds * count)
        self.assertEqual(
            len(found), rounds * count,
            f'{rounds * count - len(found)} of {rounds * count} reports never reached the manager')

    def test_events_of_one_code_arrive_in_order(self):
        """FAILED then PASSED reported at once on a fresh reporter ends healed for every code."""
        count = 48
        probe = Probe(mode='order', count=count, prefix='ORDER',
                      fault_reporter__local_filtering__enabled='false')
        probe.wait_for(lambda line: line.startswith('DONE'))
        probe.stop(exits_alone=True)
        found = self.wait_faults(
            'ORDER_',
            lambda f: len(f) == count and all(
                x.status == Fault.STATUS_HEALED for x in f.values()))
        self.assertEqual(len(found), count)
        wrong = sorted(c for c, f in found.items() if f.status != Fault.STATUS_HEALED)
        self.assertEqual(wrong, [], f'{len(wrong)} codes not healed: {wrong[:5]}')

    def held_burst(self, prefix, reply_queue_depth=None):
        """
        Report 100 codes from one reporter that is not spun until the manager stored them all.

        Return the number of reports sent again once the reporter is spun: after every answer
        with the default depth, at the first resend with a set depth.
        """
        count = 100  # the default reply_queue_depth; the default service queue holds 10
        go_file = os.path.join(self.tmp, f'go_{prefix}')
        params = {}
        if reply_queue_depth is not None:
            params['fault_reporter__delivery__reply_queue_depth'] = reply_queue_depth
        # The timeout outlasts the hold: once spun, a due timer resends before answers are read.
        probe = Probe(mode='held', count=count, prefix=prefix, go_file=go_file, log_level='debug',
                      fault_reporter__delivery__ack_timeout_sec=10.0, **params)
        try:
            probe.wait_reported(count)
            found = self.wait_faults(f'{prefix}_', lambda f: len(f) == count)
            self.assertEqual(len(found), count)
            open(go_file, 'w').close()
            if reply_queue_depth is None:
                probe.wait_for(lambda line: line == 'PENDING 0', timeout=60)
            else:
                probe.wait_for(lambda line: f"No response for the report for '{prefix}_" in line)
            return resends(probe, prefix)
        finally:
            probe.stop()

    def test_one_reporter_reads_every_answer_to_a_burst(self):
        """Answers to a burst of codes wait in the client until the reporter is spun."""
        self.assertEqual(self.held_burst('HELD'), 0)

    def test_a_small_reply_queue_loses_answers_to_a_burst(self):
        """With reply_queue_depth 10, answers past 10 are dropped and their reports sent again."""
        self.assertGreater(self.held_burst('SMALLQ', reply_queue_depth=10), 0)

    def test_report_queue_depth_parameter(self):
        """The depth defaults to 100, is accepted at both ends of its range, clamped past them."""
        cases = [(None, 100), (1, 1), (65536, 65536), (0, 1), (-1, 1), (65537, 65536),
                 (4294967297, 65536)]
        for value, effective in cases:
            with self.subTest(value=value):
                params = {} if value is None else {'report_fault_queue_depth': value}
                manager = Manager('fm_depth', **params)
                try:
                    line = manager.wait_for(lambda line: 'Report queue depth:' in line, timeout=30)
                    self.assertTrue(line.endswith(f'Report queue depth: {effective}'), line)
                    self.assertEqual(manager.count('report_fault_queue_depth must be in'),
                                     0 if value in (None, effective) else 1)
                finally:
                    manager.stop()

    def test_report_queue_depth_is_read_only(self):
        """Setting the depth on a running manager is refused."""
        setter = self.node.create_client(SetParameters, '/fault_manager/set_parameters')
        try:
            self.assertTrue(setter.wait_for_service(timeout_sec=20.0))
            req = SetParameters.Request()
            depth = Parameter('report_fault_queue_depth', Parameter.Type.INTEGER, 5)
            req.parameters = [depth.to_parameter_msg()]
            result = self.ask(setter, req)
            self.assertFalse(result.results[0].successful)
            self.assertIn('read-only', result.results[0].reason)
        finally:
            self.node.destroy_client(setter)

    def test_reports_wait_for_an_unresponsive_manager(self):
        """Reports made while no manager answers arrive once a manager answers."""
        count, name = 6, 'fm_wait'
        codes = [f'WAIT_{i}' for i in range(count)]
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        silent = Silent(name)
        manager = None
        probe = None
        try:
            probe = Probe(
                mode='stalled', count=count, prefix='WAIT', service=f'/{name}/report_fault',
                fault_reporter__delivery__ack_timeout_sec=0.2,
                fault_reporter__delivery__max_attempts=100)
            probe.wait_reported(count)
            # Each report outlives an ack timeout with no answer.
            silent.wait_taken(codes, attempts=2)
            silent.stop()
            manager = Manager(name)
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            found = self.wait_faults('WAIT_', lambda f: len(f) == count, lister=lister)
            self.assert_probe_running(probe)
            self.assertEqual(sorted(found), sorted(codes))
            probe.wait_for(lambda line: line == 'PENDING 0')
        finally:
            if probe is not None:
                probe.stop()
            silent.stop()
            if manager is not None:
                manager.stop()
            self.node.destroy_client(lister)

    def test_report_is_dropped_after_the_attempt_budget(self):
        """With no response, a report is sent max_attempts times, then dropped with a warning."""
        count = 4
        for attempts in (1, 3):
            name = f'fm_budget_{attempts}'
            codes = [f'BUDGET_{i}' for i in range(count)]
            go_file = os.path.join(self.tmp, f'go_{name}')
            with self.subTest(attempts=attempts):
                silent = Silent(name)
                probe = None
                try:
                    probe = Probe(
                        mode='stalled', count=count, prefix='BUDGET', warm_up='true',
                        go_file=go_file, service=f'/{name}/report_fault',
                        fence='true', fault_reporter__delivery__ack_timeout_sec=0.1,
                        fault_reporter__delivery__max_attempts=attempts)
                    # The server knows every client from here on: no request gets lost.
                    silent.wait_taken(f'WARM_{code}' for code in codes)
                    open(go_file, 'w').close()
                    probe.wait_reported(count)
                    probe.wait_for(lambda line: line == 'PENDING 0')
                    for code in codes:
                        probe.wait_for(lambda line, code=code:
                                       f"dropping the report for '{code}'" in line
                                       and f'after {attempts} attempts' in line)
                    # Each reporter sends its fence after its last attempt: the server has taken
                    # them all.
                    silent.wait_taken(f'BUDGET_FENCE_{i}' for i in range(count))
                    self.assertEqual({code: silent.taken(code) for code in codes},
                                     dict.fromkeys(codes, attempts))
                finally:
                    if probe is not None:
                        probe.stop()
                    silent.stop()

    def test_no_attempt_limit(self):
        """With max_attempts 0, the default, a report is sent for as long as nobody answers."""
        for limit in (None, 0):
            with self.subTest(max_attempts=limit):
                name = f'fm_unlimited_{limit}'.lower()
                params = {} if limit is None else {
                    'fault_reporter__delivery__max_attempts': limit}
                silent = Silent(name)
                probe = Probe(mode='stalled', count=2, prefix='UNLIMITED',
                              service=f'/{name}/report_fault',
                              fault_reporter__delivery__ack_timeout_sec=0.05,
                              fault_reporter__delivery__max_backoff_sec=0.05, **params)
                try:
                    probe.wait_reported(2)
                    silent.wait_taken(['UNLIMITED_0', 'UNLIMITED_1'], attempts=12)
                    self.assertEqual(probe.count('dropping '), 0, probe.lines())
                finally:
                    probe.stop()
                    silent.stop()

    def test_a_flood_of_one_code_leaves_room_for_the_others(self):
        """
        With the queue full, repeats of a code make room: a new code and each last state get in.

        FLOOD fills the queue of 8 alone. Every later report takes the place of one of its repeats.
        """
        name = 'fm_flood'
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        manager = None
        probe = Probe(mode='stalled', wait_service='false', service=f'/{name}/report_fault',
                      script='FLOOD:2*50 FLOOD_OTHER:2 '
                             'FLOOD_RAISED:2 FLOOD_RAISED- FLOOD_RAISED:2 '
                             'FLOOD_HEALED:2 FLOOD_HEALED-',
                      fault_reporter__local_filtering__enabled='false',
                      fault_reporter__delivery__max_pending=8)
        try:
            line = probe.wait_for(lambda line: line.startswith('REPORTED'))
            self.assertEqual(line, 'REPORTED pending=8')
            manager = Manager(name)
            probe.wait_for(lambda line: line == 'PENDING 0')
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            found = self.wait_faults('FLOOD', lambda f: len(f) == 4, lister=lister)
            self.assertEqual({c: f.status for c, f in found.items()}, {
                'FLOOD': Fault.STATUS_CONFIRMED, 'FLOOD_OTHER': Fault.STATUS_CONFIRMED,
                'FLOOD_RAISED': Fault.STATUS_CONFIRMED, 'FLOOD_HEALED': Fault.STATUS_HEALED})
            self.assertEqual(found['FLOOD'].description, '#50')
            self.assertEqual(probe.count("dropping older repeats of 'FLOOD'"), 1, probe.lines())
            self.assertEqual(probe.count('dropping '), 1, probe.lines())
        finally:
            probe.stop()
            if manager is not None:
                manager.stop()
            self.node.destroy_client(lister)

    def test_only_a_repeat_makes_room(self):
        """
        A full queue gives up its oldest repeat: same event and severity as the report after it.

        The queue holds reports 1 to 8 when 9 and 10 come, and gives up 5 and 6. It keeps 1, the
        front, 2, whose next report has another severity, and 4, a PASSED before a FAILED.
        """
        name = 'fm_repeat'
        recorder = None
        probe = Probe(mode='stalled', wait_service='false', service=f'/{name}/report_fault',
                      script='CHANGES:0*2 CHANGES:1 CHANGES- CHANGES:0*5 CHANGES-',
                      fault_reporter__local_filtering__enabled='false',
                      fault_reporter__delivery__ack_timeout_sec=UNHURRIED_ACK,
                      fault_reporter__delivery__max_pending=8)
        try:
            line = probe.wait_for(lambda line: line.startswith('REPORTED'))
            self.assertEqual(line, 'REPORTED pending=8')
            recorder = Silent(name, answer=True)
            probe.wait_for(lambda line: line == 'PENDING 0')
            recorder.stop()
            self.assertEqual(recorder.events('CHANGES'), [
                'FAILED 0 #1', 'FAILED 0 #2', 'FAILED 1 #3', 'PASSED 0',
                'FAILED 0 #7', 'FAILED 0 #8', 'FAILED 0 #9', 'PASSED 0'])
        finally:
            probe.stop()
            if recorder is not None:
                recorder.stop()

    def test_the_code_with_the_most_reports_makes_room(self):
        """Of two codes with repeats the one with more reports gives one up, not the first name."""
        name = 'fm_longest'
        recorder = None
        probe = Probe(mode='stalled', wait_service='false', service=f'/{name}/report_fault',
                      script='A_SHORT:2*3 B_LONG:2*5 C_NEW:2',
                      fault_reporter__delivery__ack_timeout_sec=UNHURRIED_ACK,
                      fault_reporter__delivery__max_pending=8)
        try:
            probe.wait_for(lambda line: line == 'REPORTED pending=8')
            recorder = Silent(name, answer=True)
            probe.wait_for(lambda line: line == 'PENDING 0')
            recorder.stop()
            self.assertEqual(
                {code: recorder.events(code) for code in ('A_SHORT', 'B_LONG', 'C_NEW')},
                {'A_SHORT': ['FAILED 2 #1', 'FAILED 2 #2', 'FAILED 2 #3'],
                 'B_LONG': ['FAILED 2 #4', 'FAILED 2 #6', 'FAILED 2 #7', 'FAILED 2 #8'],
                 'C_NEW': ['FAILED 2 #9']})
        finally:
            probe.stop()
            if recorder is not None:
                recorder.stop()

    def test_reports_of_destroyed_reporters_are_capped(self):
        """Destroyed reporters leave at most max_pending reports behind, the rest is named."""
        cap, name = 8, 'fm_orphans'
        codes = {f'ORPHAN_{i}' for i in range(12)}
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        manager = None
        # Two reporters with 6 codes each.
        probe = Probe(mode='stalled', count=len(codes), reporters=2, prefix='ORPHAN',
                      destroy='true', wait_service='false', service=f'/{name}/report_fault',
                      fault_reporter__delivery__max_pending=cap)
        try:
            probe.wait_for(lambda line: line == 'DESTROYED')
            manager = Manager(name)
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            self.wait_faults('ORPHAN_', lambda f: len(f) >= cap, lister=lister)
            # Once their reports are answered the reporters free their clients: the list is final.
            self.assertEqual(self.wait_clients_gone(f'/{name}/report_fault', probe), [])
            dropped = {m.group(1) for m in (
                re.search(r"dropping 1 report\(s\) for '(\w+)'", line)
                for line in probe.lines()) if m}
            self.assertEqual(len(dropped), len(codes) - cap, probe.lines())
            self.wait_codes('ORPHAN_', codes - dropped, lister)
        finally:
            probe.stop()
            if manager is not None:
                manager.stop()
            self.node.destroy_client(lister)

    def test_pending_reports_are_capped(self):
        """Past max_pending a new report is dropped with a warning; memory stays bounded."""
        cap, count, name = 8, 20, 'fm_cap'
        kept = [f'CAP_{i}' for i in range(cap)]
        lister = self.node.create_client(ListFaults, f'/{name}/list_faults')
        silent = Silent(name)
        manager = None
        probe = None
        try:
            probe = Probe(
                mode='stalled', count=count, reporters=1, prefix='CAP',
                service=f'/{name}/report_fault',
                fault_reporter__delivery__max_pending=cap,
                fault_reporter__delivery__ack_timeout_sec=0.3)
            probe.wait_reported(cap)
            silent.wait_taken(kept)
            silent.stop()
            manager = Manager(name)
            self.assertTrue(lister.wait_for_service(timeout_sec=20.0))
            self.wait_faults('CAP_', lambda f: len(f) >= cap, lister=lister)
            probe.wait_for(lambda line: line == 'PENDING 0')
            # With nothing pending the reporter sends nothing more: the manager's list is final.
            found = self.faults('CAP_', lister)
            self.assertEqual(probe.count('dropping the report for'), count - cap)
            # The reports kept are the first `cap`; none after them gets in.
            self.assertEqual(sorted(found), sorted(kept))
        finally:
            if probe is not None:
                probe.stop()
            silent.stop()
            if manager is not None:
                manager.stop()
            self.node.destroy_client(lister)

    def test_delivery_parameters(self):
        """Each parameter is accepted at both ends of its range; a bad value gets the default."""
        default = 'CONFIG ack=0.5 attempts=0 backoff=5 pending=1024 reply=100'
        cases = [
            ({'ack_timeout_sec': 0.05, 'max_attempts': 0, 'max_backoff_sec': 0.05,
              'max_pending': 1, 'reply_queue_depth': 1},
             'CONFIG ack=0.05 attempts=0 backoff=0.05 pending=1 reply=1'),
            ({'ack_timeout_sec': 60.0, 'max_attempts': 100, 'max_backoff_sec': 300.0,
              'max_pending': 100000, 'reply_queue_depth': 65536},
             'CONFIG ack=60 attempts=100 backoff=300 pending=100000 reply=65536'),
            ({'max_attempts': 1},
             'CONFIG ack=0.5 attempts=1 backoff=5 pending=1024 reply=100'),
            ({'reply_queue_depth': 0}, default),
            ({'reply_queue_depth': -1}, default),
            ({'reply_queue_depth': 65537}, default),
            ({'ack_timeout_sec': '.nan'}, default),
            ({'ack_timeout_sec': -1.0}, default),
            ({'ack_timeout_sec': 0.04}, default),
            ({'ack_timeout_sec': 60.5}, default),
            ({'max_attempts': -1}, default),
            ({'max_attempts': 101}, default),
            ({'max_attempts': 4294967306}, default),
            ({'max_backoff_sec': 0.04}, default),
            ({'max_backoff_sec': 300.5}, default),
            ({'max_backoff_sec': -1.0}, default),
            ({'max_backoff_sec': '.nan'}, default),
            ({'max_backoff_sec': '.inf'}, default),
            ({'max_pending': -5}, default),
            ({'max_pending': 100001}, default),
            ({'max_pending': 4294967297}, default),
        ]
        for params, expected in cases:
            with self.subTest(params=params):
                probe = Probe(mode='config', **{
                    f'fault_reporter__delivery__{k}': v for k, v in params.items()})
                line = probe.wait_for(lambda line: line.startswith('CONFIG'), timeout=30)
                self.assertEqual(probe.stop(exits_alone=True), 0, probe.exit_message())
                self.assertEqual(line, expected)
                probe.wait_exit(5.0)  # every line is read once stdout ends
                refused = [f'fault_reporter.delivery.{key} ' for key in params
                           if expected == default]
                self.assertEqual(probe.count('is out of range, using'), len(refused),
                                 probe.lines())
                for start in refused:
                    self.assertEqual(probe.count(start), 1, probe.lines())
