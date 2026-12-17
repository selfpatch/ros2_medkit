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

"""Drive ``ghost_node_injector`` (demo_nodes/ghost_node_injector.cpp) and read a ROS graph.

``--leftover`` leaves a real node's leftover in every graph on the domain; ``--ghost`` and
``--backed`` build the same empty-enclave shape for a node no graph saw running.
"""

import os
import queue
import re
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from rclpy.node import NodeNameNonExistentError

from ros2_medkit_test_utils.ros_graph import wait_until

PACKAGE = 'ros2_medkit_integration_tests'


def fixture_path(name):
    """Absolute path of an executable this package installs next to its demo nodes."""
    path = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, name)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'test fixture not installed: {path}')
    return path


def split_fqn(fqn):
    """(name, namespace) of a fully qualified node name, as a ROS graph reports them."""
    namespace, _, name = fqn.rpartition('/')
    return name, namespace or '/'


def observed_enclaves(node, fqn):
    """Enclave of every entry `node`'s ROS graph lists for `fqn`, in graph order."""
    name, namespace = split_fqn(fqn)
    entries = node.get_node_names_and_namespaces_with_enclaves()
    return [
        enclave
        for node_name, node_namespace, enclave in entries
        if node_name == name and node_namespace == namespace
    ]


def wait_observed(node, fqn, predicate, timeout):
    """Poll `node`'s graph until `predicate(enclaves of fqn)` holds; return whether it did.

    Like every wait in this module, `timeout` is already scaled by the caller.
    """
    return bool(wait_until(lambda: predicate(observed_enclaves(node, fqn)),
                           timeout=max(0.0, timeout), interval=0.05, scale=False))


def wait_marker_listed(node, fqn, timeout):
    """Wait until `node`'s graph lists the leftover marker of `fqn`; return whether it does.

    The marker is the last endpoint LeftoverNode creates, and the sample that lists it is
    the participant's last one before the announce (``capture_leftover_message()`` in the
    injector finds that sample by the same endpoint). A sample that only lists the node
    can be an earlier one, and the last can still arrive after the announce and replace it.
    """
    name, namespace = split_fqn(fqn)
    marker = f'{fqn}/leftover_marker'

    def listed():
        try:
            topics = node.get_publisher_names_and_types_by_node(name, namespace)
        except NodeNameNonExistentError:
            return False
        return any(topic == marker for topic, _ in topics)

    wait_until(listed, timeout=max(0.0, timeout), interval=0.05, scale=False)
    return listed()


def wait_running(node, fqns, timeout):
    """Wait until `node`'s graph lists every node in `fqns` running; return those it does not."""
    deadline = time.monotonic() + timeout
    return [fqn for fqn in fqns
            if not wait_observed(node, fqn, lambda enclaves: '/' in enclaves,
                                 deadline - time.monotonic())]


def participant_listed(node, participant_gid):
    """Whether `node`'s graph still has the participant with GID `participant_gid` (hex).

    rclpy lists no participants, so this looks for the participant's own
    ``ros_discovery_info`` writer: every participant has one, it lives until the
    participant is destroyed, and its endpoint GID starts with the participant's
    12-byte GUID prefix.
    """
    prefix = participant_gid[:24]
    return any(
        bytes(info.endpoint_gid[:12]).hex() == prefix
        for info in node.get_publishers_info_by_topic('ros_discovery_info', no_mangle=True))


def wait_participant_listed(node, participant_gid, timeout):
    """Wait until `node`'s graph lists the participant; return whether it does.

    GET /apps listing a node shows the gateway discovered it, not this process: under
    sanitizers this process can see the participant seconds later.
    """
    wait_until(lambda: participant_listed(node, participant_gid),
               timeout=timeout, interval=0.05, scale=False)
    return participant_listed(node, participant_gid)


def wait_departed(node, fqns, timeout, participant_gid):
    """Wait until `node`'s graph lists neither `fqns` nor their participant; return what is left.

    A late discovery sample must reach a graph after the participant's departure did. One
    that arrives first is filed under the participant that is still there, and the departure
    then drops it with the rest, so that graph never shows the leftover. The nodes going
    missing is not enough: the fixture destroys its node before its context, so the node
    removal can arrive while the participant is still known.
    """
    deadline = time.monotonic() + timeout
    for fqn in fqns:
        wait_observed(node, fqn, lambda enclaves: not enclaves, deadline - time.monotonic())
    wait_until(lambda: not participant_listed(node, participant_gid),
               timeout=max(0.0, deadline - time.monotonic()), interval=0.05, scale=False)
    left = [fqn for fqn in fqns if observed_enclaves(node, fqn)]
    if participant_listed(node, participant_gid):
        left.append(f'participant {participant_gid}')
    return left


def stop_process(proc, timeout):
    """SIGTERM `proc` and wait for it, killing it if it outlives `timeout`."""
    if proc is None or proc.poll() is not None:
        return
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=10)


class _FixtureProcess:
    """One ghost_node_injector process, its output collected line by line."""

    def __init__(self, args, env=None):
        self.proc = subprocess.Popen(
            [fixture_path('ghost_node_injector')] + args, env=env,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self._lines = queue.Queue()
        self._output = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            self._output.append(line)
            self._lines.put(line)

    def wait_line(self, pattern, timeout):
        """Return the first match of `pattern` on a line printed from now on, or None."""
        regex = re.compile(pattern)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                line = self._lines.get(timeout=0.1)
            except queue.Empty:
                if self.proc.poll() is not None and self._lines.empty():
                    return None
                continue
            match = regex.search(line)
            if match:
                return match
        return None

    def send(self, command):
        self.proc.stdin.write(command + '\n')
        self.proc.stdin.flush()

    def output(self):
        """Return what the process printed, then whether it runs and where its threads wait."""
        return f"{''.join(self._output) or '(no output)'}\n[ghost_node_injector {self.status()}]"

    def status(self):
        """Return the exit code, or each thread's name, state and kernel wait channel."""
        code = self.proc.poll()
        if code is not None:
            return f'exited with code {code}'
        threads = []
        task_dir = f'/proc/{self.proc.pid}/task'
        try:
            for tid in sorted(os.listdir(task_dir), key=int):
                with open(f'{task_dir}/{tid}/stat') as stat:
                    name_end = stat.read().rpartition(')')
                name = name_end[0].partition('(')[2]
                state = name_end[2].split()[0]
                with open(f'{task_dir}/{tid}/wchan') as wchan:
                    threads.append(f'{name}:{state}:{wchan.read().strip() or "-"}')
        except OSError as error:
            threads.append(f'({error})')
        return f'runs, pid {self.proc.pid}, threads {" ".join(threads)}'

    def stop(self, timeout=30.0):
        stop_process(self.proc, timeout)


class GhostInjection(_FixtureProcess):
    """``--ghost`` and ``--backed`` nodes for GIDs no participant owns.

    The backed nodes go out before the ghosts, so a ROS graph that lists a ghost of this
    injection also lists every backed node of it.
    """

    def __init__(self, ghosts=(), backed=(), env=None):
        args = []
        for fqn in backed:
            args += ['--backed', fqn]
        for fqn in ghosts:
            args += ['--ghost', fqn]
        super().__init__(args, env)
        self.entries = len(ghosts) + len(backed)

    def wait_status(self, timeout):
        """(matched_subscriptions, entries, acked) once the messages went out, or None."""
        match = self.wait_line(
            r'ghost_node_injector: matched_subscriptions=(\d+) entries=(\d+) acked=(true|false)',
            timeout)
        if match is None:
            return None
        return int(match.group(1)), int(match.group(2)), match.group(3) == 'true'


class LeftoverNode(_FixtureProcess):
    """A real node that, on `leave()`, leaves a leftover of itself in every graph.

    `announce_nodes()` adds `announce` nodes ``<name>_<NNNNN>`` to its participant; they are
    left over with it.
    """

    def __init__(self, fqn, delay_sec, announce=0, env=None):
        args = ['--leftover', fqn, '--delay', f'{delay_sec:.3f}']
        if announce:
            args += ['--announce', str(announce)]
        super().__init__(args, env)
        self.fqn = fqn
        self.announce = announce
        self.participant_gid = None

    def announced_fqns(self):
        return [f'{self.fqn}_{index:05d}' for index in range(self.announce)]

    def wait_ready(self, timeout):
        """Whether the node runs and its participant's discovery message was captured."""
        match = self.wait_line(r'ghost_node_injector: leftover_ready participant_gid=([0-9a-f]+)',
                               timeout)
        if match is None:
            return False
        self.participant_gid = match.group(1)
        return True

    def announce_nodes(self, timeout):
        """Publish the announced nodes; whether every matched reader acknowledged them."""
        self.send('announce')
        match = self.wait_line(
            r'ghost_node_injector: leftover_announced count=\d+ acked=(true|false)', timeout)
        return match is not None and match.group(1) == 'true'

    def remove_node(self, timeout):
        """Remove the node but keep its participant; whether the fixture confirmed it.

        No late sample can list a node its participant outlives. `publish()` after it sends the
        node under a GID no participant owns.
        """
        self.send('remove')
        return self.wait_line(r'ghost_node_injector: leftover_node_removed', timeout) is not None

    def leave(self):
        """Remove the node and its participant; the late sample follows after the delay."""
        self.send('leave')

    def publish(self):
        """Send the late sample now, after `leave()` or `remove_node()`, not after the delay."""
        self.send('publish')

    def wait_published(self, timeout):
        """Whether the late sample went out and every matched reader acknowledged it."""
        match = self.wait_line(
            r'ghost_node_injector: leftover_published matched_subscriptions=\d+ '
            r'acked=(true|false)', timeout)
        return match is not None and match.group(1) == 'true'
