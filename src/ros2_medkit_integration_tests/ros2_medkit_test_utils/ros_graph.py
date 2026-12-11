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

"""Read node identity from the ROS graph, as an operator's tools see it."""

import collections
import contextlib
import os
import subprocess
import threading
import time

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor


@contextlib.contextmanager
def spinning_node(name):
    """Yield a node of the test process that spins in the background.

    The node has its own context, so a test can use one next to the gateway
    under test without touching any other test's rclpy state.
    """
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node(name, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        yield node
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        spinner.join(timeout=5)


def wait_until(condition, *, timeout=30.0, interval=0.1):
    """Poll until ``condition()`` is truthy; return its value, or None at the deadline."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = condition()
        if value:
            return value
        time.sleep(interval)
    return None


def join_fqn(namespace, name):
    """Return the fully qualified node name for *namespace* and *name*."""
    return namespace.rstrip('/') + '/' + name


def leaf_name(fqn):
    """Return the node name part of a fully qualified name."""
    return fqn.rsplit('/', 1)[-1]


def node_fqns(node):
    """Return the FQN of every node in the graph, hidden nodes included."""
    return [join_fqn(ns, name) for name, ns in node.get_node_names_and_namespaces()]


def duplicate_fqns(fqns):
    """Return the FQNs that appear more than once, sorted."""
    return sorted(fqn for fqn, count in collections.Counter(fqns).items() if count > 1)


def wait_for_graph(node, predicate, *, timeout=30.0, interval=0.2):
    """Poll the graph until ``predicate(fqns)`` is true; return the last FQN list."""
    deadline = time.monotonic() + timeout
    fqns = node_fqns(node)
    while time.monotonic() < deadline:
        fqns = node_fqns(node)
        if predicate(fqns):
            return fqns
        time.sleep(interval)
    return fqns


def _split_fqn(fqn):
    namespace, _, name = fqn.rpartition('/')
    return name, namespace or '/'


def subscribed_topics(node, fqn):
    """Return the topics the node at *fqn* subscribes to."""
    return {topic for topic, _ in node.get_subscriber_names_and_types_by_node(*_split_fqn(fqn))}


def advertised_services(node, fqn):
    """Return the services the node at *fqn* advertises."""
    return {service for service, _ in node.get_service_names_and_types_by_node(*_split_fqn(fqn))}


def topic_publishers(node, topic):
    """Return the FQN of every node that publishes on *topic*."""
    return {
        join_fqn(info.node_namespace, info.node_name)
        for info in node.get_publishers_info_by_topic(topic)
    }


def get_bool_parameter(node, fqn, name, *, timeout=10.0):
    """Read a bool parameter from the node at *fqn*; None when unreadable."""
    client = node.create_client(GetParameters, fqn + '/get_parameters')
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(GetParameters.Request(names=[name]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        result = future.result()
        if result is None or len(result.values) != 1:
            return None
        value = result.values[0]
        if value.type != ParameterType.PARAMETER_BOOL:
            return None
        return value.bool_value
    finally:
        node.destroy_client(client)


def ros2_param_list(fqn, *, timeout=60.0):
    """Run ``ros2 param list <fqn>`` and return (parameter names, raw stdout).

    Uses ``--no-daemon`` so the answer comes from this process's own discovery
    on the test domain, not from a daemon started earlier on another one.
    """
    result = subprocess.run(
        ['ros2', 'param', 'list', fqn, '--no-daemon', '--spin-time', '5'],
        capture_output=True, text=True, timeout=timeout, env=os.environ.copy(),
        check=False,
    )
    names = [
        line.strip() for line in result.stdout.splitlines()
        if line.strip() and not line.rstrip().endswith(':')
    ]
    return names, result.stdout + result.stderr


# How long `ros2 param` may spend discovering a node.
PARAM_DISCOVERY_TIMEOUT_SEC = 30
# Discovery time a `ros2 param` call without `--timeout` spins before it looks for the node.
PARAM_SPIN_TIME_SEC = 10
_CLI_WAITS = {}


def _cli_waits_for_node(verb):
    """Return True when `ros2 param <verb>` takes `--timeout` to wait for the node."""
    if verb not in _CLI_WAITS:
        usage = subprocess.run(['ros2', 'param', verb, '--help'], capture_output=True,
                               text=True, timeout=30, check=False).stdout
        _CLI_WAITS[verb] = '--timeout' in usage
    return _CLI_WAITS[verb]


# Longest one `ros2 param` process may run before its request is sent again.
PARAM_ATTEMPT_TIMEOUT_SEC = 30
# Wall time the call may take beyond its discovery timeout, as attempts and their waits.
PARAM_CALL_SLACK_SEC = 30


def ros2_param(verb, *args, timeout=PARAM_DISCOVERY_TIMEOUT_SEC,
               attempt_timeout=PARAM_ATTEMPT_TIMEOUT_SEC):
    """Run ``ros2 param <verb> --no-daemon <args>`` and return (returncode, output).

    With discovery limited to localhost, a new CLI process can need several seconds to find
    a node, longer than the CLI waits by default. A verb with ``--timeout`` waits for the
    node in one discovery. A verb without it (``list``, and every verb on Humble) spins
    ``--spin-time`` first. ``get`` and ``set`` then discover the node again in a new
    participant and wait only 5 s for its parameter services. The call repeats while the
    node or its parameter services are missing.

    The CLI waits for the service response without a limit, and a participant that has not
    yet matched the server's writer can lose it. A process still running after
    ``attempt_timeout`` is killed and the request is sent again, so every verb the callers
    use (get, set, list, load) must be idempotent. ``subprocess.TimeoutExpired`` is raised
    when ``timeout + PARAM_CALL_SLACK_SEC`` is used up.
    """
    if _cli_waits_for_node(verb):
        wait = ['--timeout', str(int(timeout))]
    else:
        wait = ['--spin-time', str(min(PARAM_SPIN_TIME_SEC, timeout))]
    start = time.monotonic()
    deadline = start + timeout
    hard_deadline = start + timeout + PARAM_CALL_SLACK_SEC
    command = ['ros2', 'param', verb, '--no-daemon', *wait, *args]
    while True:
        remaining = hard_deadline - time.monotonic()
        try:
            completed = subprocess.run(
                command, capture_output=True, text=True,
                timeout=min(attempt_timeout, remaining), check=False,
            )
        except subprocess.TimeoutExpired:
            if time.monotonic() >= hard_deadline:
                raise
            continue
        output = completed.stdout + completed.stderr
        missing = 'Node not found' in output or 'Wait for service timed out' in output
        if not missing or time.monotonic() >= deadline:
            return completed.returncode, output
        time.sleep(1)
