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
import subprocess
import threading
import time

from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.executors import SingleThreadedExecutor

from ros2_medkit_test_utils.constants import get_time_scale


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


def wait_until(condition, *, timeout=30.0, interval=0.1, message=None, scale=True):
    """Poll until ``condition()`` is truthy and return its value.

    ``timeout`` is the budget at normal speed. It is multiplied by
    ``get_time_scale()`` here, so callers pass plain seconds and never scale by
    hand. A caller whose timeout is already scaled, such as a module constant
    defined as ``30.0 * TIME_SCALE``, passes ``scale=False`` so it is not
    scaled twice. ``condition`` runs at least once, and once more after the deadline is
    seen, which can be up to ``interval`` past it.

    At the deadline this returns None. With ``message`` it raises
    AssertionError instead, naming the message, the budget and the last value
    ``condition`` returned, so a failure says what it was still seeing.
    """
    budget = timeout * get_time_scale() if scale else timeout
    deadline = time.monotonic() + budget
    while True:
        value = condition()
        if value:
            return value
        if time.monotonic() >= deadline:
            break
        # nosemgrep: medkit-test-sleep -- the interval of the shared poll
        time.sleep(interval)
    if message is None:
        return None
    raise AssertionError(f'{message}: last value {value!r} after {budget:.1f} s')


def _wait_for_count(counter, what, count, timeout):
    seen = [0]

    def enough():
        seen[0] = counter()
        return seen[0] >= count

    if not wait_until(enough, timeout=timeout):
        raise AssertionError(
            f'wanted {count} {what}, saw {seen[0]} after {timeout * get_time_scale():.1f} s')


def wait_for_publishers(node, topic, count=1, *, timeout=30.0):
    """Wait until ``node`` sees at least ``count`` publishers on ``topic``; raise if not."""
    _wait_for_count(lambda: node.count_publishers(topic), f'publisher(s) on {topic}',
                    count, timeout)


def probe_service(client, request, *, timeout=30.0, attempt_timeout=2.0, accept=None,
                  interval=1.0):
    """Send ``request`` until a response arrives and return the response.

    A service that is listed can still drop the first request, before the
    client and the server have matched. So the request is sent again after
    ``attempt_timeout`` without an answer. Use it only for a request that is
    safe to send twice.

    ``accept(response)`` decides whether a response ends the wait. A rejected
    response is sent again too, for a server that answers "not ready yet".
    The client's node must be spun by another thread, for example by
    ``spinning_node``. Both budgets are scaled like ``wait_until``'s.
    ``interval`` is the pause between attempts: a server that logs every
    rejected request (greenwave logs an ERROR) logs about once a second.
    So the wait can overrun ``timeout``: the last attempt can start up to
    ``interval`` after the deadline and wait ``attempt_timeout`` for the
    service and the same again for the answer, so it can end up to
    ``interval + 2 * attempt_timeout`` (both timeouts scaled) past ``timeout``,
    plus up to 0.25 s with rclpy, whose ``wait_for_service`` sleeps in 0.25 s
    steps.
    The failure names the time really spent.
    """
    attempt_budget = attempt_timeout * get_time_scale()
    start = time.monotonic()
    last = []

    def attempt():
        if not client.wait_for_service(timeout_sec=attempt_budget):
            return None
        answered = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: answered.set())
        if not answered.wait(attempt_budget):
            future.cancel()
            return None
        response = future.result()
        last[:] = [response]
        if accept is None or accept(response):
            return response
        return None

    response = wait_until(attempt, timeout=timeout, interval=interval)
    if response is None:
        seen = repr(last[0]) if last else 'no response'
        raise AssertionError(
            f'service {client.srv_name}: {seen} after {time.monotonic() - start:.1f} s '
            f'(budget {timeout * get_time_scale():.1f} s)')
    return response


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
        # nosemgrep: medkit-test-sleep -- the interval of the shared graph poll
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


# How long `ros2 param` may spend discovering a node.
PARAM_DISCOVERY_TIMEOUT_SEC = 30
# Discovery time a `ros2 param` call without `--timeout` spins before it looks for the node.
PARAM_SPIN_TIME_SEC = 10
_CLI_WAITS = {}


def ros2_param_list(fqn, *, timeout=PARAM_DISCOVERY_TIMEOUT_SEC):
    """Run ``ros2 param list <fqn>`` and return (parameter names, raw output).

    Uses ``--no-daemon`` so the answer comes from this process's own discovery
    on the test domain, not from a daemon started earlier on another one. Like
    :func:`ros2_param`, it repeats while the CLI does not find the node.
    """
    completed = _run_ros2_param('list', fqn, timeout=timeout)
    names = [
        line.strip() for line in completed.stdout.splitlines()
        if line.strip() and not line.rstrip().endswith(':')
    ]
    return names, completed.stdout + completed.stderr


def _cli_waits_for_node(verb):
    """Return True when `ros2 param <verb>` takes `--timeout` to wait for the node."""
    if verb not in _CLI_WAITS:
        usage = subprocess.run(['ros2', 'param', verb, '--help'], capture_output=True,
                               text=True, timeout=30, check=False).stdout
        _CLI_WAITS[verb] = '--timeout' in usage
    return _CLI_WAITS[verb]


# Longest one `ros2 param` process may run, past its fixed spins, before it is sent again.
PARAM_ATTEMPT_TIMEOUT_SEC = 30
# Wall time the call may take beyond its discovery timeout, as attempts and their waits.
PARAM_CALL_SLACK_SEC = 30
# Participants a verb without `--timeout` opens before its request, each spinning the full
# `--spin-time`. Counted in Humble's ros2param; Jazzy and Lyrical open no more.
PARAM_SPIN_PARTICIPANTS = {'get': 2, 'set': 2, 'list': 3, 'load': 2}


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
    yet matched the server's writer can lose it. A process still waiting after
    ``attempt_timeout`` is killed and the request is sent again, so every verb the callers
    use (get, set, list, load) must be idempotent. With ``--spin-time`` an attempt also gets
    its fixed spins, and the hard deadline gets them twice: one killed attempt and one full one.
    ``subprocess.TimeoutExpired`` is raised when ``timeout + PARAM_CALL_SLACK_SEC`` and those
    spins are used up.
    """
    completed = _run_ros2_param(verb, *args, timeout=timeout, attempt_timeout=attempt_timeout)
    return completed.returncode, completed.stdout + completed.stderr


def _run_ros2_param(verb, *args, timeout, attempt_timeout=PARAM_ATTEMPT_TIMEOUT_SEC):
    """Run ``ros2 param <verb>`` as :func:`ros2_param` says; return the last CompletedProcess."""
    if _cli_waits_for_node(verb):
        wait = ['--timeout', str(int(timeout))]
        spin = 0
    else:
        spin_time = min(PARAM_SPIN_TIME_SEC, timeout)
        wait = ['--spin-time', str(spin_time)]
        spin = PARAM_SPIN_PARTICIPANTS[verb] * spin_time
    start = time.monotonic()
    deadline = start + timeout
    hard_deadline = start + timeout + PARAM_CALL_SLACK_SEC + 2 * spin
    command = ['ros2', 'param', verb, '--no-daemon', *wait, *args]
    while True:
        remaining = hard_deadline - time.monotonic()
        try:
            completed = subprocess.run(
                command, capture_output=True, text=True,
                timeout=min(attempt_timeout + spin, remaining), check=False,
            )
        except subprocess.TimeoutExpired:
            if time.monotonic() >= hard_deadline:
                raise
            continue
        output = completed.stdout + completed.stderr
        missing = 'Node not found' in output or 'Wait for service timed out' in output
        if not missing or time.monotonic() >= deadline:
            return completed
        # nosemgrep: medkit-test-sleep -- retry pause until the node exists; deadline above
        time.sleep(1)
