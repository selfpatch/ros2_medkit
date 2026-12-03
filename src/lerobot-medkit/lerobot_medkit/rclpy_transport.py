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

"""ROS 2 backend. Plain rclpy, so any rmw works (DDS, Zenoh, ...).

The setup is described on `setup_topic` (`std_msgs/String`, JSON, reliable,
transient local), so a gateway that starts later still gets it. Faults go to
the fault manager's `ReportFault` service, with the entity they belong to as
`source_id`. What the policy got and did goes on plain topics, for the fault
manager's recordings: arrays as `std_msgs/Float32MultiArray` (one labelled
dimension), images as `sensor_msgs/Image` `32FC<channels>` (height x width x
channels), numbers as `std_msgs/Float32`. Each publisher is made by
`open_topics()`, else on first use.

`wait_for_recorder()` waits until the fault manager's report service is found
and every subscription the graph shows on the topics has matched their
publishers. Only the subscriptions of the fault manager (the node that serves
the report service) say a topic is recorded; another subscriber, such as a
`ros2 topic echo`, does not. While the fault manager subscribes to none of the
topics (it has not scanned a run's new topics yet), the wait holds for its
first subscription; then a topic it still does not subscribe to holds it
`NEW_TOPIC_GRACE_SEC` more, as one scan subscribes all the new topics a fault
manager records. A set `stop` event ends it at once.

Fault reports never block the caller. They go into a queue that a timer sends
one at a time, oldest first, so a fault seen while the fault manager is
starting, restarting or gone is reported late, in order:

- a report leaves the queue when the fault manager accepts it;
- a report it refuses (`accepted` false, for example while its storage is
  down) is sent again after `retry_sec`, at most `max_attempts` times, then
  dropped with a warning;
- a report still unanswered when the service disappears is sent again when
  a fault manager is back. One still unanswered after `ack_timeout_sec` with
  the service still there (a hung fault manager) is sent again too: if the
  first copy was only late, the fault manager counts the event twice;
- the queue keeps the newest `max_pending` reports;
- nothing is sent in the first `settle_sec` after the service appears: the
  graph lists it before its request and response topics are matched, and a
  request sent then is lost without an error (it would only go again after
  `ack_timeout_sec`).

Every problem is logged once, when it starts, and once when it is over.
"""

import collections
import json
import threading
import time

from lerobot_medkit.transport import RecorderWait, Transport

# Two of the fault manager's 500 ms topic rescans (rosbag_capture.cpp, discovery timer).
NEW_TOPIC_GRACE_SEC = 1.0


def _fqn(name, namespace):
    return f"{namespace.rstrip('/')}/{name}"


class _Report:
    __slots__ = ('request', 'attempts', 'not_before')

    def __init__(self, request):
        self.request = request
        self.attempts = 0
        self.not_before = 0.0


class RclpyTransport(Transport):
    """Sends through `node`, or through a node of its own named `node_name`.

    Without `node`, the transport makes an rclpy context of its own (without
    signal handlers: SIGINT and SIGTERM keep their Python behaviour, so
    `lerobot-rollout` still stops on them), a node in it, and a thread that
    spins it; `close()` ends all three. Nothing outside is touched: an
    `rclpy.init()` before or after, in the same process, and other
    transports, keep working. With `node`, the caller owns its context and
    spins it, and must not call `flush()` from the thread that spins it.

    Threads: `describe`, `report_fault` and `pass_fault` run on the caller's
    thread (LeRobot's control loop); `_flush` on the thread that spins the
    node. They share the queue under `_lock`. Nothing is logged while `_lock`
    is held.
    """

    def __init__(
        self,
        node=None,
        node_name='_lerobot_medkit',
        setup_topic='/lerobot_medkit/setup',
        report_service='/fault_manager/report_fault',
        ack_timeout_sec=30.0,
        retry_sec=1.0,
        max_attempts=5,
        max_pending=100,
        settle_sec=1.0,
    ):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from ros2_medkit_msgs.msg import Fault
        from ros2_medkit_msgs.srv import ReportFault
        from std_msgs.msg import String

        if max_pending < 1:
            raise ValueError('max_pending must be at least 1')
        self._String = String
        self._ReportFault = ReportFault
        self._publishers = {}  # topic -> publisher, made on first use
        self._severity = {
            'info': Fault.SEVERITY_INFO,
            'warn': Fault.SEVERITY_WARN,
            'error': Fault.SEVERITY_ERROR,
            'critical': Fault.SEVERITY_CRITICAL,
        }
        self._context = None
        self._executor = None
        self._thread = None
        self._node = None
        self._own = node is None
        self._ack_timeout = ack_timeout_sec
        self._retry_sec = retry_sec
        self._max_attempts = max_attempts
        self._pending = collections.deque()
        self._max_pending = max_pending
        self._lock = threading.Lock()
        self._in_flight = None  # (report, future, sent at)
        self._problems = set()  # what is currently wrong, each logged once
        self._dropped = 0
        self._checks = 0
        self._settle_sec = settle_sec
        self._ready_since = None  # when the service was last seen appearing
        if self._own:
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.signals import SignalHandlerOptions

            self._context = rclpy.Context()
            rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            if self._own:
                node = rclpy.create_node(node_name, namespace='/', context=self._context)
            self._node = node
            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._setup_pub = node.create_publisher(String, setup_topic, qos)
            self._client = node.create_client(ReportFault, report_service)
            self._timer = node.create_timer(0.1, self._flush)
            if self._own:
                self._executor = SingleThreadedExecutor(context=self._context)
                self._executor.add_node(node)
                self._thread = threading.Thread(target=self._spin, name=node_name, daemon=True)
                self._thread.start()
        except BaseException:
            # Failed or interrupted (a second Ctrl-C) half way: release what is made.
            if self._own:
                self._release()
            raise

    @property
    def node(self):
        return self._node

    @property
    def pending(self):
        """Count reports not yet accepted (or dropped)."""
        with self._lock:
            return len(self._pending)

    @property
    def dropped(self):
        """Count reports given up on: refused too often, or pushed out of a full queue."""
        with self._lock:
            return self._dropped

    @property
    def checks(self):
        """Count the times the queue was looked at (every 0.1 s while the node spins)."""
        with self._lock:
            return self._checks

    def describe(self, setup):
        described = dict(setup, node=self._node.get_fully_qualified_name())
        self._setup_pub.publish(self._String(data=json.dumps(described, sort_keys=True)))

    def _publisher(self, topic, kind):
        publisher = self._publishers.get(topic)
        if publisher is None:
            publisher = self._publishers[topic] = self._node.create_publisher(kind, topic, 10)
        return publisher

    def listened(self, topic):
        from sensor_msgs.msg import Image

        return self._publisher(topic, Image).get_subscription_count() > 0

    def open_topics(self, kinds):
        from sensor_msgs.msg import Image
        from std_msgs.msg import Float32, Float32MultiArray

        types = {'array': Float32MultiArray, 'image': Image, 'number': Float32}
        for topic, kind in kinds.items():
            self._publisher(topic, types[kind])

    def wait_for_recorder(self, topics, timeout_sec, stop=None):
        """Wait until the fault manager is found and receives `topics` (see the module doc)."""
        if stop is None:
            stop = threading.Event()
        start = time.monotonic()
        deadline = start + timeout_sec
        found_at = subscribed_at = None
        recorders = set()  # the nodes that serve the report service

        def wait(found, unmatched, now, stopped=False):
            def after(at):
                return None if at is None else at - start

            return RecorderWait(
                found, unmatched, after(found_at), after(subscribed_at), now - start, stopped
            )

        while True:
            now = time.monotonic()
            if stop.is_set():
                return wait(found_at is not None, {}, now, stopped=True)
            if found_at is None and self._client.service_is_ready():
                found_at = now
            if found_at is not None and not recorders:
                recorders = self._report_service_nodes()
            unmatched, unseen = {}, []
            for topic in topics:
                publisher = self._publishers.get(topic)
                if publisher is None:
                    continue  # not opened: nothing of it to match
                infos = self._node.get_subscriptions_info_by_topic(topic)
                recorded = any(_fqn(i.node_name, i.node_namespace) in recorders for i in infos)
                matched = publisher.get_subscription_count()
                if recorded and subscribed_at is None:
                    subscribed_at = now
                if matched < len(infos):
                    unmatched[topic] = (matched, len(infos))
                elif not recorded:
                    unseen.append(topic)
            # One scan of the fault manager subscribes all new topics it records.
            unseen_due = unseen and (
                subscribed_at is None or now - subscribed_at < NEW_TOPIC_GRACE_SEC
            )
            if found_at is not None and not unmatched and not unseen_due:
                return wait(True, {}, now)
            if now >= deadline:
                if subscribed_at is None:
                    unmatched.update((topic, (0, 0)) for topic in unseen)
                return wait(found_at is not None, unmatched, now)
            # Discovery and matching run on DDS threads: this polls their result.
            stop.wait(0.02)

    def _report_service_nodes(self):
        """Return the fully qualified names of the nodes that serve the report service."""
        from rclpy.node import NodeNameNonExistentError

        service, nodes = self._client.service_name, set()
        for name, namespace in self._node.get_node_names_and_namespaces():
            try:
                served = self._node.get_service_names_and_types_by_node(name, namespace)
            except NodeNameNonExistentError:  # gone since the list was read
                continue
            if any(served_name == service for served_name, _ in served):
                nodes.add(_fqn(name, namespace))
        return nodes

    def publish_array(self, topic, values, labels=()):
        from std_msgs.msg import Float32MultiArray, MultiArrayDimension

        flat = [float(v) for v in values]
        msg = Float32MultiArray()
        label = ','.join(labels) or 'value'
        msg.layout.dim = [MultiArrayDimension(label=label, size=len(flat), stride=len(flat))]
        msg.data = flat
        self._publisher(topic, Float32MultiArray).publish(msg)

    def publish_image(self, topic, image):
        import numpy as np
        from sensor_msgs.msg import Image

        hwc = np.ascontiguousarray(np.transpose(np.asarray(image, dtype=np.float32), (1, 2, 0)))
        msg = Image()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.height, msg.width, channels = (int(n) for n in hwc.shape)
        msg.encoding = f'32FC{channels}'
        msg.step = msg.width * channels * 4
        msg.data = hwc.tobytes()
        self._publisher(topic, Image).publish(msg)

    def publish_number(self, topic, value):
        from std_msgs.msg import Float32

        self._publisher(topic, Float32).publish(Float32(data=float(value)))

    def report_fault(self, code, severity, description, source):
        request = self._ReportFault.Request.EVENT_FAILED
        self._queue(code, request, self._severity[severity], description, source)

    def pass_fault(self, code, source):
        request = self._ReportFault.Request.EVENT_PASSED
        self._queue(code, request, self._severity['info'], '', source)

    def flush(self, timeout_sec=2.0):
        """Wait until every queued report is accepted or dropped. False on timeout."""
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self.pending == 0:
                return True
            time.sleep(0.02)
        return self.pending == 0

    def close(self, flush_timeout_sec=1.0):
        if self._own:
            self.flush(timeout_sec=flush_timeout_sec)
        with self._lock:
            lost = len(self._pending)
        if lost:
            self._node.get_logger().warning(
                f'closing with {lost} fault report(s) the fault manager has not accepted'
            )
        self._timer.cancel()
        if not self._own:
            self._node.destroy_timer(self._timer)
            self._node.destroy_client(self._client)
            self._node.destroy_publisher(self._setup_pub)
            for publisher in self._publishers.values():
                self._node.destroy_publisher(publisher)
            return
        self._release()

    def _release(self):
        """End the own context: its executor, node and spin thread."""
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=1.0)
        if self._node is not None:
            self._node.destroy_node()
        self._context.try_shutdown()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _spin(self):
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass

    def _queue(self, code, event_type, severity, description, source):
        request = self._ReportFault.Request()
        request.fault_code = code
        request.event_type = event_type
        request.severity = severity
        request.description = description
        request.source_id = source
        messages = []
        with self._lock:
            report = _Report(request)
            if len(self._pending) >= self._max_pending:
                # The oldest report that is not on its way: the one in flight
                # stays, or its answer would take the next report off the queue.
                in_flight = self._in_flight is not None and self._pending[0] is self._in_flight[0]
                self._dropped += 1
                self._problem(messages, 'overflow', True,
                              f'more than {self._max_pending} fault reports waiting: '
                              'dropping the oldest not yet sent')
                if in_flight and len(self._pending) == 1:
                    report = None  # nothing else to drop: drop the new one
                else:
                    del self._pending[1 if in_flight else 0]
            if report is not None:
                self._pending.append(report)
        self._log(messages)

    def _problem(self, messages, name, active, text):
        """Note a problem starting (active) or ending; log only the changes."""
        if active and name not in self._problems:
            self._problems.add(name)
            messages.append(('warning', text))
        elif not active and name in self._problems:
            self._problems.discard(name)
            messages.append(('info', text))

    def _log(self, messages):
        logger = self._node.get_logger()
        for level, text in messages:
            if level == 'warning':
                logger.warning(text)
            else:
                logger.info(text)

    def _forget(self, future):
        remove = getattr(self._client, 'remove_pending_request', None)
        if remove is not None:
            remove(future)

    def _flush(self):
        messages = []
        with self._lock:
            self._flush_locked(messages)
        self._log(messages)

    def _flush_locked(self, messages):
        self._checks += 1
        now = time.monotonic()
        ready = self._client.service_is_ready()
        if not ready:
            self._ready_since = None
        elif self._ready_since is None:
            self._ready_since = now
        for _ in range(20):
            if self._in_flight is not None:
                report, future, sent = self._in_flight
                if future.done():
                    self._in_flight = None
                    self._problem(messages, 'hung', False, 'the fault manager answers again')
                    response = future.result()
                    if response is not None and response.accepted:
                        self._pending.popleft()
                        self._problem(messages, 'refused', False,
                                      'the fault manager accepts reports again')
                        continue
                    report.attempts += 1
                    if report.attempts >= self._max_attempts:
                        self._pending.popleft()
                        self._dropped += 1
                        messages.append(('warning', (
                            f'the fault manager refused {report.request.fault_code} '
                            f'{report.attempts} times: dropped')))
                        continue
                    report.not_before = now + self._retry_sec
                    self._problem(messages, 'refused', True,
                                  f'the fault manager refused {report.request.fault_code}, '
                                  f'sending it again every {self._retry_sec:g} s')
                    return
                elif not ready:
                    # The fault manager went away with the request: send it to the next one.
                    self._forget(future)
                    self._in_flight = None
                elif now - sent > self._ack_timeout:
                    self._forget(future)
                    self._in_flight = None
                    self._problem(messages, 'hung', True,
                                  f'no answer from the fault manager for '
                                  f'{self._ack_timeout:g} s, sending again')
                else:
                    return
            if not self._pending:
                self._problem(messages, 'overflow', False, 'fault report queue drained')
                return
            if not ready:
                self._problem(messages, 'unavailable', True,
                              f'fault manager not available, {len(self._pending)} fault '
                              'report(s) waiting')
                return
            self._problem(messages, 'unavailable', False, 'fault manager available')
            report = self._pending[0]
            if now < report.not_before or now - self._ready_since < self._settle_sec:
                return
            self._in_flight = (report, self._client.call_async(report.request), now)
