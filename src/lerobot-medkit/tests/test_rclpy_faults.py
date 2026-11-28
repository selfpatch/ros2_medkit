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

"""RclpyTransport's fault reports against a stand-in fault manager service.

No test waits a fixed time: each one waits for the transport to have looked at
its queue (`checks`) a few more times, or for what it expects, then asserts.
"""

import os
import threading
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('ros2_medkit_msgs')

from lerobot_medkit.rclpy_transport import RclpyTransport  # noqa: E402, I100
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from ros2_medkit_msgs.srv import ReportFault  # noqa: E402

FAILED, PASSED = ReportFault.Request.EVENT_FAILED, ReportFault.Request.EVENT_PASSED


class FakeFaultManager:
    """Answers after `delay_sec`; refuses the first `refuse` requests. In its own context."""

    def __init__(self, service, delay_sec=0.0, refuse=0):
        self.requests = []
        self.delay_sec = delay_sec
        self.refuse = refuse
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node(f'fake_fm_{uuid.uuid4().hex[:6]}', context=self.context)
        self.service = self.node.create_service(ReportFault, service, self._on_report)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:  # noqa: B902 - a late answer after stop() (the service is gone)
            pass

    def _on_report(self, request, response):
        self.requests.append(
            (request.fault_code, request.event_type, request.severity, request.source_id)
        )
        if self.delay_sec:
            time.sleep(self.delay_sec)
        response.accepted = len(self.requests) > self.refuse
        return response

    def stop(self):
        self.node.destroy_service(self.service)
        self.executor.shutdown(timeout_sec=0.1)
        self.node.destroy_node()
        self.context.try_shutdown()


def wait_for(predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def checked(t, times=5, timeout=10.0):
    """Wait until the transport has looked at its queue `times` more times."""
    start = t.checks
    assert wait_for(lambda: t.checks >= start + times, timeout), 'the transport stopped checking'


@pytest.fixture
def service():
    os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    return f'/t{uuid.uuid4().hex[:8]}/report_fault'


@pytest.fixture
def make(service):
    made = []

    def make(**kwargs):
        t = RclpyTransport(
            node_name=f'_lm_{uuid.uuid4().hex[:6]}', report_service=service, **kwargs
        )
        made.append(t)
        return t

    yield make
    for t in made:
        t.close()


def test_each_report_carries_its_entity(service, make):
    manager = FakeFaultManager(service)
    t = make()
    try:
        t.report_fault('LEROBOT_INFERENCE_SLOW', 'warn', 'slow', 'so101-lerobot-policy')
        t.report_fault('LEROBOT_CAMERA_WRIST_FROZEN', 'error', 'frozen', '/so101/so101_sim')
        t.clear_fault('LEROBOT_INFERENCE_SLOW', 'so101-lerobot-policy')
        assert t.flush(timeout_sec=10.0)
        assert manager.requests == [
            ('LEROBOT_INFERENCE_SLOW', FAILED, 1, 'so101-lerobot-policy'),
            ('LEROBOT_CAMERA_WRIST_FROZEN', FAILED, 2, '/so101/so101_sim'),
            ('LEROBOT_INFERENCE_SLOW', PASSED, 0, 'so101-lerobot-policy'),
        ]
    finally:
        manager.stop()


def test_reports_wait_for_a_late_fault_manager(service, make):
    t = make()
    t.report_fault('LATE', 'warn', 'before the manager', 'x')
    checked(t)  # looked at it several times, with no fault manager
    assert t.pending == 1
    manager = FakeFaultManager(service)
    try:
        # Delivered soon after the manager appears, not after the 30 s ack timeout: a
        # request sent the moment the service shows in the graph is lost.
        assert t.flush(timeout_sec=10.0)
        assert [(r[0], r[3]) for r in manager.requests] == [('LATE', 'x')]
    finally:
        manager.stop()


def test_a_slow_answer_is_not_sent_twice(service, make):
    manager = FakeFaultManager(service, delay_sec=1.5)
    t = make(ack_timeout_sec=30.0)
    try:
        t.report_fault('SLOW_ANSWER', 'warn', '', 'x')
        assert t.flush(timeout_sec=10.0)
        checked(t)  # a resend would have gone out by now
        assert len(manager.requests) == 1
    finally:
        manager.stop()


def test_a_refused_report_is_sent_again_then_accepted(service, make):
    manager = FakeFaultManager(service, refuse=2)
    t = make(retry_sec=0.2)
    try:
        t.report_fault('REFUSED', 'warn', '', 'x')
        assert t.flush(timeout_sec=10.0)
        assert [r[0] for r in manager.requests] == ['REFUSED'] * 3
    finally:
        manager.stop()


def test_a_report_refused_too_often_is_dropped_and_the_queue_moves_on(service, make):
    manager = FakeFaultManager(service, refuse=3)
    t = make(retry_sec=0.1, max_attempts=3)
    try:
        t.report_fault('DROPPED', 'warn', '', 'x')
        t.report_fault('NEXT', 'warn', '', 'x')
        assert t.flush(timeout_sec=10.0)
        assert [r[0] for r in manager.requests] == ['DROPPED'] * 3 + ['NEXT']
        assert t.dropped == 1
    finally:
        manager.stop()


def test_an_unanswered_report_is_sent_again_after_the_ack_timeout(service, make):
    manager = FakeFaultManager(service, delay_sec=4.0)  # hung: answers too late
    t = make(ack_timeout_sec=1.0)
    try:
        t.report_fault('HUNG', 'warn', '', 'x')
        assert wait_for(lambda: len(manager.requests) >= 2, timeout=15.0)
        assert [r[0] for r in manager.requests[:2]] == ['HUNG', 'HUNG']
        # The first request is given up on, not left waiting in the client.
        assert len(t._client._pending_requests) <= 1
    finally:
        manager.stop()


def test_a_report_in_flight_when_the_manager_goes_goes_to_the_next_one(service, make):
    first = FakeFaultManager(service, delay_sec=3.0)
    t = make(ack_timeout_sec=60.0)
    t.report_fault('MOVED', 'warn', '', 'x')
    assert wait_for(lambda: first.requests)
    first.stop()  # gone with the request unanswered
    # The transport sees the service gone and lets the request go.
    assert wait_for(lambda: not t._client.service_is_ready() and t._in_flight is None, 15.0)
    second = FakeFaultManager(service)
    try:
        assert t.flush(timeout_sec=15.0)
        assert [r[0] for r in second.requests] == ['MOVED']
    finally:
        second.stop()


def test_close_sends_what_is_queued(service):
    manager = FakeFaultManager(service)
    t = RclpyTransport(node_name=f'_lm_{uuid.uuid4().hex[:6]}', report_service=service)
    assert wait_for(t._client.service_is_ready)
    t.report_fault('AT_CLOSE', 'warn', '', 'x')
    t.close(flush_timeout_sec=5.0)  # right away: only the flush in close() can deliver it
    try:
        assert [r[0] for r in manager.requests] == ['AT_CLOSE']
    finally:
        manager.stop()


def test_overflow_keeps_the_report_in_flight_and_counts_the_one_dropped(service, make):
    manager = FakeFaultManager(service, delay_sec=2.0)
    t = make(max_pending=3)
    try:
        t.report_fault('F0', 'warn', '', 'x')
        assert wait_for(lambda: manager.requests)  # F0 is in flight
        for code in ('F1', 'F2', 'F3'):
            t.report_fault(code, 'warn', '', 'x')
        assert t.flush(timeout_sec=15.0)
        assert [r[0] for r in manager.requests] == ['F0', 'F2', 'F3']
        assert t.dropped == 1
    finally:
        manager.stop()


def test_overflow_keeps_a_refused_report_in_flight_for_its_retry(service, make):
    manager = FakeFaultManager(service, delay_sec=2.0, refuse=1)
    t = make(max_pending=3, retry_sec=0.2)
    try:
        t.report_fault('F0', 'warn', '', 'x')
        assert wait_for(lambda: manager.requests)
        for code in ('F1', 'F2', 'F3'):
            t.report_fault(code, 'warn', '', 'x')
        assert t.flush(timeout_sec=15.0)
        assert [r[0] for r in manager.requests] == ['F0', 'F0', 'F2', 'F3']
    finally:
        manager.stop()


def test_queue_keeps_the_newest_reports(service, make):
    t = make(max_pending=3)
    for i in range(5):
        t.report_fault(f'F{i}', 'warn', '', 'x')
    assert t.pending == 3
    manager = FakeFaultManager(service)
    try:
        assert t.flush(timeout_sec=10.0)
        assert [r[0] for r in manager.requests] == ['F2', 'F3', 'F4']
        assert t.dropped == 2
    finally:
        manager.stop()
