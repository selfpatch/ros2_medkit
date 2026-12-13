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

"""The event waits the launch tests use instead of fixed sleeps.

No ROS graph: ``probe_service`` gets a fake client.
"""

import time

import pytest

from ros2_medkit_test_utils import ros_graph
from ros2_medkit_test_utils.ros_graph import probe_service, wait_for_publishers, wait_until


# ---------------------------------------------------------------------------
# wait_until
# ---------------------------------------------------------------------------


@pytest.fixture
def no_scale(monkeypatch):
    monkeypatch.delenv('MEDKIT_TEST_TIME_SCALE', raising=False)


def test_wait_until_returns_the_first_truthy_value(no_scale):
    values = iter([0, None, 'ready'])
    assert wait_until(lambda: next(values), timeout=5.0, interval=0.01) == 'ready'


def test_wait_until_returns_none_at_the_deadline(no_scale):
    start = time.monotonic()
    assert wait_until(lambda: False, timeout=0.3, interval=0.05) is None
    assert 0.3 <= time.monotonic() - start < 2.0


def test_wait_until_message_reports_what_it_saw(no_scale):
    with pytest.raises(AssertionError) as raised:
        wait_until(lambda: [], timeout=0.2, interval=0.05, message='no publisher')
    assert 'no publisher' in str(raised.value)
    assert 'last value []' in str(raised.value)
    assert '0.2 s' in str(raised.value)


def test_wait_until_budget_is_scaled(monkeypatch):
    monkeypatch.setenv('MEDKIT_TEST_TIME_SCALE', '3')
    start = time.monotonic()
    assert wait_until(lambda: False, timeout=0.2, interval=0.05) is None
    assert time.monotonic() - start >= 0.6


def test_wait_until_checks_once_more_at_the_deadline(no_scale):
    start = time.monotonic()

    def late():
        return time.monotonic() - start >= 0.25

    # interval longer than the budget: only the check at the deadline sees it.
    assert wait_until(late, timeout=0.25, interval=0.3) is True


# ---------------------------------------------------------------------------
# wait_for_publishers
# ---------------------------------------------------------------------------


class _Node:
    """Reports the scripted publisher counts in turn, then repeats the last."""

    def __init__(self, counts):
        self.counts = list(counts)
        self.topics = []

    def count_publishers(self, topic):
        self.topics.append(topic)
        return self.counts.pop(0) if len(self.counts) > 1 else self.counts[0]


def test_wait_for_publishers_returns_once_the_count_is_reached(no_scale):
    node = _Node([0, 1, 2])
    wait_for_publishers(node, '/t', count=2, timeout=5.0)
    assert node.topics == ['/t', '/t', '/t']


def test_wait_for_publishers_failure_names_the_count_it_saw(no_scale):
    node = _Node([1])
    with pytest.raises(AssertionError, match=r'wanted 2 publisher\(s\) on /t, saw 1'):
        wait_for_publishers(node, '/t', count=2, timeout=0.2)


# ---------------------------------------------------------------------------
# probe_service
# ---------------------------------------------------------------------------


class _Future:

    def __init__(self, response):
        self._response = response
        self._callbacks = []
        self.cancelled = False

    def add_done_callback(self, callback):
        if self._response is not None:
            callback(self)
        else:
            self._callbacks.append(callback)

    def cancel(self):
        self.cancelled = True

    def result(self):
        return self._response


class _Client:
    """A client whose answers are scripted: None means the request is dropped."""

    srv_name = '/fake/service'

    def __init__(self, answers, ready_after=0):
        self.answers = list(answers)
        self.ready_after = ready_after
        self.waits = 0
        self.requests = []
        self.futures = []
        self.wait_budgets = []

    def wait_for_service(self, timeout_sec):
        self.waits += 1
        self.wait_budgets.append(timeout_sec)
        return self.waits > self.ready_after

    def call_async(self, request):
        self.requests.append(request)
        answer = self.answers.pop(0) if len(self.answers) > 1 else self.answers[0]
        future = _Future(answer)
        self.futures.append(future)
        return future


def test_probe_service_sends_again_after_a_dropped_request(no_scale):
    client = _Client([None, 'ok'])
    assert probe_service(client, 'req', timeout=5.0, attempt_timeout=0.05, interval=0.01) == 'ok'
    assert client.requests == ['req', 'req']
    assert client.futures[0].cancelled


def test_probe_service_waits_for_the_service_to_appear(no_scale):
    client = _Client(['ok'], ready_after=3)
    assert probe_service(client, 'req', timeout=5.0, attempt_timeout=0.05, interval=0.01) == 'ok'
    assert len(client.requests) == 1


def test_probe_service_retries_a_rejected_answer(no_scale):
    client = _Client(['not yet', 'not yet', 'done'])
    response = probe_service(client, 'req', timeout=5.0, attempt_timeout=0.05, interval=0.01,
                             accept=lambda r: r == 'done')
    assert response == 'done'
    assert len(client.requests) == 3


def test_probe_service_failure_names_the_service_and_last_answer(no_scale):
    client = _Client(['not yet'])
    with pytest.raises(AssertionError) as raised:
        probe_service(client, 'req', timeout=0.3, attempt_timeout=0.05, interval=0.01,
                      accept=lambda r: False)
    assert '/fake/service' in str(raised.value)
    assert "'not yet'" in str(raised.value)


def test_probe_service_failure_says_when_nothing_answered(no_scale):
    client = _Client([None])
    with pytest.raises(AssertionError, match='no response'):
        probe_service(client, 'req', timeout=0.3, attempt_timeout=0.05, interval=0.01)


def test_probe_service_attempt_budget_is_scaled(monkeypatch):
    monkeypatch.setenv('MEDKIT_TEST_TIME_SCALE', '3')
    client = _Client(['ok'])
    probe_service(client, 'req', timeout=5.0, attempt_timeout=0.05, interval=0.01)
    assert client.wait_budgets == [pytest.approx(0.15)]


def test_probe_service_failure_names_the_time_really_spent(no_scale):
    # The last attempt may end past the budget; the message says how far.
    client = _Client([None])
    with pytest.raises(AssertionError) as raised:
        probe_service(client, 'req', timeout=0.1, attempt_timeout=0.3, interval=0.01)
    message = str(raised.value)
    assert 'budget 0.1 s' in message
    spent = float(message.split(' after ')[1].split(' s')[0])
    assert spent >= 0.3


class _FakeClock:
    """Monotonic time that moves only when something sleeps on it."""

    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class _SlowClient(_Client):
    """A listed service that takes the whole wait to show and never answers."""

    def __init__(self, clock):
        super().__init__([None])
        self.clock = clock

    def wait_for_service(self, timeout_sec):
        self.clock.sleep(timeout_sec)
        return True


def test_probe_service_overrun_is_bounded_by_interval_plus_two_attempt_budgets(
        no_scale, monkeypatch):
    # On a fake clock: attempt 1 runs 0.0-0.2 s, the 0.4 s pause ends at 0.6 s,
    # past the 0.5 s deadline, and attempt 2 waits 0.1 s for the service and
    # 0.1 s for the answer: it ends at 0.8 s, 0.3 s past the budget. That is
    # more than one attempt_timeout and at most interval + 2 * attempt_timeout.
    clock = _FakeClock()
    monkeypatch.setattr(ros_graph, 'time', clock)
    monkeypatch.setattr(ros_graph.threading.Event, 'wait',
                        lambda self, timeout=None: clock.sleep(timeout) or self.is_set())
    timeout, attempt, interval = 0.5, 0.1, 0.4
    with pytest.raises(AssertionError):
        probe_service(_SlowClient(clock), 'req', timeout=timeout, attempt_timeout=attempt,
                      interval=interval)
    overrun = clock.now - timeout
    assert overrun == pytest.approx(0.3)
    assert attempt < overrun <= interval + 2 * attempt
