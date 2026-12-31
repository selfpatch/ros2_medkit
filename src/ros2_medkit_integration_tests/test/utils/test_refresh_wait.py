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

"""wait_refresh_passes over scripted /health states and gateway log lines."""

import pytest

from ros2_medkit_test_utils import entity_cache

GATEWAY = object()


class _Output:
    """Stand-in for launch_testing's proc_output: the gateway printed passes 1..`last`."""

    def __init__(self, last):
        self.last = last
        self.waited = []

    def waitFor(self, line, process=None, timeout=10):  # noqa: N802 - launch_testing's name
        assert process is GATEWAY
        self.waited.append(line)
        number = int(line.split()[2])
        return number <= self.last


@pytest.fixture
def statuses(monkeypatch):
    """Serve the given /health refresh states in order, the last one for good."""
    served_headers = []
    served = []

    def serve(*states):
        queue = list(states)

        def refresh_status(base_url, timeout=10, headers=None):
            state = queue.pop(0) if len(queue) > 1 else queue[0]
            served.append(state)
            served_headers.append(headers)
            return {'passes': state[0], 'pending': state[1]}

        monkeypatch.setattr(entity_cache, 'refresh_status', refresh_status)
        monkeypatch.setenv('MEDKIT_TEST_TIME_SCALE', '1')
        return served

    serve.headers = served_headers
    return serve


def test_waits_for_the_line_of_each_pass(statuses):
    statuses((5, False), (7, False))
    output = _Output(last=9)
    assert entity_cache.wait_refresh_passes(output, GATEWAY, 'http://gw', 2) == {
        'passes': 7, 'pending': False}
    assert output.waited == ['refresh pass 6 done', 'refresh pass 7 done']


def test_waits_for_two_passes_by_default(statuses):
    statuses((5, False), (7, False))
    output = _Output(last=9)
    entity_cache.wait_refresh_passes(output, GATEWAY, 'http://gw')
    assert output.waited[-1] == 'refresh pass 7 done'


def test_check_runs_after_every_pass(statuses):
    statuses((5, False), (7, False))
    output = _Output(last=9)
    seen = []
    entity_cache.wait_refresh_passes(output, GATEWAY, 'http://gw',
                                     check=lambda: seen.append(output.waited[-1]))
    assert seen == ['refresh pass 6 done', 'refresh pass 7 done']


def test_a_failing_check_ends_the_wait(statuses):
    statuses((5, False))

    def check():
        raise AssertionError('listed')

    with pytest.raises(AssertionError, match='listed'):
        entity_cache.wait_refresh_passes(_Output(last=9), GATEWAY, 'http://gw', check=check)


def test_keeps_waiting_while_a_change_is_pending(statuses):
    served = statuses((5, False), (6, True), (7, False))
    output = _Output(last=9)
    assert entity_cache.wait_refresh_passes(output, GATEWAY, 'http://gw', 1) == {
        'passes': 7, 'pending': False}
    assert output.waited == ['refresh pass 6 done', 'refresh pass 7 done']
    assert served[-1] == (7, False)


def test_sends_the_given_headers_on_every_read(statuses):
    statuses((5, False), (6, False))
    auth = {'Authorization': 'Bearer t'}
    entity_cache.wait_refresh_passes(_Output(last=9), GATEWAY, 'http://gw', 1, headers=auth)
    assert statuses.headers == [auth, auth]


def test_raises_when_the_pass_line_never_comes(statuses):
    statuses((5, False))
    expected = 'after 5 with none pending; no "refresh pass 6 done"'
    with pytest.raises(AssertionError, match=expected):
        entity_cache.wait_refresh_passes(_Output(last=5), GATEWAY, 'http://gw', 1, timeout=0.05)


class _Health:

    def __init__(self, body):
        self._body = body

    def raise_for_status(self):
        pass

    def json(self):
        return self._body


def test_names_auth_when_health_has_no_discovery_section(monkeypatch):
    monkeypatch.setattr(entity_cache.requests, 'get',
                        lambda *a, **kw: _Health({'status': 'healthy'}))
    with pytest.raises(AssertionError, match='no discovery section'):
        entity_cache.refresh_status('http://gw')


def test_reads_the_refresh_status_with_the_given_headers(monkeypatch):
    seen = {}

    def get(url, timeout, headers):
        seen.update(url=url, headers=headers)
        return _Health({'discovery': {'refresh': {'passes': 3, 'pending': False}}})

    monkeypatch.setattr(entity_cache.requests, 'get', get)
    auth = {'Authorization': 'Bearer t'}
    status = entity_cache.refresh_status('http://gw', headers=auth)
    assert status == {'passes': 3, 'pending': False}
    assert seen == {'url': 'http://gw/health', 'headers': auth}
