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

"""Run a test phase while a gateway's entity cache stays as it was.

A phase that checks how a gateway answers before its cache learns something
cannot stop the gateway from refreshing. It can prove that the cache did not
change: the generation in /health moves only when a refresh changes what the
cache holds. A run during which it moved proves nothing, so the phase runs
again from its starting state.

For the other direction, waiting until the gateway has run refresh passes after
a change, use wait_refresh_passes: /health counts every pass, changed or not.
"""

import time

import requests

from ros2_medkit_test_utils.constants import get_time_scale


def cache_generation(base_url, timeout=10):
    """Return the x-medkit-entity-cache generation of the gateway at `base_url`."""
    response = requests.get(f'{base_url}/health', timeout=timeout)
    response.raise_for_status()
    return response.json()['x-medkit-entity-cache']['generation']


def refresh_status(base_url, timeout=10, headers=None):
    """Return the gateway's discovery.refresh from /health: {'passes': int, 'pending': bool}.

    With auth on, /health without a token has no ``discovery``: pass ``headers``.
    """
    response = requests.get(f'{base_url}/health', timeout=timeout, headers=headers)
    response.raise_for_status()
    body = response.json()
    if 'discovery' not in body:
        raise AssertionError(
            f'{base_url}/health has no discovery section (auth on? pass headers with a token)')
    return body['discovery']['refresh']


def wait_refresh_passes(proc_output, gateway, base_url, count=2, *, timeout=30.0,
                        headers=None, check=None):
    """Wait until `count` refresh passes end after this call and none is pending.

    Use it after a change to the ROS graph, before checking what the gateway
    lists, and instead of a fixed sleep before a check that something is *not*
    listed. A change the gateway has not seen yet is not pending, so this
    proves that passes ran, not that the gateway saw the change.

    `proc_output` is launch_testing's output handler and `gateway` the gateway's
    launch action, started with ``create_gateway_node(refresh_log=True)``: the
    gateway prints ``refresh pass <n> done`` after each pass, and this waits for
    those lines (proc_output.waitFor blocks on the output, no polling). The pass
    number is read once from /health at the start.

    A pass counts once it ends: one that started before this call and ended
    after it counts too, so the default `count` of 2 makes sure one started
    after the call. Pass 1 only when any pass that ends later will do.
    Failed passes count too. If a change is pending after `count` passes, it
    waits for more. On a quiet graph a pass comes only from the backstop timer,
    so this can take up to ``refresh_interval_ms``. `timeout` is multiplied by
    get_time_scale(). Return the last /health status; raise AssertionError at
    the deadline.

    `check`, if given, is called after each pass, the only time the cache
    changes, so a claim that something is *not* listed is checked against
    every pass. It fails the test by raising.
    """
    start = refresh_status(base_url, headers=headers)['passes']
    budget = timeout * get_time_scale()
    deadline = time.monotonic() + budget
    passes = start
    while True:
        passes += 1
        line = f'refresh pass {passes} done'
        remaining = max(deadline - time.monotonic(), 0.0)
        if not proc_output.waitFor(line, process=gateway, timeout=remaining):
            raise AssertionError(
                f'wanted {count} refresh pass(es) after {start} with none pending; '
                f'no "{line}" line after {budget:.1f} s (gateway started with refresh_log=True?)')
        if check is not None:
            check()
        if passes >= start + count:
            status = refresh_status(base_url, headers=headers)
            if not status['pending']:
                return status


def run_while_cache_unchanged(base_url, phase, reset, attempts=5):
    """Return what `phase()` returns from a run during which the cache did not change.

    `reset()` brings the system back to the state `phase()` starts from. If the
    cache changed during each of `attempts` runs, raise AssertionError.
    """
    changes = []
    for _ in range(attempts):
        before = cache_generation(base_url)
        result = phase()
        after = cache_generation(base_url)
        if after == before:
            return result
        changes.append((before, after))
        reset()
    raise AssertionError(f'the cache changed during every run of the phase: {changes}')
