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
"""

import requests


def cache_generation(base_url, timeout=10):
    """Return the x-medkit-entity-cache generation of the gateway at `base_url`."""
    response = requests.get(f'{base_url}/health', timeout=timeout)
    response.raise_for_status()
    return response.json()['x-medkit-entity-cache']['generation']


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
