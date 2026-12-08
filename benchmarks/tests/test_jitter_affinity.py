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
from benchmarks.lib import jitter
import pytest


@pytest.mark.parametrize('nproc, cpu', [(1, 0), (2, 2)])
def test_affinity_without_a_free_or_valid_cpu_is_refused(nproc, cpu):
    with pytest.raises(ValueError):
        jitter.check_affinity(nproc, cpu)


def test_load_parity_requires_fault_bursts():
    row = {'load': {'fault_bursts': 0, 'faults_accepted': 0, 'faults_requested': 0,
                    'http_per_s': 100.0, 'http_requests': 1000, 'http_errors': 0}}
    problems = jitter.check_load_parity(row, row)
    assert any('burst' in p for p in problems)


def test_load_parity_requires_http_and_sse():
    def row(http, sse_open):
        return {'load': {'fault_bursts': 3, 'faults_accepted': 12, 'faults_requested': 12,
                         'http_per_s': 100.0 if http else 0.0, 'http_requests': http,
                         'http_errors': 0, 'sse_requested': 4, 'sse_open': sse_open}}
    assert jitter.check_load_parity(row(1000, 4), row(1000, 4)) == []
    assert any('HTTP' in p for p in jitter.check_load_parity(row(0, 4), row(0, 4)))
    assert any('stream' in p for p in jitter.check_load_parity(row(1000, 4), row(1000, 2)))
