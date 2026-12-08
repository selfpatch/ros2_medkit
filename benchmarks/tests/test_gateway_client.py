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
from benchmarks.lib.gateway_client import parse_items_count


def test_items_count():
    assert parse_items_count('{"items":[{"id":"a"},{"id":"b"}]}') == 2


def test_items_count_empty():
    assert parse_items_count('{"items":[]}') == 0
