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

"""Step 3: a robot id that is not an entity id names the same component on both sides.

Last of the session: the fault manager keeps one record per code, so the
EPISODE_FAILED of a second robot id joins the record the other tests use.
"""

from conftest import get, wait_for


def test_a_robot_id_an_entity_id_does_not_allow(example):
    # The runner and the monitor take the component id from lerobot-medkit: the same one.
    example.stop()
    saved, example.env = example.env, dict(example.env, ROBOT_ID='arm/a')
    try:
        example.start()
        attempt = example.run_attempts(1)[0]
        assert attempt['outcome'] == 'failure', attempt
        component = 'arm_a-lerobot'
        assert get(f'/components/{component}')[0] == 200  # what the monitor described
        assert get(f'/apps/{component}-policy')[0] == 200
        # The runner's failure is reported with that id as its source.
        wait_for(
            lambda: component in next(
                (f['reporting_sources'] for f in get('/faults?status=all')[1]['items']
                 if f['fault_code'] == 'EPISODE_FAILED'), []),
            60,
            f'EPISODE_FAILED reported by {component}',
        )
    finally:
        example.stop()
        example.env = saved
        example.start()
