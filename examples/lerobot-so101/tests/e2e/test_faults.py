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

"""Step 3: faults from LeRobot and from ROS 2, each on the entity it is about."""

from conftest import COMPONENT, get, wait_for
import pytest

SIM = '/so101/so101_sim'


def faults(path):
    """Every fault on an entity (healed ones too), by code."""
    status, body = get(f'{path}/faults?status=all')
    assert status == 200, path
    return {f['fault_code']: f for f in body['items']}


@pytest.fixture
def restore(example):
    yield
    example.ros2('param', 'set', SIM, 'camera_fault', 'none')
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '0')
    example.ros2('param', 'set', '/episode_runner', 'robot_failure_after_steps', '0')


def test_frozen_camera_on_the_node_that_publishes_it(example, restore):
    example.ros2('param', 'set', SIM, 'camera_fault_camera', 'overhead')
    example.ros2('param', 'set', SIM, 'camera_fault_start_step', '5')
    example.ros2('param', 'set', SIM, 'camera_fault', 'frozen')
    attempt = example.run_attempts(1)[0]
    assert attempt['outcome'] == 'failure', attempt  # random policy, 30 steps

    on_sim = wait_for(
        lambda: (f := faults('/apps/so101_sim'))
        and {'CAMERA_OVERHEAD_FROZEN', 'SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN'} <= set(f) and f,
        60,
        'both frozen-camera faults on so101_sim',
    )
    for code in ('CAMERA_OVERHEAD_FROZEN', 'SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN'):
        assert on_sim[code]['reporting_sources'] == [SIM], on_sim[code]
    # The camera that stayed live raised nothing: the check sees frames, and they change.
    assert 'CAMERA_WRIST_FROZEN' not in on_sim
    assert 'SO101_LEROBOT_CAMERA_WRIST_FROZEN' not in on_sim
    # Not on the nodes that saw it.
    assert get('/apps/camera_monitor/faults?status=all')[1]['items'] == []


def confirmed_for(attempt):
    """EPISODE_FAILED on the component, once it shows this attempt's failure."""
    return wait_for(
        lambda: (f := faults(f'/components/{COMPONENT}').get('EPISODE_FAILED'))
        and f['status'] == 'CONFIRMED' and f['last_occurred'] >= attempt['end'] - 5 and f,
        60,
        f"EPISODE_FAILED of attempt {attempt['number']}",
    )


def test_failed_attempt_on_the_lerobot_component(example):
    attempt = example.run_attempts(1)[0]
    assert attempt['outcome'] == 'failure', attempt
    episode = confirmed_for(attempt)
    assert episode['reporting_sources'] == [COMPONENT]
    # The attempt, with its start and end, is in the description.
    assert attempt['episode_id'] in episode['description']
    assert 'EPISODE_FAILED' not in faults('/apps/so101_sim')


def test_each_failed_attempt_is_counted(example):
    # The runner clears EPISODE_FAILED when an attempt starts: each failed attempt is a
    # new occurrence, confirmed with its own recording, and occurrence_count counts them.
    count = confirmed_for(example.run_attempts(1)[0])['occurrence_count']
    attempts = example.run_attempts(2)
    assert [a['outcome'] for a in attempts] == ['failure', 'failure'], attempts
    assert confirmed_for(attempts[-1])['occurrence_count'] == count + 2


def test_slow_inference_on_the_policy_app(example, restore):
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '400')
    example.run_attempts(1)
    on_policy = wait_for(
        lambda: (f := faults(f'/apps/{COMPONENT}-policy'))
        and 'SO101_LEROBOT_INFERENCE_SLOW' in f and f,
        60,
        'SO101_LEROBOT_INFERENCE_SLOW on the policy app',
    )
    sources = on_policy['SO101_LEROBOT_INFERENCE_SLOW']['reporting_sources']
    assert sources == [f'{COMPONENT}-policy']
    # It rolls up to the component.
    assert 'SO101_LEROBOT_INFERENCE_SLOW' in faults(f'/components/{COMPONENT}')
    # And heals once the inferences are fast again.
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '0')
    example.run_attempts(1)
    wait_for(
        lambda: faults(f'/apps/{COMPONENT}-policy')['SO101_LEROBOT_INFERENCE_SLOW']['status']
        == 'HEALED',
        60,
        'SO101_LEROBOT_INFERENCE_SLOW to heal',
    )


def test_a_robot_failure_ends_the_rollout_with_a_fault_on_the_component(example, restore):
    example.ros2('param', 'set', '/episode_runner', 'robot_failure_after_steps', '5')
    attempt = example.run_attempts(1)[0]
    # The run ended on its own: an aborted attempt, not a failure of the policy.
    assert attempt['outcome'] == 'aborted' and attempt['rollout_exit_code'] != 0, attempt
    code = 'SO101_LEROBOT_ROLLOUT_FAILED'
    fault = wait_for(
        lambda: (f := faults(f'/components/{COMPONENT}').get(code))
        and f['status'] == 'CONFIRMED' and f,
        60,
        f'{code} on {COMPONENT}',
    )
    assert fault['reporting_sources'] == [COMPONENT]
    assert 'a robot failure: send_action: ConnectionError' in fault['description'], fault
    # The next run of the component passes it when it attaches.
    example.ros2('param', 'set', '/episode_runner', 'robot_failure_after_steps', '0')
    example.run_attempts(1)
    wait_for(
        lambda: faults(f'/components/{COMPONENT}')[code]['status'] == 'HEALED',
        60,
        f'{code} to heal',
    )
