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

import subprocess
import time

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
    example.ros2('param', 'set', '/camera_monitor', 'frozen_frames', '10')
    for name in ('inference_delay_ms', 'robot_failure_after_steps', 'inference_failure_after'):
        example.ros2('param', 'set', '/episode_runner', name, '0')


def freeze_overhead(example, start_step=5):
    example.ros2('param', 'set', SIM, 'camera_fault_camera', 'overhead')
    example.ros2('param', 'set', SIM, 'camera_fault_start_step', str(start_step))
    example.ros2('param', 'set', SIM, 'camera_fault', 'frozen')


def camera_fault():
    return faults('/apps/so101_sim').get('CAMERA_OVERHEAD_FROZEN')


def test_a_frozen_camera_is_one_fault_on_the_node_that_publishes_it(example, restore):
    # From the first step: the same pixels in every attempt, a camera that stays dead.
    freeze_overhead(example, start_step=0)
    diagnostics = subprocess.Popen(
        ['ros2', 'topic', 'echo', '/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray'],
        env=example.env, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        attempt = example.run_attempts(1)[0]
        assert attempt['outcome'] == 'failure', attempt  # random policy, 30 steps
        # camera_monitor (via the diagnostic bridge) and lerobot-medkit report one code.
        fault = wait_for(lambda: (f := camera_fault()) and f['status'] == 'CONFIRMED' and f, 60,
                         'CAMERA_OVERHEAD_FROZEN on so101_sim')
    finally:
        diagnostics.terminate()
        echoed = diagnostics.communicate(timeout=30)[0]
    assert fault['reporting_sources'] == [SIM], fault
    # camera_monitor's own report: its ERROR, on the node that publishes the camera.
    assert 'overhead camera frames are identical' in echoed, echoed[-2000:]
    assert 'hardware_id: /so101/so101_sim' in echoed
    # The camera that stayed live raised nothing, and nothing is on the nodes that saw it.
    assert 'CAMERA_WRIST_FROZEN' not in faults('/apps/so101_sim')
    assert get('/apps/camera_monitor/faults?status=all')[1]['items'] == []
    # The next attempt starts on a camera that is still frozen: neither detector passes
    # the fault on its first frames (each tells only once frames differ).
    before = len(example.attempts())
    example.start_attempts(1)
    seen = set()
    while len(example.attempts()) == before:
        seen.add(camera_fault()['status'])
        time.sleep(0.5)
    assert seen == {'CONFIRMED'}, seen
    # Frames change again: both pass it.
    example.ros2('param', 'set', SIM, 'camera_fault', 'none')
    example.run_attempts(1)
    wait_for(lambda: camera_fault()['status'] == 'HEALED', 60, 'CAMERA_OVERHEAD_FROZEN to heal')


def test_lerobot_medkit_sees_a_frozen_camera_on_its_own(example, restore):
    # camera_monitor looks away: what is raised comes from the policy's side.
    example.ros2('param', 'set', '/camera_monitor', 'frozen_frames', '100000')
    freeze_overhead(example)
    start = time.time()
    example.run_attempts(1)
    fault = wait_for(
        lambda: (f := faults('/apps/so101_sim').get('CAMERA_OVERHEAD_FROZEN'))
        and f['status'] == 'CONFIRMED' and f['last_occurred'] >= start - 5 and f,
        60,
        "lerobot-medkit's CAMERA_OVERHEAD_FROZEN on so101_sim",
    )
    assert 'as the policy received them' in fault['description'], fault
    assert fault['reporting_sources'] == [SIM], fault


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


def test_each_failed_attempt_confirms_again(example):
    # The runner passes EPISODE_FAILED when an attempt starts and fails it when the
    # attempt fails: each failed attempt confirms it again. The count is the runner's.
    first = confirmed_for(example.run_attempts(1)[0])
    before = len(example.attempts())
    example.start_attempts(1)
    wait_for(
        lambda: faults(f'/components/{COMPONENT}')['EPISODE_FAILED']['status'] == 'HEALED',
        120,
        'EPISODE_FAILED passed when the next attempt starts',
    )
    wait_for(lambda: len(example.attempts()) > before, 300, 'the attempt to end')
    attempt = example.attempts()[-1]
    assert attempt['outcome'] == 'failure', attempt
    again = confirmed_for(attempt)
    assert again['last_occurred'] > first['last_occurred']
    # Without a clear the fault manager keeps one occurrence; the attempts count them.
    assert again['occurrence_count'] == first['occurrence_count']
    assert sum(a['outcome'] == 'failure' for a in example.attempts()) >= 2


def test_slow_inference_on_the_policy_app(example, restore):
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '400')
    example.run_attempts(1)
    on_policy = wait_for(
        lambda: (f := faults(f'/apps/{COMPONENT}-policy')) and 'INFERENCE_SLOW' in f and f,
        60,
        'INFERENCE_SLOW on the policy app',
    )
    assert on_policy['INFERENCE_SLOW']['reporting_sources'] == [f'{COMPONENT}-policy']
    # It rolls up to the component.
    assert 'INFERENCE_SLOW' in faults(f'/components/{COMPONENT}')
    # And heals once the inferences are fast again.
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '0')
    example.run_attempts(1)
    wait_for(
        lambda: faults(f'/apps/{COMPONENT}-policy')['INFERENCE_SLOW']['status'] == 'HEALED',
        60,
        'INFERENCE_SLOW to heal',
    )


def rollout_failed():
    return faults(f'/components/{COMPONENT}').get('ROLLOUT_FAILED')


def test_a_robot_failure_ends_the_rollout_with_a_fault_on_the_component(example, restore):
    example.ros2('param', 'set', '/episode_runner', 'robot_failure_after_steps', '5')
    attempt = example.run_attempts(1)[0]
    # The run ended on its own: an aborted attempt, not a failure of the policy.
    assert attempt['outcome'] == 'aborted' and attempt['rollout_exit_code'] != 0, attempt
    fault = wait_for(
        lambda: (f := rollout_failed()) and f['status'] == 'CONFIRMED' and f,
        60,
        f'ROLLOUT_FAILED on {COMPONENT}',
    )
    assert fault['reporting_sources'] == [COMPONENT]
    assert 'a robot failure: send_action: ConnectionError' in fault['description'], fault
    # The next run of the component passes it when it attaches.
    example.ros2('param', 'set', '/episode_runner', 'robot_failure_after_steps', '0')
    example.run_attempts(1)
    wait_for(lambda: rollout_failed()['status'] == 'HEALED', 60, 'ROLLOUT_FAILED to heal')


def test_a_failed_inference_engine_is_reported_with_its_traceback(example, restore):
    example.ros2('param', 'set', '/episode_runner', 'inference_failure_after', '2')
    start = time.time()
    attempt = example.run_attempts(1)[0]
    assert attempt['outcome'] == 'aborted' and attempt['rollout_exit_code'] == 1, attempt
    fault = wait_for(
        lambda: (f := rollout_failed()) and f['status'] == 'CONFIRMED'
        and f['last_occurred'] >= start and f,
        60,
        f'ROLLOUT_FAILED of the inference engine on {COMPONENT}',
    )
    description = fault['description']
    # The engine's own traceback, down to the exception the model raised.
    assert 'a terminal fault of its inference engine' in description, description
    assert 'RuntimeError: injected: the model failed at inference 3' in description, description


def test_a_stop_signal_twice_is_not_a_failure(example):
    before = len(example.attempts())
    # A clean run first: whatever ROLLOUT_FAILED an earlier test left is passed.
    example.run_attempts(1)
    wait_for(lambda: (f := rollout_failed()) is None or f['status'] == 'HEALED', 60,
             'no ROLLOUT_FAILED raised')
    example.start_attempts(1)
    # The monitor is attached (its app online): LeRobot's signal handler is in place.
    wait_for(policy_online, 120, 'lerobot-medkit-rollout to run the policy')
    # Ctrl-C, and a second one while LeRobot stops.
    subprocess.run(['pkill', '-INT', '-f', 'lerobot-medkit-rollout'])
    time.sleep(0.05)
    subprocess.run(['pkill', '-INT', '-f', 'lerobot-medkit-rollout'])
    wait_for(lambda: len(example.attempts()) >= before + 2, 300, 'the stopped attempt')
    attempt = example.attempts()[-1]
    # Exit 1: LeRobot's forced exit, so the second signal arrived while it stopped.
    assert attempt['outcome'] == 'aborted' and attempt['rollout_exit_code'] == 1, attempt
    # The process has exited: a report it made was flushed to the fault manager first.
    fault = rollout_failed()
    assert fault is None or fault['status'] == 'HEALED', fault


def policy_online():
    status, body = get(f'/apps/{COMPONENT}-policy')
    return status == 200 and body.get('x-medkit', {}).get('is_online')
