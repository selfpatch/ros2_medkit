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

import contextlib
import json
import os
import selectors
import shlex
import subprocess
import time

from conftest import clear_fault, COMPONENT, get, wait_for
import pytest
import yaml

SIM = '/so101/so101_sim'


def faults(path):
    """Every fault on an entity (healed ones too), by code."""
    status, body = get(f'{path}/faults?status=all')
    assert status == 200, path
    return {f['fault_code']: f for f in body['items']}


@contextlib.contextmanager
def slow_inference_config(example, tmp_path, **settings):
    """Run the attempts inside on the example's lerobot-medkit config, `settings` laid over.

    `settings` go into `slow_inference`.
    """
    out = example.ros2('param', 'get', '/episode_runner', 'rollout_command')
    command = out.split('String value is:', 1)[1].strip()
    args = shlex.split(command)
    at = next(i for i, arg in enumerate(args) if arg.startswith('--medkit.config='))
    with open(args[at].split('=', 1)[1]) as shipped:
        config = yaml.safe_load(shipped)
    config['lerobot_medkit']['slow_inference'].update(settings)
    path = tmp_path / 'lerobot_medkit.yaml'
    path.write_text(yaml.safe_dump(config))
    args[at] = f'--medkit.config={path}'

    def use(value):
        # A JSON string is a YAML one: ros2 param set keeps it a string, as it is.
        example.ros2('param', 'set', '/episode_runner', 'rollout_command', json.dumps(value))

    use(shlex.join(args))
    try:
        yield
    finally:
        use(command)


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


def read_until(stream, done, timeout, what):
    """Read a pipe until `done(text read so far)`; fail with `what` after `timeout`."""
    text = ''
    deadline = time.monotonic() + timeout
    with selectors.DefaultSelector() as selector:
        selector.register(stream, selectors.EVENT_READ)
        while not done(text):
            left = deadline - time.monotonic()
            if left <= 0 or not selector.select(left):
                pytest.fail(f'{what} within {timeout:.0f} s: {text[-2000:]}')
            chunk = os.read(stream.fileno(), 65536)
            if not chunk:
                pytest.fail(f'{what}: the output ended: {text[-2000:]}')
            text += chunk.decode(errors='replace')
    return text


def test_a_frozen_camera_is_one_fault_on_the_node_that_publishes_it(example, restore):
    freeze_overhead(example)
    # Unbuffered: each message is in the pipe as it arrives. ros2 topic echo can stay in
    # rclpy.spin after SIGTERM, so it is killed once its output is read.
    diagnostics = subprocess.Popen(
        ['ros2', 'topic', 'echo', '/diagnostics', 'diagnostic_msgs/msg/DiagnosticArray'],
        env=dict(example.env, PYTHONUNBUFFERED='1'), stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL)
    try:
        attempt = example.run_attempts(1)[0]
        assert attempt['outcome'] == 'failure', attempt  # random policy, 30 steps
        # camera_monitor (via the diagnostic bridge) and lerobot-medkit report one code.
        fault = wait_for(lambda: (f := camera_fault()) and f['status'] == 'CONFIRMED' and f, 60,
                         'CAMERA_OVERHEAD_FROZEN on so101_sim')
        # camera_monitor's own report: its ERROR, on the node that publishes the camera.
        read_until(
            diagnostics.stdout,
            lambda text: 'overhead camera frames are identical' in text
            and 'hardware_id: /so101/so101_sim' in text,
            30,
            "camera_monitor's ERROR for the overhead camera on /diagnostics",
        )
    finally:
        diagnostics.kill()
        diagnostics.wait(timeout=30)
        diagnostics.stdout.close()
    assert fault['reporting_sources'] == [SIM], fault
    # The camera that stayed live raised nothing, and nothing is on the nodes that saw it.
    assert 'CAMERA_WRIST_FROZEN' not in faults('/apps/so101_sim')
    assert get('/apps/camera_monitor/faults?status=all')[1]['items'] == []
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


def test_slow_inference_on_the_policy_app(example, restore, tmp_path):
    policy = f'/apps/{COMPONENT}-policy'
    # An earlier run whose own inferences were slow can have raised it: this run must.
    clear_fault(policy, 'INFERENCE_SLOW')
    # Each inference takes 400 ms more than the model: above the example's 300 ms limit
    # on any machine.
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '400')
    example.run_attempts(1)
    on_policy = wait_for(
        lambda: (f := faults(policy)) and 'INFERENCE_SLOW' in f and f,
        60,
        'INFERENCE_SLOW on the policy app',
    )
    assert on_policy['INFERENCE_SLOW']['reporting_sources'] == [f'{COMPONENT}-policy']
    # It rolls up to the component.
    assert 'INFERENCE_SLOW' in faults(f'/components/{COMPONENT}')
    # And heals once a run's inferences are under its limit: a limit no inference
    # reaches (max_ms at the top of its range), so the model's speed does not count.
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '0')
    with slow_inference_config(example, tmp_path, max_ms=1e7):
        example.run_attempts(1)
    wait_for(
        lambda: faults(policy)['INFERENCE_SLOW']['status'] == 'HEALED',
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
    logs = example.results_file.parent / 'logs'
    earlier = set(logs.glob('*.log'))
    example.start_attempts(1)
    # The monitor is attached (its app online): LeRobot's signal handler is in place.
    wait_for(policy_online, 120, 'lerobot-medkit-rollout to run the policy')
    log = wait_for(lambda: next(iter(set(logs.glob('*.log')) - earlier), None), 30,
                   "the stopped attempt's log")
    # Ctrl-C, and a second one once LeRobot has taken the first: two signals inside
    # one C call (a torch inference) would run its handler once.
    subprocess.run(['pkill', '-INT', '-f', 'lerobot-medkit-rollout'])
    wait_for(lambda: 'Shutdown signal 2 received' in log.read_text(errors='replace'), 30,
             "LeRobot's handler to take the first SIGINT", interval=0.01)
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
