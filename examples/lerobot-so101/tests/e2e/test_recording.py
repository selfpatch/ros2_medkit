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

"""Step 4: one MCAP per fault event, with the LeRobot side and the ROS 2 side."""

import urllib.request

from conftest import clear_fault, COMPONENT, GATEWAY, get, wait_for
import pytest

SIM = '/so101/so101_sim'
LEROBOT = '/lerobot/example'  # topics.namespace, config/lerobot_medkit.yaml
ROS_TOPICS = {
    f'{SIM}/joint_states',
    f'{SIM}/joint_command',
    f'{SIM}/camera/overhead/image_raw/compressed',
}
LEROBOT_TOPICS = {
    f'{LEROBOT}/observation/state',
    f'{LEROBOT}/observation/images/overhead',
    f'{LEROBOT}/action',
    f'{LEROBOT}/inference_ms',
}


def recordings(path, code=None):
    """Return the recordings listed on `path`, only those of fault `code` when it is given."""
    status, body = get(f'{path}/bulk-data/rosbags')
    if status != 200:
        return []
    return [i for i in body['items']
            if code is None or code in i.get('x-medkit', {}).get('fault_codes', [])]


def new_recordings(path, code, before, count=1, timeout=90):
    """Wait for `count` recordings of `code` not in `before` (ids); return them, oldest first.

    The fault manager lists recordings newest first, so a position says nothing:
    a recording is new when its id was not there before the injection.
    """
    found = wait_for(
        lambda: len(r := [i for i in recordings(path, code) if i['id'] not in before]) >= count
        and r,
        timeout,
        f'{count} new recording(s) of {code} on {path}',
    )
    return sorted(found, key=lambda i: i['creation_date'])


def ids(path, code=None):
    return {i['id'] for i in recordings(path, code)}


def download(path, recording, tmp_path):
    target = tmp_path / f"{recording['id']}.mcap"
    with urllib.request.urlopen(f"{GATEWAY}{path}/bulk-data/rosbags/{recording['id']}") as r:
        target.write_bytes(r.read())
    return target


def counts_of(example, bag):
    """Each topic of a recording with its message count, from `ros2 bag info`."""
    counts = {}
    for line in example.ros2('bag', 'info', '-s', 'mcap', str(bag)).splitlines():
        if 'Topic:' in line and 'Count:' in line:
            topic = line.split('Topic:')[1].split('|')[0].strip()
            counts[topic] = int(line.split('Count:')[1].split('|')[0].strip())
    return counts


def messages(bag, topic):
    """Every message on `topic` in a recording, in order."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        out.append(deserialize_message(data, get_message(types[topic])))
    return out


def receive_times(bag, topic):
    """Return the times (ns, wall clock) the fault manager received each message on `topic`."""
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while reader.has_next():
        out.append(reader.read_next()[2])
    return out


def created(recording):
    """Return when the fault manager made `recording` (s, wall clock)."""
    import datetime
    return datetime.datetime.fromisoformat(recording['creation_date']).timestamp()


def assert_held_from_first_step(bags, attempt):
    """Assert that the recordings `bags` together hold `attempt` from its first step, both sides.

    There is a command for each step of the attempt, the first answers the observation
    the reset published, and each pairs with the action it was made from (/action:
    robot units, the command: radians), and back.
    """
    import numpy as np
    start, end = int(attempt['start'] * 1e9), int(attempt['end'] * 1e9)

    def of_attempt(topic):
        received = [(t, m) for bag in bags
                    for t, m in zip(receive_times(bag, topic), messages(bag, topic))
                    if start <= t <= end]
        return [m for _, m in sorted(received, key=lambda pair: pair[0])]

    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    # Every stamp is on the wall clock: the reset's is the first after the start.
    reset = min(s for s in map(stamp, of_attempt(f'{SIM}/joint_states')) if s >= attempt['start'])
    commands = of_attempt(f'{SIM}/joint_command')
    assert len(commands) >= attempt['steps'], (len(commands), attempt['steps'])
    assert stamp(commands[0]) == reset, (reset, [stamp(c) for c in commands[:3]])
    low, high = -0.17453292519943295, 1.7453292519943295  # the gripper's travel
    made = []
    for action in (np.array(m.data) for m in of_attempt(f'{LEROBOT}/action')):
        radians = np.radians(action)
        radians[5] = low + action[5] / 100.0 * (high - low)
        made.append(radians)
    sent = [np.array(c.position) for c in commands]
    unsent = [m for m in made if not any(np.allclose(m, s, atol=1e-4) for s in sent)]
    unmade = [s for s in sent if not any(np.allclose(s, m, atol=1e-4) for m in made)]
    assert not unsent and not unmade, (len(made), len(sent), unsent[:2], unmade[:2])


def assert_both_sides(example, bag):
    counts = counts_of(example, bag)
    for topic in ROS_TOPICS | LEROBOT_TOPICS:
        assert counts.get(topic, 0) > 0, (topic, counts)


def assert_one_file(example, bag, recording):
    # The download is the first storage file: the recording must fit in one.
    assert recording.get('size', 0) < 50 * 1024 * 1024, recording
    info = example.ros2('bag', 'info', '-s', 'mcap', str(bag))
    assert 'Files:' in info and info.count('.mcap') == 1, info


@pytest.fixture
def restore(example):
    yield
    example.ros2('param', 'set', SIM, 'camera_fault', 'none')
    for name in ('inference_delay_ms', 'inference_failure_after'):
        example.ros2('param', 'set', '/episode_runner', name, '0')


def test_frozen_camera_recording_has_both_sides(example, restore, tmp_path):
    code = 'CAMERA_OVERHEAD_FROZEN'
    before = ids('/apps/so101_sim', code)
    example.ros2('param', 'set', SIM, 'camera_fault_camera', 'overhead')
    example.ros2('param', 'set', SIM, 'camera_fault_start_step', '5')
    example.ros2('param', 'set', SIM, 'camera_fault', 'frozen')
    attempt = example.run_attempts(1)[0]
    recording = new_recordings('/apps/so101_sim', code, before)[-1]
    bag = download('/apps/so101_sim', recording, tmp_path)
    assert_both_sides(example, bag)
    assert_one_file(example, bag, recording)

    # /action is in robot units: each one is a joint command the robot plugin sent,
    # once in radians. The random policy's actions are normalized with mean 10 and std
    # 5, so an action published before the postprocessor would not match any.
    # The window also holds the end of the runs before this one, whose last action
    # can be published with no command recorded (the run is stopped and exits): only
    # this attempt's actions are checked.
    import numpy as np
    start_ns = int(attempt['start'] * 1e9)
    commands = [np.array(m.position) for m in messages(bag, f'{SIM}/joint_command')]
    topic = f'{LEROBOT}/action'
    actions = [
        np.array(m.data)
        for t, m in zip(receive_times(bag, topic), messages(bag, topic))
        if t >= start_ns
    ]
    assert actions and commands
    low, high = -0.17453292519943295, 1.7453292519943295  # the gripper's travel
    for action in actions[:5]:
        radians = np.radians(action)
        radians[5] = low + action[5] / 100.0 * (high - low)
        assert any(np.allclose(radians, c, atol=1e-4) for c in commands), action
    # The images as the policy got them, taken down to the budget.
    image = messages(bag, f'{LEROBOT}/observation/images/overhead')[0]
    assert (image.height, image.width, image.encoding) == (60, 80, '32FC3')


def test_each_failed_attempt_has_its_own_recording(example, tmp_path):
    path, code = f'/components/{COMPONENT}', 'EPISODE_FAILED'
    before, before_any = ids(path, code), ids(path)
    attempts = example.run_attempts(2)
    assert [a['outcome'] for a in attempts] == ['failure', 'failure'], attempts
    found = new_recordings(path, code, before, count=2, timeout=120)
    assert len({r['creation_date'] for r in found}) == len(found)
    new = [r for r in recordings(path) if r['id'] not in before_any]
    bags = {r['id']: download(path, r, tmp_path) for r in new}
    # Reported after the rollout has exited, it still has the attempt, both sides.
    assert_both_sides(example, bags[found[-1]['id']])
    assert_one_file(example, bags[found[-1]['id']], found[-1])
    # The run waits for the fault manager to hear it: the recordings of the component made
    # since an attempt started hold it from its first step. The fault manager has one
    # buffer, so another fault in the attempt (INFERENCE_SLOW on a loaded CPU) takes the
    # start into its own recording.
    for attempt in attempts:
        since = [bags[r['id']] for r in new if created(r) >= attempt['start']]
        assert_held_from_first_step(since, attempt)


def test_slow_inference_recording_has_both_sides(example, restore, tmp_path):
    path, code = f'/apps/{COMPONENT}-policy', 'INFERENCE_SLOW'
    before = ids(path, code)
    # Raised and not healed, by an earlier run whose own inferences were slow, it would
    # not be confirmed again: no new recording. Each inference here takes 400 ms more
    # than the model, above the example's 300 ms limit on any machine.
    clear_fault(path, code)
    example.ros2('param', 'set', '/episode_runner', 'inference_delay_ms', '400')
    example.run_attempts(1)
    recording = new_recordings(path, code, before)[-1]
    assert_both_sides(example, download(path, recording, tmp_path))


def test_a_failed_inference_engine_recording_has_both_sides(example, restore, tmp_path):
    # LeRobot's asynchronous engine: the observation comes from predict_action_chunk on
    # the engine's thread, and the action from what the engine handed the robot.
    path, code = f'/components/{COMPONENT}', 'ROLLOUT_FAILED'
    before = ids(path, code)
    # Inference 3 fails, at about step 11 of 30: each inference gives n_action_steps (10)
    # actions and one more chunk waits in the queue.
    example.ros2('param', 'set', '/episode_runner', 'inference_failure_after', '2')
    attempt = example.run_attempts(1)[0]
    assert attempt['outcome'] == 'aborted', attempt
    recording = new_recordings(path, code, before)[-1]
    # Ended by the injected failure, not by one of LeRobot's own limits.
    status, body = get(f'{path}/faults?status=all')
    fault = next(f for f in body['items'] if f['fault_code'] == code)
    assert 'RuntimeError: injected: the model failed' in fault['description'], fault
    bag = download(path, recording, tmp_path)
    assert_both_sides(example, bag)
    # The window also holds the runs before this one, on the same topics: what this
    # run published on the RTC path comes after its start.
    start_ns = int(attempt['start'] * 1e9)
    for topic in LEROBOT_TOPICS:
        assert any(t >= start_ns for t in receive_times(bag, topic)), topic
