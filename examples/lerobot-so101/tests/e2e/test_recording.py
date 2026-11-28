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

from conftest import COMPONENT, GATEWAY, get, wait_for
import pytest

SIM = '/so101/so101_sim'
LEROBOT = '/lerobot/so101_lerobot'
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


def recordings(path, code):
    status, body = get(f'{path}/bulk-data/rosbags')
    if status != 200:
        return []
    return [i for i in body['items'] if code in i.get('x-medkit', {}).get('fault_codes', [])]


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


def assert_both_sides(example, bag):
    counts = counts_of(example, bag)
    for topic in ROS_TOPICS | LEROBOT_TOPICS:
        assert counts.get(topic, 0) > 0, (topic, counts)


@pytest.fixture
def restore(example):
    yield
    example.ros2('param', 'set', SIM, 'camera_fault', 'none')


def test_frozen_camera_recording_has_both_sides(example, restore, tmp_path):
    example.ros2('param', 'set', SIM, 'camera_fault_camera', 'overhead')
    example.ros2('param', 'set', SIM, 'camera_fault_start_step', '5')
    example.ros2('param', 'set', SIM, 'camera_fault', 'frozen')
    before = len(recordings('/apps/so101_sim', 'SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN'))
    example.run_attempts(1)
    found = wait_for(
        lambda: (r := recordings('/apps/so101_sim', 'SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN'))
        and len(r) > before and r,
        90,
        'a recording of SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN on so101_sim',
    )
    bag = download('/apps/so101_sim', found[-1], tmp_path)
    assert_both_sides(example, bag)

    # /action is in robot units: each one is a joint command the robot plugin sent,
    # once in radians. The random policy's actions are normalized with mean 10 and std
    # 5, so an action published before the postprocessor would not match any.
    import numpy as np
    commands = [np.array(m.position) for m in messages(bag, f'{SIM}/joint_command')]
    actions = [np.array(m.data) for m in messages(bag, f'{LEROBOT}/action')]
    assert actions and commands
    low, high = -0.17453292519943295, 1.7453292519943295  # the gripper's travel
    for action in actions[:5]:
        radians = np.radians(action)
        radians[5] = low + action[5] / 100.0 * (high - low)
        assert any(np.allclose(radians, c, atol=1e-4) for c in commands), action


def test_each_failed_attempt_has_its_own_recording(example, tmp_path):
    example.run_attempts(1)
    before = wait_for(
        lambda: recordings(f'/components/{COMPONENT}', 'EPISODE_FAILED'),
        90,
        'a recording of EPISODE_FAILED',
    )
    example.run_attempts(2)
    after = wait_for(
        lambda: (r := recordings(f'/components/{COMPONENT}', 'EPISODE_FAILED'))
        and len(r) >= len(before) + 2 and r,
        120,
        'two more EPISODE_FAILED recordings',
    )
    assert len({r['id'] for r in after}) == len(after)
    # Reported after the rollout has exited, it still has the attempt, both sides.
    assert_both_sides(example, download(f'/components/{COMPONENT}', after[-1], tmp_path))
