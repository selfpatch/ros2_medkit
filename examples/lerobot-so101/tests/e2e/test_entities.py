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

"""Step 2: with lerobot-medkit attached, LeRobot is in the entity tree next to the ROS 2 part."""

from conftest import COMPONENT, get, wait_for

APPS = {f'{COMPONENT}-policy', f'{COMPONENT}-medkit'}


def hosted_apps():
    status, body = get(f'/components/{COMPONENT}/hosts')
    return {item['id'] for item in body['items']} if status == 200 else set()


def test_lerobot_component_hosts_its_policy_and_monitor(example):
    assert get(f'/components/{COMPONENT}')[0] == 404  # nothing attached yet
    attempt = example.run_attempts(1)[0]
    assert attempt['rollout_exit_code'] == 0, attempt
    wait_for(lambda: hosted_apps() == APPS, 60, f'{COMPONENT} hosting {sorted(APPS)}')
    status, component = get(f'/components/{COMPONENT}')
    assert status == 200
    assert component['id'] == COMPONENT
    for app in APPS:
        status, body = get(f'/apps/{app}/is-located-on')
        assert status == 200 and [i['id'] for i in body['items']] == [COMPONENT], app


def test_ros_side_next_to_it_and_no_helper_nodes(example):
    if not hosted_apps():
        example.run_attempts(1)
    wait_for(lambda: hosted_apps() == APPS, 60, f'{COMPONENT} in the tree')
    status, body = get('/apps')
    assert status == 200
    ids = {item['id'] for item in body['items']}
    assert 'so101_sim' in ids  # the robot's ROS 2 node, from runtime discovery
    assert APPS <= ids
    # lerobot-medkit's and the robot plugin's nodes start with "_": not apps of their own.
    assert not [i for i in ids if i.startswith('_') or 'lerobot_medkit' in i], ids


def test_entities_come_back_after_a_gateway_restart(example):
    if not hosted_apps():
        example.run_attempts(1)
    wait_for(lambda: hosted_apps() == APPS, 60, f'{COMPONENT} in the tree')
    import subprocess
    subprocess.run(['pkill', '-f', 'lib/ros2_medkit_gateway/gateway_node'], check=True)
    # The launch file starts it again; no rollout runs, so only the state file has them.
    wait_for(lambda: get('/components')[0] is None, 30, 'the gateway to go')
    wait_for(lambda: hosted_apps() == APPS, 120, f'{COMPONENT} back after the restart')
    assert get(f'/apps/{COMPONENT}-policy')[0] == 200


def test_entities_stay_after_the_rollout_ends(example):
    attempt = example.run_attempts(1)[0]
    assert attempt['rollout_exit_code'] == 0, attempt
    # lerobot-rollout has exited: its nodes are gone, the LeRobot entities are not.
    wait_for(lambda: '_lerobot_medkit_so101_lerobot' not in example.ros2('node', 'list', '-a'),
             30, 'the monitor node to leave the graph')
    assert get(f'/components/{COMPONENT}')[0] == 200
    assert hosted_apps() == APPS
