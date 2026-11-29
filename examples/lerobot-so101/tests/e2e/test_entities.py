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

from conftest import COMPONENT, get, launch, request, stop, wait_for

APPS = {f'{COMPONENT}-policy', f'{COMPONENT}-medkit'}
ROUTE = f'/components/{COMPONENT}/x-medkit-lerobot'


def hosted_apps():
    status, body = get(f'/components/{COMPONENT}/hosts')
    return {item['id'] for item in body['items']} if status == 200 else set()


def online():
    """Each LeRobot app with its is_online flag, from /apps."""
    status, body = get('/apps')
    assert status == 200
    return {
        item['id']: item.get('x-medkit', {}).get('is_online')
        for item in body['items'] if item['id'] in APPS
    }


def app_ids():
    status, body = get('/apps')
    assert status == 200
    return {item['id'] for item in body['items']}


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


def test_online_while_the_rollout_runs_offline_after(example):
    before = len(example.attempts())
    example.start_attempts(1)
    # While lerobot-medkit-rollout runs: both apps online, next to the robot's node,
    # and none of the helper nodes (lerobot-medkit's, the robot plugin's: "_...") is an app.
    wait_for(lambda: online() == dict.fromkeys(APPS, True), 120, 'both LeRobot apps online')
    ids = app_ids()
    assert 'so101_sim' in ids  # the robot's ROS 2 node, from runtime discovery
    assert not [i for i in ids if i.startswith('_') or 'lerobot_medkit' in i], ids
    # Its monitor runs: the setup cannot be removed.
    status, body = request('DELETE', ROUTE)
    assert status == 409, body
    wait_for(lambda: len(example.attempts()) > before, 300, 'the attempt to end')
    assert example.attempts()[-1]['rollout_exit_code'] == 0, example.attempts()[-1]
    # Its process has exited: the entities stay, offline.
    wait_for(lambda: online() == dict.fromkeys(APPS, False), 60, 'both LeRobot apps offline')
    assert get(f'/components/{COMPONENT}')[0] == 200
    assert hosted_apps() == APPS
    assert not [i for i in app_ids() if i.startswith('_') or 'lerobot_medkit' in i]


def test_a_setup_no_longer_used_is_removed(example):
    if not hosted_apps():
        example.run_attempts(1)
    wait_for(lambda: online() == dict.fromkeys(APPS, False), 60, 'both LeRobot apps offline')
    status, body = request('DELETE', ROUTE)
    assert status == 200 and body == {'id': COMPONENT, 'removed': True}, body
    wait_for(lambda: get(f'/components/{COMPONENT}')[0] == 404, 30, f'{COMPONENT} to go')
    assert not APPS & app_ids()
    assert request('DELETE', ROUTE)[0] == 404
    assert request('DELETE', '/components/lerobot-so101/x-medkit-lerobot')[0] == 404  # the host
    # The next run describes it again.
    example.run_attempts(1)
    wait_for(lambda: hosted_apps() == APPS, 60, f'{COMPONENT} back')


def test_entities_come_back_after_a_gateway_restart(example):
    if not hosted_apps():
        example.run_attempts(1)
    wait_for(lambda: hosted_apps() == APPS, 60, f'{COMPONENT} in the tree')
    example.stop()
    # ros2_medkit alone, as a user starts it: no robot and no LeRobot runs, so only
    # the plugin's state file can bring the entities back.
    medkit = launch(['ros2_medkit_lerobot', 'lerobot.launch.py'], example.log_path, example.env)
    try:
        wait_for(lambda: hosted_apps() == APPS, 120, f'{COMPONENT} back after the restart')
        assert online() == dict.fromkeys(APPS, False)
        assert get(f'/apps/{COMPONENT}-policy')[0] == 200
    finally:
        stop(medkit)
        example.stop()  # waits until the gateway is gone
        example.start()
