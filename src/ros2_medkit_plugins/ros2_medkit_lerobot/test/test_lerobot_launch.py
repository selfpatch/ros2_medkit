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

"""lerobot.launch.py: the shipped params, laid under a file of the user's own."""

import importlib.util
import os

import pytest
import yaml

HERE = os.path.dirname(__file__)
LAUNCH = os.path.join(HERE, '..', 'launch', 'lerobot.launch.py')
SHIPPED = os.path.join(HERE, '..', 'config', 'lerobot_params.yaml')
PLUGIN = '/opt/ws/lib/ros2_medkit_lerobot/libros2_medkit_lerobot.so'


@pytest.fixture(scope='module')
def launch():
    spec = importlib.util.spec_from_file_location('lerobot_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def shipped():
    with open(SHIPPED) as f:
        return yaml.safe_load(f)


def values(params, node):
    return params[node]['ros__parameters']


def test_shipped_file_loads_the_plugin_and_heals_and_records(launch, shipped):
    params = launch.merged_params(shipped, None, PLUGIN)
    gateway = values(params, 'ros2_medkit_gateway')
    assert gateway['plugins'] == ['lerobot']
    assert gateway['plugins.lerobot.path'] == PLUGIN
    fault_manager = values(params, 'fault_manager')
    assert fault_manager['healing_enabled'] is True
    assert fault_manager['confirmation_threshold'] == -1
    assert fault_manager['snapshots.rosbag.enabled'] is True
    assert fault_manager['snapshots.rosbag.topics'] == 'all'


def test_extra_file_wins_key_by_key(launch, shipped):
    # Nested in the user's file, dotted in the shipped one: one key, the user's value.
    extra = {
        '/fault_manager': {'ros__parameters': {
            'snapshots': {'rosbag': {'include_topics': ['/cam/compressed'], 'duration_sec': 30.0}},
        }},
    }
    fault_manager = values(launch.merged_params(shipped, extra, PLUGIN), 'fault_manager')
    assert fault_manager['snapshots.rosbag.include_topics'] == ['/cam/compressed']
    assert fault_manager['snapshots.rosbag.duration_sec'] == 30.0
    assert 'snapshots' not in fault_manager  # no nested copy left beside the dotted keys
    assert fault_manager['snapshots.rosbag.enabled'] is True  # the rest stays


def test_a_plugin_path_the_user_sets_is_kept(launch, shipped):
    extra = {'ros2_medkit_gateway': {'ros__parameters': {'plugins.lerobot.path': '/my.so'}}}
    gateway = values(launch.merged_params(shipped, extra, PLUGIN), 'ros2_medkit_gateway')
    assert gateway['plugins.lerobot.path'] == '/my.so'


def test_other_nodes_of_the_extra_file_are_added(launch, shipped):
    extra = {'/**': {'ros__parameters': {'use_sim_time': True}}}
    params = launch.merged_params(shipped, extra, PLUGIN)
    assert values(params, '/**') == {'use_sim_time': True}


def test_the_written_file_keeps_the_gateway_section_before_a_users_slash_star_star(
        launch, shipped):
    # The launch values for the gateway are a `/**` section that rcl merges into the
    # first `/**`: the gateway's own section must come before it, or it wins.
    extra = {'/**': {'ros__parameters': {'use_sim_time': True}}}
    text = launch.params_yaml(launch.merged_params(shipped, extra, PLUGIN))
    assert list(yaml.safe_load(text)) == ['ros2_medkit_gateway', 'fault_manager', '/**']


@pytest.mark.parametrize('extra', [['a'], {'fault_manager': {'healing_enabled': True}}])
def test_a_file_that_is_not_a_params_file_is_refused(launch, shipped, extra):
    with pytest.raises(ValueError, match='extra_params_file'):
        launch.merged_params(shipped, extra, PLUGIN)
