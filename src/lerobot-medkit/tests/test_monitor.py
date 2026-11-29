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

"""The monitor and its description of the setup, without ROS, torch or LeRobot."""

import types

from lerobot_medkit import attach, from_dict, make_transport, MemoryTransport, NullTransport
from lerobot_medkit.entities import component_id
import pytest


class FakePolicy:
    """The attributes of a LeRobot policy the monitor reads."""

    def __init__(self, kind='act', path='selfpatch/lerobot-so101-act'):
        self.config = types.SimpleNamespace(type=kind, pretrained_path=path)


def robot(robot_id='so101', robot_type='so101_ros'):
    return types.SimpleNamespace(id=robot_id, robot_type=robot_type, name=robot_type)


def test_attach_describes_the_setup_once():
    transport = MemoryTransport()
    monitor = attach(FakePolicy(), {'transport': 'none'}, robot=robot(), transport=transport)
    assert monitor.attached
    assert len(transport.setups) == 1
    setup = transport.setups[0]
    assert setup['version'] == 1
    assert setup['component']['id'] == 'so101-lerobot'
    assert "so101_ros 'so101'" in setup['component']['description']
    apps = {app['name']: app for app in setup['apps']}
    assert apps['policy']['id'] == 'so101-lerobot-policy'
    assert apps['policy']['description'] == 'act policy from selfpatch/lerobot-so101-act'
    assert apps['medkit']['id'] == 'so101-lerobot-medkit'
    with pytest.raises(RuntimeError):
        monitor.attach()


def test_close_closes_the_transport():
    transport = MemoryTransport()
    monitor = attach(FakePolicy(), {}, robot=robot(), transport=transport)
    monitor.close()
    assert transport.closed and not monitor.attached


@pytest.mark.parametrize(
    'config, robot_, expected',
    [
        ({}, robot('so101'), 'so101-lerobot'),
        ({'component_id': 'arm-1'}, robot('so101'), 'arm-1'),
        ({}, robot('my arm/left'), 'my_arm_left-lerobot'),  # what an entity id allows
        ({'component_id': 'arm-1'}, robot(None), 'arm-1'),
        ({'component_id': 'arm-1'}, None, 'arm-1'),
    ],
)
def test_component_id(config, robot_, expected):
    assert component_id(from_dict(config), robot_) == expected


def test_component_id_from_a_robot_id_alone():
    # A process that starts lerobot-rollout and reports on the same component.
    assert component_id(from_dict({}), robot_id='arm/a') == 'arm_a-lerobot'
    assert component_id(from_dict({}), robot('x'), robot_id='so101') == 'so101-lerobot'


@pytest.mark.parametrize('robot_', [robot(None), robot(''), robot('//'), None])
def test_no_robot_id_and_no_component_id_is_refused(robot_):
    # Two arms of one type would otherwise merge into one component (`so101_ros-lerobot`).
    with pytest.raises(ValueError, match=r'--robot\.id.*component_id'):
        component_id(from_dict({}), robot_)
    with pytest.raises(ValueError, match=r'--robot\.id.*component_id'):
        attach(FakePolicy(), {}, robot=robot_, transport=MemoryTransport())


def test_policy_without_a_path():
    transport = MemoryTransport()
    attach(FakePolicy(path=None), {'component_id': 'arm-1'}, transport=transport)
    policy = transport.setups[0]['apps'][0]
    assert policy['description'] == 'act policy'
    assert transport.setups[0]['component']['description'] == 'LeRobot running the act policy'


def test_bad_config_raises_at_attach():
    with pytest.raises(ValueError, match='unknown key'):
        attach(FakePolicy(), {'nope': 1}, transport=MemoryTransport())


def test_transport_none():
    assert isinstance(make_transport(from_dict({'transport': 'none'}), 'x'), NullTransport)
