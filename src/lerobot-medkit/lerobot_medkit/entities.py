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

"""What a LeRobot setup looks like in ros2_medkit: one component and its apps.

The gateway plugin `lerobot` (src/ros2_medkit_plugins/ros2_medkit_lerobot)
turns this description into entities:

- the component `<robot id>-lerobot`: this LeRobot, driving this robot;
- the app `<component>-policy`: the policy it runs;
- the app `<component>-medkit`: lerobot-medkit, watching it.

All three are external entities: a fault reported with one of these ids as
`source_id` is listed on that entity.
"""

import re

VERSION = 1


def _entity_id(text):
    return re.sub(r'[^A-Za-z0-9_-]+', '_', str(text)).strip('_')[:240]


def code_prefix(config, component):
    """`config.code_prefix`, else the component id in capitals with `_` for anything else."""
    return config.code_prefix or re.sub(r'[^A-Z0-9]+', '_', component.upper()).strip('_')


def component_id(config, robot=None, robot_id=None):
    """Return the LeRobot component's id: `config.component_id`, else `<robot id>-lerobot`.

    The robot id is `robot.id` (`--robot.id` of lerobot-rollout), or `robot_id`
    for a process that has no robot object, such as one that starts
    lerobot-rollout and reports on the same component. Characters an entity id
    does not allow become `_`. Without a usable robot id and without
    `component_id`, ValueError: two robots of one type would share one component.
    """
    if config.component_id:
        return config.component_id
    if robot_id is None:
        robot_id = getattr(robot, 'id', None)
    name = _entity_id(robot_id) if robot_id is not None else ''
    if not name:
        raise ValueError(
            f'lerobot_medkit: no component id: the robot id is {robot_id!r}. Give the robot '
            'an id (--robot.id of lerobot-rollout; the component is <robot id>-lerobot) or '
            'set component_id in the lerobot_medkit config'
        )
    return f'{name}-lerobot'


def describe(policy, config, robot=None, version=''):
    """Describe the setup of `policy` (and `robot`) as the gateway plugin reads it."""
    component = component_id(config, robot)
    policy_config = getattr(policy, 'config', None)
    policy_type = getattr(policy_config, 'type', None) or type(policy).__name__
    path = getattr(policy_config, 'pretrained_path', None)
    robot_text = ''
    if robot is not None:
        robot_type = getattr(robot, 'robot_type', None) or getattr(robot, 'name', '?')
        robot_text = f" driving {robot_type} '{getattr(robot, 'id', None)}'"
    return {
        'version': VERSION,
        'component': {
            'id': component,
            'name': f'LeRobot ({component.removesuffix("-lerobot")})',
            'description': f'LeRobot running the {policy_type} policy{robot_text}',
        },
        'apps': [
            {
                'id': f'{component}-policy',
                'name': 'policy',
                'description': f'{policy_type} policy' + (f' from {path}' if path else ''),
            },
            {
                'id': f'{component}-medkit',
                'name': 'medkit',
                'description': f'lerobot-medkit {version}'.strip(),
            },
        ],
    }
