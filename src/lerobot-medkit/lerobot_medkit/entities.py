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
    return re.sub(r'[^A-Za-z0-9_-]+', '_', str(text)).strip('_')[:240] or 'lerobot'


def component_id(config, robot=None):
    """`config.component_id`, else `<robot id>-lerobot`, else `lerobot`."""
    if config.component_id:
        return config.component_id
    name = getattr(robot, 'id', None) or getattr(robot, 'name', None)
    return f'{_entity_id(name)}-lerobot' if name else 'lerobot'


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
