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

import hashlib
import re

VERSION = 1


def _features(policy):
    features = getattr(getattr(policy, 'config', None), 'input_features', None) or {}
    return [key for key in features if str(key).startswith('observation.')]


def _entity_id(text):
    return re.sub(r'[^A-Za-z0-9_-]+', '_', str(text)).strip('_')[:240]


def fault_code(config, name):
    """Return the code of fault `name`: after `config.code_prefix` and `_` if one is set."""
    return f'{config.code_prefix}_{name}' if config.code_prefix else name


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


MAX_TOKEN = 64  # a component id may be 256 long; a topic name at most 255


def topic_token(text):
    """Return `text` as one ROS 2 name token: A-Z a-z 0-9 _, not starting with a digit or `_`.

    Any other character becomes `_`, runs of `_` become one, a leading or
    trailing `_` is dropped (a leading one would hide the topic: `_wrist`
    gives `wrist`), and a token that starts with a digit gets `id_` in front.
    An empty token is `id`. A token longer than MAX_TOKEN keeps its start and
    gets a hash of the whole text, so two long ids stay apart.
    """
    token = re.sub(r'_+', '_', re.sub(r'[^A-Za-z0-9_]', '_', str(text))).strip('_') or 'id'
    if token[0].isdigit():
        token = 'id_' + token
    if len(token) > MAX_TOKEN:
        digest = hashlib.sha1(str(text).encode()).hexdigest()[:8]
        token = f'{token[:MAX_TOKEN - 9].rstrip("_")}_{digest}'
    return token


def topic_namespace(config, component):
    """Where the policy app's topics go: `topics.namespace`, else /lerobot/<component>."""
    return config.topics.namespace or '/lerobot/' + topic_token(component)


def topic_names(config, component, input_features):
    """Return (topic of each observation key, plus action and inference_ms; keys left out).

    Each part of a key (`observation.images.wrist-left`) is a token of its own
    (`observation/images/wrist_left`). Two keys that give one topic: the second
    is left out, and returned, so the caller can say so.
    """
    ns = topic_namespace(config, component)
    topics, taken, clashes = {}, {f'{ns}/action', f'{ns}/inference_ms'}, []
    for key in input_features:
        topic = ns + '/' + '/'.join(topic_token(part) for part in str(key).split('.'))
        if topic in taken:
            clashes.append(key)
            continue
        taken.add(topic)
        topics[key] = topic
    topics['action'] = f'{ns}/action'
    topics['inference_ms'] = f'{ns}/inference_ms'
    return topics, clashes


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
                'topics': sorted(topic_names(config, component, _features(policy))[0].values())
                if config.topics.enabled
                else [],
            },
            {
                'id': f'{component}-medkit',
                'name': 'medkit',
                'description': f'lerobot-medkit {version}'.strip(),
            },
        ],
    }
