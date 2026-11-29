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

"""Configuration, from a YAML file or a dict. Unknown keys are an error.

The settings of each backend are in a section named after it (`rclpy:`), so
another backend adds its own section and the rest stays the same.
"""

import dataclasses
import re

TRANSPORTS = ('rclpy', 'none')
ENTITY_ID = re.compile(r'[A-Za-z0-9_-]{1,256}')
NODE_NAME = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')
TOPIC = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


def _expect(name, value, kind):
    if not isinstance(value, kind) or (kind is not bool and isinstance(value, bool)):
        raise ValueError(f'{name}: expected {kind.__name__}, got {value!r}')


@dataclasses.dataclass
class RclpyConfig:
    """The ROS 2 backend (`transport: rclpy`)."""

    # Empty: `_lerobot_medkit_<component id>`. A leading `_` keeps the node out
    # of ros2_medkit's runtime discovery (filter_internal_nodes): the gateway
    # plugin `lerobot` shows the LeRobot entities instead.
    node_name: str = ''
    # Where the LeRobot setup is described for the gateway plugin.
    setup_topic: str = '/lerobot_medkit/setup'

    def validate(self, where):
        _expect(f'{where}.node_name', self.node_name, str)
        _expect(f'{where}.setup_topic', self.setup_topic, str)
        if self.node_name and not NODE_NAME.fullmatch(self.node_name):
            raise ValueError(f'{where}.node_name {self.node_name!r}: use A-Z a-z 0-9 _')
        if not TOPIC.fullmatch(self.setup_topic):
            raise ValueError(f'{where}.setup_topic {self.setup_topic!r}: an absolute topic name')


@dataclasses.dataclass
class MedkitConfig:
    # The id of the LeRobot component in ros2_medkit. Empty: `<robot id>-lerobot`,
    # from the robot given to attach() (`--robot.id` of lerobot-rollout); attach()
    # refuses a robot without an id then.
    component_id: str = ''
    transport: str = 'rclpy'
    rclpy: RclpyConfig = dataclasses.field(default_factory=RclpyConfig)

    def __post_init__(self):
        _expect('component_id', self.component_id, str)
        _expect('transport', self.transport, str)
        if self.component_id and not ENTITY_ID.fullmatch(self.component_id):
            raise ValueError(f'component_id {self.component_id!r}: 1 to 256 of A-Z a-z 0-9 _ -')
        if self.transport not in TRANSPORTS:
            raise ValueError(f'transport {self.transport!r}: use one of {TRANSPORTS}')
        self.rclpy.validate('rclpy')


def _build(cls, values, where):
    if not isinstance(values, dict):
        raise ValueError(f'{where}: expected a mapping')
    fields = {f.name: f for f in dataclasses.fields(cls)}
    unknown = sorted(set(values) - set(fields))
    if unknown:
        raise ValueError(f'{where}: unknown key(s) {unknown}')
    kwargs = {}
    for name, value in values.items():
        nested = fields[name].default_factory
        if dataclasses.is_dataclass(nested):
            # An empty section (`rclpy:` with nothing under it) is the defaults; any
            # other value that is not a mapping is refused by _build.
            kwargs[name] = _build(nested, {} if value is None else value, f'{where}.{name}')
        else:
            kwargs[name] = value
    return cls(**kwargs)


def from_dict(values):
    """Build a MedkitConfig from a dict, with or without a `lerobot_medkit:` top key."""
    if values is None:  # an empty file
        values = {}
    if isinstance(values, dict) and set(values) == {'lerobot_medkit'}:
        values = values['lerobot_medkit']
        if values is None:
            values = {}
    return _build(MedkitConfig, values, 'lerobot_medkit')


def load(path):
    import yaml

    with open(path) as f:
        return from_dict(yaml.safe_load(f))
