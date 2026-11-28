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

"""Watches a LeRobot policy from inside LeRobot.

`attach()` describes the setup (entities.py) so that ros2_medkit shows this
LeRobot, its policy and the monitor as entities, next to the ROS 2 part of
the robot.
"""

import logging

from lerobot_medkit import entities

logger = logging.getLogger('lerobot_medkit')


class PolicyMonitor:
    """Monitors `policy` (driving `robot`, if given) with `config`, through `transport`."""

    def __init__(self, policy, config, transport, robot=None):
        from lerobot_medkit import __version__

        self._policy = policy
        self._config = config
        self._transport = transport
        self._robot = robot
        self.setup = entities.describe(policy, config, robot, version=__version__)
        self._attached = False

    @property
    def attached(self):
        return self._attached

    @property
    def component_id(self):
        return self.setup['component']['id']

    def attach(self):
        if self._attached:
            raise RuntimeError('already attached')
        self._transport.describe(self.setup)
        self._attached = True
        return self

    def close(self):
        self._attached = False
        self._transport.close()


def make_transport(config, component_id):
    """Build the transport `config` names."""
    if config.transport == 'none':
        from lerobot_medkit.transport import NullTransport

        return NullTransport()
    from lerobot_medkit.rclpy_transport import RclpyTransport

    node_name = config.rclpy.node_name or f"_lerobot_medkit_{component_id.replace('-', '_')}"
    return RclpyTransport(node_name=node_name, setup_topic=config.rclpy.setup_topic)


def attach(policy, config, robot=None, transport=None):
    """Monitor `policy`. `config`: a MedkitConfig, a dict, or a YAML path.

    `robot`: the LeRobot `Robot` the policy drives, if any; its `id` names the
    component (`<robot id>-lerobot`) unless `component_id` is set.
    `transport`: a Transport to use instead of the one `config` names, for
    example `RclpyTransport(node=my_node)` to report through a node of your own.
    """
    from lerobot_medkit import config as config_module

    if isinstance(config, str):
        config = config_module.load(config)
    elif isinstance(config, dict):
        config = config_module.from_dict(config)
    if transport is None:
        transport = make_transport(config, entities.component_id(config, robot))
    return PolicyMonitor(policy, config, transport, robot=robot).attach()
