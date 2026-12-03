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

"""`--robot.type=so101_ros`: the configuration."""

from dataclasses import dataclass, field

from lerobot.robots.config import RobotConfig

SO101_JOINTS = (
    'shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'
)


@dataclass
class ROSCameraConfig:
    """One camera: an `sensor_msgs/Image` topic (rgb8) and the size the policy expects."""

    topic: str = ''
    width: int = 320
    height: int = 240
    # Nominal rate, for LeRobot (datasets, videos). The images come when the driver sends them.
    fps: int = 30


def _default_cameras():
    return {
        name: ROSCameraConfig(topic=f'camera/{name}/image_raw') for name in ('wrist', 'overhead')
    }


@RobotConfig.register_subclass('so101_ros')
@dataclass(kw_only=True)
class SO101ROSConfig(RobotConfig):
    """An SO-101 driven over ROS 2 topics.

    Relative topics are resolved under `namespace`, the namespace of the driver node.
    """

    namespace: str = '/so101/so101_sim'
    joint_states_topic: str = 'joint_states'
    joint_command_topic: str = 'joint_command'
    cameras: dict[str, ROSCameraConfig] = field(default_factory=_default_cameras)
    joints: list[str] = field(default_factory=lambda: list(SO101_JOINTS))
    gripper_joint: str = 'gripper'
    # Closed and open gripper positions in radians (the so101-nexus simulation's).
    gripper_limits_rad: tuple[float, float] = (-0.17453292519943295, 1.7453292519943295)
    # A leading underscore hides the node from ros2_medkit's runtime discovery
    # (filter_internal_nodes): it is LeRobot's side of the link, not a part of the robot.
    node_name: str = '_lerobot_so101_ros'
    # connect() waits this long for the first complete observation.
    connect_timeout_s: float = 60.0
    # get_observation() waits this long for an observation newer than the last one,
    # then returns the last one again (the driver holds the arm meanwhile).
    step_timeout_s: float = 2.0
    # connect() then waits, at most match_timeout_s, until the command publisher has
    # matched every subscription the graph shows on the command topic, those of these
    # nodes (fully qualified: /fault_manager) among them: a command sent before a
    # subscription matches never reaches it. 0 to 120; 0: no wait. A shutdown signal
    # at any point in connect() ends it.
    match_nodes: list[str] = field(default_factory=list)
    match_timeout_s: float = 10.0
