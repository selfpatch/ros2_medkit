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

"""Launch the LeRobot SO-101 example: the simulated arm, the episode runner, ros2_medkit.

The runner starts `lerobot-medkit-rollout` for each attempt (see
episode_runner.py): `lerobot-rollout` with lerobot-medkit attached, LeRobot
driving the arm through the `so101_ros` robot plugin. `camera_monitor` watches
the camera topics from the ROS 2 side. ros2_medkit is started the way a user
with a LeRobot of their own starts it, with ros2_medkit_lerobot's
lerobot.launch.py: the gateway with the `lerobot` plugin (each LeRobot that
lerobot-medkit watches as a component), the fault manager and the bridges, and
the diagnostic bridge for camera_monitor.

Arguments:
  num_episodes  attempts per campaign (default 10)
  autostart     start a campaign at launch (default false)
  medkit        start ros2_medkit (default true)
  max_steps     steps before an episode ends without success (default 300)
  results_file  where the runner appends each attempt (default /data/results/attempts.jsonl)

Environment (docker-compose.yml sets them):
  POLICY_PATH      Hugging Face repo id or local directory of the checkpoint
  POLICY_REVISION  revision of the repo (a commit hash pins it); empty for a directory
  ROBOT_ID         LeRobot's id for the robot (default so101)
"""

import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TASK = 'Pick up the red cube and lift it.'


def rollout_command(config):
    policy = os.environ.get('POLICY_PATH', '/opt/policy')
    revision = os.environ.get('POLICY_REVISION', '')
    args = [
        'lerobot-medkit-rollout',
        f"--medkit.config={os.path.join(config, 'lerobot_medkit.yaml')}",
        '--robot.type=so101_ros',
        f"--robot.id={os.environ.get('ROBOT_ID', 'so101')}",
        f'--policy.path={policy}',
        # The checkpoint holds every weight: no ImageNet backbone download.
        '--policy.pretrained_backbone_weights=null',
        '--device=cpu',
        '--strategy.type=base',
        # The rate of the training data. The simulation steps in lockstep, so the loop
        # runs as fast as it renders (about 3 Hz on a laptop CPU), and LeRobot says so.
        '--fps=50',
        # The runner puts the scene back for the next attempt.
        '--return_to_initial_position=false',
        # The first command waits for the fault manager: its recording holds it.
        '--robot.match_nodes=[/fault_manager]',
        f'--task={TASK}',
    ]
    if revision:
        args.insert(5, f'--policy.pretrained_revision={revision}')
    return shlex.join(args)


def generate_launch_description():
    policy = os.environ.get('POLICY_PATH', '/opt/policy')
    revision = os.environ.get('POLICY_REVISION', '')
    config = os.path.join(get_package_share_directory('lerobot_so101_example'), 'config')
    return LaunchDescription(
        [
            DeclareLaunchArgument('num_episodes', default_value='10'),
            DeclareLaunchArgument('autostart', default_value='false'),
            DeclareLaunchArgument('medkit', default_value='true'),
            DeclareLaunchArgument('max_steps', default_value='300'),
            DeclareLaunchArgument('results_file', default_value='/data/results/attempts.jsonl'),
            # ros2_medkit as a user with a LeRobot of their own starts it.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('ros2_medkit_lerobot'),
                        'launch',
                        'lerobot.launch.py',
                    )
                ),
                launch_arguments={
                    # All interfaces inside the container, for Docker's port mapping;
                    # the port is published on 127.0.0.1 only (docker-compose.yml),
                    # since authentication is off.
                    'server_host': '0.0.0.0',
                    'allow_unauthenticated_remote': 'true',
                    # The image topics to record: the only setting the example adds.
                    'extra_params_file': os.path.join(config, 'medkit_params.yaml'),
                }.items(),
                condition=IfCondition(LaunchConfiguration('medkit')),
            ),
            Node(
                package='ros2_medkit_diagnostic_bridge',
                executable='diagnostic_bridge_node',
                name='diagnostic_bridge',
                output='screen',
                parameters=[os.path.join(config, 'diagnostic_bridge.yaml')],
                condition=IfCondition(LaunchConfiguration('medkit')),
            ),
            Node(
                package='lerobot_so101_example',
                executable='camera_monitor',
                name='camera_monitor',
                output='screen',
            ),
            Node(
                package='lerobot_so101_example',
                executable='so101_sim_node',
                name='so101_sim',
                namespace='so101',
                output='screen',
                parameters=[
                    {
                        'max_steps': ParameterValue(
                            LaunchConfiguration('max_steps'), value_type=int
                        ),
                    }
                ],
            ),
            Node(
                package='lerobot_so101_example',
                executable='episode_runner',
                name='episode_runner',
                output='screen',
                parameters=[
                    {
                        'num_episodes': ParameterValue(
                            LaunchConfiguration('num_episodes'), value_type=int
                        ),
                        'autostart': ParameterValue(
                            LaunchConfiguration('autostart'), value_type=bool
                        ),
                        'rollout_command': rollout_command(config),
                        'checkpoint': f'{policy}@{revision}' if revision else policy,
                        'results_file': LaunchConfiguration('results_file'),
                        'robot_id': os.environ.get('ROBOT_ID', 'so101'),
                        'medkit_config': os.path.join(config, 'lerobot_medkit.yaml'),
                    }
                ],
            ),
        ]
    )
