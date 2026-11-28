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

"""Launch the LeRobot SO-101 example: the simulated arm and the episode runner.

The runner starts `lerobot-rollout` for each attempt (see episode_runner.py),
with LeRobot driving the arm through the `so101_ros` robot plugin.

Arguments:
  num_episodes  attempts per campaign (default 10)
  autostart     start a campaign at launch (default false)

Environment (docker-compose.yml sets them):
  POLICY_PATH      Hugging Face repo id or local directory of the checkpoint
  POLICY_REVISION  revision of the repo (a commit hash pins it); empty for a directory
  ROBOT_ID         LeRobot's id for the robot (default so101)
"""

import os
import shlex

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

TASK = 'Pick up the red cube and lift it.'


def rollout_command():
    policy = os.environ.get('POLICY_PATH', '/opt/policy')
    revision = os.environ.get('POLICY_REVISION', '')
    args = [
        'lerobot-rollout',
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
        f'--task={TASK}',
    ]
    if revision:
        args.insert(4, f'--policy.pretrained_revision={revision}')
    return shlex.join(args)


def generate_launch_description():
    policy = os.environ.get('POLICY_PATH', '/opt/policy')
    revision = os.environ.get('POLICY_REVISION', '')
    return LaunchDescription(
        [
            DeclareLaunchArgument('num_episodes', default_value='10'),
            DeclareLaunchArgument('autostart', default_value='false'),
            Node(
                package='lerobot_so101_example',
                executable='so101_sim_node',
                name='so101_sim',
                namespace='so101',
                output='screen',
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
                        'rollout_command': rollout_command(),
                        'checkpoint': f'{policy}@{revision}' if revision else policy,
                    }
                ],
            ),
        ]
    )
