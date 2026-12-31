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

"""Devices of the robot: bridge to the simulated sensors, motor controllers, robot description."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    share = get_package_share_directory('offmission_robot')
    urdf = xacro.process_file(os.path.join(share, 'urdf', 'robot.urdf.xacro')).toxml()
    return LaunchDescription([
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='device_bridge',
            parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'use_sim_time': True, 'robot_description': urdf}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[os.path.join(share, 'config', 'controllers.yaml')],
            remappings=[('/wheels/cmd_vel', '/cmd_vel'), ('/wheels/odom', '/wheel_odom')],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster', 'wheels', 'motor_status',
                '--controller-manager-timeout', '60', '--switch-timeout', '60'],
        ),
    ])
