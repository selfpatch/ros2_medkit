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

"""Medkit on the robot: the fault manager with its recorder, and the gateway with the REST API."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

DATA = '/data'


def generate_launch_description():
    config = os.path.join(get_package_share_directory('offmission_robot'), 'config')
    gateway = os.path.join(get_package_share_directory('ros2_medkit_gateway'), 'config')
    recording = os.environ.get('RECORDING', 'true')
    if recording not in ('true', 'false'):
        raise RuntimeError(f'RECORDING is true or false, not "{recording}"')
    return LaunchDescription([
        Node(
            package='ros2_medkit_fault_manager', executable='fault_manager_node',
            name='fault_manager',
            parameters=[os.path.join(config, 'fault_manager.yaml'), {
                'database_path': f'{DATA}/faults.db',
                'snapshots.rosbag.enabled': recording == 'true',
                'snapshots.rosbag.storage_path': f'{DATA}/recordings',
            }],
        ),
        Node(
            package='ros2_medkit_gateway', executable='gateway_node',
            name='ros2_medkit_gateway',
            parameters=[
                os.path.join(gateway, 'gateway_params.yaml'),
                os.path.join(config, 'gateway.yaml'),
                {'discovery.manifest_path': os.path.join(config, 'manifest.yaml')},
            ],
        ),
    ])
