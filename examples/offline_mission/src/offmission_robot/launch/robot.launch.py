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

"""All software of the robot: devices, position, navigation, inspection, mission and Medkit."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def localization(config):
    """Two filters: a smooth position from the wheels, and the place on the map with GNSS."""
    return [
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_odom',
            parameters=[config],
            remappings=[('odometry/filtered', '/odometry/local')],
        ),
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_map',
            parameters=[config],
            remappings=[('odometry/filtered', '/odometry/global')],
        ),
        Node(
            package='robot_localization', executable='navsat_transform_node',
            name='navsat_transform', parameters=[config],
            remappings=[
                ('gps/fix', '/gnss'), ('imu', '/imu'),
                ('odometry/filtered', '/odometry/global'), ('odometry/gps', '/gnss_odom')],
        ),
    ]


def navigation(config, behavior_tree):
    nodes = [
        Node(package='nav2_map_server', executable='map_server', parameters=[config]),
        Node(package='nav2_planner', executable='planner_server', parameters=[config]),
        Node(package='nav2_controller', executable='controller_server', parameters=[config]),
        Node(
            package='nav2_bt_navigator', executable='bt_navigator',
            parameters=[config, {'default_nav_through_poses_bt_xml': behavior_tree}],
        ),
    ]
    # The manager activates the nodes above. It comes last: they need the position, and a
    # request that it sends before they have found each other would be lost.
    manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager', parameters=[config])
    wait = Node(package='offmission_robot', executable='wait_for_position')

    def on_exit(event, _):
        return [manager] if event.returncode == 0 else []

    return [
        *nodes,
        RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=on_exit)),
        wait,
    ]


def generate_launch_description():
    share = get_package_share_directory('offmission_robot')
    config = os.path.join(share, 'config')
    launch = os.path.join(share, 'launch')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch, 'base.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch, 'medkit.launch.py'))),
        *localization(os.path.join(config, 'localization.yaml')),
        *navigation(
            os.path.join(config, 'nav2.yaml'),
            os.path.join(share, 'behavior_trees', 'rows.xml')),
        Node(
            package='offmission_camera', executable='inspection_camera_driver',
            parameters=[{'use_sim_time': True}],
            additional_env={
                'FASTRTPS_DEFAULT_PROFILES_FILE': os.path.join(config, 'fastdds_images.xml')},
        ),
        Node(package='offmission_robot', executable='inspection'),
        Node(package='offmission_robot', executable='mission_controller'),
        Node(package='offmission_robot', executable='commands'),
        # Not a part of the robot, but the gateway only offers what runs beside it.
        Node(package='offmission_sim', executable='simulator.py'),
    ])
