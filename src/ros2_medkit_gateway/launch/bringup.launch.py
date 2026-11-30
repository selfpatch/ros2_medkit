# Copyright 2026 mfaferek93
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

"""Single-command bringup for the local medkit stack."""

# Composes the gateway, the fault_manager and the generic fault bridges via
# IncludeLaunchDescription so a user gets a fault-diagnosable stack with one
# command and no manual topic/service wiring. Each component is individually
# toggleable, and a shared params file turns on healing and black-box capture
# that the conservative per-node defaults leave off.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(package, launch_file, enable_arg=None, launch_arguments=None):
    source = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(package), 'launch', launch_file))
    kwargs = {}
    if launch_arguments is not None:
        kwargs['launch_arguments'] = launch_arguments.items()
    if enable_arg is not None:
        kwargs['condition'] = IfCondition(LaunchConfiguration(enable_arg))
    return IncludeLaunchDescription(source, **kwargs)


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('ros2_medkit_gateway'),
        'config',
        'bringup_params.yaml',
    )
    default_gateway_config = os.path.join(
        get_package_share_directory('ros2_medkit_gateway'),
        'config',
        'gateway_params.yaml',
    )

    params_file = LaunchConfiguration('params_file')
    server_host = LaunchConfiguration('server_host')
    server_port = LaunchConfiguration('server_port')
    cors_allowed_origins = LaunchConfiguration('cors_allowed_origins')

    args = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Parameter file applied to the fault_manager (turns on healing + '
                        'black-box rosbag). The bridges run with their own configs; tune '
                        'those via their launch args. The gateway reads gateway_config_file.'),
        # config_file:= on the command line reaches an included launch file as is, so
        # it was the way to give the gateway a file: it stays the default here.
        DeclareLaunchArgument(
            'gateway_config_file',
            default_value=LaunchConfiguration('config_file', default=default_gateway_config),
            description='Parameter file for the gateway (its config_file in gateway.launch.py), '
                        'applied over the gateway defaults: plugins and their settings, for '
                        'example. Defaults to config_file when that is given. One file can '
                        'hold both the fault_manager and the ros2_medkit_gateway sections and '
                        'be passed as both arguments.'),
        DeclareLaunchArgument(
            'server_host', default_value='127.0.0.1',
            description='Host to bind the gateway REST server (127.0.0.1 or 0.0.0.0).'),
        DeclareLaunchArgument(
            'allow_unauthenticated_remote', default_value='false',
            description='Let the gateway bind a non-loopback server_host with authentication off. '
                        'Without it, or MEDKIT_JWT_SECRET, such a gateway refuses to start.'),
        DeclareLaunchArgument(
            'server_port', default_value='8080',
            description='Gateway REST API port.'),
        DeclareLaunchArgument(
            'cors_allowed_origins',
            default_value='http://localhost:3000,http://localhost:5173',
            description='Comma-separated CORS origins allowed to call the gateway from a browser, '
                        'so the web UI works out of the box. Empty disables CORS.'),
        DeclareLaunchArgument(
            'enable_fault_manager', default_value='true',
            description='Start the fault_manager node.'),
        DeclareLaunchArgument(
            'enable_log_bridge', default_value='true',
            description='Start the log_bridge (/rosout -> faults). Cost scales with log volume; '
                        'raise log_bridge severity_floor on chatty stacks.'),
        DeclareLaunchArgument(
            'enable_action_status_bridge', default_value='true',
            description='Start the action_status_bridge (aborted action goals -> faults). '
                        'Rescans the ROS graph every rescan_period_sec (raise on large graphs).'),
        DeclareLaunchArgument(
            'enable_diagnostic_bridge', default_value='false',
            description='Start the diagnostic_bridge (/diagnostics -> faults). Opt-in: for legacy '
                        'diagnostic_updater publishers; new code should report faults natively.'),
    ]

    allow_unauthenticated_remote = LaunchConfiguration('allow_unauthenticated_remote')
    gateway = _include(
        'ros2_medkit_gateway', 'gateway.launch.py',
        launch_arguments={'config_file': LaunchConfiguration('gateway_config_file'),
                          'server_host': server_host, 'server_port': server_port,
                          'allow_unauthenticated_remote': allow_unauthenticated_remote,
                          'cors_allowed_origins': cors_allowed_origins})
    fault_manager = _include(
        'ros2_medkit_fault_manager', 'fault_manager.launch.py',
        enable_arg='enable_fault_manager',
        launch_arguments={'params_file': params_file})
    log_bridge = _include(
        'ros2_medkit_log_bridge', 'log_bridge.launch.py',
        enable_arg='enable_log_bridge')
    action_status_bridge = _include(
        'ros2_medkit_action_status_bridge', 'action_status_bridge.launch.py',
        enable_arg='enable_action_status_bridge')
    diagnostic_bridge = _include(
        'ros2_medkit_diagnostic_bridge', 'diagnostic_bridge.launch.py',
        enable_arg='enable_diagnostic_bridge')

    return LaunchDescription(
        args + [gateway, fault_manager, log_bridge, action_status_bridge, diagnostic_bridge])
