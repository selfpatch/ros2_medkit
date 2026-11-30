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

"""
ros2_medkit for LeRobot: bringup.launch.py with the lerobot plugin, healing and recording.

    ros2 launch ros2_medkit_lerobot lerobot.launch.py [extra_params_file:=mine.yaml]

Starts ros2_medkit_gateway's bringup.launch.py (the gateway, the fault manager and
the generic bridges) with config/lerobot_params.yaml as both its params_file and
its gateway_config_file. `extra_params_file` is laid over it, key by key and node
by node, so a file of your own only holds what differs (include_topics, paths).
Every other bringup.launch.py argument (server_host, server_port, enable_* ...)
is declared here too, with bringup's default and description, and passed on.

Then attach lerobot-medkit to the policy (lerobot-medkit-rollout, or
lerobot_medkit.attach()): the LeRobot component and its apps appear in the
gateway next to the robot's ROS 2 nodes.
"""

import importlib.util
import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PACKAGE = 'ros2_medkit_lerobot'
# Set by this file; the user's settings go in extra_params_file.
OWN_ARGUMENTS = ('params_file', 'gateway_config_file')
PLUGIN_PATH_KEY = 'plugins.lerobot.path'


def _flatten(prefix, value, out):
    if isinstance(value, dict):
        for key, item in value.items():
            _flatten(f'{prefix}.{key}' if prefix else str(key), item, out)
    else:
        out[prefix] = value


def _sections(data, where):
    """Return {node: {dotted key: value}} of a params file's contents."""
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ValueError(f'{where}: not a ROS 2 parameter file (no node sections)')
    sections = {}
    for node, section in data.items():
        if not isinstance(section, dict) or not isinstance(section.get('ros__parameters'), dict):
            raise ValueError(f'{where}: {node!r} has no ros__parameters mapping')
        # `fault_manager` and `/fault_manager` name the same node.
        name = node if node == '/**' else str(node).lstrip('/')
        flat = sections.setdefault(name, {})
        _flatten('', section['ros__parameters'], flat)
    return sections


def merged_params(shipped, extra, plugin_path):
    """
    Lay `extra` over `shipped` (parsed params files) and fill the plugin path.

    Both are flattened to dotted keys first, so `snapshots: {rosbag: {...}}` in one
    and `snapshots.rosbag.enabled` in the other are the same key, and the extra
    file's value wins. An empty plugins.lerobot.path becomes `plugin_path`.
    """
    sections = _sections(shipped, 'lerobot_params.yaml')
    for node, values in _sections(extra, 'extra_params_file').items():
        sections.setdefault(node, {}).update(values)
    gateway = sections.setdefault('ros2_medkit_gateway', {})
    if not gateway.get(PLUGIN_PATH_KEY):
        gateway[PLUGIN_PATH_KEY] = plugin_path
    return {node: {'ros__parameters': values} for node, values in sections.items()}


def params_yaml(params):
    """
    Return the params file text of `merged_params`, its sections in that order.

    rcl merges a section name seen again into its first place, and the launch
    file's own values for the gateway are a `/**` section: sorted, a `/**` of the
    user's would come before `ros2_medkit_gateway`, whose plugins list would then
    win over the one gateway.launch.py adds the graph provider to.
    """
    import yaml

    return yaml.safe_dump(params, sort_keys=False)


def _launch_setup(context, *_args, **_kwargs):
    import yaml

    share = get_package_share_directory(PACKAGE)
    with open(os.path.join(share, 'config', 'lerobot_params.yaml')) as f:
        shipped = yaml.safe_load(f)
    extra = None
    extra_path = LaunchConfiguration('extra_params_file').perform(context)
    if extra_path:
        with open(extra_path) as f:
            extra = yaml.safe_load(f)
    plugin = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, f'lib{PACKAGE}.so')
    params = merged_params(shipped, extra, plugin)
    # One file for both nodes: each reads its own section.
    handle, path = tempfile.mkstemp(prefix='lerobot_medkit_params_', suffix='.yaml')
    with os.fdopen(handle, 'w') as f:
        f.write(params_yaml(params))

    def remove(*_):
        try:
            os.remove(path)
        except OSError:
            pass

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=remove)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(_bringup_path()),
            launch_arguments=dict(
                {arg.name: LaunchConfiguration(arg.name) for arg in bringup_arguments()},
                params_file=path,
                gateway_config_file=path,
            ).items(),
        )
    ]


def _bringup_path():
    return os.path.join(
        get_package_share_directory('ros2_medkit_gateway'), 'launch', 'bringup.launch.py')


def bringup_arguments():
    """
    Return bringup.launch.py's arguments, less the two this file sets.

    Declared here as bringup declares them (one default, bringup's), so
    `--show-args` lists them, and passed on to it.
    """
    spec = importlib.util.spec_from_file_location('ros2_medkit_bringup', _bringup_path())
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return [
        DeclareLaunchArgument(arg.name, default_value=arg.default_value,
                              description=arg.description)
        # Its own declarations only, not those of the files it includes.
        for arg in module.generate_launch_description().entities
        if isinstance(arg, DeclareLaunchArgument) and arg.name not in OWN_ARGUMENTS
    ]


def generate_launch_description():
    return LaunchDescription(bringup_arguments() + [
        DeclareLaunchArgument(
            'extra_params_file', default_value='',
            description='Params file laid over config/lerobot_params.yaml, key by key, for '
                        'the gateway and the fault manager. Empty: the shipped file alone.'),
        OpaqueFunction(function=_launch_setup),
    ])
