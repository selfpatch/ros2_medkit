# Copyright 2025 mfaferek93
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

import os

from ament_index_python.packages import get_package_prefix
from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Default web UI origins enabled when the user does not override CORS, so the
# bundled web UI works out of the box. A wildcard is deliberately not used.
CORS_DEFAULT = 'http://localhost:3000,http://localhost:5173'


def cors_override(cors_arg, config_file, default_config):
    """
    Return the ``cors.allowed_origins`` entry for the final overrides, or {}.

    The final overrides dict is applied after the config file, so anything in it
    wins per key. To avoid silently overriding a user's ``config_file``:

    - an explicit ``cors_allowed_origins`` arg always wins (empty -> [''], which
      the gateway reads as CORS off);
    - with no arg and a *custom* config file, inject nothing so the file's
      ``cors.allowed_origins`` is respected;
    - with no arg and the default config, apply the web UI origins so the bundled
      UI works out of the box.

    An empty list cannot be passed as a launch parameter (and is the untyped-empty
    shape that aborts startup), so the off case uses [''] - the same placeholder
    the gateway config ships; config.cpp filters the empty string.
    """
    if cors_arg.strip() != CORS_DEFAULT:
        origins = [o.strip() for o in cors_arg.split(',') if o.strip()] or ['']
        return {'cors.allowed_origins': origins}
    if not config_file or config_file == default_config:
        return {'cors.allowed_origins': CORS_DEFAULT.split(',')}
    return {}


GATEWAY_NODE = 'ros2_medkit_gateway'


def _gateway_parameters(path):
    """Return the gateway's parameters in a params file, as dotted keys; {} if unreadable."""
    import yaml
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        # The gateway reports a file it cannot read; here it just lists no plugins.
        return {}
    if not isinstance(data, dict):
        return {}
    out = {}

    def flatten(prefix, value):
        if isinstance(value, dict):
            for key, item in value.items():
                flatten(f'{prefix}.{key}' if prefix else str(key), item)
        else:
            out[prefix] = value

    # `/**` first, so a section that names the node wins, as in ROS 2.
    for key in sorted(data, key=lambda k: k != '/**'):
        if key == '/**' or str(key).strip('/').split('/')[-1] == GATEWAY_NODE:
            section = data[key]
            if isinstance(section, dict) and isinstance(section.get('ros__parameters'), dict):
                flatten('', section['ros__parameters'])
    return out


def plugin_overrides(files, graph_provider_path):
    """
    Return the ``plugins`` entries for the final overrides, or {}.

    The final overrides are applied after the params files and win per key, so
    ``plugins: [graph_provider]`` alone would drop every plugin the files list
    (``plugins: [lerobot]`` in a config_file, say). The graph provider is added
    to the plugins of the last file that lists any instead, once, without the
    ``[""]`` placeholder; its path is set only when no file sets one.
    """
    if not graph_provider_path:
        return {}
    plugins, path = [], ''
    for file in files:
        parameters = _gateway_parameters(file)
        listed = parameters.get('plugins')
        if isinstance(listed, list):
            plugins = [str(name) for name in listed if name]
        path = parameters.get('plugins.graph_provider.path') or path
    if 'graph_provider' not in plugins:
        plugins.append('graph_provider')
    overrides = {'plugins': plugins}
    if not path:
        overrides['plugins.graph_provider.path'] = graph_provider_path
    return overrides


def generate_launch_description():
    pkg_dir = get_package_share_directory('ros2_medkit_gateway')
    default_config = os.path.join(pkg_dir, 'config', 'gateway_params.yaml')

    # Resolve graph provider plugin path (optional - gateway starts without it)
    graph_provider_path = ''
    try:
        graph_provider_prefix = get_package_prefix('ros2_medkit_graph_provider')
        graph_provider_path = os.path.join(
            graph_provider_prefix, 'lib', 'ros2_medkit_graph_provider',
            'libros2_medkit_graph_provider_plugin.so')
    except PackageNotFoundError:
        print('[gateway.launch.py] ros2_medkit_graph_provider not installed '
              '- graph endpoints will not be available')

    if graph_provider_path and not os.path.isfile(graph_provider_path):
        print('[gateway.launch.py] WARNING: graph provider .so not found at '
              f'{graph_provider_path} - plugin will not load')
        graph_provider_path = ''

    declare_override_config_arg = DeclareLaunchArgument(
        'config_file', default_value=default_config,
        description='Path to YAML config file to override gateway parameters. Default config '
                    'is the ros2_medkit_gateway/config/gateway_params.yaml.')

    declare_host_arg = DeclareLaunchArgument(
        'server_host', default_value='127.0.0.1',
        description='Host to bind REST server (127.0.0.1 or 0.0.0.0)')

    declare_allow_remote_arg = DeclareLaunchArgument(
        'allow_unauthenticated_remote', default_value='',
        description='Let the gateway bind a non-loopback host with authentication off. '
                    'Without it such a gateway refuses to start. When set, true or false '
                    'overrides server.allow_unauthenticated_remote from the config file; '
                    'empty leaves the file in charge.')

    declare_port_arg = DeclareLaunchArgument(
        'server_port', default_value='8080',
        description='Port for REST API')

    declare_refresh_arg = DeclareLaunchArgument(
        'refresh_interval_ms', default_value='30000',
        description=(
            'Safety-backstop refresh interval in milliseconds. Primary '
            'refresh is graph-event driven (~100 ms latency); this only '
            'controls the periodic forced refresh. Must match the default '
            'in config/gateway_params.yaml.'))

    declare_cors_arg = DeclareLaunchArgument(
        'cors_allowed_origins',
        default_value=CORS_DEFAULT,
        description='Comma-separated CORS origins allowed to call the REST API from a browser, so '
                    'the bundled web UI (a different origin) works out of the box. Pass an '
                    'explicit value to override (empty disables CORS); when left at the default, '
                    'a config_file that sets cors.allowed_origins is respected. A wildcard is '
                    'intentionally not the default: with auth off and write methods enabled it '
                    'would let any site drive cross-origin writes.')

    # The cors arg is resolved at launch time (a comma-separated LaunchConfiguration
    # cannot be passed straight through as a string-array parameter) and folded in
    # by cors_override, which keeps a config_file's CORS from being silently
    # overridden by the launch default.
    def _launch_setup(context, *_args, **_kwargs):
        param_overrides = {
            'server.host': LaunchConfiguration('server_host'),
            'server.port': LaunchConfiguration('server_port'),
            'refresh_interval_ms': LaunchConfiguration('refresh_interval_ms'),
        }
        param_overrides.update(plugin_overrides(
            [default_config, LaunchConfiguration('config_file').perform(context)],
            graph_provider_path))
        # Empty leaves the config_file in charge; true and false both override it.
        allow_remote = LaunchConfiguration('allow_unauthenticated_remote').perform(context)
        if allow_remote.strip().lower() in ('true', 'false'):
            param_overrides['server.allow_unauthenticated_remote'] = (
                allow_remote.strip().lower() == 'true')
        param_overrides.update(cors_override(
            LaunchConfiguration('cors_allowed_origins').perform(context),
            LaunchConfiguration('config_file').perform(context), default_config))
        gateway = Node(
            package='ros2_medkit_gateway',
            executable='gateway_node',
            name='ros2_medkit_gateway',
            output='screen',
            parameters=[default_config, LaunchConfiguration('config_file'), param_overrides],
            arguments=['--ros-args', '--log-level', 'info'])

        def _gateway_exited(event, context):
            # A stack whose gateway is gone serves nothing: end the launch, and fail
            # it when the gateway failed (a refused start included). An exit during
            # the launch's own shutdown is not a failure.
            if context.is_shutdown:
                return None
            if event.returncode:
                raise RuntimeError(f'gateway_node exited with code {event.returncode}')
            return [Shutdown(reason='gateway_node exited')]

        on_exit = OnProcessExit(target_action=gateway, on_exit=_gateway_exited)
        return [gateway, RegisterEventHandler(on_exit)]

    return LaunchDescription([
        declare_override_config_arg,
        declare_host_arg,
        declare_allow_remote_arg,
        declare_port_arg,
        declare_refresh_arg,
        declare_cors_arg,
        OpaqueFunction(function=_launch_setup),
    ])
