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

"""gateway.launch.py keeps the plugins its config_file lists when it adds the graph provider."""

import importlib.util
import os

import pytest

LAUNCH = os.path.join(os.path.dirname(__file__), '..', '..', 'launch', 'gateway.launch.py')
GRAPH = '/opt/x/libros2_medkit_graph_provider_plugin.so'


@pytest.fixture(scope='module')
def launch():
    spec = importlib.util.spec_from_file_location('gateway_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def params(tmp_path, name, text):
    path = tmp_path / name
    path.write_text(text)
    return str(path)


DEFAULT = """
ros2_medkit_gateway:
  ros__parameters:
    plugins: [""]
    plugins.graph_provider.path: ""
"""


def test_default_config_gets_the_graph_provider(launch, tmp_path):
    default = params(tmp_path, 'default.yaml', DEFAULT)
    assert launch.plugin_overrides([default, default], GRAPH) == {
        'plugins': ['graph_provider'],
        'plugins.graph_provider.path': GRAPH,
    }


def test_plugins_of_a_config_file_are_kept(launch, tmp_path):
    default = params(tmp_path, 'default.yaml', DEFAULT)
    mine = params(tmp_path, 'mine.yaml', """
ros2_medkit_gateway:
  ros__parameters:
    plugins: ["lerobot"]
    plugins.lerobot.path: "/opt/lib/libros2_medkit_lerobot.so"
""")
    overrides = launch.plugin_overrides([default, mine], GRAPH)
    assert overrides['plugins'] == ['lerobot', 'graph_provider']
    assert overrides['plugins.graph_provider.path'] == GRAPH


def test_listed_graph_provider_is_not_added_twice_and_its_path_is_kept(launch, tmp_path):
    mine = params(tmp_path, 'mine.yaml', """
/ros2_medkit_gateway:
  ros__parameters:
    plugins: ["graph_provider", "lerobot"]
    plugins.graph_provider.path: "/my/graph.so"
""")
    assert launch.plugin_overrides([mine], GRAPH) == {'plugins': ['graph_provider', 'lerobot']}


def test_nested_keys_are_read_like_dotted_ones(launch, tmp_path):
    mine = params(tmp_path, 'mine.yaml', """
ros2_medkit_gateway:
  ros__parameters:
    plugins.graph_provider:
      path: "/my/graph.so"
""")
    assert launch.plugin_overrides([mine], GRAPH) == {'plugins': ['graph_provider']}


def plugins_of(launch, files, fqn='/ros2_medkit_gateway'):
    return launch.plugin_overrides(files, GRAPH, fqn)['plugins']


def test_sections_apply_in_file_order_like_ros2(launch, tmp_path):
    # rclcpp applies each matching section in turn: the later one wins, named or not.
    wildcard_last = params(tmp_path, 'a.yaml', """
ros2_medkit_gateway:
  ros__parameters:
    plugins: ["lerobot"]
/**:
  ros__parameters:
    plugins: ["other"]
""")
    assert plugins_of(launch, [wildcard_last]) == ['other', 'graph_provider']
    named_last = params(tmp_path, 'b.yaml', """
/**:
  ros__parameters:
    plugins: ["other"]
ros2_medkit_gateway:
  ros__parameters:
    plugins: ["lerobot"]
""")
    assert plugins_of(launch, [named_last]) == ['lerobot', 'graph_provider']


def test_a_section_keeps_the_place_it_was_first_seen_in(launch, tmp_path):
    # rcl reads all files into one list: /** of the second file updates the /**
    # of the first, which comes before the named section.
    first = params(tmp_path, 'first.yaml', """
/**:
  ros__parameters:
    plugins: ["a"]
ros2_medkit_gateway:
  ros__parameters:
    plugins: ["named"]
""")
    second = params(tmp_path, 'second.yaml', """
/**:
  ros__parameters:
    plugins: ["b"]
""")
    assert plugins_of(launch, [first, second]) == ['named', 'graph_provider']


def test_a_section_matches_the_full_node_name(launch, tmp_path):
    mine = params(tmp_path, 'mine.yaml', """
/other/ros2_medkit_gateway:
  ros__parameters:
    plugins: ["other"]
""")
    assert plugins_of(launch, [mine]) == ['graph_provider']
    assert plugins_of(launch, [mine], '/other/ros2_medkit_gateway') == ['other', 'graph_provider']


def test_one_segment_wildcard(launch, tmp_path):
    mine = params(tmp_path, 'mine.yaml', """
/*:
  ros__parameters:
    plugins: ["root"]
/*/ros2_medkit_gateway:
  ros__parameters:
    plugins: ["namespaced"]
""")
    assert plugins_of(launch, [mine]) == ['root', 'graph_provider']
    assert plugins_of(launch, [mine], '/robot/ros2_medkit_gateway') == [
        'namespaced', 'graph_provider']
    assert plugins_of(launch, [mine], '/a/b/ros2_medkit_gateway') == ['graph_provider']


def test_nested_namespace_keys_name_a_section(launch, tmp_path):
    mine = params(tmp_path, 'mine.yaml', """
robot:
  ros2_medkit_gateway:
    ros__parameters:
      plugins: ["nested"]
""")
    assert plugins_of(launch, [mine]) == ['graph_provider']
    assert plugins_of(launch, [mine], '/robot/ros2_medkit_gateway') == ['nested', 'graph_provider']


def test_gateway_fqn_under_a_launch_namespace(launch):
    assert launch.gateway_fqn(None) == '/ros2_medkit_gateway'
    assert launch.gateway_fqn('') == '/ros2_medkit_gateway'
    assert launch.gateway_fqn('/robot/') == '/robot/ros2_medkit_gateway'
    assert launch.gateway_fqn('robot') == '/robot/ros2_medkit_gateway'


def test_other_nodes_and_unreadable_files_are_ignored(launch, tmp_path):
    other = params(tmp_path, 'other.yaml', """
fault_manager:
  ros__parameters:
    plugins: ["nope"]
""")
    broken = params(tmp_path, 'broken.yaml', 'ros2_medkit_gateway: [unclosed')
    missing = str(tmp_path / 'missing.yaml')
    assert launch.plugin_overrides([other, broken, missing], GRAPH) == {
        'plugins': ['graph_provider'],
        'plugins.graph_provider.path': GRAPH,
    }


def test_without_the_graph_provider_nothing_is_overridden(launch, tmp_path):
    mine = params(tmp_path, 'mine.yaml', DEFAULT)
    assert launch.plugin_overrides([mine], '') == {}
