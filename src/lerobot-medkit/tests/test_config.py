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

from lerobot_medkit import default_yaml, from_dict, load
from lerobot_medkit.config import print_defaults
import pytest
import yaml


def test_shipped_file_is_the_defaults():
    assert from_dict(yaml.safe_load(default_yaml())) == from_dict({})


def test_printed_defaults_load_as_the_defaults(tmp_path, capsys):
    print_defaults([])
    path = tmp_path / 'medkit.yaml'
    path.write_text(capsys.readouterr().out)
    assert load(str(path)) == from_dict({})


def test_print_defaults_takes_no_arguments():
    with pytest.raises(SystemExit):
        print_defaults(['medkit.yaml'])


def test_with_or_without_top_key():
    assert from_dict({'lerobot_medkit': {'component_id': 'a'}}) == from_dict({'component_id': 'a'})


@pytest.mark.parametrize('values', [None, {'lerobot_medkit': None}, {'rclpy': None}])
def test_empty_file_or_section_is_the_defaults(values):
    assert from_dict(values) == from_dict({})


def test_backend_settings_are_in_their_section():
    config = from_dict({'rclpy': {'node_name': '_mine', 'setup_topic': '/x/setup'}})
    assert config.rclpy.node_name == '_mine' and config.rclpy.setup_topic == '/x/setup'


@pytest.mark.parametrize(
    'values, message',
    [
        ({'node_name': 'x'}, 'unknown key'),  # moved into rclpy:
        ({'rclpy': {'bogus': '/x'}}, 'unknown key'),
        ({'component_id': 'my arm'}, 'component_id'),
        ({'component_id': 'a/b'}, 'component_id'),
        ({'component_id': 5}, 'component_id'),
        ({'transport': 'zenoh'}, 'transport'),
        ({'rclpy': {'node_name': '1node'}}, 'node_name'),
        ({'rclpy': {'node_name': 'a-b'}}, 'node_name'),
        ({'rclpy': {'setup_topic': 'relative'}}, 'setup_topic'),
        ({'rclpy': 'yes'}, 'expected a mapping'),
        # Only an empty section is the defaults: a value of another type is refused.
        ({'rclpy': []}, 'rclpy: expected a mapping'),
        ({'rclpy': 0}, 'rclpy: expected a mapping'),
        ({'rclpy': ''}, 'rclpy: expected a mapping'),
        ({'rclpy': False}, 'rclpy: expected a mapping'),
        ({'lerobot_medkit': []}, 'lerobot_medkit: expected a mapping'),
        ({'lerobot_medkit': 'yes'}, 'lerobot_medkit: expected a mapping'),
        (['component_id'], 'lerobot_medkit: expected a mapping'),
    ],
)
def test_rejected(values, message):
    with pytest.raises(ValueError, match=message):
        from_dict(values)
