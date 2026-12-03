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

"""Configuration, from a YAML file or a dict. Unknown keys are an error.

The settings of each backend are in a section named after it (`rclpy:`), so
another backend adds its own section and the rest stays the same.
"""

import dataclasses
import importlib.resources
import re
import sys

TRANSPORTS = ('rclpy', 'none')
SEVERITIES = ('info', 'warn', 'error', 'critical')
MAX_WINDOW = 100000
MAX_NAMESPACE = 120  # with the topic names under it, within the 255 of a ROS 2 name
ENTITY_ID = re.compile(r'[A-Za-z0-9_-]{1,256}')
NODE_NAME = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')
TOPIC = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')


def _expect(name, value, kind):
    if not isinstance(value, kind) or (kind is not bool and isinstance(value, bool)):
        raise ValueError(f'{name}: expected {kind.__name__}, got {value!r}')


def _integer(name, value, low, high):
    _expect(name, value, int)
    if not low <= value <= high:
        raise ValueError(f'{name}: {value} is not in [{low}, {high}]')


def _number(name, value, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name}: expected a number, got {value!r}')
    if not low <= value <= high:
        raise ValueError(f'{name}: {value} is not in [{low}, {high}]')


def _severity(name, value):
    if value not in SEVERITIES:
        raise ValueError(f'{name} {value!r}: use one of {SEVERITIES}')


@dataclasses.dataclass
class RclpyConfig:
    """The ROS 2 backend (`transport: rclpy`)."""

    # Empty: `_lerobot_medkit_<component id>`. A leading `_` keeps the node out
    # of ros2_medkit's runtime discovery (filter_internal_nodes): the gateway
    # plugin `lerobot` shows the LeRobot entities instead.
    node_name: str = ''
    # Where the LeRobot setup is described for the gateway plugin.
    setup_topic: str = '/lerobot_medkit/setup'
    # The fault manager's ReportFault service.
    report_service: str = '/fault_manager/report_fault'

    def validate(self, where):
        _expect(f'{where}.node_name', self.node_name, str)
        _expect(f'{where}.setup_topic', self.setup_topic, str)
        _expect(f'{where}.report_service', self.report_service, str)
        if not TOPIC.fullmatch(self.report_service):
            raise ValueError(
                f'{where}.report_service {self.report_service!r}: an absolute service name'
            )
        if self.node_name and not NODE_NAME.fullmatch(self.node_name):
            raise ValueError(f'{where}.node_name {self.node_name!r}: use A-Z a-z 0-9 _')
        if not TOPIC.fullmatch(self.setup_topic):
            raise ValueError(f'{where}.setup_topic {self.setup_topic!r}: an absolute topic name')


@dataclasses.dataclass
class SlowInferenceConfig:
    """`INFERENCE_SLOW`, on the policy app."""

    # Mean time above this raises the fault; 0 turns the check off. A clearly slow
    # model: one inference of a chunked policy takes tens of milliseconds on a CPU.
    max_ms: float = 1000.0
    # 'chunk': each model inference (predict_action_chunk). 'step': each select_action
    # call, what the control loop waits for.
    measure: str = 'chunk'
    window: int = 3
    clear_ratio: float = 0.8
    severity: str = 'warn'

    def validate(self, where):
        _number(f'{where}.max_ms', self.max_ms, 0.0, 1e7)
        if self.measure not in ('step', 'chunk'):
            raise ValueError(f"{where}.measure: use 'step' or 'chunk'")
        _integer(f'{where}.window', self.window, 1, MAX_WINDOW)
        _number(f'{where}.clear_ratio', self.clear_ratio, 0.0, 1.0)
        if self.clear_ratio == 0.0:
            raise ValueError(f'{where}.clear_ratio must be > 0')
        _severity(f'{where}.severity', self.severity)


@dataclasses.dataclass
class FrozenCameraConfig:
    """`CAMERA_<NAME>_FROZEN`, on the camera's entity."""

    # This many identical frames in a row, as the policy received them, raise the
    # fault; 0 turns the check off. A camera slower than the loop repeats frames on
    # purpose (15 fps at 30 Hz: 2 in a row): 30 is a clearly frozen camera.
    identical_frames: int = 30
    severity: str = 'error'
    # The source_id of each camera's fault, by camera name. For a camera a ROS 2 node
    # publishes: the full name of that node (`/so101/so101_sim`); the gateway lists the
    # fault on that node's app only for its full name. Empty for a camera: what the
    # robot says (`robot.camera_sources`), else the LeRobot component.
    sources: dict = dataclasses.field(default_factory=dict)

    def validate(self, where):
        _integer(f'{where}.identical_frames', self.identical_frames, 0, MAX_WINDOW)
        if self.identical_frames == 1:
            raise ValueError(f'{where}.identical_frames: 0 (off) or at least 2')
        _severity(f'{where}.severity', self.severity)
        if not isinstance(self.sources, dict) or not all(
            isinstance(k, str) and isinstance(v, str) and v for k, v in self.sources.items()
        ):
            raise ValueError(f'{where}.sources: a mapping of camera name to source id')


@dataclasses.dataclass
class TopicsConfig:
    """What the policy got and did, on ROS 2 topics of the policy app, for the recordings."""

    enabled: bool = True
    # Empty: /lerobot/<component id, - as _>. Under it: observation/state,
    # observation/images/<name>, action, inference_ms.
    namespace: str = ''
    # Processed camera images are float32: 3.7 MB for one 640x480 frame. Each camera
    # sends at most one image per image_period_sec (only while something subscribes),
    # taken down so that all cameras together send at most image_bytes_per_sec: 60 s
    # of them, 7.5 MiB by default, fit the fault manager's buffer and one 50 MB bag
    # file next to the robot's own topics. The state, the action and the inference
    # time go at every step and inference (a few kB/s).
    image_period_sec: float = 1.0
    image_bytes_per_sec: int = 131072
    # Each run starts new publishers: what they send before the fault manager's
    # subscriptions match them is not recorded. lerobot-medkit-rollout starts the loop
    # once they match, or after this long (DDS discovery of the fault manager takes
    # seconds on a loaded CPU). A fault manager that records none of these topics
    # makes every run wait this long, with a warning: set 0 there. 0: no wait.
    wait_for_recorder_sec: float = 10.0

    def validate(self, where):
        _expect(f'{where}.enabled', self.enabled, bool)
        _expect(f'{where}.namespace', self.namespace, str)
        if self.namespace and not (
            TOPIC.fullmatch(self.namespace) and len(self.namespace) <= MAX_NAMESPACE
        ):
            raise ValueError(
                f'{where}.namespace {self.namespace!r}: an absolute topic name of at most '
                f'{MAX_NAMESPACE} characters'
            )
        _number(f'{where}.image_period_sec', self.image_period_sec, 0.01, 3600.0)
        _integer(f'{where}.image_bytes_per_sec', self.image_bytes_per_sec, 1024, 10**8)
        _number(f'{where}.wait_for_recorder_sec', self.wait_for_recorder_sec, 0.0, 120.0)


@dataclasses.dataclass
class MedkitConfig:
    # The id of the LeRobot component in ros2_medkit. Empty: `<robot id>-lerobot`,
    # from the robot given to attach() (`--robot.id` of lerobot-rollout); attach()
    # refuses a robot without an id then.
    component_id: str = ''
    # Put in front of every fault code, with `_` (POLICY: POLICY_INFERENCE_SLOW).
    # Empty: the codes alone. The fault manager keeps one record per code, so
    # LeRobots that share a fault manager and a prefix share each code: a PASSED
    # from one heals the fault another raised.
    code_prefix: str = ''
    transport: str = 'rclpy'
    rclpy: RclpyConfig = dataclasses.field(default_factory=RclpyConfig)
    slow_inference: SlowInferenceConfig = dataclasses.field(default_factory=SlowInferenceConfig)
    frozen_camera: FrozenCameraConfig = dataclasses.field(default_factory=FrozenCameraConfig)
    topics: TopicsConfig = dataclasses.field(default_factory=TopicsConfig)

    def __post_init__(self):
        _expect('component_id', self.component_id, str)
        _expect('code_prefix', self.code_prefix, str)
        _expect('transport', self.transport, str)
        if self.code_prefix and not re.fullmatch(r'[A-Z][A-Z0-9_]*', self.code_prefix):
            raise ValueError(f'code_prefix {self.code_prefix!r}: use A-Z, 0-9 and _')
        if self.component_id and not ENTITY_ID.fullmatch(self.component_id):
            raise ValueError(f'component_id {self.component_id!r}: 1 to 256 of A-Z a-z 0-9 _ -')
        if self.transport not in TRANSPORTS:
            raise ValueError(f'transport {self.transport!r}: use one of {TRANSPORTS}')
        self.rclpy.validate('rclpy')
        self.slow_inference.validate('slow_inference')
        self.frozen_camera.validate('frozen_camera')
        self.topics.validate('topics')


def _build(cls, values, where):
    if not isinstance(values, dict):
        raise ValueError(f'{where}: expected a mapping')
    fields = {f.name: f for f in dataclasses.fields(cls)}
    unknown = sorted(set(values) - set(fields))
    if unknown:
        raise ValueError(f'{where}: unknown key(s) {unknown}')
    kwargs = {}
    for name, value in values.items():
        nested = fields[name].default_factory
        if dataclasses.is_dataclass(nested):
            # An empty section (`rclpy:` with nothing under it) is the defaults; any
            # other value that is not a mapping is refused by _build.
            kwargs[name] = _build(nested, {} if value is None else value, f'{where}.{name}')
        else:
            kwargs[name] = value
    return cls(**kwargs)


def from_dict(values):
    """Build a MedkitConfig from a dict, with or without a `lerobot_medkit:` top key."""
    if values is None:  # an empty file
        values = {}
    if isinstance(values, dict) and set(values) == {'lerobot_medkit'}:
        values = values['lerobot_medkit']
        if values is None:
            values = {}
    return _build(MedkitConfig, values, 'lerobot_medkit')


def load(path):
    import yaml

    with open(path) as f:
        return from_dict(yaml.safe_load(f))


def default_yaml():
    """Return the shipped configuration file: every key, with its default, commented."""
    return importlib.resources.files('lerobot_medkit').joinpath('medkit.yaml').read_text()


def print_defaults(argv=None):
    """`lerobot-medkit-config`: print the shipped configuration, to start a file from."""
    args = sys.argv[1:] if argv is None else argv
    if args:
        sys.exit('usage: lerobot-medkit-config > medkit.yaml')
    sys.stdout.write(default_yaml())
