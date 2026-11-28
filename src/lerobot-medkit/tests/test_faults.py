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

"""Each fault on the entity it is about, through the wrapped policy. No ROS, no torch."""

import types

from lerobot_medkit import attach, MemoryTransport
import numpy as np
import pytest

from test_monitor import robot  # noqa: I100


class Clock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


class ChunkedPolicy:
    """Like ACT: select_action pops a queue, refilled by predict_action_chunk every n steps."""

    def __init__(self, clock, n_action_steps=2, inference_ms=10.0):
        self.config = types.SimpleNamespace(
            type='act', pretrained_path=None, n_action_steps=n_action_steps
        )
        self.clock = clock
        self.inference_ms = inference_ms
        self.queue = []
        self.resets = 0

    def reset(self):
        self.resets += 1
        self.queue = []

    def predict_action_chunk(self, batch):
        self.clock.now += self.inference_ms / 1000.0
        return np.zeros((1, self.config.n_action_steps, 6), dtype=np.float32)

    def select_action(self, batch):
        if not self.queue:
            self.queue = list(self.predict_action_chunk(batch)[0])
        return self.queue.pop(0)


def batch(value=0):
    frame = np.full((3, 4, 4), value, dtype=np.float32)
    return {'observation.images.wrist': frame, 'observation.images.overhead': frame + 1}


@pytest.fixture
def setup():
    clock = Clock()
    policy = ChunkedPolicy(clock)
    transport = MemoryTransport()
    config = {
        'slow_inference': {'max_ms': 100.0, 'window': 2},
        'frozen_camera': {'identical_frames': 3},
    }
    monitor = attach(policy, config, robot=robot(), transport=transport)
    monitor._clock = clock
    return policy, transport, monitor, clock


def faults(transport, code):
    return [e for e in transport.events if e[1] == code]


def test_attach_passes_a_failure_the_last_run_left(setup):
    _, transport, _, _ = setup
    assert transport.events[0] == ('clear', 'SO101_LEROBOT_ROLLOUT_FAILED', 'so101-lerobot')


def test_slow_inference_on_the_policy_app(setup):
    policy, transport, _, _ = setup
    for _ in range(4):  # two inferences
        policy.select_action(batch(_))
    assert faults(transport, 'SO101_LEROBOT_INFERENCE_SLOW') == [
        ('clear', 'SO101_LEROBOT_INFERENCE_SLOW', 'so101-lerobot-policy')
    ]
    policy.inference_ms = 500.0
    for i in range(4):
        policy.select_action(batch(i))
    raised = faults(transport, 'SO101_LEROBOT_INFERENCE_SLOW')[-1]
    assert raised[0] == 'raise' and raised[4] == 'so101-lerobot-policy'
    # (10 + 500) / 2: the first slow inference already lifts the mean of 2 over 100 ms.
    assert raised[3] == 'mean time 255 ms over the last 2 inferences, limit 100 ms'


def test_frozen_camera_on_the_node_that_publishes_it(setup):
    policy, transport, monitor, _ = setup
    policy.select_action(batch(6))  # first frame: the robot does not know the camera's node yet
    monitor._robot.camera_sources = {'overhead': '/so101/so101_sim'}
    for _ in range(3):
        policy.select_action(batch(7))  # identical frames
    raised = {e[1]: e for e in transport.events if e[0] == 'raise'}
    assert raised['SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN'][4] == '/so101/so101_sim'
    # A camera the robot does not name: the component.
    assert raised['SO101_LEROBOT_CAMERA_WRIST_FROZEN'][4] == 'so101-lerobot'
    policy.select_action(batch(8))
    cleared = [e for e in transport.events if e[0] == 'clear' and 'CAMERA' in e[1]]
    assert ('clear', 'SO101_LEROBOT_CAMERA_OVERHEAD_FROZEN', '/so101/so101_sim') in cleared


def test_configured_camera_source_wins():
    transport = MemoryTransport()
    config = {'frozen_camera': {'identical_frames': 2, 'sources': {'wrist': '/arm/wrist_cam'}}}
    r = robot()
    r.camera_sources = {'wrist': '/so101/so101_sim'}
    monitor = attach(ChunkedPolicy(Clock()), config, robot=r, transport=transport)
    assert monitor.camera_source('wrist') == '/arm/wrist_cam'
    assert monitor.camera_source('overhead') == 'so101-lerobot'


def test_frames_differing_never_raise(setup):
    policy, transport, _, _ = setup
    for i in range(10):
        policy.select_action(batch(i))
    assert not [e for e in transport.events if e[0] == 'raise']


def test_rollout_failed_on_the_component(setup):
    _, transport, monitor, _ = setup
    monitor.report_rollout_failed('engine died')
    assert transport.events[-1] == (
        'raise', 'SO101_LEROBOT_ROLLOUT_FAILED', 'error', 'engine died', 'so101-lerobot'
    )


def test_wrappers_return_what_the_policy_returns_and_detach(setup):
    policy, _, monitor, _ = setup
    action = policy.select_action(batch())
    assert action.shape == (6,)
    monitor.close()
    assert 'select_action' not in vars(policy)


def test_two_lerobots_never_share_a_code():
    # The fault manager keys faults by code: one LeRobot's PASSED must not heal another's fault.
    transport = MemoryTransport()
    config = {'slow_inference': {'max_ms': 100.0, 'window': 2}}
    a = attach(ChunkedPolicy(Clock()), config, robot=robot('arm_a'), transport=transport)
    b = attach(ChunkedPolicy(Clock()), config, robot=robot('arm_b'), transport=transport)
    assert a.code('INFERENCE_SLOW') == 'ARM_A_LEROBOT_INFERENCE_SLOW'
    assert b.code('INFERENCE_SLOW') == 'ARM_B_LEROBOT_INFERENCE_SLOW'
    cleared = [e[1] for e in transport.events if e[0] == 'clear']
    assert cleared == ['ARM_A_LEROBOT_ROLLOUT_FAILED', 'ARM_B_LEROBOT_ROLLOUT_FAILED']


def test_a_configured_prefix_is_used_as_given():
    monitor = attach(ChunkedPolicy(Clock()), {'code_prefix': 'POLICY'}, robot=robot(),
                     transport=MemoryTransport())
    assert monitor.code('INFERENCE_SLOW') == 'POLICY_INFERENCE_SLOW'


def test_repeated_observations_are_not_a_frozen_camera(setup):
    policy, transport, monitor, _ = setup
    monitor._robot.observation_repeated = True  # the driver stalled: the robot sends the last one
    for _ in range(5):
        policy.select_action(batch(7))
    assert not [e for e in transport.events if e[0] == 'raise' and 'CAMERA' in e[1]]
    monitor._robot.observation_repeated = False
    for _ in range(3):
        policy.select_action(batch(7))
    assert [e for e in transport.events if e[0] == 'raise' and 'CAMERA' in e[1]]
