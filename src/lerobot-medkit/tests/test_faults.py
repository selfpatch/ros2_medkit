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
    assert transport.events[0] == ('pass', 'ROLLOUT_FAILED', 'so101-lerobot')


def test_slow_inference_on_the_policy_app(setup):
    policy, transport, _, _ = setup
    for _ in range(4):  # two inferences
        policy.select_action(batch(_))
    assert faults(transport, 'INFERENCE_SLOW') == [
        ('pass', 'INFERENCE_SLOW', 'so101-lerobot-policy')
    ]
    policy.inference_ms = 500.0
    for i in range(4):
        policy.select_action(batch(i))
    raised = faults(transport, 'INFERENCE_SLOW')[-1]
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
    assert raised['CAMERA_OVERHEAD_FROZEN'][4] == '/so101/so101_sim'
    # A camera the robot does not name: the component.
    assert raised['CAMERA_WRIST_FROZEN'][4] == 'so101-lerobot'
    policy.select_action(batch(8))
    cleared = [e for e in transport.events if e[0] == 'pass' and 'CAMERA' in e[1]]
    assert ('pass', 'CAMERA_OVERHEAD_FROZEN', '/so101/so101_sim') in cleared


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
        'raise', 'ROLLOUT_FAILED', 'error', 'engine died', 'so101-lerobot'
    )


def test_wrappers_return_what_the_policy_returns_and_detach(setup):
    policy, _, monitor, _ = setup
    action = policy.select_action(batch())
    assert action.shape == (6,)
    monitor.close()
    assert 'select_action' not in vars(policy)


def test_codes_name_the_fault_and_the_source_names_the_robot():
    # One code per fault, the same on every robot; the entity says which robot.
    transport = MemoryTransport()
    a = attach(ChunkedPolicy(Clock()), {}, robot=robot('arm_a'), transport=transport)
    b = attach(ChunkedPolicy(Clock()), {}, robot=robot('arm_b'), transport=transport)
    assert a.code('INFERENCE_SLOW') == b.code('INFERENCE_SLOW') == 'INFERENCE_SLOW'
    assert [e for e in transport.events if e[0] == 'pass'] == [
        ('pass', 'ROLLOUT_FAILED', 'arm_a-lerobot'),
        ('pass', 'ROLLOUT_FAILED', 'arm_b-lerobot'),
    ]


def test_a_configured_prefix_is_used_as_given():
    transport = MemoryTransport()
    monitor = attach(ChunkedPolicy(Clock()), {'code_prefix': 'POLICY'}, robot=robot(),
                     transport=transport)
    assert monitor.code('INFERENCE_SLOW') == 'POLICY_INFERENCE_SLOW'
    assert transport.events == [('pass', 'POLICY_ROLLOUT_FAILED', 'so101-lerobot')]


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


def test_the_callers_own_faults_go_on_the_component():
    transport = MemoryTransport()
    monitor = attach(ChunkedPolicy(Clock()), {}, robot=robot(), transport=transport)
    monitor.pass_fault('EPISODE_FAILED')
    monitor.report_fault('EPISODE_FAILED', 'error', 'attempt 3')
    assert transport.events[-2:] == [
        ('pass', 'EPISODE_FAILED', 'so101-lerobot'),
        ('raise', 'EPISODE_FAILED', 'error', 'attempt 3', 'so101-lerobot'),
    ]
    prefixed = MemoryTransport()
    monitor = attach(ChunkedPolicy(Clock()), {'code_prefix': 'ARM_A'}, robot=robot(),
                     transport=prefixed)
    monitor.report_fault('EPISODE_FAILED', 'error', 'x')
    assert prefixed.events[-1][1] == 'ARM_A_EPISODE_FAILED'


def test_another_process_names_the_same_component_and_code():
    from lerobot_medkit import component_id, fault_code, from_dict

    config = from_dict({'code_prefix': 'ARM_A'})
    monitor = attach(ChunkedPolicy(Clock()), config, robot=robot('arm/a'),
                     transport=MemoryTransport())
    assert component_id(config, robot_id='arm/a') == monitor.component_id == 'arm_a-lerobot'
    assert fault_code(config, 'EPISODE_FAILED') == monitor.code('EPISODE_FAILED')
    assert fault_code(from_dict({}), 'EPISODE_FAILED') == 'EPISODE_FAILED'


@pytest.mark.parametrize('measure', ['chunk', 'step'])
def test_the_end_time_waits_for_the_device(measure):
    # On a GPU the call returns once the work is queued; the device finishes later.
    from lerobot_medkit import from_dict, PolicyMonitor

    clock = Clock()
    policy = ChunkedPolicy(clock, inference_ms=1.0)
    waits = []

    def synchronize():
        waits.append(clock.now)
        clock.now += 0.5  # what the device still had to do

    config = from_dict({'slow_inference': {'max_ms': 100.0, 'window': 2, 'measure': measure},
                        'topics': {'enabled': False}})
    transport = MemoryTransport()
    PolicyMonitor(policy, config, transport, robot=robot(), clock=clock,
                  synchronize=synchronize).attach()
    for _ in range(4):
        policy.select_action(batch())
    assert waits  # waited, after the call
    raised = [e for e in transport.events if e[:2] == ('raise', 'INFERENCE_SLOW')]
    assert raised and 'mean time 50' in raised[0][3], transport.events


def test_no_wait_when_nothing_is_timed():
    from lerobot_medkit import from_dict, PolicyMonitor

    waits = []
    config = from_dict({'slow_inference': {'max_ms': 0.0}, 'topics': {'enabled': False}})
    policy = ChunkedPolicy(Clock())
    PolicyMonitor(policy, config, MemoryTransport(), robot=robot(),
                  synchronize=lambda: waits.append(1)).attach()
    policy.select_action(batch())
    assert waits == []


def test_a_failing_wait_never_reaches_the_caller():
    from lerobot_medkit import from_dict, PolicyMonitor

    def synchronize():
        raise RuntimeError('CUDA error')

    policy = ChunkedPolicy(Clock())
    monitor = PolicyMonitor(policy, from_dict({}), MemoryTransport(), robot=robot(),
                            synchronize=synchronize).attach()
    assert policy.select_action(batch()).shape == (6,)
    assert monitor._failures == {'synchronize': 1}


def test_the_policys_own_device_is_waited_for(monkeypatch):
    from lerobot_medkit.monitor import device_synchronizer

    waited = []
    cuda = types.SimpleNamespace(synchronize=waited.append)
    fake_torch = types.SimpleNamespace(cuda=cuda, device=lambda d: types.SimpleNamespace(type=d))
    monkeypatch.setitem(__import__('sys').modules, 'torch', fake_torch)
    on_gpu1 = types.SimpleNamespace(type='cuda', index=1)

    class GpuPolicy:

        def parameters(self):
            return iter([types.SimpleNamespace(device=on_gpu1)])

    device_synchronizer(GpuPolicy())()
    assert waited == [on_gpu1]  # cuda:1, not the current device

    class CpuPolicy:

        def parameters(self):
            return iter([types.SimpleNamespace(device=types.SimpleNamespace(type='cpu'))])

    assert device_synchronizer(CpuPolicy()) is None
    # No parameters: the configured device.
    configured = types.SimpleNamespace(config=types.SimpleNamespace(device='cuda'))
    assert device_synchronizer(configured) is not None


def test_the_published_inference_time_waits_for_the_device_too():
    # inference_ms is published with the check off: it is the device's time as well.
    from lerobot_medkit import from_dict, PolicyMonitor

    waits = []
    config = from_dict({'slow_inference': {'max_ms': 0.0}})
    policy = ChunkedPolicy(Clock())
    PolicyMonitor(policy, config, MemoryTransport(), robot=robot(),
                  synchronize=lambda: waits.append(1)).attach()
    policy.select_action(batch())
    assert waits == [1]  # once, after the inference; not after the step
