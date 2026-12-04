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

"""What the policy got and did, on the policy app's topics. No ROS, no torch."""

import re
import types

from lerobot_medkit import attach, MemoryTransport
import numpy as np

from test_faults import ChunkedPolicy, Clock  # noqa: I100
from test_monitor import robot  # noqa: I100

NS = '/lerobot/so101_lerobot'
# A full ROS 2 topic name: tokens of A-Z a-z 0-9 _, none starting with a digit.
VALID = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')
FEATURES = {'observation.state': None, 'observation.images.wrist': None}


def policy():
    p = ChunkedPolicy(Clock())
    p.config.input_features = FEATURES
    return p


def batch(value):
    return {
        'observation.state': np.full((1, 6), value, dtype=np.float32),
        'observation.images.wrist': np.full((1, 3, 4, 5), value, dtype=np.float32),
        'task': ['pick'],
    }


def test_described_on_the_policy_app():
    transport = MemoryTransport()
    attach(policy(), {}, robot=robot(), transport=transport)
    app = transport.setups[0]['apps'][0]
    assert app['id'] == 'so101-lerobot-policy'
    assert app['topics'] == [
        f'{NS}/action',
        f'{NS}/inference_ms',
        f'{NS}/observation/images/wrist',
        f'{NS}/observation/state',
    ]


def test_each_step_publishes_observation_action_and_inference_time():
    transport = MemoryTransport()
    p = policy()
    attach(p, {}, robot=robot(), transport=transport, postprocess=lambda a: a + 100.0)
    p.select_action(batch(3.0))  # runs an inference, then pops the first action
    topics = [t for t, _ in transport.published]
    assert topics == [
        f'{NS}/inference_ms',
        f'{NS}/observation/state',
        f'{NS}/observation/images/wrist',
        f'{NS}/action',
    ]
    values = dict(transport.published)
    assert values[f'{NS}/observation/state'].tolist() == [3.0] * 6  # first of the batch
    assert values[f'{NS}/observation/images/wrist'].shape == (3, 4, 5)
    assert values[f'{NS}/action'].tolist() == [100.0] * 6  # through postprocess


def attached(config=None, features=FEATURES, transport=None, clock=None):
    """Return a ChunkedPolicy with the monitor attached, on a clock of the test's."""
    from lerobot_medkit import from_dict, PolicyMonitor

    clock = clock or Clock()
    p = ChunkedPolicy(clock)
    p.config.input_features = features
    transport = transport or MemoryTransport()
    monitor = PolicyMonitor(p, from_dict(config or {}), transport, robot=robot(),
                            clock=clock, synchronize=None).attach()
    return p, transport, monitor, clock


def test_an_image_at_most_once_per_period():
    p, transport, _, clock = attached({'topics': {'image_period_sec': 0.5}})
    for i in range(30):  # 30 Hz: with the inferences' time, 1.15 s
        p.select_action(batch(i))
        clock.now += 1 / 30
    images = [t for t, _ in transport.published if 'images' in t]
    states = [t for t, _ in transport.published if t.endswith('/state')]
    assert len(images) == 3 and len(states) == 30  # at 0, 0.5 and 1.0 s


def test_sixty_seconds_of_two_real_cameras_fit_the_budget():
    # Two 640x480 cameras at 30 Hz, the SO-101 setup of LeRobot's docs, for the 60 s a
    # recording holds: the images stay under image_bytes_per_sec, all of them.
    features = {'observation.state': None, 'observation.images.wrist': None,
                'observation.images.front': None}
    p, transport, _, clock = attached(features=features)
    frame = np.random.default_rng(0).random((1, 3, 480, 640), dtype=np.float32)
    for _ in range(60 * 30):
        p.select_action({'observation.state': np.zeros((1, 6), np.float32),
                         'observation.images.wrist': frame, 'observation.images.front': frame})
        clock.now += 1 / 30
    images = [v for t, v in transport.published if 'images' in t]
    sent = sum(v.nbytes for v in images)
    assert sent <= 131072 * 60, sent  # the default budget, 7.5 MiB per minute
    assert len(images) >= 2 * 59  # and an image of each camera every second
    assert images[0].shape == (3, 60, 80)  # every 8th row and column of 480x640


def test_an_image_is_taken_down_on_the_tensor_before_it_is_copied():
    class Tensor:
        """Records the slice taken from it before anything is copied off."""

        def __init__(self, array):
            self.array, self.ndim, self.shape, self.sliced = array, array.ndim, array.shape, None

        def __getitem__(self, index):
            if isinstance(index, int):
                return Tensor(self.array[index])
            self.sliced = self.array[index]
            return types.SimpleNamespace(
                detach=lambda: types.SimpleNamespace(
                    float=lambda: types.SimpleNamespace(
                        cpu=lambda: types.SimpleNamespace(numpy=lambda: self.sliced))))

    from lerobot_medkit.monitor import _downsampled

    image = Tensor(np.zeros((1, 3, 480, 640), np.float32))
    small = _downsampled(image, 65536)
    assert small.shape == (3, 60, 80) and small.nbytes <= 65536
    assert _downsampled(np.zeros((3, 4, 4), np.float32), 8) is None  # not even one pixel


def test_topic_names_are_valid_for_any_id_and_camera():
    from lerobot_medkit import from_dict
    from lerobot_medkit.entities import topic_names, topic_token

    config = from_dict({})
    features = ['observation.images.wrist-left', 'observation.images.0',
                'observation.images._hidden', 'observation.state']
    topics, clashes = topic_names(config, '101-lerobot', features)
    assert topics['observation.images.wrist-left'] == (
        '/lerobot/id_101_lerobot/observation/images/wrist_left')
    assert topics['observation.images.0'] == '/lerobot/id_101_lerobot/observation/images/id_0'
    assert topics['observation.images._hidden'].endswith('/images/hidden')
    assert clashes == []
    longest = 'a' * 256  # the longest component id the config accepts
    for topic in topic_names(from_dict({'component_id': longest}), longest, features)[0].values():
        assert len(topic) < 200 and VALID.fullmatch(topic), topic
    assert topic_token('a' * 100) != topic_token('a' * 99 + 'b')  # long ids stay apart


def test_two_keys_with_one_topic_publish_the_first_only():
    features = {'observation.images.wrist-left': None, 'observation.images.wrist_left': None}
    p, transport, monitor, _ = attached(features=features)
    assert sorted(monitor._topics) == ['action', 'inference_ms', 'observation.images.wrist-left']


def test_an_engine_without_select_action_publishes_what_the_policy_got():
    # lerobot's asynchronous engine: predict_action_chunk on its own thread, actions
    # from get_action, which lerobot-medkit-rollout publishes.
    p, transport, monitor, _ = attached()
    monitor.actions_from_engine = True
    p.predict_action_chunk(batch(2.0))
    topics = [t for t, _ in transport.published]
    assert topics == [f'{NS}/observation/state', f'{NS}/observation/images/wrist',
                      f'{NS}/inference_ms']
    monitor.publish_action(np.full((6,), 7.0, np.float32))
    assert transport.published[-1][0] == f'{NS}/action'
    # select_action does not publish an action of its own then.
    transport.published.clear()
    p.select_action(batch(1.0))
    assert f'{NS}/action' not in [t for t, _ in transport.published]


def test_warmup_inferences_are_neither_timed_nor_published():
    p, transport, monitor, clock = attached({'slow_inference': {'max_ms': 5.0, 'window': 1}})
    monitor.warming_up = lambda: True
    p.predict_action_chunk(batch(1.0))  # 10 ms: slow, but a warmup
    assert transport.published == []
    assert [e for e in transport.events if e[0] == 'raise'] == []
    monitor.warming_up = lambda: False
    p.predict_action_chunk(batch(1.0))
    assert [e[1] for e in transport.events if e[0] == 'raise'] == ['INFERENCE_SLOW']


def test_off():
    transport = MemoryTransport()
    p = policy()
    attach(p, {'topics': {'enabled': False}}, robot=robot(), transport=transport)
    p.select_action(batch(1))
    assert transport.published == [] and transport.setups[0]['apps'][0]['topics'] == []


def test_namespace():
    transport = MemoryTransport()
    p = policy()
    attach(p, {'topics': {'namespace': '/arm/lerobot'}}, robot=robot(), transport=transport)
    p.select_action(batch(1))
    assert {t.rsplit('/', 1)[0] for t, _ in transport.published} >= {'/arm/lerobot'}


def test_no_image_work_without_a_listener():
    class Unheard(MemoryTransport):

        def listened(self, topic):
            return False

    transport = Unheard()
    p = policy()
    attach(p, {}, robot=robot(), transport=transport)
    p.select_action(batch(1))
    topics = [t for t, _ in transport.published]
    assert f'{NS}/observation/images/wrist' not in topics
    assert f'{NS}/observation/state' in topics and f'{NS}/action' in topics


def test_an_engine_transition_publishes_its_action():
    import enum

    class TransitionKey(enum.Enum):
        ACTION = 'action'
        PREDICTION = 'prediction'

    p, transport, monitor, _ = attached()
    monitor.publish_action({TransitionKey.ACTION: np.full((6,), 2.0, np.float32),
                            TransitionKey.PREDICTION: {'x': 1}})
    assert transport.published[-1][0] == f'{NS}/action'
    assert transport.published[-1][1].tolist() == [2.0] * 6
