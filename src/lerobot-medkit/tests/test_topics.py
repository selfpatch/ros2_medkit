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

from lerobot_medkit import attach, MemoryTransport
import numpy as np

from test_faults import ChunkedPolicy, Clock  # noqa: I100
from test_monitor import robot  # noqa: I100

NS = '/lerobot/so101_lerobot'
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


def test_images_every_n_steps():
    transport = MemoryTransport()
    p = policy()
    attach(p, {'topics': {'image_every': 3}}, robot=robot(), transport=transport)
    for i in range(6):
        p.select_action(batch(i))
    images = [t for t, _ in transport.published if 'images' in t]
    states = [t for t, _ in transport.published if t.endswith('/state')]
    assert len(images) == 2 and len(states) == 6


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
    attach(p, {'topics': {'image_every': 1}}, robot=robot(), transport=transport)
    p.select_action(batch(1))
    topics = [t for t, _ in transport.published]
    assert f'{NS}/observation/images/wrist' not in topics
    assert f'{NS}/observation/state' in topics and f'{NS}/action' in topics
