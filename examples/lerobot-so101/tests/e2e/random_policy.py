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

"""Write a randomly initialized ACT checkpoint with the example's features.

The end-to-end tests run lerobot-rollout without the trained checkpoint (no
download, no GPU): this policy moves the arm at random, which is all they need.
Its actions are normalized with made-up statistics (mean 10, std 5), so an
action that skipped the postprocessor shows: see test_recording.py.
Usage: python random_policy.py <directory>
"""

import sys

from lerobot.configs.types import FeatureType, NormalizationMode, PolicyFeature
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors
import torch


MEAN, STD = 10.0, 5.0  # degrees (and percent for the gripper)


def write(directory, seed=0):
    torch.manual_seed(seed)
    image = PolicyFeature(type=FeatureType.VISUAL, shape=(3, 240, 320))
    config = ACTConfig(
        input_features={
            'observation.state': PolicyFeature(type=FeatureType.STATE, shape=(6,)),
            'observation.images.wrist': image,
            'observation.images.overhead': image,
        },
        output_features={'action': PolicyFeature(type=FeatureType.ACTION, shape=(6,))},
        # No dataset statistics: the values go to the model as they are.
        normalization_mapping={
            'VISUAL': NormalizationMode.IDENTITY,
            'STATE': NormalizationMode.IDENTITY,
            'ACTION': NormalizationMode.MEAN_STD,
        },
        pretrained_backbone_weights=None,
        chunk_size=20,
        n_action_steps=10,
        dim_model=64,
        dim_feedforward=128,
        n_encoder_layers=1,
        n_decoder_layers=1,
        use_vae=False,
        device='cpu',
    )
    policy = ACTPolicy(config)
    policy.save_pretrained(directory)
    stats = {'action': {'mean': torch.full((6,), MEAN), 'std': torch.full((6,), STD)}}
    pre, post = make_pre_post_processors(config, dataset_stats=stats)
    pre.save_pretrained(directory)
    post.save_pretrained(directory)


if __name__ == '__main__':
    write(sys.argv[1])
