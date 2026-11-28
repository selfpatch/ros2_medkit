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

import math

from lerobot_robot_so101_ros.units import to_lerobot, to_ros
import numpy as np
import pytest

LIMITS = (-0.17453292519943295, 1.7453292519943295)


def test_body_joints_in_degrees_gripper_in_percent():
    values = to_lerobot([math.pi / 2, -math.pi / 4, 0.0, 0.0, 0.0, LIMITS[1]], 5, LIMITS)
    assert values[:2] == pytest.approx([90.0, -45.0])
    assert values[5] == pytest.approx(100.0)
    assert to_lerobot([0.0] * 5 + [LIMITS[0]], 5, LIMITS)[5] == pytest.approx(0.0)


def test_round_trip():
    radians = np.array([0.3, -1.2, 0.7, 0.1, -0.5, 0.9])
    assert to_ros(to_lerobot(radians, 5, LIMITS), 5, LIMITS) == pytest.approx(radians)


def test_matches_so101_nexus():
    nexus = pytest.importorskip('so101_nexus.lerobot_dataset')
    radians = np.array([0.3, -1.2, 0.7, 0.1, -0.5, 0.9])
    assert to_lerobot(radians, 5, LIMITS) == pytest.approx(nexus.sim_qpos_to_dataset_row(radians))


@pytest.mark.parametrize('limits', [(1.0, 1.0), (2.0, 1.0), (float('nan'), 1.0), (0.0, math.inf)])
def test_bad_gripper_limits(limits):
    with pytest.raises(ValueError, match='gripper_limits_rad'):
        to_lerobot([0.0] * 6, 5, limits)
