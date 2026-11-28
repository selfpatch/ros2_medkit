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

"""ROS units (radians) to LeRobot SO-101 units and back, without ROS or LeRobot.

LeRobot's SO-101 follower reports the body joints in degrees and the gripper
in percent of its travel (`MotorNormMode.RANGE_0_100`). A ROS 2 driver reports
every joint in radians, the gripper included, so the gripper needs its travel
in radians: `gripper_limits_rad = (closed, open)`.
"""

import math

import numpy as np


def check_gripper_limits(limits):
    low, high = (float(v) for v in limits)
    if not (math.isfinite(low) and math.isfinite(high) and low < high):
        raise ValueError(
            f'gripper_limits_rad must be two finite values, low < high, got {limits!r}'
        )
    return low, high


def to_lerobot(radians, gripper_index, gripper_limits_rad):
    """Joint positions in radians -> body joints in degrees, gripper in 0-100 %."""
    low, high = check_gripper_limits(gripper_limits_rad)
    values = np.degrees(np.asarray(radians, dtype=np.float64))
    values[gripper_index] = (float(radians[gripper_index]) - low) / (high - low) * 100.0
    return values


def to_ros(values, gripper_index, gripper_limits_rad):
    """Inverse of `to_lerobot`."""
    low, high = check_gripper_limits(gripper_limits_rad)
    radians = np.radians(np.asarray(values, dtype=np.float64))
    radians[gripper_index] = low + float(values[gripper_index]) / 100.0 * (high - low)
    return radians
