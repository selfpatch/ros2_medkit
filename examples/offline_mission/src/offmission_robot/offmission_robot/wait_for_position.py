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

"""End when the robot knows where it is on the map. The launch file starts navigation then."""

import sys
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node(
        'wait_for_position', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    TransformListener(buffer, node)
    # Without GNSS the filter also publishes a position, but one that starts at zero.
    gnss = []
    node.create_subscription(Odometry, '/gnss_odom', gnss.append, 10)
    good = 0
    log_time = time.monotonic()
    while rclpy.ok() and good < 20:
        rclpy.spin_once(node, timeout_sec=0.1)
        ready = len(gnss) >= 5 and buffer.can_transform('map', 'base_link', Time())
        good = good + 1 if ready else 0
        if time.monotonic() - log_time > 10.0:
            log_time = time.monotonic()
            node.get_logger().warning(
                f'waiting for the position, {len(gnss)} messages from GNSS so far')
    return 0 if good else 1


if __name__ == '__main__':
    sys.exit(main())
