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

"""Drive along row 17, from the depot up the slope, or back again.

    ros2 run offmission_robot drive_row               up to the end of the row
    ros2 run offmission_robot drive_row --to -2.0     backwards to the depot

The robot knows its position from GNSS and its heading from the IMU, like the real thing. The
status light is green while it drives. After that the mission controller uses it again. It does
not start while a mission is running.
"""

import argparse
import math
import sys
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from offmission_interfaces.msg import MissionState
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import ColorRGBA

# Where x and y are zero, the same place as in sim/make_world.py.
ORIGIN_LATITUDE = 37.4
ORIGIN_LONGITUDE = -5.9
# The GNSS antenna on the robot, seen from base_link.
ANTENNA = (-0.38, 0.14, 0.62)

LANE_Y = -2.75
DEPOT_X = -2.0
END_OF_ROW_X = 26.0
MIN_SPEED = 0.05
# The limit in config/controllers.yaml.
MAX_SPEED = 0.8
ARRIVED = 0.05
GREEN = ColorRGBA(r=0.0, g=0.8, b=0.1, a=1.0)
YELLOW = ColorRGBA(r=0.9, g=0.6, b=0.0, a=1.0)
RED = ColorRGBA(r=0.9, g=0.0, b=0.0, a=1.0)


def metres_per_degree(latitude):
    """Return the length of one degree of latitude and of longitude on the WGS84 ellipsoid."""
    phi = math.radians(latitude)
    north = 111132.92 - 559.82 * math.cos(2 * phi) + 1.175 * math.cos(4 * phi)
    east = 111412.84 * math.cos(phi) - 93.5 * math.cos(3 * phi)
    return north, east


def clamp(value, limit):
    return max(-limit, min(limit, value))


def rotate(q, v):
    """Return x and y of the vector v after the rotation q."""
    x = ((1 - 2 * (q.y * q.y + q.z * q.z)) * v[0] + 2 * (q.x * q.y - q.w * q.z) * v[1]
         + 2 * (q.x * q.z + q.w * q.y) * v[2])
    y = (2 * (q.x * q.y + q.w * q.z) * v[0] + (1 - 2 * (q.x * q.x + q.z * q.z)) * v[1]
         + 2 * (q.y * q.z - q.w * q.x) * v[2])
    return x, y


class RowDriver(Node):

    def __init__(self):
        super().__init__('drive_row')
        self.heading = None
        self.antenna = None
        self.position = None
        self.heading_time = 0.0
        self.position_time = 0.0
        self.north, self.east = metres_per_degree(ORIGIN_LATITUDE)
        self.command = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.light = self.create_publisher(ColorRGBA, '/status_light', 10)
        self.mission_phase = None
        self.wheels_ready = False
        self.create_subscription(Odometry, '/wheel_odom', self.on_wheels, 10)
        self.create_subscription(
            MissionState, '/mission_controller/state', self.on_mission, 10)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/gnss', self.on_gnss, qos_profile_sensor_data)

    def on_wheels(self, _):
        self.wheels_ready = True

    def on_mission(self, message):
        self.mission_phase = message.phase

    def on_imu(self, message):
        q = message.orientation
        self.heading = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # On the slope the antenna is not straight above its place on the ground.
        self.antenna = rotate(q, ANTENNA)
        self.heading_time = time.monotonic()

    def on_gnss(self, message):
        if self.heading is None:
            return
        x = (message.longitude - ORIGIN_LONGITUDE) * self.east
        y = (message.latitude - ORIGIN_LATITUDE) * self.north
        self.position = (x - self.antenna[0], y - self.antenna[1])
        self.position_time = time.monotonic()

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=max(0.0, end - time.monotonic()))

    def send(self, speed, turn):
        message = TwistStamped()
        # A zero stamp means "now" for the controller.
        message.header.frame_id = 'base_link'
        message.twist.linear.x = speed
        message.twist.angular.z = turn
        self.command.publish(message)

    def wait_until_ready(self, timeout):
        """Wait for the sensors, the controller of the wheels and the state of the mission."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin_for(0.5)
            if self.position and self.wheels_ready and self.mission_phase is not None:
                return True
        return False

    def drive_to(self, target_x, top_speed):
        """Return None at the goal, or the reason why the robot gave up."""
        best = abs(target_x - self.position[0])
        progress_time = time.monotonic()
        while True:
            self.spin_for(0.05)
            now = time.monotonic()
            if now - self.position_time > 2.0:
                return 'no GNSS position for 2 s'
            if now - self.heading_time > 2.0:
                return 'no heading from the IMU for 2 s'
            left = target_x - self.position[0]
            if abs(left) < ARRIVED:
                return None
            if abs(left) < best - 0.1:
                best, progress_time = abs(left), now
            elif now - progress_time > 15.0:
                return f'no progress for 15 s at x={self.position[0]:.2f}'
            direction = math.copysign(1.0, left)
            speed = direction * min(top_speed, max(0.08, 0.6 * abs(left)))
            # Steer towards the lane. Backwards the same turn moves the robot the other way.
            wanted_heading = direction * clamp(0.7 * (LANE_Y - self.position[1]), 0.4)
            self.send(speed, clamp(1.2 * (wanted_heading - self.heading), 0.3))
            self.light.publish(GREEN)

    def stop(self, colour):
        self.send(0.0, 0.0)
        self.light.publish(colour)
        self.spin_for(0.5)

    def run(self, target_x, top_speed):
        """Drive and return the exit code."""
        if not self.wait_until_ready(60.0):
            self.light.publish(RED)
            self.get_logger().error(
                'no position, wheel controller or mission controller after 60 s')
            return 1
        if self.mission_phase in ('driving', 'inspecting', 'returning'):
            self.get_logger().error('a mission is running')
            return 1
        self.get_logger().info(f'driving from x={self.position[0]:.2f} to x={target_x:.2f}')
        start = time.monotonic()
        problem = self.drive_to(target_x, top_speed)
        self.stop(RED if problem else GREEN)
        if problem:
            self.get_logger().error(f'gave up: {problem}')
            return 1
        self.get_logger().info(
            f'arrived at x={self.position[0]:.2f} after {time.monotonic() - start:.0f} s')
        return 0


def main():
    parser = argparse.ArgumentParser(description='Drive along row 17.')
    parser.add_argument(
        '--to', type=float, default=END_OF_ROW_X, metavar='X',
        help=f'from {DEPOT_X} (depot) to {END_OF_ROW_X} (end of the row, default)')
    parser.add_argument('--speed', type=float, default=0.3, help='m/s (default: %(default)s)')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not DEPOT_X <= args.to <= END_OF_ROW_X:
        parser.error(f'--to has to be from {DEPOT_X} to {END_OF_ROW_X}')
    if not MIN_SPEED <= args.speed <= MAX_SPEED:
        parser.error(f'--speed has to be from {MIN_SPEED} to {MAX_SPEED}')
    # Without the handler of ROS, a last command can still go out after Ctrl-C.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    driver = RowDriver()
    try:
        return driver.run(args.to, args.speed)
    except KeyboardInterrupt:
        driver.stop(YELLOW)
        return 130


if __name__ == '__main__':
    sys.exit(main())
