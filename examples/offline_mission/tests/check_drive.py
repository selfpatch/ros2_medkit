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

"""Drive up row 17 and back to the slope, and compare with the exact position from the simulator.

Runs inside of the robot container, started by run_e2e.sh. The robot itself never gets the
exact position.
"""

import math
import os
import signal
import subprocess
import sys
import time

from control_msgs.msg import DynamicInterfaceGroupValues
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import ColorRGBA

LANE_Y = -2.75
END_OF_ROW_X = 26.0
# On the slope and on the rough part, where a robot without grip slides sideways.
PARK_X = 18.0
FLAT = (2.0, 11.0)
SLOPE = (13.0, 23.0)
PROCESSES = []


class Recorder:

    def __init__(self, node):
        self.path = []
        self.current = 0.0
        self.clock = None
        self.lamp = None
        self.lamps = set()
        self.count = {'scan': 0, 'image': 0}
        node.create_subscription(Odometry, '/truth', self.on_truth, qos_profile_sensor_data)
        node.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        node.create_subscription(
            DynamicInterfaceGroupValues, '/motor_status/gpio_states', self.on_motors, 10)
        node.create_subscription(ColorRGBA, '/status_light', self.on_lamp, 10)
        node.create_subscription(
            LaserScan, '/scan', lambda _: self.on_sensor('scan'), qos_profile_sensor_data)
        node.create_subscription(
            Image, '/front_camera/image', lambda _: self.on_sensor('image'),
            qos_profile_sensor_data)

    def on_clock(self, message):
        self.clock = message.clock.sec + message.clock.nanosec * 1e-9

    def on_lamp(self, message):
        green, yellow = message.g > 0.7 > message.r, message.r > 0.7 and message.g > 0.4
        self.lamp = 'green' if green else 'yellow' if yellow else 'red'
        self.lamps.add(self.lamp)

    def on_sensor(self, name):
        self.count[name] += 1

    def on_motors(self, message):
        currents = [
            value for group in message.interface_values
            for name, value in zip(group.interface_names, group.values) if name == 'current']
        self.current = sum(currents) / len(currents)

    def on_truth(self, message):
        p = message.pose.pose.position
        self.path.append((p.x, p.y, p.z, self.current))


def mean_current(path, part):
    values = [current for x, _, _, current in path if part[0] < x < part[1]]
    return sum(values) / max(1, len(values))


def start(*command):
    """Start a program in a group of its own, "ros2 run" starts the real one as a child."""
    return subprocess.Popen(['ros2', 'run', *command], start_new_session=True)


def spin_until(node, done, timeout):
    end = time.monotonic() + timeout
    while not done():
        if time.monotonic() > end:
            return False
        rclpy.spin_once(node, timeout_sec=0.1)
    return True


def drive(node, recorder, *arguments):
    """Run drive_row to its end. Return if it succeeded, and its part of the path."""
    first = len(recorder.path)
    driver = start('offmission_robot', 'drive_row', *arguments)
    PROCESSES.append(driver)
    finished = spin_until(node, lambda: driver.poll() is not None, 240)
    return finished and driver.returncode == 0, recorder.path[first:]


def check(node, recorder):
    if not spin_until(node, lambda: recorder.path and recorder.clock, 60):
        return [('data from the simulator', False)]
    wall_start, sim_start = time.monotonic(), recorder.clock
    recorder.count.update(scan=0, image=0)
    recorder.lamps.clear()
    went_up, up = drive(node, recorder)
    wall, sim = time.monotonic() - wall_start, recorder.clock - sim_start
    rate = {name: count / wall for name, count in recorder.count.items()}

    went_back, back = drive(node, recorder, '--to', str(PARK_X))
    spin_until(node, lambda: False, 3)
    parked = recorder.path[-1]
    spin_until(node, lambda: False, 10)
    x, y = recorder.path[-1][:2]
    creep = math.hypot(x - parked[0], y - parked[1])

    climbed = up[-1][2] - up[0][2]
    off_lane = [max(abs(point[1] - LANE_Y) for point in part) for part in (up, back)]
    flat, slope = mean_current(up, FLAT), mean_current(up, SLOPE)
    return [
        ('drove up without an error', went_up),
        (f'end of the row, x={up[-1][0]:.2f}', abs(up[-1][0] - END_OF_ROW_X) < 0.2),
        (f'climbed {climbed:.2f} m', climbed > 1.4),
        (f'motor current {flat:.1f} A on the flat part, {slope:.1f} A on the slope',
         slope > 1.5 * flat > 0),
        ('drove backwards without an error', went_back),
        (f'back on the slope, x={parked[0]:.2f}', abs(parked[0] - PARK_X) < 0.1),
        (f'at most {off_lane[0]:.2f} m and {off_lane[1]:.2f} m beside the lane',
         max(off_lane) < 0.3),
        (f'moved {creep * 100:.1f} cm in 10 s while parked on the slope', creep < 0.005),
        ('green lamp during the drive', 'green' in recorder.lamps),
        (f'{recorder.lamp} lamp away from the depot', recorder.lamp == 'yellow'),
        (f'simulation speed {sim / wall:.2f} over {wall:.0f} s', 0.95 < sim / wall < 1.05),
        (f'{rate["scan"]:.1f} LiDAR scans per second', rate['scan'] > 9.0),
        (f'{rate["image"]:.1f} front camera images per second', rate['image'] > 4.5),
    ]


def main():
    PROCESSES.append(start(
        'ros_gz_bridge', 'parameter_bridge',
        '/robot/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '--ros-args', '-r', '/robot/truth:=/truth', '-r', '__node:=truth_bridge'))
    rclpy.init()
    node = rclpy.create_node('check_drive')
    try:
        checks = check(node, Recorder(node))
    finally:
        for process in PROCESSES:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
    for text, passed in checks:
        print('ok  ' if passed else 'FAIL', text)
    return 0 if all(passed for _, passed in checks) else 1


if __name__ == '__main__':
    sys.exit(main())
