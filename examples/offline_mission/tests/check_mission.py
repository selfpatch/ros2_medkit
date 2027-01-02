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

"""Run missions and compare the result with the exact position from the simulator.

    check_mission.py healthy      the short route, with a cable that loses packets for a while
    check_mission.py restarts     a new mission at the moment in which the last one ends
    check_mission.py stops        starts on the slope: cancel, dead motors, no camera, no Nav2

Runs inside of the robot container, started by run_e2e.sh.
"""

import math
import os
import signal
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from offmission_interfaces.action import StartMission
from offmission_interfaces.msg import (
    CameraStatus, InspectionResult, InspectionStatus, MissionState)
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from ros2_medkit_msgs.srv import ListFaults
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool

DOCK = (-2.0, -2.75)
# The images in front of the dirty panels of row 17, see sim/make_world.py.
DIRTY_IMAGES = [4, 7, 8, 11]
LOSS_PERCENT = 5
RESTARTS = 20
ABORTS = 3


class Robot:
    """What the test sees of the robot and of the simulator."""

    def __init__(self, node):
        self.node = node
        self.truth = None
        self.clock = None
        self.network = None
        # Each change of the network, with the distance from the dock.
        self.network_changes = []
        self.state = MissionState()
        self.camera = CameraStatus()
        self.results = []
        self.scan_rates = []
        self.on_state = None
        node.create_subscription(Odometry, '/truth', self.on_truth, qos_profile_sensor_data)
        node.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        node.create_subscription(Bool, '/network', self.on_network, 10)
        node.create_subscription(MissionState, '/mission_controller/state', self.take_state, 10)
        node.create_subscription(
            CameraStatus, '/inspection_camera/status',
            lambda message: setattr(self, 'camera', message), 10)
        node.create_subscription(InspectionResult, '/inspection/result', self.results.append, 10)
        node.create_subscription(
            InspectionStatus, '/inspection/status',
            lambda message: self.scan_rates.append(message.scans_per_second), 10)
        self.missions = ActionClient(node, StartMission, '/mission_controller/start_mission')
        self.faults = node.create_client(ListFaults, '/fault_manager/list_faults')

    def on_truth(self, message):
        position = message.pose.pose.position
        self.truth = (position.x, position.y)

    def on_clock(self, message):
        self.clock = message.clock.sec + message.clock.nanosec * 1e-9

    def on_network(self, message):
        if self.truth and message.data != self.network:
            self.network = message.data
            self.network_changes.append((message.data, self.from_dock()))

    def take_state(self, message):
        self.state = message
        if self.on_state:
            self.on_state(message)

    def spin_until(self, done, timeout):
        end = time.monotonic() + timeout
        while not done():
            if time.monotonic() > end:
                return False
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return True

    def refuses(self, route):
        future = self.missions.send_goal_async(StartMission.Goal(route=route))
        return self.spin_until(future.done, 5) and not future.result().accepted

    def start(self, route, timeout):
        """Try until the robot is ready. Return the handle of the mission, or None."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if not self.missions.wait_for_server(1.0):
                continue
            future = self.missions.send_goal_async(StartMission.Goal(route=route))
            if self.spin_until(future.done, 5) and future.result().accepted:
                return future.result()
            self.spin_until(lambda: False, 1)
        return None

    def finish(self, handle, timeout):
        """Return the status and the result of the mission, or None."""
        future = handle.get_result_async()
        if not self.spin_until(future.done, timeout):
            return None, StartMission.Result()
        self.spin_until(lambda: False, 1)
        return future.result().status, future.result().result

    def mission_fault(self):
        """Return the text of the open fault MISSION_ABORTED, or None without an answer."""
        # A request that is sent before the two have found each other is lost.
        if not self.faults.wait_for_service(5.0):
            return None
        future = self.faults.call_async(ListFaults.Request())
        if not self.spin_until(future.done, 5):
            return None
        return next((fault.description for fault in future.result().faults
                     if fault.fault_code == 'MISSION_ABORTED'), '')

    def check_fault(self, end):
        """Return the check that the last mission is in the fault, with this end of its text."""
        text = f'mission {self.state.run_id} aborted {end}'
        good = self.spin_until(lambda: self.mission_fault() == text, 5)
        return f'fault "{self.mission_fault()}"', good

    def from_dock(self):
        return math.hypot(self.truth[0] - DOCK[0], self.truth[1] - DOCK[1])


def run(*command):
    subprocess.run(command, check=True, timeout=10)


def lose_packets(percent):
    run('gz', 'topic', '-t', '/robot/camera_loss', '-m', 'gz.msgs.Double',
        '-p', f'data: {percent}')


def check_restarts(robot):
    """Start the next mission as soon as the state says that the last one has ended."""
    handle = robot.start('home', 120)
    if not handle:
        return [('the mission starts', False)]
    robot.finish(handle, 60)
    refused = {'done': 0, 'canceled': 0}
    for _ in range(RESTARTS):
        for route, last in (('short', 'done'), ('home', 'canceled')):
            future = robot.missions.send_goal_async(StartMission.Goal(route=route))
            robot.spin_until(future.done, 5)
            handle = future.result()
            if not handle.accepted:
                refused[last] += 1
                handle = robot.start(route, 10)
            # The old phase is still there until the first message of this mission.
            robot.spin_until(lambda: robot.state.route == route, 10)
            if route == 'short':
                handle.cancel_goal_async()
            end = 'canceled' if route == 'short' else 'done'
            robot.spin_until(lambda: robot.state.phase == end, 60)
    return [
        *((f'{count} of {RESTARTS} missions refused right after "{phase}"', count == 0)
          for phase, count in refused.items()),
        *check_restart_after_abort(robot)]


def check_restart_after_abort(robot):
    """Unplug the camera, and start the way home when the state says "aborted"."""
    started = 0
    for _ in range(ABORTS):
        handle = robot.start('short', 30)
        if not handle:
            break
        robot.spin_until(lambda: robot.state.route == 'short', 10)
        run('ip', 'link', 'set', 'cam0', 'down')
        try:
            aborted = robot.spin_until(lambda: robot.state.phase == 'aborted', 60)
            future = robot.missions.send_goal_async(StartMission.Goal(route='home'))
            robot.spin_until(future.done, 5)
        finally:
            run('ip', 'link', 'set', 'cam0', 'up')
        home = future.result()
        started += bool(aborted and home.accepted)
        robot.finish(home if home.accepted else handle, 60)
    return [(f'{started} of {ABORTS} missions started right after "aborted"', started == ABORTS)]


def check_healthy(robot):
    asked = {'loss': False, 'end': False}

    def on_state(state):
        if state.phase == 'inspecting' and not asked['loss']:
            asked['loss'] = True
            lose_packets(LOSS_PERCENT)
        if state.images_done >= 6 and not asked['end']:
            asked['end'] = True
            lose_packets(0)

    handle = robot.start('short', 120)
    if not handle:
        return [('the mission starts', False)]
    robot.scan_rates.clear()
    robot.network_changes.clear()
    robot.on_state = on_state
    # The driver counts since its start, and an earlier check can have unplugged the camera.
    robot.spin_until(lambda: robot.camera.images_delivered, 10)
    before = robot.camera
    before_fault = robot.mission_fault()
    wall_start, sim_start = time.monotonic(), robot.clock
    status, result = robot.finish(handle, 900)
    wall, sim = time.monotonic() - wall_start, robot.clock - sim_start
    dirty = [message.number for message in robot.results if message.dirty]
    # The mean of 5 s, like in the preflight. The rate comes five times per second.
    rates = robot.scan_rates
    slowest = min(sum(rates[i:i + 25]) / 25 for i in range(len(rates) - 24))
    fault = robot.mission_fault()
    resent = robot.camera.packets_resent - before.packets_resent
    dropped = robot.camera.images_dropped - before.images_dropped
    changes = robot.network_changes
    network = [f'{"back" if up else "lost"} at {distance:.1f} m' for up, distance in changes]
    return [
        (f'mission complete after {wall:.0f} s, reason "{result.reason}"',
         status == GoalStatus.STATUS_SUCCEEDED),
        (f'{result.images_done} of {result.images_planned} images',
         result.images_done == result.images_planned == 12),
        (f'missing rows {list(result.missing_rows)}', not result.missing_rows),
        (f'no fault of this mission, "{before_fault}" before and "{fault}" after',
         before_fault is not None and fault == before_fault),
        (f'dirty panels in the images {dirty}', dirty == DIRTY_IMAGES),
        (f'{resent} lost packets sent again', resent > 0),
        (f'{dropped} images dropped', dropped == 0),
        (f'parked {robot.from_dock() * 100:.0f} cm beside the dock', robot.from_dock() < 0.15),
        (f'network {", ".join(network)}', [up for up, _ in changes] == [False, True]
         and 1.1 < changes[0][1] < 1.5 and changes[1][1] < 0.5),
        (f'at least {slowest:.1f} LiDAR scans per second', slowest > 8.0),
        (f'simulation speed {sim / wall:.2f}', 0.95 < sim / wall < 1.05),
    ]


def signal_motors(name):
    run('pkill', f'-{name}', '-f', 'ros2_control_node')


def check_way_home(robot):
    """Cancel on the slope, stop the motors on the flat part, then drive home."""
    away = robot.start('home', 30)
    if not away:
        return [('drives home from the slope', False)]
    refused = robot.refuses('short') and robot.refuses('home')
    start = robot.truth[0]
    drove = robot.spin_until(lambda: robot.truth[0] < start - 1.0, 60)
    x, y = robot.truth
    away.cancel_goal_async()
    canceled = robot.finish(away, 15)[0]
    # It brakes, and then rocks a little on the rough ground.
    robot.spin_until(lambda: False, 3)
    braked = math.hypot(robot.truth[0] - x, robot.truth[1] - y)
    x, y = robot.truth
    robot.spin_until(lambda: False, 5)
    moved = math.hypot(robot.truth[0] - x, robot.truth[1] - y)
    refused_away = robot.refuses('short')

    # On the flat part: without its motors the robot rolls down the slope.
    handle = robot.start('home', 30)
    flat = handle and robot.spin_until(lambda: robot.truth[0] < 9.0, 90)
    signal_motors('STOP')
    try:
        status, result = robot.finish(handle, 40) if handle else (None, None)
        fault = robot.check_fault(
            'on the way home: NO_PROGRESS. The robot cannot drive home: NO_PROGRESS')
    finally:
        signal_motors('CONT')
    handle = robot.start('home', 30)
    home_status = robot.finish(handle, 120)[0] if handle else None
    return [
        ('refused a second mission', refused),
        ('canceled on the way', drove and canceled == GoalStatus.STATUS_CANCELED),
        (f'stopped within {braked * 100:.0f} cm, then moved {moved * 100:.1f} cm in 5 s',
         braked < 0.25 and moved < 0.005),
        ('refused a mission away from the depot', refused_away),
        (f'dead motors, reason "{result.reason if result else "not started"}"',
         flat and status == GoalStatus.STATUS_ABORTED and result.reason == 'NO_PROGRESS'),
        fault,
        (f'drove home, {robot.from_dock() * 100:.0f} cm beside the dock',
         home_status == GoalStatus.STATUS_SUCCEEDED and robot.from_dock() < 0.15),
    ]


def check_stops(robot):
    checks = check_way_home(robot)
    handle = robot.start('short', 30)
    if not handle:
        return [*checks, ('the mission starts', False)]
    pulled = robot.spin_until(lambda: robot.state.images_done >= 2, 120)
    run('ip', 'link', 'set', 'cam0', 'down')
    aborted = robot.spin_until(lambda: robot.state.abort_reason, 10)
    status, result = robot.finish(handle, 240)
    camera_fault = robot.check_fault(f'in row 17: NO_IMAGES, {result.images_done} of 12 images')
    delivered = robot.camera.images_delivered
    run('ip', 'link', 'set', 'cam0', 'up')
    back = robot.spin_until(lambda: robot.camera.images_delivered > delivered, 10)
    parked = robot.from_dock()
    handle = robot.start('short', 30)
    driving = handle and robot.spin_until(lambda: robot.truth[0] > 0.0, 60)
    run('pkill', '-KILL', '-f', 'bt_navigator')
    crash = robot.finish(handle, 60) if handle else (None, StartMission.Result())
    crash_fault = robot.check_fault(
        f'in row 17: NAVIGATION, {crash[1].images_done} of 12 images. '
        'The robot cannot drive home: NAVIGATION')
    x, y = robot.truth
    robot.spin_until(lambda: False, 3)
    coasted = math.hypot(robot.truth[0] - x, robot.truth[1] - y)
    return [
        *checks,
        ('gave up within 10 s after the camera was unplugged', pulled and aborted),
        (f'mission aborted, reason "{result.reason}"',
         status == GoalStatus.STATUS_ABORTED and result.reason == 'NO_IMAGES'),
        camera_fault,
        (f'{result.images_done} of {result.images_planned} images, '
         f'missing rows {list(result.missing_rows)}',
         2 <= result.images_done < 12 and list(result.missing_rows) == [17, 16, 18]),
        (f'back at the depot, {parked * 100:.0f} cm beside the dock', parked < 0.15),
        ('images come again with the cable', back),
        (f'Nav2 crashed, reason "{crash[1].reason}"',
         driving and crash[0] == GoalStatus.STATUS_ABORTED and crash[1].reason == 'NAVIGATION'),
        crash_fault,
        (f'moved {coasted * 100:.1f} cm in 3 s after that', coasted < 0.01),
    ]


def main():
    check = {
        'healthy': check_healthy, 'restarts': check_restarts,
        'stops': check_stops}[sys.argv[1]]
    bridge = subprocess.Popen(
        ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
         '/robot/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
         '/robot/network@std_msgs/msg/Bool[gz.msgs.Boolean',
         '--ros-args', '-r', '/robot/truth:=/truth', '-r', '/robot/network:=/network',
         '-r', '__node:=truth_bridge'],
        start_new_session=True)
    rclpy.init()
    robot = Robot(rclpy.create_node('check_mission'))
    try:
        if not robot.spin_until(
                lambda: robot.truth and robot.clock and robot.network is not None, 60):
            checks = [('data from the simulator', False)]
        else:
            checks = check(robot)
    finally:
        os.killpg(bridge.pid, signal.SIGTERM)
    for text, passed in checks:
        print('ok  ' if passed else 'FAIL', text)
    return 0 if all(passed for _, passed in checks) else 1


if __name__ == '__main__':
    sys.exit(main())
