#!/usr/bin/env python3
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

"""The app "simulator": breaks a part of the robot, and puts the robot back into its dock.

It is not a part of the robot. The robot only sees what happens, never the name of the fault: this
node writes no log about it, and what it does to the parts goes through Gazebo and not through ROS.
"""

from datetime import datetime, timezone
import math
import sys
import threading
import time

from action_msgs.srv import CancelGoal
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GazeboNode
from offmission_interfaces.msg import MissionState
from offmission_interfaces.srv import ShowFault, StartFault
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from ros2_medkit_msgs.srv import ClearFault, ListFaults
from std_srvs.srv import Trigger

sys.path.insert(0, '/assets')
from field import DOCK, height, ROUGH  # noqa: E402, I100

# Seconds after the start of the fault, and if the plug of the camera has contact then.
FAULTS = {
    'camera-cable-loose': ((0.5, False), (0.9, True), (1.8, False)),
}
# The plug sits still at the depot, so it has contact again at this distance from the dock.
AT_DEPOT = 1.0
# A fault that was started at the depot is over after this time.
TIME_AT_DEPOT = 15.0
# For the whole reset. The gateway waits 10 s for the answer, and it should be the reason.
RESET_TIME = 8.0


class Problem(Exception):
    """Why a request cannot be done."""


class Simulator(Node):

    def __init__(self):
        super().__init__('simulator')
        self.lock = threading.RLock()  # for everything about the fault
        self.fault = ''
        self.started = None  # when it was started the last time
        self.last_start = ''
        self.step = 0
        self.in_field = False
        self.truth = None
        self.state = None
        self.state_time = 0.0
        self.resetting = threading.Lock()
        self.deadline = 0.0  # of the reset

        self.gazebo = GazeboNode()
        self.gazebo.subscribe(Odometry, '/robot/truth', self.on_truth)
        # A reset waits for the answers of other nodes, and they have to arrive meanwhile.
        group = ReentrantCallbackGroup()
        self.create_subscription(
            MissionState, '/mission_controller/state', self.on_state, 10, callback_group=group)
        self.cancel = self.create_client(
            CancelGoal, '/mission_controller/start_mission/_action/cancel_goal',
            callback_group=group)
        self.list_faults = self.create_client(
            ListFaults, '/fault_manager/list_faults', callback_group=group)
        self.clear_fault = self.create_client(
            ClearFault, '/fault_manager/clear_fault', callback_group=group)
        self.create_service(
            StartFault, '~/start_fault', self.on_start_fault, callback_group=group)
        self.create_service(ShowFault, '~/show_fault', self.on_show_fault, callback_group=group)
        self.create_service(Trigger, '~/reset_robot', self.on_reset_robot, callback_group=group)
        self.create_timer(0.05, self.tick)

    def on_truth(self, message):
        self.truth = message

    def on_state(self, message):
        self.state = message
        self.state_time = time.monotonic()

    # The fault.

    def from_dock(self):
        if self.truth is None:
            return math.inf
        position = self.truth.pose.position
        return math.hypot(position.x - DOCK[0], position.y - DOCK[1])

    def on_rough_part(self):
        if self.truth is None:
            return False
        position = self.truth.pose.position
        return (ROUGH['x0'] + 0.5 < position.x < ROUGH['x1']
                and ROUGH['y0'] < position.y < ROUGH['y1'])

    def plug(self, contact):
        """Move the plug of the camera cable. Return if that worked."""
        done, answer = self.gazebo.request(
            '/robot/camera_cable', Boolean(data=contact), Boolean, Boolean, 1000)
        return done and answer.data

    def begin(self):
        self.started = time.monotonic()
        self.last_start = datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')
        self.step = 0
        self.in_field = self.from_dock() > AT_DEPOT

    def tick(self):
        with self.lock:
            if not self.fault:
                return
            if self.started is None:
                if not self.on_rough_part():
                    return
                self.begin()
            plan = FAULTS[self.fault]
            elapsed = time.monotonic() - self.started
            # A step that did not work is done again in the next tick.
            while self.step < len(plan) and elapsed >= plan[self.step][0]:
                if not self.plug(plan[self.step][1]):
                    return
                self.step += 1
            over = self.in_field or elapsed > TIME_AT_DEPOT
            if self.step == len(plan) and over and self.from_dock() < AT_DEPOT:
                if self.plug(True):
                    self.started = None  # until the next mission

    def on_start_fault(self, request, response):
        when = request.when or 'mission'
        if request.fault not in FAULTS:
            response.message = f'the fault is one of: {", ".join(FAULTS)}'
        elif when not in ('mission', 'now'):
            response.message = 'when is mission or now'
        else:
            with self.lock:
                if self.resetting.locked():
                    response.message = 'a reset is running'
                    return response
                if not self.plug(True):
                    response.message = 'the camera does not answer'
                    return response
                self.fault = request.fault
                self.started = None
                self.last_start = ''
                if when == 'now':
                    self.begin()
            response.success = True
            response.message = 'it starts now' if when == 'now' else (
                'it starts on the rough part of row 17, in each mission')
        return response

    def on_show_fault(self, _, response):
        with self.lock:
            response.fault = self.fault
            response.active = self.started is not None
            response.last_start = self.last_start
        return response

    # The reset.

    def on_reset_robot(self, _, response):
        if not self.resetting.acquire(blocking=False):
            response.message = 'a reset is running'
            return response
        self.deadline = time.monotonic() + RESET_TIME
        try:
            self.repair()
            self.stop_mission()
            self.put_into_dock()
            self.wait_until_ready()
            cleared = self.clear_faults()
            response.success = True
            response.message = 'the robot is in its dock and ready, ' + (
                f'cleared: {", ".join(cleared)}' if cleared else 'no fault was open')
        except Problem as problem:
            response.message = str(problem)
        finally:
            self.resetting.release()
        return response

    def repair(self):
        with self.lock:
            self.fault = ''
            self.started = None
            self.last_start = ''
            if not self.plug(True):
                raise Problem('the camera does not answer')

    def stop_mission(self):
        # An empty request means all missions.
        self.ask(self.cancel, CancelGoal.Request(), 'the mission controller')
        # The state comes five times per second. An older one can be from before the cancel.
        asked = time.monotonic() + 0.3
        self.wait(lambda: self.state_time > asked, 3.0, 'the mission controller does not answer')
        self.wait(
            lambda: not any('is running' in p.text for p in self.state.not_ready), 5.0,
            'the robot is still in use, by a mission or by drive_row')
        self.wait(
            lambda: self.truth and abs(self.truth.twist.linear.x) < 0.02, 3.0,
            'the robot does not stand still')

    def put_into_dock(self):
        pose = Pose(name='robot')
        pose.position.x, pose.position.y = DOCK
        pose.position.z = float(height(*DOCK)) + 0.07
        pose.orientation.w = 1.0
        done, answer = self.gazebo.request(
            '/world/farm/set_pose', pose, Pose, Boolean, 1000)
        if not done or not answer.data:
            raise Problem('the simulator does not answer')
        self.wait(lambda: self.from_dock() < 0.1, 3.0, 'the robot did not get into its dock')

    def wait_until_ready(self):
        """Wait for the position, the images and Nav2."""
        asked = time.monotonic() + 0.3

        def ready():
            return self.state_time > asked and not self.state.not_ready
        try:
            self.wait(ready, RESET_TIME, '')
        except Problem:
            reasons = '; '.join(p.text for p in self.state.not_ready)
            if self.state_time <= asked:
                reasons = 'the mission controller does not answer'
            raise Problem(f'the robot is in its dock, but not ready: {reasons}') from None

    def clear_faults(self):
        request = ListFaults.Request(statuses=['PREFAILED', 'CONFIRMED', 'PREPASSED'])
        faults = self.ask(self.list_faults, request, 'the fault manager').faults
        codes = sorted({fault.fault_code for fault in faults})
        for code in codes:
            answer = self.ask(
                self.clear_fault, ClearFault.Request(fault_code=code), 'the fault manager')
            if not answer.success:
                raise Problem(f'the fault {code} is still open: {answer.message}')
        return codes

    def ask(self, client, request, who):
        """Call a service and return its answer."""
        if client.service_is_ready():
            future = client.call_async(request)
            try:
                self.wait(future.done, 3.0, '')
                return future.result()
            except Problem:
                client.remove_pending_request(future)
        raise Problem(f'{who} does not answer')

    def wait(self, done, seconds, problem):
        end = min(time.monotonic() + seconds, self.deadline)
        while not done():
            if time.monotonic() > end:
                raise Problem(problem)
            time.sleep(0.02)


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(Simulator())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
