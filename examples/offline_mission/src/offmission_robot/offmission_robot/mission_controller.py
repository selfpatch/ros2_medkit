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

"""Inspect the rows of the solar farm: where to drive, when to take an image, when to give up.

The action ~/start_mission runs a mission. It is aborted when no images arrive (NO_IMAGES), when
the robot does not move although it should (NO_PROGRESS) or when it cannot follow its path
(NAVIGATION). After that the robot drives back to the depot. After a cancel it stops where it
is, the route "home" brings it back.

An aborted mission is the fault MISSION_ABORTED. No other node and no later mission ends it: a
person has to look at the reason and clear it.
"""

import math
import threading
import time
import uuid

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry
from offmission_interfaces.action import StartMission
from offmission_interfaces.msg import InspectionStatus, MissionState, Problem
from offmission_interfaces.srv import Inspect
from offmission_robot.fault_reports import FaultReports
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float64
from std_srvs.srv import Trigger
import yaml

GREEN = ColorRGBA(r=0.0, g=0.8, b=0.1, a=1.0)
YELLOW = ColorRGBA(r=0.9, g=0.6, b=0.0, a=1.0)
RED = ColorRGBA(r=0.9, g=0.0, b=0.0, a=1.0)

# How often each route visits the rows.
ROUTES = {'short': 1, 'long': 2, 'home': 0}
# The camera looks to the left of the robot, at the panels.
LOOK_LEFT = math.pi / 2
LOOK_AHEAD = 0.0
# An image can be taken a little late. After this distance it would show the next panel.
IMAGE_WINDOW = 1.2


class Abort(Exception):
    """The mission cannot go on. The text is the reason."""


class Canceled(Exception):
    """Somebody canceled the mission."""


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, limit):
    return max(-limit, min(limit, value))


class MissionController(Node):

    def __init__(self):
        super().__init__('mission_controller')
        routes = self.declare_parameter('routes', '/assets/map/routes.yaml').value
        # NO_PROGRESS: less than this distance and angle in this time, although the robot should
        # drive or turn.
        self.min_progress = self.declare_parameter('min_progress_m', 0.1).value
        self.min_turn = self.declare_parameter('min_turn_rad', 0.2).value
        self.progress_time = self.declare_parameter('progress_time_s', 3.0).value
        self.max_image_age = self.declare_parameter('max_image_age_s', 2.0).value
        with open(routes, encoding='ascii') as file:
            self.plan = yaml.safe_load(file)
        self.rows = {row['number']: row for row in self.plan['rows']}

        # The goal of the mission that uses the robot now.
        self.running = None
        self.reserved_until = 0.0
        # For the start and the end of a mission, and for the state that says if one can start.
        self.goal_lock = threading.RLock()
        self.light = YELLOW
        self.shown_light = None
        self.state = MissionState(phase='idle')
        self.pose = None  # x, y and heading on the map
        self.pose_stamp = None
        self.pose_time = 0.0
        self.moving = False  # the last command asks for a real movement
        self.command_time = 0.0
        self.progress = (0.0, 0.0, 0.0)  # where the robot last made progress, and when
        self.progress_since = 0.0
        self.inspection = None
        self.inspection_time = 0.0
        self.navigation_time = 0.0  # when Nav2 last said that it is active
        self.navigation_request = None
        self.drive_row = False  # drive_row uses the robot

        # The mission runs in a thread of its own and waits there, the rest has to go on.
        group = ReentrantCallbackGroup()
        self.create_subscription(
            Odometry, '/odometry/global', self.on_pose, 10, callback_group=group)
        self.create_subscription(
            TwistStamped, '/cmd_vel', self.on_command, 10, callback_group=group)
        self.create_subscription(
            InspectionStatus, '/inspection/status', self.on_inspection, 10, callback_group=group)
        self.state_pub = self.create_publisher(MissionState, '~/state', 10)
        self.light_pub = self.create_publisher(ColorRGBA, '/status_light', 10)
        self.camera_pan = self.create_publisher(Float64, '/camera_pan', 10)
        self.command = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.navigation = ActionClient(
            self, NavigateThroughPoses, '/navigate_through_poses', callback_group=group)
        self.navigation_state = self.create_client(
            Trigger, '/lifecycle_manager/is_active', callback_group=group)
        self.cancel_path = self.create_client(
            CancelGoal, '/follow_path/_action/cancel_goal', callback_group=group)
        self.inspect = self.create_client(Inspect, '/inspection/inspect', callback_group=group)
        self.server = ActionServer(
            self, StartMission, '~/start_mission', self.run, goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.faults = FaultReports(self)
        self.abort_text = ''  # what the fault says about this mission
        self.create_timer(0.2, self.publish_state, callback_group=group)
        self.create_timer(1.0, self.watch, callback_group=group)

    # What the robot knows.

    def on_pose(self, message):
        now = time.monotonic()
        position, q = message.pose.pose.position, message.pose.pose.orientation
        self.pose = (position.x, position.y, 2 * math.atan2(q.z, q.w))
        self.pose_stamp = message.header.stamp
        self.pose_time = now
        should_move = self.moving and now - self.command_time < 0.3
        turned = abs(wrap(self.pose[2] - self.progress[2]))
        if (not should_move or turned > self.min_turn
                or distance(self.pose, self.progress) > self.min_progress):
            self.progress, self.progress_since = self.pose, now

    def on_command(self, message):
        speed, turn = abs(message.twist.linear.x), abs(message.twist.angular.z)
        # Nav2 starts a turn from the measured speed, so with a dead motor it only asks for a
        # very slow one.
        self.moving = speed > 0.05 or (speed < 0.01 and turn > 0.02)
        self.command_time = time.monotonic()

    def on_inspection(self, message):
        self.inspection = message
        self.inspection_time = time.monotonic()

    def images_ok(self):
        return (time.monotonic() - self.inspection_time < self.max_image_age
                and self.inspection.images_ok)

    def navigation_ok(self):
        # When a part of Nav2 crashes, its manager does not say so, it stops to answer.
        return time.monotonic() - self.navigation_time < 4.0

    def busy(self):
        """Return what uses the robot now, if anything."""
        if self.running or time.monotonic() < self.reserved_until:
            return [Problem(app='mission_controller', text='a mission is running')]
        if self.drive_row:
            return [Problem(app='mission_controller', text='drive_row is running')]
        return []

    def not_ready(self, route):
        """Return the reasons why this route cannot start now."""
        reasons = []
        if time.monotonic() - self.pose_time > 1.0:
            reasons.append(Problem(app='ekf_map', text='no position'))
        elif route != 'home' and distance(self.pose, self.plan['dock']) > 0.5:
            reasons.append(Problem(
                app='mission_controller', text='the robot is not at the depot'))
        if route != 'home' and not self.images_ok():
            reasons.append(Problem(
                app='inspection_camera', text='no images from the inspection camera'))
        if not self.navigation_ok():
            reasons.append(Problem(app='bt_navigator', text='navigation is not active'))
        return reasons

    # What the robot shows.

    def watch(self):
        """Ask for the state of navigation, and show with the lamp if a mission can start."""
        if self.navigation_request:
            self.navigation_state.remove_pending_request(self.navigation_request)
        self.navigation_request = self.navigation_state.call_async(Trigger.Request())
        self.navigation_request.add_done_callback(self.on_navigation_state)
        self.drive_row = self.drive_row_runs()
        if self.state.phase in ('idle', 'done'):
            self.light = YELLOW if self.not_ready('short') else GREEN
        self.show_light()

    def on_navigation_state(self, future):
        if future.result() is not None and future.result().success:
            self.navigation_time = time.monotonic()

    def drive_row_runs(self):
        return 'drive_row' in self.get_node_names()

    def show_light(self):
        if self.drive_row_runs():
            # It uses the lamp for itself. Show the own colour again when it is gone.
            self.shown_light = None
        elif self.light != self.shown_light and self.light_pub.get_subscription_count() > 0:
            self.shown_light = self.light
            self.light_pub.publish(self.light)

    def publish_state(self):
        # The time of the simulation, without listening to 250 clock messages per second.
        if self.pose_stamp:
            self.state.header.stamp = self.pose_stamp
        with self.goal_lock:
            self.state.not_ready = self.busy() or self.not_ready('short')
            self.state_pub.publish(self.state)

    def enter(self, phase, row=0):
        self.state.phase = phase
        self.state.row = row
        self.publish_state()
        self.show_light()

    # Driving.

    def supervise(self, goal):
        """Send feedback. Raise when there is a reason to stop."""
        state = self.state
        goal.publish_feedback(StartMission.Feedback(
            phase=state.phase, row=state.row, images_done=state.images_done,
            images_planned=state.images_planned))
        if goal.is_cancel_requested:
            raise Canceled
        if time.monotonic() - self.pose_time > 2.0 or not self.navigation_ok():
            raise Abort('NAVIGATION')
        if time.monotonic() - self.progress_since > self.progress_time:
            raise Abort('NO_PROGRESS')
        if state.phase != 'returning' and not self.images_ok():
            raise Abort('NO_IMAGES')

    @staticmethod
    def wait(future, seconds):
        """Return the result, or None when there is none in time."""
        end = time.monotonic() + seconds
        while not future.done():
            if time.monotonic() > end:
                return None
            time.sleep(0.02)
        return future.result()

    def drive_to(self, goal, x, y, on_the_way=None):
        """Drive on a straight line, with a goal for Nav2 about every 4 m."""
        start = self.pose
        length = distance(start, (x, y))
        if length < 0.15:
            return
        self.supervise(goal)
        heading = math.atan2(y - start[1], x - start[0])
        count = max(1, round(length / 4))
        request = NavigateThroughPoses.Goal()
        for i in range(1, count + 1):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = start[0] + (x - start[0]) * i / count
            pose.pose.position.y = start[1] + (y - start[1]) * i / count
            pose.pose.orientation.z = math.sin(heading / 2)
            pose.pose.orientation.w = math.cos(heading / 2)
            request.poses.append(pose)
        answer = self.navigation.send_goal_async(request)
        handle = self.wait(answer, 5.0)
        if handle is None:
            # Nav2 can still accept it later. Nobody waits for it then.
            answer.add_done_callback(lambda future: future.result().cancel_goal_async())
        if handle is None or not handle.accepted:
            raise Abort('NAVIGATION')
        result = handle.get_result_async()
        try:
            while not result.done():
                self.supervise(goal)
                if on_the_way:
                    on_the_way()
                time.sleep(0.1)
        finally:
            self.stop_navigation(handle, result)
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise Abort('NAVIGATION')

    def stop_navigation(self, handle, result):
        """Return when Nav2 does not drive any more."""
        for attempt in range(5):
            if result.done():
                return
            if attempt > 0:
                # The navigator does not answer. The controller would follow its last path to the
                # end, so cancel everything there. An empty request means all goals.
                self.cancel_path.call_async(CancelGoal.Request())
            handle.cancel_goal_async()
            self.send(0.0, 0.0)
            self.wait(result, 1.0)
        self.get_logger().error('Nav2 does not answer to a cancel')

    def take_image(self, number):
        response = self.wait(self.inspect.call_async(Inspect.Request(
            run_id=self.state.run_id, row=self.state.row, number=number)), 1.5)
        if response is None or not response.success:
            message = response.message if response else 'the inspection does not answer'
            self.get_logger().warning(f'image {number}: {message}')
            return False
        self.state.images_done += 1
        self.get_logger().info(
            f'image {number} of {self.state.images_planned}: '
            f'{"dirty" if response.result.dirty else "clean"} ({response.result.dirt:.2f})')
        return True

    def inspect_row(self, goal, number):
        """Drive along the row and back. The images are taken on the way up."""
        row = self.rows[number]
        waiting = []
        if number == self.plan['images']['row'] and self.state.images_done == 0:
            waiting = list(enumerate(self.plan['images']['x'], 1))

        def take_images():
            if waiting and self.pose[0] >= waiting[0][1]:
                image, x = waiting[0]
                if self.take_image(image) or self.pose[0] > x + IMAGE_WINDOW:
                    waiting.pop(0)

        self.enter('inspecting', number)
        self.camera_pan.publish(Float64(data=LOOK_LEFT))
        self.drive_to(goal, row['end_x'], row['lane_y'], take_images)
        self.camera_pan.publish(Float64(data=LOOK_AHEAD))
        if (number == self.plan['images']['row']
                and self.state.images_done < self.state.images_planned):
            raise Abort('NO_IMAGES')
        self.drive_to(goal, self.plan['cross_x'], row['lane_y'])
        self.state.rows_done.append(number)

    def drive_home(self, goal):
        """Leave the row, drive to the depot and back into the dock."""
        self.enter('returning')
        self.camera_pan.publish(Float64(data=LOOK_AHEAD))
        cross_x, (_, dock_y) = self.plan['cross_x'], self.plan['dock']
        x, y, _ = self.pose
        if x > cross_x + 0.3:
            lane = min((row['lane_y'] for row in self.rows.values()), key=lambda v: abs(v - y))
            self.drive_to(goal, cross_x, lane)
        if abs(self.pose[1] - dock_y) > 0.3:
            self.drive_to(goal, cross_x, dock_y)
        self.back_into_dock(goal)

    def back_into_dock(self, goal):
        """Turn to the east and drive backwards. Nav2 only drives forwards here."""
        dock_x, dock_y = self.plan['dock']
        turning = True
        end = time.monotonic() + 60.0
        while time.monotonic() < end:
            self.supervise(goal)
            x, y, heading = self.pose
            heading = wrap(heading)
            if turning and abs(heading) < 0.04:
                turning = False
            if turning:
                turn = clamp(1.5 * heading, 0.5)
                self.send(0.0, -math.copysign(max(0.15, abs(turn)), heading))
            elif x > dock_x + 0.03:
                # Backwards the same turn moves the robot the other way.
                self.send(
                    -max(0.08, min(0.3, 0.8 * (x - dock_x))),
                    clamp(0.7 * (y - dock_y) - 1.6 * heading, 0.3))
            else:
                self.send(0.0, 0.0)
                return
            time.sleep(0.05)
        raise Abort('NAVIGATION')

    def send(self, speed, turn):
        message = TwistStamped()
        # A zero stamp means "now" for the controller.
        message.header.frame_id = 'base_link'
        message.twist.linear.x = speed
        message.twist.angular.z = turn
        self.command.publish(message)

    # The mission.

    def on_goal(self, request):
        with self.goal_lock:
            self.drive_row = self.drive_row_runs()
            if request.route not in ROUTES:
                reasons = [f'the route is one of {", ".join(ROUTES)}']
            else:
                reasons = [problem.text
                           for problem in self.busy() or self.not_ready(request.route)]
            if not reasons:
                # Only for a moment: when the client is gone already, run() is never called.
                self.reserved_until = time.monotonic() + 5.0
                return GoalResponse.ACCEPT
        self.get_logger().warning(f'mission refused: {"; ".join(reasons)}')
        return GoalResponse.REJECT

    def run(self, goal):
        self.running = goal
        try:
            return self.run_mission(goal)
        finally:
            if self.running is goal:
                # An error in this program. The action server logs it and aborts the action.
                self.send(0.0, 0.0)
                self.light = RED
                self.report_abort('an error in the mission controller, see its log')
                self.finish('aborted')

    def finish(self, phase, end=lambda: None):
        """End the mission.

        The lock keeps a new goal waiting until all of this is done. So a client that starts the
        next mission as soon as it sees the end of this one is not refused.
        """
        with self.goal_lock:
            end()
            self.reserved_until = 0.0
            self.running = None
            self.enter(phase)

    def run_mission(self, goal):
        route = goal.request.route
        order = self.plan['order'] * ROUTES[route]
        self.state = state = MissionState(
            run_id=uuid.uuid4().hex[:8], route=route,
            images_planned=len(self.plan['images']['x']) if order else 0)
        self.abort_text = ''
        self.progress_since = time.monotonic()
        self.light = GREEN
        self.get_logger().info(f'mission {state.run_id}: {route} route, rows {order}')
        try:
            for number in order:
                self.enter('driving')
                lane_y = self.rows[number]['lane_y']
                if abs(self.pose[1] - lane_y) > 0.3:
                    self.drive_to(goal, self.plan['cross_x'], lane_y)
                self.inspect_row(goal, number)
            self.drive_home(goal)
            self.finish('done', goal.succeed)
        except Abort as abort:
            self.give_up(goal, str(abort))
        except Canceled:
            self.stop_here(goal)
        self.get_logger().info(
            f'mission {state.run_id}: {state.phase} {state.abort_reason}, '
            f'{state.images_done} of {state.images_planned} images')
        return StartMission.Result(
            run_id=state.run_id, reason=state.abort_reason, images_done=state.images_done,
            images_planned=state.images_planned,
            missing_rows=[n for n in dict.fromkeys(order) if n not in state.rows_done])

    def report_abort(self, reason):
        """Report the mission as a fault, with all that a person needs to know first.

        The gateway forgets a finished action after 5 minutes, and never has its result. A second
        reason makes the text of the same fault longer: then somebody has to get the robot.
        """
        state = self.state
        if self.abort_text:
            self.abort_text += f'. The robot cannot drive home: {reason}'
        else:
            if state.row:
                place = f'in row {state.row}'
            else:
                place = 'on the way home' if state.phase == 'returning' else 'on the way to a row'
            self.abort_text = f'mission {state.run_id} aborted {place}: {reason}'
            if state.images_planned:
                self.abort_text += f', {state.images_done} of {state.images_planned} images'
        self.get_logger().error(self.abort_text)
        self.faults.failed('MISSION_ABORTED', self.abort_text)

    def give_up(self, goal, reason):
        self.state.abort_reason = reason
        self.light = RED
        # The way home sets the row to 0. So the recording has the row and the reason together.
        self.publish_state()
        self.report_abort(reason)
        self.progress_since = time.monotonic()
        try:
            self.drive_home(goal)
        except Abort as abort:
            self.send(0.0, 0.0)
            self.report_abort(str(abort))
        except Canceled:
            self.stop_here(goal)
            return
        self.finish('aborted', goal.abort)

    def stop_here(self, goal):
        self.send(0.0, 0.0)
        self.camera_pan.publish(Float64(data=LOOK_AHEAD))
        self.light = YELLOW
        self.finish('canceled', goal.canceled)


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(MissionController())
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
