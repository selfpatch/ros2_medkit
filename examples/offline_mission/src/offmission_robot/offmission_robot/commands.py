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

"""Commands for the people who use the robot: is it ready, start a mission and stop it.

They are services, so every client of Medkit can call them: an operation of an app that answers
at once. The mission itself is an action of the mission controller.
"""

from collections import deque
import shutil
import time

from action_msgs.srv import CancelGoal
from offmission_interfaces.action import StartMission
from offmission_interfaces.msg import InspectionStatus, MissionState, Problem
from offmission_interfaces.srv import Preflight, StartRoute
from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ListFaults
from std_srvs.srv import Trigger

# The LiDAR is judged over this time, one late scan is not a problem.
SCAN_TIME = 5.0
# The state of the robot comes five times per second.
MAX_AGE = 1.0


class Commands(Node):

    def __init__(self):
        super().__init__('commands')
        self.data_dir = self.declare_parameter('data_dir', '/data').value
        # Read at each check, so they can be changed while the robot runs.
        self.declare_parameter('min_free_disk_mb', 500, ParameterDescriptor(
            description='Free disk space for the recordings of a mission',
            integer_range=[IntegerRange(from_value=0, to_value=1_000_000_000)]))
        self.declare_parameter('min_scans_per_second', 8.0, ParameterDescriptor(
            description='LiDAR scans that the robot needs to see obstacles in time',
            floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0)]))
        self.mission = None
        self.mission_time = 0.0
        self.scans = deque()  # when, and how many scans per second

        self.create_subscription(
            MissionState, '/mission_controller/state', self.on_mission, 10)
        self.create_subscription(
            InspectionStatus, '/inspection/status', self.on_inspection, 10)
        # A command awaits answers of other nodes, and they have to arrive meanwhile.
        self.group = group = ReentrantCallbackGroup()
        self.faults = self.create_client(
            ListFaults, '/fault_manager/list_faults', callback_group=group)
        self.missions = ActionClient(
            self, StartMission, '/mission_controller/start_mission', callback_group=group)
        self.cancel = self.create_client(
            CancelGoal, '/mission_controller/start_mission/_action/cancel_goal',
            callback_group=group)
        self.create_service(Preflight, '~/preflight', self.on_preflight, callback_group=group)
        self.create_service(
            StartRoute, '~/start_mission', self.on_start_mission, callback_group=group)
        self.create_service(
            Trigger, '~/stop_mission', self.on_stop_mission, callback_group=group)

    def on_mission(self, message):
        self.mission = message
        self.mission_time = time.monotonic()

    def on_inspection(self, message):
        self.scans.append((time.monotonic(), message.scans_per_second))
        self.forget_old_scans()

    def forget_old_scans(self):
        while self.scans and time.monotonic() - self.scans[0][0] > SCAN_TIME:
            self.scans.popleft()

    async def wait(self, future, seconds):
        """Return the result, or None when there is none in time."""
        over = Future()

        def finish(_=None):
            if not over.done():
                over.set_result(None)

        future.add_done_callback(finish)
        timer = self.create_timer(seconds, finish, callback_group=self.group)
        await over
        self.destroy_timer(timer)
        return future.result() if future.done() else None

    # The check before a mission. Each part returns its problems.

    def check_mission(self):
        """Position, place, camera and navigation. The mission controller knows them."""
        if time.monotonic() - self.mission_time > MAX_AGE:
            return [Problem(
                app='mission_controller', text='the mission controller does not answer')]
        return list(self.mission.not_ready)

    def mission_runs(self):
        """Also true while it stops. The answer to a cancel leaves such a mission out."""
        return self.mission is not None and self.mission.phase in (
            'driving', 'inspecting', 'returning')

    def scan_rate(self):
        """Return the LiDAR scans per second, or None when the inspection is silent."""
        self.forget_old_scans()
        if not self.scans or time.monotonic() - self.scans[-1][0] > MAX_AGE:
            return None
        return sum(rate for _, rate in self.scans) / len(self.scans)

    def check_scans(self, rate):
        if rate is None:
            return [Problem(app='inspection', text='the inspection does not answer')]
        needed = self.get_parameter('min_scans_per_second').value
        if rate < needed:
            return [Problem(app='inspection', text=(
                f'only {rate:.1f} LiDAR scans per second, {needed:.1f} are needed'))]
        return []

    def check_recorder(self):
        """Look if the recorder listens, its parameter does not change when it is running."""
        # The LiDAR is not in snapshots.default_topics, so only the recorder listens to it.
        listeners = self.get_subscriptions_info_by_topic('/scan')
        if any(listener.node_name == 'fault_manager' for listener in listeners):
            return []
        return [Problem(app='fault_manager', text=(
            'the recorder is off, a fault in the field would have no recording'))]

    async def check_faults(self):
        """Return the problems of the fault manager: faults that are open, and its recorder."""
        silent = [Problem(app='fault_manager', text='the fault manager does not answer')]
        if not self.faults.service_is_ready():
            return silent
        request = self.faults.call_async(ListFaults.Request())
        response = await self.wait(request, 3.0)
        if response is None:
            self.faults.remove_pending_request(request)
            return silent
        problems = self.check_recorder()
        for fault in response.faults:
            if fault.severity >= Fault.SEVERITY_ERROR:
                source = (fault.reporting_sources or ['fault_manager'])[0]
                problems.append(Problem(
                    app=source.split('/')[-1],
                    text=f'the fault {fault.fault_code} is open: {fault.description}'))
        return problems

    def check_disk(self, free):
        needed = self.get_parameter('min_free_disk_mb').value
        if free < needed:
            return [Problem(app='fault_manager', text=(
                f'only {free} MB of disk space are free, {needed} MB are needed'))]
        return []

    async def on_preflight(self, _, response):
        rate = self.scan_rate()
        free = shutil.disk_usage(self.data_dir).free // 1_000_000
        response.problems = [
            *self.check_mission(), *self.check_scans(rate), *await self.check_faults(),
            *self.check_disk(free)]
        response.ready = not response.problems
        response.scans_per_second = round(rate or 0.0, 1)
        response.free_disk_mb = free
        return response

    # Start and stop.

    async def on_start_mission(self, request, response):
        # The way home has to work with a problem, too.
        if request.route != 'home':
            check = await self.on_preflight(None, Preflight.Response())
            if not check.ready:
                response.message = 'not ready: ' + '; '.join(p.text for p in check.problems)
                return response
        if not self.missions.server_is_ready():
            response.message = 'the mission controller does not answer'
            return response
        answer = self.missions.send_goal_async(StartMission.Goal(route=request.route))
        handle = await self.wait(answer, 3.0)
        if handle is None:
            # It can still be accepted later. The caller thinks that it did not start then.
            answer.add_done_callback(lambda future: future.result().cancel_goal_async())
            response.message = 'the mission controller does not answer'
        elif not handle.accepted:
            response.message = 'refused, the reason is in the log of the mission controller'
        else:
            response.success = True
            response.message = 'started, see the state of the mission controller'
        return response

    async def on_stop_mission(self, _, response):
        """Cancel the mission, no matter who started it. The robot stops where it is."""
        answer = None
        if self.cancel.service_is_ready():
            # An empty request means all goals.
            request = self.cancel.call_async(CancelGoal.Request())
            answer = await self.wait(request, 3.0)
            if answer is None:
                self.cancel.remove_pending_request(request)
        if answer is None:
            response.message = 'the mission controller does not answer'
        elif not answer.goals_canceling and not self.mission_runs():
            response.message = 'no mission is running'
        else:
            response.success = True
            response.message = 'the robot stops, the route home brings it back'
        return response


def main():
    rclpy.init()
    try:
        rclpy.spin(Commands())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
