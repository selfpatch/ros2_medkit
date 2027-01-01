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

"""Look for dirty panels in the images of the inspection camera.

The mission controller asks for a check when the robot is in front of a panel. The inspection
also needs fresh LiDAR scans, and reports how many it gets.

Without images it reports the fault NO_IMAGES. The fault is over when images arrive again, and not
before: the end of a mission does not repair a camera.
"""

from collections import deque
import time

import numpy as np
from offmission_interfaces.msg import InspectionResult, InspectionStatus
from offmission_interfaces.srv import Inspect
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault
from sensor_msgs.msg import Image, LaserScan

SCAN_WINDOW = 2.0


def dirt_share(picture):
    """Return which share of the visible panel is covered with dust, from 0 to 1.

    Dust is brown and bright, a clean panel is dark blue. Only the middle of the picture counts,
    because the panels next to it can be seen at the sides.
    """
    height, width = picture.shape[:2]
    middle = picture[:, width // 4:3 * width // 4]
    # Average small blocks, so that single pixels do not count.
    size = max(1, height // 180)
    rows, columns = middle.shape[0] // size, middle.shape[1] // size
    blocks = middle[:rows * size, :columns * size].reshape(rows, size, columns, size, 3)
    red, green, blue = np.moveaxis(blocks.mean(axis=(1, 3)), -1, 0)
    glass = (blue >= red - 4) & (red + green + blue < 330) & (green < blue + 25)
    dust = (red > blue + 12) & (red > 70) & (abs(red - green) < 45) & (green < red + 6)
    panel = np.count_nonzero(glass | dust)
    if panel < 0.07 * rows * columns:
        return 0.0
    return np.count_nonzero(dust) / panel


class Inspection(Node):

    def __init__(self):
        super().__init__('inspection')
        self.dirt_limit = self.declare_parameter('dirt_limit', 0.35).value
        self.max_image_age = self.declare_parameter('max_image_age_s', 2.0).value
        self.image = None
        self.image_time = time.monotonic()
        self.scan_stamp = None
        self.scan_times = deque()
        self.images_ok = None  # what the fault manager was told last
        self.reports = deque()
        self.answer = None
        self.sent = 0.0
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/inspection_camera/image', self.on_image, newest)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.status = self.create_publisher(InspectionStatus, '~/status', 10)
        self.result = self.create_publisher(InspectionResult, '~/result', 10)
        self.create_service(Inspect, '~/inspect', self.on_inspect)
        self.fault_manager = self.create_client(ReportFault, '/fault_manager/report_fault')
        self.create_timer(0.2, self.publish_status)

    def on_image(self, message):
        self.image = message
        self.image_time = time.monotonic()

    def on_scan(self, message):
        self.scan_stamp = message.header.stamp
        self.scan_times.append(time.monotonic())

    def image_age(self):
        return time.monotonic() - self.image_time

    def on_inspect(self, request, response):
        if self.image is None or self.image_age() > 1.0:
            response.message = f'no new image for {self.image_age():.1f} s'
            return response
        picture = np.frombuffer(self.image.data, np.uint8).reshape(
            self.image.height, self.image.width, 3)
        dirt = dirt_share(picture)
        response.success = True
        response.result = InspectionResult(
            header=self.image.header, run_id=request.run_id, row=request.row,
            number=request.number, dirt=dirt, dirty=dirt > self.dirt_limit)
        self.result.publish(response.result)
        return response

    def publish_status(self):
        while self.scan_times and time.monotonic() - self.scan_times[0] > SCAN_WINDOW:
            self.scan_times.popleft()
        age = self.image_age()
        message = InspectionStatus(
            images_ok=self.image is not None and age < self.max_image_age,
            image_age_s=age, scans_per_second=len(self.scan_times) / SCAN_WINDOW)
        # The time of the simulation, without listening to 250 clock messages per second.
        if self.scan_stamp:
            message.header.stamp = self.scan_stamp
        self.status.publish(message)
        # Before the first image the camera is still starting. The first one is reported too: the
        # fault can be open from before a restart of this node.
        if self.image is not None and message.images_ok != self.images_ok:
            self.images_ok = message.images_ok
            self.reports.append(ReportFault.Request(
                fault_code='NO_IMAGES', source_id=self.get_fully_qualified_name(),
                event_type=ReportFault.Request.EVENT_PASSED if message.images_ok
                else ReportFault.Request.EVENT_FAILED,
                severity=Fault.SEVERITY_ERROR,
                description=f'no image from the inspection camera for {age:.1f} s'))
        self.send_report()

    def send_report(self):
        """Send one report after the other. One without an answer is sent again."""
        if self.answer is not None:
            if self.answer.done():
                self.reports.popleft()
            elif time.monotonic() - self.sent < 3.0:
                return
            else:
                self.fault_manager.remove_pending_request(self.answer)
            self.answer = None
        if self.reports and self.fault_manager.service_is_ready():
            self.answer = self.fault_manager.call_async(self.reports[0])
            self.sent = time.monotonic()


def main():
    rclpy.init()
    try:
        rclpy.spin(Inspection())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
