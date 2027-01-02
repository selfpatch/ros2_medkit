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

"""Tell the fault manager about the faults of a node, without waiting for it."""

from collections import deque
import time

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from ros2_medkit_msgs.msg import Fault
from ros2_medkit_msgs.srv import ReportFault


class FaultReports:
    """Sends one report after the other. One without an answer is sent again.

    A report can be added from any thread.
    """

    def __init__(self, node):
        self.source = node.get_fully_qualified_name()
        self.reports = deque()
        self.answer = None
        self.sent = 0.0
        self.fault_manager = node.create_client(
            ReportFault, '/fault_manager/report_fault',
            callback_group=MutuallyExclusiveCallbackGroup())
        node.create_timer(0.1, self.send, callback_group=MutuallyExclusiveCallbackGroup())

    def failed(self, code, description):
        self.add(code, ReportFault.Request.EVENT_FAILED, description)

    def passed(self, code, description):
        self.add(code, ReportFault.Request.EVENT_PASSED, description)

    def add(self, code, event, description):
        self.reports.append(ReportFault.Request(
            fault_code=code, source_id=self.source, event_type=event,
            severity=Fault.SEVERITY_ERROR, description=description))

    def send(self):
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
