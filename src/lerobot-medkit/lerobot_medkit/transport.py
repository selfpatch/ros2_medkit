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

"""Where lerobot-medkit sends what it knows. One interface, several backends.

The monitor calls these from LeRobot's control loop; a backend must not block
it. `rclpy_transport.RclpyTransport` is the ROS 2 backend; another backend
implements the same methods.
"""

import abc


class Transport(abc.ABC):

    @abc.abstractmethod
    def describe(self, setup):
        """Announce the LeRobot setup to ros2_medkit (see entities.describe)."""

    @abc.abstractmethod
    def report_fault(self, code, severity, description, source):
        """Raise `code` on the entity `source` (severity: info, warn, error or critical)."""

    @abc.abstractmethod
    def pass_fault(self, code, source):
        """Pass `code` on the entity `source`: the condition is gone."""

    def flush(self, timeout_sec):
        """Wait up to `timeout_sec` until what was reported is delivered. False if not."""
        return True

    def publish_array(self, topic, values, labels=()):
        """Publish a 1-D float32 array (a state, an action) on `topic`."""

    def publish_image(self, topic, image):
        """Publish a float32 image, channels first (C, H, W), on `topic`."""

    def listened(self, topic):
        """Tell whether anything receives `topic`: the monitor skips costly work for it if not."""
        return True

    def publish_number(self, topic, value):
        """Publish one float (an inference time in ms) on `topic`."""

    def close(self):
        """Release what the backend holds."""


class NullTransport(Transport):
    """Drops everything (transport: none)."""

    def describe(self, setup):
        pass

    def report_fault(self, code, severity, description, source):
        pass

    def pass_fault(self, code, source):
        pass


class MemoryTransport(Transport):
    """Keeps every call, in order. For tests."""

    def __init__(self):
        self.setups = []
        # ('raise', code, severity, description, source) / ('pass', code, source)
        self.events = []
        self.published = []  # (topic, value)
        self.closed = False

    def describe(self, setup):
        self.setups.append(setup)

    def report_fault(self, code, severity, description, source):
        self.events.append(('raise', code, severity, description, source))

    def pass_fault(self, code, source):
        self.events.append(('pass', code, source))

    def publish_array(self, topic, values, labels=()):
        self.published.append((topic, values))

    def publish_image(self, topic, image):
        self.published.append((topic, image))

    def publish_number(self, topic, value):
        self.published.append((topic, value))

    def close(self):
        self.closed = True
