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

"""Camera monitor: reports a frozen camera on the standard `/diagnostics` topic.

One diagnostic status per camera, named "camera_monitor: <camera> frozen":
ERROR when the same image arrived `frozen_frames` times in a row, OK otherwise.
ros2_medkit's diagnostic bridge turns ERROR into a fault and OK into its
healing, so this node needs no ros2_medkit code and works the same on a real
camera driver's topic.

The fault belongs to the camera, not to this node: each status carries, as
`hardware_id`, the node that publishes the images (from the ROS graph), and
the bridge reports it with that as `source_id` (config/diagnostic_bridge.yaml).
It is then listed on that node's app (`so101_sim` here).

An image with the stamp of the previous one is the same moment sent again (the
simulation repeats its observation while it waits for a command) and is not
counted. A frozen camera sends the same pixels under new stamps.

A status goes out once the camera's state is known, then only when it changes.
It is known once two frames in a row differ (fine), or `frozen_frames`
identical frames have arrived (frozen): the first frame of a camera that is
already frozen says nothing, and must not pass the fault. Nothing is repeated:
the bridge forwards every message, and lerobot-medkit reports the same code on
the same node from the policy's side, so an OK repeated while the policy still
sees the camera frozen would pass that fault.
"""

import hashlib

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

CAMERAS = ('wrist', 'overhead')


class FrozenCheck:
    """Counts identical frames in a row."""

    def __init__(self):
        self.last = None
        self.repeats = 0
        self.changed = False  # two frames in a row that differ seen

    def update(self, data):
        digest = hashlib.blake2b(data, digest_size=16).digest()
        if self.last is not None and digest != self.last:
            self.changed = True
        self.repeats = self.repeats + 1 if digest == self.last else 0
        self.last = digest
        return self.repeats + 1  # identical frames in a row, this one included


class CameraMonitor(Node):

    def __init__(self):
        super().__init__('camera_monitor')
        self.declare_parameter('robot_ns', '/so101/so101_sim')
        self.declare_parameter('frozen_frames', 10)
        ns = self.get_parameter('robot_ns').value
        self._topics = {c: f'{ns}/camera/{c}/image_raw' for c in CAMERAS}
        self._checks = {c: FrozenCheck() for c in CAMERAS}
        self._frozen = dict.fromkeys(CAMERAS)  # None until the first frame is checked
        self._stamps = dict.fromkeys(CAMERAS)
        self._sources = {}
        self._diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        for camera in CAMERAS:
            self.create_subscription(
                Image, self._topics[camera], lambda m, c=camera: self._on_image(c, m), 10
            )

    def _source(self, camera):
        """Return the node that publishes `camera`'s images, once the graph shows exactly one."""
        if camera not in self._sources:
            nodes = {
                f"{info.node_namespace.rstrip('/')}/{info.node_name}"
                for info in self.get_publishers_info_by_topic(self._topics[camera])
            }
            # Not yet one publisher whose node the graph knows: look again next frame.
            if len(nodes) != 1 or '_UNKNOWN_' in next(iter(nodes)):
                return None
            self._sources[camera] = nodes.pop()
        return self._sources[camera]

    def _on_image(self, camera, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self._stamps[camera]:
            return  # the same moment sent again
        self._stamps[camera] = stamp
        if self._source(camera) is None:
            return  # no single publisher in the graph yet: nobody to report it on
        check = self._checks[camera]
        same = check.update(bytes(msg.data))
        frozen = same >= int(self.get_parameter('frozen_frames').value)
        if not frozen and not check.changed:
            return  # not known yet: no two frames that differ
        if frozen != self._frozen[camera]:
            first = self._frozen[camera] is None
            self._frozen[camera] = frozen
            if first and not frozen:
                pass  # the first state, fine: sent, nothing to log
            elif frozen:
                self.get_logger().warning(f'{camera} camera: the last {same} frames are identical')
            else:
                self.get_logger().info(f'{camera} camera: frames change again')
            self._publish([camera])

    def _publish(self, cameras):
        if not cameras:
            return
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        for camera in cameras:
            status = DiagnosticStatus()
            status.name = f'camera_monitor: {camera} frozen'
            status.hardware_id = self._sources[camera]
            repeats = self._checks[camera].repeats + 1 if self._checks[camera].last else 0
            if self._frozen[camera]:
                status.level = DiagnosticStatus.ERROR
                status.message = f'the last {repeats} {camera} camera frames are identical'
            else:
                status.level = DiagnosticStatus.OK
                status.message = 'frames change'
            status.values = [KeyValue(key='identical_frames', value=str(repeats))]
            array.status.append(status)
        self._diag_pub.publish(array)


def main():
    rclpy.init()
    node = CameraMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
