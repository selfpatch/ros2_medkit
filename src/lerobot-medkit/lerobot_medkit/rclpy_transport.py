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

"""ROS 2 backend. Plain rclpy, so any rmw works (DDS, Zenoh, ...).

The setup is described on `setup_topic` (`std_msgs/String`, JSON, reliable,
transient local), so a gateway that starts later still gets it.
"""

import json
import threading

from lerobot_medkit.transport import Transport


class RclpyTransport(Transport):
    """Sends through `node`, or through a node of its own named `node_name`.

    Without `node`, the transport makes an rclpy context of its own (without
    signal handlers: SIGINT and SIGTERM keep their Python behaviour, so
    `lerobot-rollout` still stops on them), a node in it, and a thread that
    spins it; `close()` ends all three. Nothing outside is touched: an
    `rclpy.init()` before or after, in the same process, and other
    transports, keep working. With `node`, the caller owns its context and
    spins it.
    """

    def __init__(
        self, node=None, node_name='_lerobot_medkit', setup_topic='/lerobot_medkit/setup'
    ):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self._String = String
        self._context = None
        self._executor = None
        self._thread = None
        self._own = node is None
        if self._own:
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.signals import SignalHandlerOptions

            self._context = rclpy.Context()
            rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
            try:
                node = rclpy.create_node(node_name, namespace='/', context=self._context)
            except BaseException:
                self._context.try_shutdown()
                raise
        self._node = node
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._setup_pub = node.create_publisher(String, setup_topic, qos)
        if self._own:
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(node)
            self._thread = threading.Thread(target=self._spin, name=node_name, daemon=True)
            self._thread.start()

    @property
    def node(self):
        return self._node

    def describe(self, setup):
        described = dict(setup, node=self._node.get_fully_qualified_name())
        self._setup_pub.publish(self._String(data=json.dumps(described, sort_keys=True)))

    def close(self):
        if not self._own:
            self._node.destroy_publisher(self._setup_pub)
            return
        self._executor.shutdown(timeout_sec=1.0)
        self._node.destroy_node()
        self._context.try_shutdown()
        self._thread.join(timeout=2.0)

    def _spin(self):
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass
