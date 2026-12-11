# Copyright 2026 bburda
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

"""A node whose ``set_parameters`` service drops the response to its first request.

The request is applied, so a retry of the same ``set`` is idempotent. Run with
``python3 -m ros2_medkit_test_utils.lossy_param_node``.
"""

import rclpy
from rclpy.node import Node

NODE_NAME = 'lossy_param_node'
PARAM_NAME = 'value'


def main():
    rclpy.init()
    node = Node(NODE_NAME)
    node.declare_parameter(PARAM_NAME, 'initial')
    service = next(s for s in node.services if s.srv_name.endswith('/set_parameters'))
    send_response = service.send_response
    dropped = []

    def send_response_after_first(response, header):
        if not dropped:
            dropped.append(header)
            return
        send_response(response, header)

    service.send_response = send_response_after_first
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
