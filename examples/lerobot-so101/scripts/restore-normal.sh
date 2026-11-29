#!/bin/bash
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

# Remove every injected fault (the inference delay from the next attempt on).
set -eu
CONTAINER="${EXAMPLE_CONTAINER:-lerobot_so101_example}"
ROS="source /opt/example_ws/install/setup.bash"
docker exec "$CONTAINER" bash -c "$ROS && \
  ros2 param set /so101/so101_sim camera_fault none && \
  ros2 param set /episode_runner inference_delay_ms 0 && \
  ros2 param set /episode_runner robot_failure_after_steps 0 && \
  ros2 param set /episode_runner inference_failure_after 0"
echo "Cameras and policy back to normal."
