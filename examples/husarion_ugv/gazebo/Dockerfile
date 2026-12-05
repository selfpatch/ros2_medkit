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

# Husarion's Gazebo image without the bridge of the battery state: the virtual UGV in the Medkit
# container publishes battery/battery_status, so exactly one node publishes it. simulation.launch.py
# reads the bridge entries from robot_bridge.yaml of husarion_ugv_gazebo and takes no argument for
# another file; the file is a link into the source tree of the image, so the entry is cut there.
FROM husarion/husarion-ugv-gazebo:jazzy-2.3.2-20260622
RUN f=/ros2_ws/src/husarion_ugv_ros/husarion_ugv_gazebo/config/robot_bridge.yaml \
 && sed -i '/battery_status/,/direction: GZ_TO_ROS/d' "$f" \
 && ! grep -q battery "$f" \
 && grep -q cmd_vel "$f"
