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

# Loads ROS 2, ros2_medkit and the packages of the example, then runs the command.
set -e
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source /opt/medkit/setup.bash
# shellcheck source=/dev/null
source /opt/offmission/setup.bash
# Gazebo would use every network that it finds, also the cable of the camera and the network that is
# lost in the field. It gets the address in the network of the simulator.
simulator=$(getent ahostsv4 sim | awk 'NR == 1 {print $1}')
if [ -n "$simulator" ]; then
  GZ_IP=$(ip -4 -o route get "$simulator" | sed -n 's/.* src \([^ ]*\).*/\1/p')
  export GZ_IP
fi
exec "$@"
