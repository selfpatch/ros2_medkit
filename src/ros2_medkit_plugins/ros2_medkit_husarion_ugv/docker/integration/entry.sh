#!/usr/bin/env bash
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

# Container entry: waits for the go file, then starts the fault manager (unless
# NO_FM=1) and the gateway as children and keeps the container alive, so a test
# can stop and start either of them. The test copies the parameter file in,
# starts publishers with docker exec, and creates the go file.
# shellcheck disable=SC1090,SC1091
source /opt/ros/"$ROS_DISTRO_NAME"/setup.bash
source /home/medkit/ws/install/setup.bash
while [ ! -e /tmp/go ]; do sleep 0.1; done
# RELAY=1: the fault manager serves the report service under another name and
# a counting relay serves the usual one.
if [ "${RELAY:-0}" = 1 ]; then
  python3 /opt/husarion/report_relay.py --out /tmp/relay.json --forward-delay-s "${RELAY_DELAY_S:-0}" \
    --plugin-counts-url "${RELAY_COUNTS_URL:-}" &
fi
if [ "${NO_FM:-0}" != 1 ]; then
  [ "${RELAY:-0}" = 1 ] && FM_ARGS="$FM_ARGS -r /fault_manager/report_fault:=/fault_manager_real/report_fault"
  # shellcheck disable=SC2086
  ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args $FM_ARGS &
fi
ros2 run ros2_medkit_gateway gateway_node --ros-args --params-file /tmp/gateway_params.yaml &
exec sleep infinity
