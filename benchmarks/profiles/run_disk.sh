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
# shellcheck disable=SC1091  # ROS/colcon setup.bash is generated at build time
# no `set -u`: colcon/ament setup.bash reference unbound vars.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash

# Disk lane: fault manager at its default settings, a topic source for captures,
# and the gateway. Only what a scenario asks for is changed:
#   BENCH_ROSBAG=1      enable rosbag recording (off by default)
#   BENCH_RETAIN=1      snapshots.retain_on_clear: a cleared fault keeps its snapshots
#   BENCH_COOLDOWN=<s>  snapshots.recapture_cooldown_sec (default 60)
mkdir -p /var/lib/ros2_medkit/rosbags
FM_ARGS=()
if [ "${BENCH_ROSBAG:-0}" = "1" ]; then
    FM_ARGS+=(-p snapshots.rosbag.enabled:=true
              -p snapshots.rosbag.storage_path:=/var/lib/ros2_medkit/rosbags)
fi
if [ "${BENCH_RETAIN:-0}" = "1" ]; then
    FM_ARGS+=(-p snapshots.retain_on_clear:=true)
fi
if [ -n "${BENCH_COOLDOWN:-}" ]; then
    # The parameter is a double: an integer literal is rejected.
    FM_ARGS+=(-p "snapshots.recapture_cooldown_sec:=${BENCH_COOLDOWN}.0")
fi

python3 -m benchmarks.scaler.topic_source --payload-bytes "${BENCH_PAYLOAD_BYTES:-1024}" &
SRC_PID=$!
ros2 run ros2_medkit_fault_manager fault_manager_node \
    --ros-args -r __node:=fault_manager "${FM_ARGS[@]}" &
FM_PID=$!
ros2 run ros2_medkit_gateway gateway_node \
    --ros-args -r __ns:=/diagnostics -r __node:=ros2_medkit_gateway \
    -p server.host:=127.0.0.1 -p server.port:=8080 &
GW_PID=$!

trap 'kill -INT "${SRC_PID}" "${FM_PID}" "${GW_PID}" 2>/dev/null || true' TERM INT
wait "${GW_PID}"
