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
# shellcheck disable=SC2054  # "definite,indirect" is a single valgrind argument
# no `set -u`: colcon/ament setup.bash reference unbound vars (COLCON_TRACE) and
# empty-array expansion is fragile under nounset. We use `${var:-}` defaults instead.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
python3 -m benchmarks.scaler.synthetic_graph &
GRAPH_PID=$!
trap 'kill -INT "$GRAPH_PID" 2>/dev/null || true' TERM INT
# The fault manager runs next to the gateway at its default settings (SQLite
# store), so the sampled runtime is both processes. TOOL runs profile the gateway
# alone and skip it.
if [ "${BENCH_FAULT_MANAGER:-1}" = "1" ] && [ "${TOOL:-none}" = "none" ]; then
  mkdir -p /var/lib/ros2_medkit
  # BENCH_ROSBAG=1 turns MCAP recording on at the fault manager's other defaults.
  FM_ARGS=()
  if [ "${BENCH_ROSBAG:-0}" = "1" ]; then
    mkdir -p /var/lib/ros2_medkit/rosbags
    FM_ARGS=(-p snapshots.enabled:=true -p snapshots.rosbag.enabled:=true \
      -p snapshots.rosbag.storage_path:=/var/lib/ros2_medkit/rosbags)
  fi
  ros2 run ros2_medkit_fault_manager fault_manager_node \
    --ros-args -r __node:=fault_manager "${FM_ARGS[@]}" &
fi
PARAMS_ARG=()
if [ -n "${BENCH_PARAMS_FILE:-}" ]; then PARAMS_ARG=(--params-file "${BENCH_PARAMS_FILE}"); fi
# Extra gateway plugins and gateway parameters (footprint --plugin / --gateway-param).
if [ -n "${BENCH_PLUGINS_JSON:-}" ] || [ -n "${BENCH_GATEWAY_PARAMS_JSON:-}" ]; then
  python3 -m benchmarks.scaler.extra_params > /tmp/extra_params.yaml
  PARAMS_ARG+=(--params-file /tmp/extra_params.yaml)
fi
# One extra process in the same container (footprint --extra-cmd), e.g. a publisher.
if [ -n "${BENCH_EXTRA_CMD:-}" ]; then
  bash -c "${BENCH_EXTRA_CMD}" &
  echo $! > /tmp/extra_cmd.pid
fi
# The gateway holds one HTTP worker per SSE stream (the load generator opens
# BENCH_SSE_CLIENTS of them): raise the stream limit and keep the pool above
# streams + data_provider.cold_wait_cap (4).
SSE_ARGS=()
if [ -n "${BENCH_SSE_CLIENTS:-}" ]; then
  SSE_ARGS=(-p "sse.max_clients:=${BENCH_SSE_CLIENTS}" \
    -p "server.http_thread_pool_size:=$((BENCH_SSE_CLIENTS + 4))")
fi
# The harness reaches the gateway from inside the container. Loopback is enough, and a
# gateway without authentication refuses any other address.
GW_ARGS=(--ros-args -r __ns:=/diagnostics -r __node:=ros2_medkit_gateway \
  -p server.host:=127.0.0.1 -p server.port:=8080 "${SSE_ARGS[@]}" "${PARAMS_ARG[@]}")
case "${TOOL:-none}" in
  heaptrack)
    # heaptrack follows forked children, so wrapping `ros2 run` (a python
    # launcher that forks the node) still profiles the gateway.
    exec heaptrack -o /tmp/heaptrack.gateway \
      ros2 run ros2_medkit_gateway gateway_node "${GW_ARGS[@]}" ;;
  valgrind)
    # valgrind does NOT trace forked children by default, so wrapping `ros2 run`
    # would profile only the python launcher while the real gateway_node runs as
    # an untraced child (no LEAK SUMMARY for the gateway). Run valgrind DIRECTLY
    # on the gateway executable; resolve its path via `ros2 pkg prefix` so the
    # install layout is not hardcoded.
    GW_EXE="$(ros2 pkg prefix ros2_medkit_gateway)/lib/ros2_medkit_gateway/gateway_node"
    exec valgrind --leak-check=full --show-leak-kinds=definite,indirect \
      --suppressions=/ws/benchmarks/profiles/fastdds.supp \
      "$GW_EXE" "${GW_ARGS[@]}" ;;
  *)
    exec ros2 run ros2_medkit_gateway gateway_node "${GW_ARGS[@]}" ;;
esac
