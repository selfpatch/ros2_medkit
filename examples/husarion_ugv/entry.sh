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

# Medkit container of the Gazebo example. Starts the fault manager, the gateway with the
# Husarion plugin, the virtual UGV for the topics Gazebo does not publish, and the Husarion
# system monitor. When any of them exits, the others are stopped the way a stop does it and
# the container exits with the status of the one that ended (1 when that was 0). The exit
# status is 1 as well when the recording that was open at the stop was not kept: it did not
# end before the deadline, or storing it failed during the stop, or the fault manager died in
# it. A write error that happened before the stop does not count. The stop is judged from the fault
# manager's log once more after the fault manager has exited.
#
#   ROBOT_MODEL_NAME  panther (default) or lynx, as for the Gazebo container
#   ROBOT_NAMESPACE   namespace of the robot's topics; empty means none
#   HUSARION_SIM_USE_SIM_TIME      1 puts the virtual UGV and the system monitor on Gazebo's /clock
#                                  (compose sets it); default 0, the system clock, for a container without Gazebo
#   HUSARION_SIM_RECORD            1 (default) records an MCAP bag per confirmed fault, 0 turns it off
#   HUSARION_SIM_BAG_BEFORE        seconds recorded before the fault, default 10
#   HUSARION_SIM_BAG_AFTER         seconds recorded after the fault, 0 to 60, default 10
#                                  (the three window settings take up to 6 decimals, as 10, 8.5, .5 or .04)
#   HUSARION_SIM_BAG_MAX_PER_FAULT whole number from 0 to 999999, bags kept per fault code, default 3, 0 = unlimited
#   HUSARION_SIM_BAG_COOLDOWN      seconds before the same fault is recorded again, default 10
#   HUSARION_SIM_GATEWAY_STOP_S    whole seconds, 1 to 10, the stop waits for the gateway to exit before it kills it, default 10
#   HUSARION_SIM_CLOCK_WAIT_S      whole seconds, 1 to 3600, the start waits for Gazebo's /clock, default 180
#   HUSARION_SIM_BAG_DIR           where the bags are written, default /var/lib/husarion-sim/bags
# shellcheck disable=SC1091
set -e
# The ROS setup scripts read unset variables, so -u comes after them.
source /opt/ros/jazzy/setup.bash
source /home/medkit/ws/install/setup.bash
source /opt/husarion_ws/install/setup.bash
set -u

# A stop waits for an open recording, so the window is bounded: stop_grace_period in
# compose.yaml must outlast it.
BAG_AFTER="${HUSARION_SIM_BAG_AFTER:-10}"
GATEWAY_STOP_S="${HUSARION_SIM_GATEWAY_STOP_S:-10}"
if ! [[ $GATEWAY_STOP_S =~ ^[0-9]{1,2}$ ]] || [ "$((10#$GATEWAY_STOP_S))" -lt 1 ] || [ "$((10#$GATEWAY_STOP_S))" -gt 10 ]; then
  echo "HUSARION_SIM_GATEWAY_STOP_S must be whole seconds from 1 to 10, got '$GATEWAY_STOP_S'" >&2
  exit 2
fi
GATEWAY_STOP_S=$((10#$GATEWAY_STOP_S))
CLOCK_WAIT_S="${HUSARION_SIM_CLOCK_WAIT_S:-180}"
if ! [[ $CLOCK_WAIT_S =~ ^[0-9]{1,4}$ ]] || [ "$((10#$CLOCK_WAIT_S))" -lt 1 ] || [ "$((10#$CLOCK_WAIT_S))" -gt 3600 ]; then
  echo "HUSARION_SIM_CLOCK_WAIT_S must be whole seconds from 1 to 3600, got '$CLOCK_WAIT_S'" >&2
  exit 2
fi
CLOCK_WAIT_S=$((10#$CLOCK_WAIT_S))
# The fault manager takes a pre-fault window above 0, a post-fault window of 0 or more, and a
# cooldown of 0 or more; a value outside that it replaces silently. The sim bounds the post-fault
# window by 60 and the other two by 3600, so a value is always finite. A number has up to 6 decimals.
if [ "${HUSARION_SIM_RECORD:-1}" = 1 ]; then
  check_seconds() { # <name> <value> <condition on v> <what the range is>
    if ! [[ $2 =~ ^([0-9]+(\.[0-9]{0,6})?|\.[0-9]{1,6})$ ]] || ! awk -v v="$2" "BEGIN { exit !($3) }"; then
      echo "$1 must be a number of seconds $4 with up to 6 decimals, got '$2'" >&2
      exit 2
    fi
  }
  check_seconds HUSARION_SIM_BAG_BEFORE "${HUSARION_SIM_BAG_BEFORE:-10}" 'v > 0 && v <= 3600' 'above 0 and up to 3600'
  check_seconds HUSARION_SIM_BAG_AFTER "$BAG_AFTER" 'v <= 60' 'from 0 to 60'
  check_seconds HUSARION_SIM_BAG_COOLDOWN "${HUSARION_SIM_BAG_COOLDOWN:-10}" 'v >= 0 && v <= 3600' 'from 0 to 3600'
  # The fault manager reads a negative limit as unlimited with a warning and stops on a fraction.
  BAG_MAX="${HUSARION_SIM_BAG_MAX_PER_FAULT:-3}"
  if ! [[ $BAG_MAX =~ ^[0-9]{1,6}$ ]]; then
    echo "HUSARION_SIM_BAG_MAX_PER_FAULT must be a whole number from 0 to 999999, got '$BAG_MAX'" >&2
    exit 2
  fi
  BAG_MAX=$((10#$BAG_MAX))
fi
# A double parameter must read as a decimal number: 10 becomes 10.0, .04 stays 0.04 (6 decimals).
ros_double() { # <seconds>
  awk -v v="$1" 'BEGIN { s = sprintf("%.6f", v); sub(/0+$/, "", s); if (s ~ /\.$/) s = s "0"; print s }'
}

MODEL="${ROBOT_MODEL_NAME:-panther}"
NS="${ROBOT_NAMESPACE-$MODEL}"
NS="${NS#/}"
NS="${NS%/}"
# The robot id must be letters, digits and underscores.
RID="${NS//\//_}"
RID="${RID:-$MODEL}"

# The gateway listens on every interface of this container and serves without authentication:
# the selfpatch agent is another container and reaches it over the compose network. compose.yaml
# publishes the port on the host's 127.0.0.1 only.
cat > /tmp/gateway_params.yaml <<EOF
ros2_medkit_gateway:
  ros__parameters:
    server:
      host: "0.0.0.0"
      port: 8080
      allow_unauthenticated_remote: true
    refresh_interval_ms: 2000
    plugins: ["husarion"]
    plugins.husarion.path: "/opt/husarion/libros2_medkit_husarion_ugv.so"
    plugins.husarion.robot_id: "${RID}"
    plugins.husarion.model: "${MODEL}"
    plugins.husarion.namespace: "${NS}"
EOF

# Gazebo publishes e_stop (its battery bridge is off); the system monitor publishes
# system_status. The virtual UGV publishes the rest, the battery included, and takes fault
# patches in /tmp/ugv_ctl (inject.sh). The directory is in the container's writable layer, so a
# restart finds the files of the run before: a patch whose inject.sh died, a hold, a claim.
# The publisher creates the directory again when it starts.
rm -rf /tmp/ugv_ctl
VIRTUAL_STATE='{"publish": {"system": false, "e_stop": false}}'

# On a stop, or when a process ends, PID 1 first stops the gateway, lets an open recording
# finish (its post-fault window) while the publishers keep running, then stops the rest and the
# fault manager and waits. The exit status is the one given, or 1 when a recording that was open
# did not complete.
# Every wait below is bounded by this clock: /proc/uptime is monotonic, in seconds with 2 decimals.
now_ms() {
  local up
  read -r up _ </proc/uptime
  echo $((10#${up%.*} * 1000 + 10#${up#*.} * 10))
}
FM_LOG=/tmp/fault_manager.log
# The log and the FIFOs are in the writable layer: a start begins without those of the run before.
rm -f "$FM_LOG" /tmp/fault_manager.*.fifo
FM_PID=
TEE_PID=
GW_PID=
UGV_PID=
MON_PID=
# Each attempt the fault manager starts ("flushing buffer") ends in exactly one of these lines
# of rosbag_capture.cpp, whichever path it took:
#   Bag file completed | Bag file created   the bag was stored, with and without a post-fault window
#   Bag file discarded                      its faults cleared before it was stored
#   Failed to store rosbag metadata         the bag was removed, it had no row (also "discarded the bag")
#   Failed to store recording               storing threw
#   Failed to create bag file               opening or flushing failed ("Failed to open/write" come first)
#   no bag created                          empty buffer and no post-fault window
RECORDING_FAILED='Failed to (create bag file|store rosbag metadata|store recording)'
RECORDING_END="Bag file (completed|created|discarded)|$RECORDING_FAILED|no bag created"
# The three questions are asked of a log text, so one read of the log answers all of them.
failed_in() { # <log text>: how many attempts it shows as failed
  grep -cE "$RECORDING_FAILED" <<<"$1" || true
}
open_in() { # <log text>: true when an attempt has started and not ended
  [ "$(grep -c 'flushing buffer' <<<"$1")" -gt "$(grep -cE "$RECORDING_END" <<<"$1")" ]
}
fault_in() { # <log text>: the fault of the last attempt
  grep -o "fault '[^']*' confirmed, flushing buffer" <<<"$1" | tail -n 1 | sed "s/fault '\(.*\)' confirmed.*/\1/"
}
# Only the fault manager of this run writes the log the stop judges.
log_text() { [ -z "$FM_PID" ] || cat "$FM_LOG" 2>/dev/null || true; }
child_name() { # <pid>
  case "$1" in
    "$FM_PID") echo "fault manager" ;;
    "$GW_PID") echo "gateway" ;;
    "$UGV_PID") echo "virtual UGV" ;;
    "$MON_PID") echo "system monitor" ;;
    *) echo "process $1" ;;
  esac
}
reap() { # <pid>: waits up to 3 s for the process, then kills it
  local pid=$1 until_ms
  [ -n "$pid" ] || return 0
  until_ms=$(($(now_ms) + 3000))
  while kill -0 "$pid" 2>/dev/null && [ "$(now_ms)" -lt "$until_ms" ]; do sleep 0.1; done
  kill -KILL "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
stop_all() { # <exit status to report>
  trap - TERM INT
  local pid deadline gw_deadline open="" status=$1 fm_status=0 failed_before failed_seen snapshot final last tee_deadline incomplete=0
  # The failures so far come from one read taken before the gateway is stopped. A report sent just
  # before the stop can still start a recording, so what is open is read again once the gateway has
  # exited: the gateway sends no report after that. The fault manager can still start and finish a
  # recording for a confirmation it already got, so the log is read again after it has exited.
  snapshot=$(log_text)
  failed_before=$(failed_in "$snapshot")
  if open_in "$snapshot"; then open=$(fault_in "$snapshot"); fi
  deadline=$(awk -v n="$(now_ms)" -v a="$BAG_AFTER" 'BEGIN { printf "%d", n + a * 1000 + 11000 }')
  if [ -n "$GW_PID" ]; then
    echo "signalling the gateway; it is killed after $GATEWAY_STOP_S s" >&2
    kill "$GW_PID" 2>/dev/null || true
    gw_deadline=$(($(now_ms) + GATEWAY_STOP_S * 1000))
    while kill -0 "$GW_PID" 2>/dev/null && [ "$(now_ms)" -lt "$gw_deadline" ]; do sleep 0.1; done
    if kill -0 "$GW_PID" 2>/dev/null; then
      echo "the gateway did not exit within $GATEWAY_STOP_S s of the stop: it was killed" >&2
      kill -KILL "$GW_PID" 2>/dev/null || true
      wait "$GW_PID" 2>/dev/null || true
    fi
  fi
  final=$(log_text)
  if open_in "$final"; then open=$(fault_in "$final"); fi
  while kill -0 "$FM_PID" 2>/dev/null && open_in "$(log_text)" && [ "$(now_ms)" -lt "$deadline" ]; do sleep 0.5; done
  final=$(log_text)
  if [ -n "$open" ] && open_in "$final"; then
    incomplete=1
    echo "the recording of $(fault_in "$final") did not complete before the stop deadline" >&2
    [ "$status" != 0 ] || status=1
  fi
  final=$(log_text)
  if [ "$(failed_in "$final")" -gt "$failed_before" ]; then
    echo "the recording of $(fault_in "$final") was not kept: storing it failed during the stop" >&2
    [ "$status" != 0 ] || status=1
  fi
  failed_seen=$(failed_in "$final")
  for pid in $(jobs -p); do
    [ "$pid" = "$FM_PID" ] || [ "$pid" = "$TEE_PID" ] || kill "$pid" 2>/dev/null || true
  done
  kill "$FM_PID" 2>/dev/null || true
  wait "$FM_PID" 2>/dev/null || fm_status=$?
  # The tee ends at the fault manager's EOF, after it has written the last line to the log.
  tee_deadline=$(($(now_ms) + 5000))
  while kill -0 "$TEE_PID" 2>/dev/null && [ "$(now_ms)" -lt "$tee_deadline" ]; do sleep 0.1; done
  if kill -0 "$TEE_PID" 2>/dev/null; then
    echo "the log copy of the fault manager did not end within 5 s of its exit: it was killed" >&2
    [ "$status" != 0 ] || status=1
  fi
  for pid in $TEE_PID $GW_PID $UGV_PID $MON_PID; do reap "$pid"; done
  last=$(log_text)
  if [ "$(failed_in "$last")" -gt "$failed_seen" ]; then
    echo "the recording of $(fault_in "$last") was not kept: storing it failed as the fault manager stopped" >&2
    [ "$status" != 0 ] || status=1
  fi
  if [ "$incomplete" = 0 ] && open_in "$last"; then
    echo "the recording of $(fault_in "$last") did not complete before the fault manager exited" >&2
    [ "$status" != 0 ] || status=1
  fi
  # 130 and 143 are a stop by SIGINT and SIGTERM.
  if [ -n "$open" ] && [ "$fm_status" != 0 ] && [ "$fm_status" != 130 ] && [ "$fm_status" != 143 ]; then
    echo "the fault manager exited with status $fm_status during the recording of $open" >&2
    [ "$status" != 0 ] || status=1
  fi
  exit "$status"
}
trap 'stop_all 0' TERM INT

# The nodes run as their own binaries, so a signal sent to a PID reaches the node: `ros2 run`
# is a wrapper that does not pass SIGTERM on.
node_bin() { # <package> <executable>
  echo "$(ros2 pkg prefix "$1")/lib/$1/$2"
}

# The plugin's stale check starts with the gateway, and the virtual UGV on sim time publishes
# after Gazebo's first /clock. Nothing starts before that clock, so a slow Gazebo start
# raises no stale fault.
if [ "${HUSARION_SIM_USE_SIM_TIME:-0}" = 1 ]; then
  echo "waiting for Gazebo's /clock" >&2
  clock_deadline=$(($(now_ms) + CLOCK_WAIT_S * 1000))
  while :; do
    clock_left=$((clock_deadline - $(now_ms)))
    if [ "$clock_left" -le 0 ]; then
      echo "Gazebo published no /clock within $CLOCK_WAIT_S s; see docker compose logs gazebo" >&2
      exit 1
    fi
    [ "$clock_left" -le 10000 ] || clock_left=10000
    ! timeout -k 2 "$((clock_left / 1000)).$(printf '%03d' $((clock_left % 1000)))" ros2 topic echo --once /clock >/dev/null 2>&1 || break
  done
fi

# Faults and the recording index are in sqlite next to the bags, in the volume that
# survives a restart.
FM_ARGS=(-p storage_type:=sqlite -p database_path:=/var/lib/husarion-sim/faults.db -p healing_enabled:=true)
if [ "${HUSARION_SIM_RECORD:-1}" = 1 ]; then
  # The plugin's components are not ROS nodes, so entity mode finds no node for a
  # fault and writes every topic of the buffer (sensor topics excluded): the
  # Husarion topics and the robot's motion.
  FM_ARGS+=(
    -p snapshots.rosbag.enabled:=true
    -p snapshots.rosbag.format:=mcap
    -p snapshots.rosbag.storage_path:="${HUSARION_SIM_BAG_DIR:-/var/lib/husarion-sim/bags}"
    -p snapshots.rosbag.duration_sec:="$(ros_double "${HUSARION_SIM_BAG_BEFORE:-10}")"
    -p snapshots.rosbag.duration_after_sec:="$(ros_double "$BAG_AFTER")"
    -p snapshots.rosbag.max_bags_per_fault:="$BAG_MAX"
    -p snapshots.recapture_cooldown_sec:="$(ros_double "${HUSARION_SIM_BAG_COOLDOWN:-10}")"
  )
fi
# The fault manager writes to a FIFO and tee copies it to the log and to stdout, so that PID 1 can
# wait for the tee to reach EOF before it reads the log.
FM_FIFO=$(mktemp -u /tmp/fault_manager.XXXXXX.fifo)
mkfifo "$FM_FIFO"
tee "$FM_LOG" <"$FM_FIFO" &
TEE_PID=$!
"$(node_bin ros2_medkit_fault_manager fault_manager_node)" --ros-args "${FM_ARGS[@]}" >"$FM_FIFO" 2>&1 &
FM_PID=$!
"$(node_bin ros2_medkit_gateway gateway_node)" --ros-args --params-file /tmp/gateway_params.yaml &
GW_PID=$!
# The nodes that stamp topics follow Gazebo's clock. The gateway and the fault manager stay on
# the system clock: fault times, recording windows and HTTP times are wall times, and the
# plugin's stale check is on the steady clock.
UGV_ARGS=()
MONITOR_ARGS=()
if [ "${HUSARION_SIM_USE_SIM_TIME:-0}" = 1 ]; then
  UGV_ARGS+=(--use-sim-time)
  SM_CONFIG=$(ros2 pkg prefix husarion_ugv_diagnostics)/share/husarion_ugv_diagnostics/config/system_monitor.yaml
  { cat "$SM_CONFIG"; printf '/**:\n  ros__parameters:\n    use_sim_time: true\n'; } > /tmp/system_monitor.yaml
  MONITOR_ARGS+=(system_monitor_config_path:=/tmp/system_monitor.yaml)
fi
python3 /opt/husarion/virtual_ugv.py --model "$MODEL" --namespace "$NS" --state "$VIRTUAL_STATE" "${UGV_ARGS[@]}" &
UGV_PID=$!
# ros2 launch refuses an empty "namespace:=", and the default is no namespace.
ros2 launch husarion_ugv_diagnostics system_monitor.launch.py ${NS:+namespace:="$NS"} "${MONITOR_ARGS[@]}" &
MON_PID=$!

set +e
ENDED=
wait -n -p ENDED
status=$?
echo "the $(child_name "$ENDED") exited with status $status" >&2
[ "$status" != 0 ] || status=1
stop_all "$status"
