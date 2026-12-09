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

# End-to-end test of the Gazebo example: Gazebo, Medkit with the Husarion plugin and the
# selfpatch agent. Docker must be local: the test reads the gateway on 127.0.0.1. Linux only
# (GNU date, bash 4, timeout). Needs curl and jq.
#
#   examples/husarion_ugv/run_e2e.sh
#   ROBOT_MODEL_NAME=lynx examples/husarion_ugv/run_e2e.sh
#   ROBOT_NAMESPACE= examples/husarion_ugv/run_e2e.sh       # topics without a namespace
#
# The example runs as its own compose project (husarion-sim-e2e, gateway on
# 127.0.0.1:18080), so a running husarion-sim and its agent are not touched. KEEP=1 leaves
# what the run started.
# The fault manager records a bag per confirmed fault; the test shortens the window
# (HUSARION_SIM_BAG_BEFORE, HUSARION_SIM_BAG_AFTER, HUSARION_SIM_BAG_COOLDOWN).
# E2E_SKIP=main,inject,battery,extra,state leaves out the main stage, the stage of the refused and
# withdrawn patches, the battery fault stage, the recording settings stage and the recording state
# stage; the quick start, the start and the agent stage always run.
# The run ends with a line that says "0 failed".
# The variables set for the checks are read inside eval strings.
# shellcheck disable=SC2034
set -eEuo pipefail

SIM_DIR=$(cd "$(dirname "$0")" && pwd)
MODEL=${ROBOT_MODEL_NAME:-panther}
NS=${ROBOT_NAMESPACE-$MODEL}
NS=${NS#/}
NS=${NS%/}
RID=${NS//\//_}
RID=${RID:-$MODEL}
export ROBOT_MODEL_NAME=$MODEL ROBOT_NAMESPACE=$NS
export HUSARION_SIM_PORT=${HUSARION_SIM_PORT:-18080}
export HUSARION_SIM_BAG_BEFORE=${HUSARION_SIM_BAG_BEFORE:-5}
export HUSARION_SIM_BAG_AFTER=${HUSARION_SIM_BAG_AFTER:-8}
export HUSARION_SIM_BAG_COOLDOWN=${HUSARION_SIM_BAG_COOLDOWN:-2}
export HUSARION_SIM_BAG_MAX_PER_FAULT=${HUSARION_SIM_BAG_MAX_PER_FAULT:-3}
export HUSARION_SIM_SUBNET=${HUSARION_SIM_SUBNET:-172.16.233.0/24}
PORT=$HUSARION_SIM_PORT
PROJECT=husarion-sim-e2e
TOPIC=${NS:+/$NS}
case "$MODEL" in
  panther) DRIVERS="front rear"; DRV=front ;;
  lynx) DRIVERS=default; DRV=default ;;
  *) echo "ROBOT_MODEL_NAME must be panther or lynx" >&2; exit 2 ;;
esac
DRV_CODE=${DRV^^}_DRIVER
DRV_ID=${RID}_${DRV}_driver
SIM=(docker compose -p "$PROJECT" -f "$SIM_DIR/compose.yaml")
PASSED=0

log() { echo "[e2e] $*"; }
skipped() { case ",${E2E_SKIP:-}," in *",$1,"*) return 0 ;; esac; return 1; }
ok() { PASSED=$((PASSED + 1)); echo "  ok: $*"; }
die() {
  trap - ERR
  echo "  FAILED: $*" >&2
  echo "--- medkit log" >&2
  "${SIM[@]}" logs --tail 60 medkit >&2 || true
  echo "--- gazebo log" >&2
  "${SIM[@]}" logs --tail 30 gazebo >&2 || true
  echo "[e2e] $PASSED passed, 1 failed"
  exit 1
}
trap 'die "a command failed at line $LINENO"' ERR
# wait_for <description> <timeout s> <command>: polls the command until it succeeds.
wait_for() {
  local deadline=$((SECONDS + $2))
  until eval "$3" >/dev/null 2>&1; do
    [ "$SECONDS" -lt "$deadline" ] || die "$1 (timed out after $2 s)"
    sleep 0.5
  done
  ok "$1"
}
check() {
  if eval "$2" >/dev/null 2>&1; then ok "$1"; else die "$1"; fi
}

cleanup() {
  [ -z "${SEEDED_ENV:-}" ] || rm -f "$SEEDED_ENV"
  [ -z "${LYNX_ENV:-}" ] || rm -f "$LYNX_ENV"
  [ -z "${CLOCK_OVERRIDE:-}" ] || rm -f "$CLOCK_OVERRIDE"
  [ "${KEEP:-0}" = 1 ] && return
  "${SIM[@]}" down -v --remove-orphans >/dev/null 2>&1 || true
  docker rm -f "$PROJECT-fake-never" "$PROJECT-fake-die" "$PROJECT-fake-failstore" "$PROJECT-fake-latefail" "$PROJECT-fake-swap" "$PROJECT-fake-termfail" "$PROJECT-fake-termopen" "$PROJECT-fake-failopen" "$PROJECT-fake-complete" "$PROJECT-fake-discard" \
    "$PROJECT-fake-never-gw" "$PROJECT-fake-complete-gw" "$PROJECT-fake-complete-gw-s0" "$PROJECT-clockwait" >/dev/null 2>&1 || true
}
trap cleanup EXIT

# --- Medkit helpers --------------------------------------------------------
gw() { curl -fsS "http://127.0.0.1:$PORT/api/v1/$1"; }
code_of() { curl -s -o /dev/null -w '%{http_code}' "http://127.0.0.1:$PORT/api/v1/$1"; }
data_value() { gw "components/$1/data/$2" | jq -c '.data'; }
# Prints the fault, or nothing when the list has none. Fails when the request fails or the body has no items array.
fault_item() { # <component> <code>
  local body
  body=$(gw "components/$1/faults?status=all") || return 1
  jq -e '.items | type == "array"' <<<"$body" >/dev/null || return 1
  jq -c --arg c "$2" '[.items[] | select(.fault_code == $c)][0] // empty' <<<"$body"
}
fault_status() { # prints absent when the list has no such fault, unreachable when the request failed
  local item
  item=$(fault_item "$1" "$2") || { echo unreachable; return 1; }
  [ -n "$item" ] || { echo absent; return 0; }
  jq -r '.status' <<<"$item"
}
# True only when the list was read and has no such fault.
fault_absent() {
  local item
  item=$(fault_item "$1" "$2") || return 1
  [ -z "$item" ]
}
# True when the list was read and the fault is not in that status (or not listed).
fault_not() { # <component> <code> <status>
  local item
  item=$(fault_item "$1" "$2") || return 1
  [ "$(jq -r '.status // empty' <<<"$item")" != "$3" ]
}
# True when the injector (inject.sh, or INJECTOR) exits with the status and its message has the text.
inject_fails() { # <status> <patch> <text>
  local out rc=0
  out=$(${INJECTOR:-inject} "$2" 2>&1) || rc=$?
  [ "$rc" = "$1" ] && grep -q "$3" <<<"$out"
}
inject_refused() { inject_fails 1 "$@"; }
# True when the recording list was read and is empty.
bags_none() {
  local ids
  ids=$(bag_ids "$1") || return 1
  [ -z "$ids" ]
}
# True when the log of a stand-in run was read and does not have the text.
fake_log_lacks() {
  grep -q 'stand-in fault manager ready' <<<"$FAKE_LOG" && ! grep -q "$1" <<<"$FAKE_LOG"
}
passed_count() { data_value "$RID" fault_report_counts | jq -r --arg c "$1" '.[$c].passed // 0'; }
# Publishers of the battery state on the graph, seen from the Medkit container.
battery_publishers() {
  "${SIM[@]}" exec -T medkit bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic info $TOPIC/battery/battery_status" \
    | sed -n 's/^Publisher count: //p'
}
# The path of the operation of a node whose name ends with $1, found over all apps.
op_path() {
  local app op
  for app in $(gw apps | jq -r '.items[].id'); do
    op=$(gw "apps/$app/operations" | jq -r --arg s "$1" '[.items[] | select(.name | endswith($s)) | .id][0] // empty') || op=""
    if [ -n "$op" ]; then echo "apps/$app/operations/$op"; return 0; fi
  done
  return 1
}
run_op() { curl -fsS -X POST -H 'Content-Type: application/json' -d '{}' "http://127.0.0.1:$PORT/api/v1/$1/executions"; }
# Recordings of the faulting component, and the contents of one bag read in the Medkit container.
bag_ids() { gw "components/$1/bulk-data/rosbags" | jq -r '.items[].id'; }
bag_info() { "${SIM[@]}" exec -T medkit bash -c "source /opt/ros/jazzy/setup.bash && ros2 bag info /var/lib/husarion-sim/bags/$1"; }
bag_count() { bag_info "$1" | sed -n "s#.*Topic: $2 | .*Count: \([0-9]*\) |.*#\1#p" | head -1; }
bag_epoch() { bag_info "$1" | sed -n "s/^$2: .*(\([0-9.]*\))\$/\1/p"; }
# Epoch seconds of the last message of a topic in a bag.
bag_last_epoch() { # <bag> <topic>
  "${SIM[@]}" exec -T medkit bash -c "source /opt/ros/jazzy/setup.bash && python3 - /var/lib/husarion-sim/bags/$1 $2" <<'PY'
import sys
import rosbag2_py

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1]), rosbag2_py.ConverterOptions("", ""))
last = 0
while reader.has_next():
    topic, _, stamp = reader.read_next()
    if topic == sys.argv[2]:
        last = stamp
print(last / 1e9)
PY
}
# The first bytes of a download are the MCAP magic.
is_mcap() { [ "$(curl -s "http://127.0.0.1:$PORT/api/v1/components/$1/bulk-data/rosbags/$2" | head -c 5 | tail -c 4)" = MCAP ]; }
bag_served() { # <component> <bag id>: listed, downloads with 200, and is MCAP
  bag_ids "$1" | grep -qx "$2" \
    && [ "$(curl -s -o /dev/null -w '%{http_code}' "http://127.0.0.1:$PORT/api/v1/components/$1/bulk-data/rosbags/$2")" = 200 ] \
    && is_mcap "$1" "$2"
}
medkit_back() { # the gateway answers again and the plugin's components are there
  wait_for "the gateway answers again" 120 "gw health"
  wait_for "the platform component $RID exists again" 60 "[ \"\$(code_of components/$RID)\" = 200 ]"
  wait_for "the driver component $DRV_ID exists again" 60 "[ \"\$(code_of components/$DRV_ID)\" = 200 ]"
  wait_for "the plugin receives driver states again" 60 "[ \"\$(data_value $RID driver_state_messages)\" -gt 0 ]"
}
# Seconds to wait for the recording of the current post-fault window: the window and a margin.
bag_wait() { awk -v a="$HUSARION_SIM_BAG_AFTER" 'BEGIN { printf "%d", a + 60 }'; }
KNOWN=""
new_bag() { bag_ids "$DRV_ID" | grep -vxF "$KNOWN" | head -1; }
# Seconds since the medkit container started.
medkit_uptime() {
  local started
  started=$(docker inspect -f '{{.State.StartedAt}}' "$("${SIM[@]}" ps -q medkit)")
  echo $(($(date +%s) - $(date -d "$started" +%s)))
}
# Runs entry.sh in a container whose fault manager is in a recording at the stop (fake-fm).
# Sets FAKE_RC and FAKE_LOG.
# Waits until the wall clock is <phase> ms into a second, within 30 ms. A shell's SECONDS changes at
# whole seconds of the wall clock, so a stop at a late phase ends a wait that counts SECONDS before
# its time.
stop_at_phase() { # <phase in ms, 100 to 850>
  local ph end=$((SECONDS + 5))
  while :; do
    ph=$((10#$(date +%N) / 1000000))
    [ "$ph" -lt $(($1 - 30)) ] || [ "$ph" -ge $(($1 + 30)) ] || return 0
    [ "$SECONDS" -lt "$end" ] || die "the stop could not be put at phase $1 ms"
  done
}
fake_stop() { # <never|complete|die|failstore|latefail|swap|termfail|termopen|discard|failopen> [seconds after which the stand-in gateway exits] [its exit status, default 5]
  local name="$PROJECT-fake-$1${2:+-gw}${3:+-s$3}"
  docker rm -f "$name" >/dev/null 2>&1 || true
  docker create --name "$name" --entrypoint bash -e ROS_DOMAIN_ID=79 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e HUSARION_SIM_BAG_AFTER=1 -e HUSARION_SIM_GATEWAY_STOP_S="${GW_STOP_S:-10}" -e FAKE_GW_IGNORE_TERM="${FAKE_GW_IGNORE_TERM:-}" -e FAKE_SLOW_TEE="${FAKE_SLOW_TEE:-}" -e FAKE_TEE_HANG="${FAKE_TEE_HANG:-}" -e FAKE_GW_END_S="${FAKE_GW_END_S:-}" -e FAKE_TEE_DELAY_S="${FAKE_TEE_DELAY_S:-}" -e FAKE_FM_MODE="$1" -e FAKE_GW_EXIT_AFTER="${2:-}" -e FAKE_GW_EXIT_STATUS="${3:-5}" -e ROBOT_MODEL_NAME="$MODEL" -e ROBOT_NAMESPACE="$NS" \
    ros2-medkit-husarion-ugv-example:local -c 'source /tmp/fake/ros2.sh; export -f ros2; exec /opt/husarion/entry.sh' >/dev/null
  docker cp "$SIM_DIR/fake-fm" "$name:/tmp/fake"
  docker start "$name" >/dev/null
  wait_for "the stand-in fault manager is up ($1)" 60 "docker logs $name 2>&1 | grep -q 'stand-in fault manager ready'"
  if [ -n "${2:-}" ]; then
    wait_for "the container ends by itself after the stand-in gateway exited" 60 "[ \"\$(docker inspect -f '{{.State.Status}}' $name)\" = exited ]"
  else
    if [ -n "${FAKE_STOP_PHASE_MS:-}" ]; then
      stop_at_phase "$FAKE_STOP_PHASE_MS"
    fi
    FAKE_STOP_START=$(date +%s%N)
    docker stop -t 60 "$name" >/dev/null
    FAKE_STOP_MS=$((($(date +%s%N) - FAKE_STOP_START) / 1000000))
  fi
  FAKE_RC=$(docker inspect -f '{{.State.ExitCode}}' "$name")
  FAKE_LOG=$(docker logs ${FAKE_TS:+--timestamps} "$name" 2>&1)
  docker rm -f "$name" >/dev/null
}
inject() { COMPOSE_PROJECT_NAME=$PROJECT "$SIM_DIR/inject.sh" "$1"; }
# inject.sh as a caller with no ROBOT_MODEL_NAME in the environment runs it.
inject_unset() { env -u ROBOT_MODEL_NAME COMPOSE_PROJECT_NAME=$PROJECT "$SIM_DIR/inject.sh" "$1"; }
# holds <description> <driver states> <command>: the command is true at every poll until
# the plugin received that many more driver states (20 Hz from the virtual UGV).
holds() {
  local target deadline
  target=$(($(data_value "$RID" driver_state_messages) + $2))
  deadline=$((SECONDS + 60))
  while [ "$(data_value "$RID" driver_state_messages)" -lt "$target" ]; do
    eval "$3" >/dev/null 2>&1 || die "$1"
    [ "$SECONDS" -lt "$deadline" ] || die "$1 (the driver states stopped)"
    sleep 0.25
  done
  ok "$1"
}
# ros2 in the Gazebo container: prints the first value of one field of a topic.
echo_field() { # <topic> <field>
  "${SIM[@]}" exec -T gazebo bash -c \
    "source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash && \
     timeout -k 2 20 ros2 topic echo --once --field $2 $1" | head -1
}
sim_sec() { echo_field /clock clock.sec; }
# Ground-truth position in the plane as [x, y].
ground_xy() {
  "${SIM[@]}" exec -T gazebo bash -c \
    "source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash && \
     timeout -k 2 20 ros2 topic echo --once --field pose.pose.position $TOPIC/odometry/ground_truth" \
    | sed -n 's/^\([xy]\): *//p' | head -2 | jq -sc '.'
}
moved() { jq -ne --argjson a "$1" --argjson b "$2" '(($b[0] - $a[0]) * ($b[0] - $a[0]) + ($b[1] - $a[1]) * ($b[1] - $a[1])) | sqrt'; }
less_than() { jq -ne --argjson v "$1" --argjson l "$2" '$v < $l'; }
drive() { # a drive command at 0.5 m/s until stop_drive; returns once it is on the topic
  "${SIM[@]}" exec -d -T gazebo bash -c \
    "source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash && \
     exec ros2 topic pub -r 10 $TOPIC/cmd_vel geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.5}}}'"
  wait_for "the drive command is on $TOPIC/cmd_vel" 60 "[ \"\$(echo_field $TOPIC/cmd_vel twist.linear.x)\" = 0.5 ]"
}
stop_drive() {
  # The bracket keeps the pattern from matching this command's own line.
  "${SIM[@]}" exec -T gazebo pkill -f '[t]opic pub -r 10' || true
}
# Waits until the simulation's clock advanced $1 seconds: the sim ran, whatever its real-time factor.
wait_sim_seconds() {
  local start target
  start=$(sim_sec)
  target=$((start + $1))
  wait_for "the simulation ran $1 s of sim time" 120 "[ \"\$(sim_sec)\" -ge $target ]"
}

# --- recording settings: fractional and the longest window, the cooldown, the cap per fault.
DEFAULT_BEFORE=$HUSARION_SIM_BAG_BEFORE
DEFAULT_AFTER=$HUSARION_SIM_BAG_AFTER
DEFAULT_COOLDOWN=$HUSARION_SIM_BAG_COOLDOWN
DEFAULT_MAX=$HUSARION_SIM_BAG_MAX_PER_FAULT
settings_up() { # <post-fault window s> <cooldown s> [recordings kept per fault, default as the run's]
  export HUSARION_SIM_BAG_AFTER=$1 HUSARION_SIM_BAG_COOLDOWN=$2 HUSARION_SIM_BAG_MAX_PER_FAULT=${3:-$DEFAULT_MAX}
  "${SIM[@]}" up -d --force-recreate --no-deps medkit >/dev/null 2>&1 || die "medkit did not start with a window of $1 s and a cooldown of $2 s"
  medkit_back
}
raise() { inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}"; }
heal() {
  inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": false}}}}"
  wait_for "${DRV_CODE}_OVERHEAT heals" 60 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = HEALED ]"
}
confirmed() { wait_for "${DRV_CODE}_OVERHEAT is confirmed${1:+ ($1)}" 30 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = CONFIRMED ]"; }

# ===========================================================================
log "simulation: $MODEL, namespace '${NS}', robot id $RID, project $PROJECT"
"${SIM[@]}" down -v --remove-orphans >/dev/null 2>&1 || true
check "the gazebo service is pinned to linux/amd64 (its image has no other platform)" \
  "\"\${SIM[@]}\" config | grep -q 'platform: linux/amd64'"
# The quick start of the README, as written, from a cold start: the first code block of the
# README runs in the repository root; only the gateway's port is the one of this project.
if [ "$MODEL" = panther ] && [ "$NS" = panther ]; then
  # shellcheck disable=SC2016
  QUICK=$(sed -n '/^```bash$/{:a;n;/^```$/q;p;ba}' "$SIM_DIR/README.md" | sed "s/localhost:8080/localhost:$PORT/")
  check "the README has a quick start" "[ -n \"\$QUICK\" ]"
  rc=0
  QUICK_OUT=$(cd "$SIM_DIR/../.." && COMPOSE_PROJECT_NAME=$PROJECT timeout 900 bash -eu -c "$QUICK") || rc=$?
  check "the quick start of the README runs to its end" "[ \"$rc\" = 0 ]"
  # The output of the block holds the build log of compose too; the answer is the JSON object.
  QUICK_JSON=$(sed -n '/^{$/,/^}$/p' <<<"$QUICK_OUT")
  check "its request answers a list of faults as JSON" "jq -e '.items | type == \"array\"' <<<\"\$QUICK_JSON\""
  # The battery walk-through of the README, as written, on the stack started again after the quick
  # start's own down.
  "${SIM[@]}" up -d >/dev/null 2>&1 || die "the stack did not start for the walk-through"
  wait_for "the battery of the robot is served" 240 "gw components/${RID}_battery/data/power_supply_health"
  # shellcheck disable=SC2016
  WALK=$(sed -n '/^## Battery fault$/,/^## /p' "$SIM_DIR/README.md" | sed -n '/^```bash$/{:a;n;/^```$/q;p;ba}' | sed "s/localhost:8080/localhost:$PORT/")
  check "the README has a battery walk-through" "[ -n \"\$WALK\" ]"
  rc=0
  WALK_OUT=$(cd "$SIM_DIR/../.." && COMPOSE_PROJECT_NAME=$PROJECT timeout 600 bash -eu -c "$WALK") || rc=$?
  check "the battery walk-through of the README runs to its end" "[ \"$rc\" = 0 ]"
  check "its last list of faults is empty after the acknowledgement" "[ \"\$(tail -n 1 <<<\"\$WALK_OUT\")\" = 0 ]"
  check "and the acknowledged fault is CLEARED" "[ \"\$(fault_status ${RID}_battery BATTERY_OVERHEAT)\" = CLEARED ]"
  check "and it left the e-stop off" "[ \"\$(data_value $RID e_stop)\" = false ]"
  "${SIM[@]}" down -v --remove-orphans >/dev/null 2>&1 || true
else
  log "the quick start of the README is for the default Panther: skipped for $MODEL, namespace '$NS'"
fi
"${SIM[@]}" build medkit >/dev/null 2>&1 || die "the Medkit image did not build"

# A stop while a recording is open exits nonzero when the recording did not complete.
fake_stop never
check "a stop with a recording that never completes exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log names the fault" "grep -q FAKE_FAULT <<<\"\$FAKE_LOG\""
# The stand-in logs the end of the recording once the stop began, then exits 3: only the
# fault manager's own exit status can fail the stop.
fake_stop die
check "a stop with a fault manager that dies in a recording exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log says the fault manager exited with its status during the recording" \
  "grep -q 'the fault manager exited with status 3 during the recording of FAKE_FAULT' <<<\"\$FAKE_LOG\""
check "and not that the recording did not complete" "fake_log_lacks 'did not complete'"
fake_stop failstore
check "a stop whose recording fails to store during the stop exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log says the recording was not kept" "grep -q 'the recording of FAKE_FAULT was not kept' <<<\"\$FAKE_LOG\""
# A recording that starts after the gateway got the stop, and fails to store, is not kept either.
fake_stop latefail
check "a stop with a recording that starts at the stop and fails to store exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log says that recording was not kept" "grep -q 'the recording of LATE_FAULT was not kept' <<<\"\$FAKE_LOG\""
# The recording that is open when the gateway has exited is the one that is named.
fake_stop swap
check "a stop in which one recording ends and another starts and stays open exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log names the recording that is open then" "grep -q 'the recording of FAULT_B did not complete' <<<\"\$FAKE_LOG\""
check "and does not name the one that ended" "fake_log_lacks 'the recording of FAULT_A'"
# A gateway that ignores the stop is killed at the setting, and the log is read after that.
GW_STOP_S=1 FAKE_GW_IGNORE_TERM=1 fake_stop complete
check "a stop with a gateway that ignores it exits 0 after the recording completed" "[ \"\$FAKE_RC\" = 0 ]"
check "and the log says the gateway was killed" "grep -q 'the gateway did not exit within 1 s of the stop: it was killed' <<<\"\$FAKE_LOG\""
check "and the gateway logged nothing after that" "! sed -n '/it was killed/,\$p' <<<\"\$FAKE_LOG\" | grep -q 'stand-in gateway still running'"
check "and it was running when the stop began" "grep -q 'stand-in gateway still running' <<<\"\$FAKE_LOG\""
# A recording that starts and fails, or never ends, only as the fault manager stops is judged too.
fake_stop termfail
check "a stop in which the fault manager fails a recording as it stops exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log names that recording" "grep -q 'the recording of TERM_FAULT was not kept: storing it failed as the fault manager stopped' <<<\"\$FAKE_LOG\""
# A slow log copy must not lose the last lines the fault manager wrote.
FAKE_SLOW_TEE=1 FAKE_TEE_DELAY_S=1 fake_stop termfail
check "a stop with a slow log copy exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and names the recording that failed as the fault manager stopped" "grep -q 'the recording of TERM_FAULT was not kept: storing it failed as the fault manager stopped' <<<\"\$FAKE_LOG\""
fake_stop termopen
check "a stop in which a recording starts as the fault manager stops and never ends exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log names that recording" "grep -q 'the recording of TERM_FAULT did not complete before the fault manager exited' <<<\"\$FAKE_LOG\""
# The kill comes no earlier than the setting after the entry script signalled the gateway (it logs that
# line itself), whatever fraction of a second the stop falls in. The stop is put at three late phases,
# where a wait that counts whole SECONDS ends 0.6 s or more early. The log driver's timestamps
# differ by up to a few milliseconds from the moments of the writes, so the bound has 50 ms.
for ph in ${KILL_PHASES:-700 760 820}; do
  GW_STOP_S=2 FAKE_GW_IGNORE_TERM=1 FAKE_TS=1 FAKE_STOP_PHASE_MS=$ph fake_stop complete
  begun=$(grep -m1 'signalling the gateway' <<<"$FAKE_LOG" | cut -d' ' -f1)
  killed=$(grep -m1 'it was killed' <<<"$FAKE_LOG" | cut -d' ' -f1)
  KILL_MS=$((($(date -d "$killed" +%s%N) - $(date -d "$begun" +%s%N)) / 1000000))
  check "the kill of a gateway that ignores the stop came no earlier than 2 s after the signal (stop at $ph ms of the second, $KILL_MS ms)" "[ $KILL_MS -ge 1950 ]"
  check "and within 1.5 s of that" "[ $KILL_MS -le 3500 ]"
done
# A log copy that does not end is killed at its deadline and the stop goes on.
FAKE_SLOW_TEE=1 FAKE_TEE_HANG=1 fake_stop complete
check "a stop with a log copy that never ends finishes within 15 s ($FAKE_STOP_MS ms)" "[ $FAKE_STOP_MS -le 15000 ]"
check "and says the log copy did not end" "grep -q 'the log copy of the fault manager did not end' <<<\"\$FAKE_LOG\""
check "and exits 1" "[ \"\$FAKE_RC\" = 1 ]"
# The deadline for an open recording is the post-fault window (1 s in the stand-in) and 11 s after the stop began.
FAKE_GW_END_S=11 fake_stop never
check "a recording that ends 11 s after the stop began, before the deadline, lets the stop exit 0" "[ \"\$FAKE_RC\" = 0 ]"
check "and the log does not say it did not complete" "fake_log_lacks 'did not complete'"
FAKE_GW_END_S=13 fake_stop never
check "a recording that ends 13 s after the stop began, after the deadline, makes the stop exit 1" "[ \"\$FAKE_RC\" = 1 ]"
check "and the log says it did not complete before the stop deadline" "grep -q 'did not complete before the stop deadline' <<<\"\$FAKE_LOG\""
fake_stop complete
check "a stop with a recording that completes exits 0" "[ \"\$FAKE_RC\" = 0 ]"
fake_stop discard
check "a stop after a recording was discarded exits 0" "[ \"\$FAKE_RC\" = 0 ]"
fake_stop failopen
check "a stop in the recording that follows a failed attempt waits for it and exits nonzero" "[ \"\$FAKE_RC\" -gt 0 ]"
check "and the log says the recording did not complete" "grep -q 'did not complete' <<<\"\$FAKE_LOG\""
check "and does not report the earlier failed attempt as a failure of this stop" "fake_log_lacks 'storing it failed during the stop'"
# A process that ends takes the container down with its own status; the open recording gets its window.
fake_stop never 3
check "the gateway ending in a recording that never completes exits with the gateway's status" "[ \"\$FAKE_RC\" = 5 ]"
check "the log names the gateway" "grep -q 'the gateway exited with status 5' <<<\"\$FAKE_LOG\""
check "and the recording that did not complete" "grep -q 'did not complete' <<<\"\$FAKE_LOG\""
fake_stop complete 3
check "the gateway ending in a recording that completes exits with the gateway's status" "[ \"\$FAKE_RC\" = 5 ]"
check "the stand-in fault manager got its stop and the recording was not cut" "fake_log_lacks 'did not complete'"
fake_stop complete 3 0
check "a gateway that ends with status 0 still takes the container down with status 1" "[ \"\$FAKE_RC\" = 1 ]"

# No /clock within the setting: the container exits 1 and says so. Medkit starts through compose with the
# setting in the caller's environment, without Gazebo (--no-deps) and without a network, so no /clock
# can reach it.
CLOCK_NAME="$PROJECT-clockwait"
CLOCK_OVERRIDE=$(mktemp)
printf 'services:\n  medkit:\n    network_mode: none\n    ports: !reset []\n' >"$CLOCK_OVERRIDE"
clock_wait_start() { # <seconds>
  docker rm -f "$CLOCK_NAME" >/dev/null 2>&1 || true
  HUSARION_SIM_CLOCK_WAIT_S="$1" "${SIM[@]}" -f "$CLOCK_OVERRIDE" run -d --no-deps --name "$CLOCK_NAME" medkit >/dev/null 2>&1 \
    || die "Medkit did not start without Gazebo with a clock wait of $1 s"
}
clock_wait_run() { # <seconds>: sets CLOCK_RC, CLOCK_LOG and CLOCK_MS, the time from the wait line to the end in milliseconds
  local waiting finished
  clock_wait_start "$1"
  wait_for "the container ends by itself when no /clock comes (setting $1 s)" "$(($1 + 40))" \
    "[ \"\$(docker inspect -f '{{.State.Status}}' $CLOCK_NAME)\" = exited ]"
  CLOCK_RC=$(docker inspect -f '{{.State.ExitCode}}' "$CLOCK_NAME")
  CLOCK_LOG=$(docker logs "$CLOCK_NAME" 2>&1)
  waiting=$(docker logs --timestamps "$CLOCK_NAME" 2>&1 | grep -m1 "waiting for Gazebo's /clock" | cut -d' ' -f1)
  finished=$(docker inspect -f '{{.State.FinishedAt}}' "$CLOCK_NAME")
  CLOCK_MS=$((($(date -d "$finished" +%s%N) - $(date -d "$waiting" +%s%N)) / 1000000))
  docker rm -f "$CLOCK_NAME" >/dev/null
}
for n in 5 1; do
  clock_wait_run "$n"
  check "a start with no /clock and a wait of $n s exits 1" "[ \"\$CLOCK_RC\" = 1 ]"
  check "and says how long it waited" "grep -q 'Gazebo published no /clock within $n s; see docker compose logs gazebo' <<<\"\$CLOCK_LOG\""
  check "and ends no earlier than $n s after the wait line ($CLOCK_MS ms)" "[ \"\$CLOCK_MS\" -ge $((n * 1000)) ]"
  check "and within 5 s of it ($CLOCK_MS ms)" "[ \"\$CLOCK_MS\" -le $((n * 1000 + 5000)) ]"
done
# The upper end of the range starts waiting; the test stops it.
clock_wait_start 3600
wait_for "a wait of 3600 s starts waiting for /clock" 60 "docker logs $CLOCK_NAME 2>&1 | grep -q \"waiting for Gazebo's /clock\""
check "and is still running" "[ \"\$(docker inspect -f '{{.State.Status}}' $CLOCK_NAME)\" = running ]"
docker stop -t 20 "$CLOCK_NAME" >/dev/null
check "and a stop ends it with status 0 and no missing-clock message" \
  "[ \"\$(docker inspect -f '{{.State.ExitCode}}' $CLOCK_NAME)\" = 0 ] && ! docker logs $CLOCK_NAME 2>&1 | grep -q 'published no /clock'"
docker rm -f "$CLOCK_NAME" >/dev/null

# Gazebo's clock arrives late: Medkit is up first. The gateway starts after the first /clock,
# so Medkit waits for it and raises no stale fault.
"${SIM[@]}" up -d --build --no-deps medkit >/dev/null 2>&1 || die "the Medkit container did not start"
wait_for "Medkit ran 12 s without Gazebo's clock" 60 "[ \"\$(medkit_uptime)\" -ge 12 ]"
"${SIM[@]}" up -d gazebo >/dev/null 2>&1 || die "the Gazebo container did not start"
ok "the simulation started"

wait_for "the gateway answers" 120 "gw health"
wait_for "the platform component $RID exists" 60 "[ \"\$(code_of components/$RID)\" = 200 ]"
for d in $DRIVERS; do
  check "the driver component ${RID}_${d}_driver exists" "[ \"\$(code_of components/${RID}_${d}_driver)\" = 200 ]"
done
check "the battery component exists" "[ \"\$(code_of components/${RID}_battery)\" = 200 ]"
check "the computer component exists" "[ \"\$(code_of components/${RID}_computer)\" = 200 ]"
wait_for "the plugin receives driver states" 60 "[ \"\$(data_value $RID driver_state_messages)\" -gt 0 ]"
check "no stale driver state fault after a late Gazebo start" "fault_absent $RID PLATFORM_DRIVER_STATE_STALE"

if ! skipped main; then
# Battery: the virtual UGV publishes it (percentage 0.75, health GOOD); Gazebo's bridge for the
# topic is off, so it is the only publisher.
wait_for "the battery percentage reads" 180 "data_value ${RID}_battery percentage | jq -e 'type == \"number\"'"
check "the virtual UGV is the only publisher of the battery state" "[ \"\$(battery_publishers)\" = 1 ]"
holds "the battery stays at the virtual UGV's 0.75 with health GOOD" 40 \
  "[ \"\$(data_value ${RID}_battery percentage)\" = 0.75 ] && [ \"\$(data_value ${RID}_battery power_supply_health)\" = 1 ]"

# Computer: the real system monitor reports one entry per CPU; the virtual UGV sends [10, 20, 30, 40].
NPROC=$("${SIM[@]}" exec -T medkit nproc)
wait_for "the computer reports CPU usage" 60 "data_value ${RID}_computer cpu_percent | jq -e 'type == \"array\"'"
holds "the CPU list has one entry per CPU ($NPROC) and is not the virtual UGV's" 40 \
  "data_value ${RID}_computer cpu_percent | jq -e --argjson n $NPROC 'length == \$n and . != [10, 20, 30, 40]'"

# E-stop: Gazebo's EStopSystem starts with the e-stop on. The virtual UGV sends its latched
# topics with every patch, so a patch must leave the e-stop as Gazebo set it.
wait_for "the e-stop reads" 120 "data_value $RID e_stop | jq -e 'type == \"boolean\"'"
check "the e-stop is on at start, as Gazebo starts it" "[ \"\$(data_value $RID e_stop)\" = true ]"
inject '{"io": {"fan": true}}'
wait_for "a patch of the virtual UGV arrived (fan on)" 30 "[ \"\$(data_value $RID fan)\" = true ]"
check "after the patch the e-stop is still Gazebo's (on)" "[ \"\$(data_value $RID e_stop)\" = true ]"

# The e-stop holds the robot: a drive command moves nothing while sim time passes.
wait_for "the ground truth pose reads" 120 "ground_xy | jq -e 'length == 2'"
P0=$(ground_xy)
drive
wait_sim_seconds 3
P1=$(ground_xy)
check "with the e-stop on the robot did not move ($P0 -> $P1)" "less_than \$(moved '$P0' '$P1') 0.05"
stop_drive

# Reset through Medkit: the operation of the Gazebo control node, found by name.
RESET=$(op_path e_stop_reset) || RESET=""
check "an e_stop_reset operation is listed ($RESET)" "[ -n \"$RESET\" ]"
check "the e-stop reset executes" "run_op $RESET"
wait_for "the e-stop reads off after the reset" 30 "[ \"\$(data_value $RID e_stop)\" = false ]"
P0=$(ground_xy)
drive
wait_for "with the e-stop off the robot drives" 120 "less_than 0.3 \$(moved '$P0' \"\$(ground_xy)\")"
stop_drive

# No stale fault: the plugin's stale check runs (its PASSED reports grow) and stays passed.
STALE_BASE=$(passed_count PLATFORM_DRIVER_STATE_STALE)
wait_for "the stale check reported passed twice more" 30 "[ \"\$(passed_count PLATFORM_DRIVER_STATE_STALE)\" -ge $((STALE_BASE + 2)) ]"
check "no stale driver state fault" "fault_absent $RID PLATFORM_DRIVER_STATE_STALE"
check "no battery fault while the battery is GOOD" "[ \"\$(gw 'components/${RID}_battery/faults?status=all' | jq '.items | length')\" = 0 ]"

# Every topic the simulation publishes reads through Medkit as a decoded message, and the
# fault manager can subscribe to all of them.
# Prints "<http code> <app> <topic>" for each topic that does not read as {data}. Fails when a
# list cannot be read or the simulation has no topic at all. A topic request that fails is
# reported as code 000.
unreadable_topics() {
  local app t enc apps topics total=0
  apps=$(gw apps | jq -r '.items[].id') || return 1
  for app in $apps; do
    topics=$(gw "apps/$app/data" | jq -r '.items[].id') || return 1
    for t in $topics; do
      total=$((total + 1))
      enc=$(printf %s "$t" | jq -sRr @uri)
      { curl -s --max-time 15 -w '\n%{http_code}' "http://127.0.0.1:$PORT/api/v1/apps/$app/data/$enc" || true; } \
        | jq -Rsr --arg a "$app" --arg t "$t" 'split("\n") | (.[-1]) as $c | (.[:-1] | join("\n")) as $b
          | select($c != "200" or (($b | fromjson? // {}) | has("data") | not)) | "\($c) \($a) \($t)"'
    done
  done
  [ "$total" -gt 0 ]
}
missing_packages() {
  local out
  out=$("${SIM[@]}" logs --since 30s medkit 2>&1) || return 1
  grep -c "package '.*' not found" <<<"$out" || true
}
# Every stamped topic of the robot carries Gazebo's clock. Sim time starts near 0 and the system
# clock is at 1.7e9 s, so 10 s (sim time; covers the echo's own start-up) tells the two apart.
STAMP_BOUND=10
stamp_skew() { # prints "<topic> <stamp s> <clock s>" for every topic with a header
  # shellcheck disable=SC2016
  "${SIM[@]}" exec -T gazebo bash -c '
    source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash
    ros2 topic list -t | while read -r topic type; do
      # The lights frames come from the lights_manager of the Gazebo image, on the system clock.
      case "$topic" in /clock|/parameter_events|/rosout|*/lights/*) continue ;; esac
      type=${type#[}
      type=${type%]}
      ros2 interface show "$type" 2>/dev/null | grep -q "^std_msgs/Header header" || continue
      stamp=$(timeout -k 2 8 ros2 topic echo --once --field header.stamp.sec "$topic" 2>/dev/null | head -1)
      # A stamp of 0 is a message the publisher does not stamp.
      [ -n "$stamp" ] && [ "$stamp" != 0 ] || continue
      clock=$(timeout -k 2 8 ros2 topic echo --once --field clock.sec /clock 2>/dev/null | head -1)
      echo "$topic $stamp $clock"
    done'
}
STAMPS=$(stamp_skew)
# shellcheck disable=SC2001
echo "$STAMPS" | sed 's/^/  stamp: /' >&2
check "at least 8 stamped topics were read ($(echo "$STAMPS" | wc -l))" "[ \"\$(echo \"\$STAMPS\" | wc -l)\" -ge 8 ]"
check "the Husarion topics are among them" "echo \"\$STAMPS\" | grep -q 'hardware/robot_driver_state' && echo \"\$STAMPS\" | grep -q 'battery/charging_status' && echo \"\$STAMPS\" | grep -q 'system_status'"
check "every stamped topic is within $STAMP_BOUND s of /clock" \
  "echo \"\$STAMPS\" | jq -Rne --argjson b $STAMP_BOUND '[inputs | split(\" \") | ((.[1] | tonumber) - (.[2] | tonumber)) | fabs] | all(. <= \$b)'"

UNREADABLE=$(unreadable_topics) || die "the topics of the simulation could not be listed, or there are none"
[ -z "$UNREADABLE" ] || echo "$UNREADABLE" >&2
check "every topic of the simulation reads through Medkit as a decoded message" "[ -z \"\$UNREADABLE\" ]"
check "the fault manager finds the message package of every topic (30 s of its log)" "[ \"\$(missing_packages)\" = 0 ]"

# Data items carry readable names; their ids are what the tests above address.
check "the platform item e_stop is named E-stop" "[ \"\$(gw components/$RID/data | jq -r '[.items[] | select(.id == \"e_stop\")][0].name')\" = E-stop ]"
check "the battery item charge is named Charge" "[ \"\$(gw components/${RID}_battery/data | jq -r '[.items[] | select(.id == \"charge\")][0].name')\" = Charge ]"
check "the computer item cpu_percent is named CPU usage per core" \
  "[ \"\$(gw components/${RID}_computer/data | jq -r '[.items[] | select(.id == \"cpu_percent\")][0].name')\" = 'CPU usage per core' ]"
check "no item of the driver is named like its id" "gw components/$DRV_ID/data | jq -e '[.items[] | select(.name == .id)] | length == 0'"

# An injected driver fault confirms under its driver and heals when the flag falls. The robot
# drives while it is recorded, and the e-stop changes inside the window, so the bag holds
# the commands and the on-change e-stop topic as well as the streams.
TRIGGER=$(op_path e_stop_trigger) || TRIGGER=""
check "an e_stop_trigger operation is listed ($TRIGGER)" "[ -n \"$TRIGGER\" ]"
check "no recording exists before the first fault" "bags_none $DRV_ID"
drive
inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}"
wait_for "${DRV_CODE}_OVERHEAT is confirmed under $DRV_ID" 30 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = CONFIRMED ]"
# The fault manager writes its buffer first and records live after that; the e-stop changes
# go in once the plugin has received 2 s of driver states since the confirmation.
E_BASE=$(data_value "$RID" driver_state_messages)
wait_for "the recording is past its buffer dump (40 driver states)" 30 "[ \"\$(data_value $RID driver_state_messages)\" -ge $((E_BASE + 40)) ]"
check "the e-stop is reset inside the recording window" "run_op $RESET"
wait_for "the e-stop reads off before it is triggered" 10 "[ \"\$(data_value $RID e_stop)\" = false ]"
check "the e-stop is triggered inside the recording window" "run_op $TRIGGER"
wait_for "the e-stop reads on after the trigger" 10 "[ \"\$(data_value $RID e_stop)\" = true ]"
FIRST_AT=$(fault_item "$DRV_ID" "${DRV_CODE}_OVERHEAT" | jq -r '.first_occurred')
wait_for "the fault has a recording under $DRV_ID" "$(bag_wait)" "[ -n \"\$(bag_ids $DRV_ID)\" ]"
BAG1=$(bag_ids "$DRV_ID" | head -1)
check "the recording is MCAP" "gw components/$DRV_ID/bulk-data/rosbags | jq -e --arg b $BAG1 '.items[] | select(.id == \$b) | .mimetype == \"application/x-mcap\" and .\"x-medkit\".format == \"mcap\" and (.\"x-medkit\".fault_codes | index(\"${DRV_CODE}_OVERHEAT\"))'"
check "the recording downloads" "[ \"\$(curl -s -o /dev/null -w '%{http_code}' http://127.0.0.1:$PORT/api/v1/components/$DRV_ID/bulk-data/rosbags/$BAG1)\" = 200 ]"
check_bag() { # <bag id>: the Husarion topics and the robot's motion, each with messages
  local t n
  for t in hardware/robot_driver_state hardware/io_state hardware/e_stop battery/battery_status battery/charging_status \
    system_status odometry/wheels odometry/filtered cmd_vel joint_states imu/data; do
    n=$(bag_count "$1" "$TOPIC/$t")
    check "the bag holds $TOPIC/$t with messages (${n:-0})" "[ \"${n:-0}\" -gt 0 ]"
  done
}
check_bag "$BAG1"
check "the fault occurred inside the bag's time span" \
  "jq -ne --argjson f $FIRST_AT --argjson s \"\$(bag_epoch $BAG1 Start)\" --argjson e \"\$(bag_epoch $BAG1 End)\" '\$s <= \$f and \$f <= \$e'"
stop_drive
inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": false}}}}"
wait_for "${DRV_CODE}_OVERHEAT heals after the flag falls" 60 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = HEALED ]"

# A second occurrence of the same fault, after the first recording closed, gets a bag of its own.
inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}"
wait_for "${DRV_CODE}_OVERHEAT is confirmed again" 30 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = CONFIRMED ]"
wait_for "the second occurrence has its own recording" 60 "[ \"\$(bag_ids $DRV_ID | wc -l)\" = 2 ]"
check "the first recording is still listed" "bag_ids $DRV_ID | grep -qx $BAG1"
BAG2=$(bag_ids "$DRV_ID" | grep -vx "$BAG1" | head -1)
check "the second recording is another bag ($BAG2)" "[ -n \"$BAG2\" ]"
check "the second bag holds the driver state" "[ \"\$(bag_count $BAG2 $TOPIC/hardware/robot_driver_state)\" -gt 0 ]"
inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": false}}}}"
wait_for "${DRV_CODE}_OVERHEAT heals again" 60 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = HEALED ]"

# The recordings and the fault history persist like a robot's: they survive a restart of Medkit.
check "before the restart the first bag is served" "bag_served $DRV_ID $BAG1"
check "before the restart the fault is in the history" "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = HEALED ]"
"${SIM[@]}" restart medkit >/dev/null 2>&1 || die "medkit did not restart"
medkit_back
check "after a restart the first bag is still served as MCAP" "bag_served $DRV_ID $BAG1"
check "after a restart the second bag is still served as MCAP" "bag_served $DRV_ID $BAG2"
check "after a restart the healed fault is still in the history" "[ -n \"\$(fault_item $DRV_ID ${DRV_CODE}_OVERHEAT)\" ]"
"${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
"${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
medkit_back
check "after stop and up the first bag is still served as MCAP" "bag_served $DRV_ID $BAG1"
check "after stop and up the second bag is still served as MCAP" "bag_served $DRV_ID $BAG2"

# A stop inside the post-fault window lets the recording finish, for a whole, a fractional and a long window.
stop_in_window() { # <post-fault window in seconds>
  local after=$1 bag
  export HUSARION_SIM_BAG_AFTER=$after
  "${SIM[@]}" up -d --force-recreate --no-deps medkit >/dev/null 2>&1 || die "medkit did not start with a window of $after s"
  medkit_back
  KNOWN=$(bag_ids "$DRV_ID")
  inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}"
  wait_for "${DRV_CODE}_OVERHEAT is confirmed (window $after s)" 30 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = CONFIRMED ]"
  "${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
  "${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
  medkit_back
  wait_for "a new recording is listed (window $after s)" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
  bag=$(new_bag)
  check "the recording cut by the stop is served as MCAP ($bag)" "bag_served $DRV_ID $bag"
  check "it has its manifest" "gw components/$DRV_ID/bulk-data/rosbags | jq -e --arg b $bag '.items[] | select(.id == \$b) | .\"x-medkit\".manifest == true'"
  check "it holds the driver state" "[ \"\$(bag_count $bag $TOPIC/hardware/robot_driver_state)\" -gt 0 ]"
  check "it spans the whole $after s window" \
    "jq -ne --argjson s \"\$(bag_epoch $bag Start)\" --argjson e \"\$(bag_epoch $bag End)\" --argjson a \"\$(printf '%.1f' $after)\" '(\$e - \$s) >= \$a'"
  # The publishers of Medkit's container run until the recording is done.
  for t in hardware/robot_driver_state battery/charging_status; do
    check "$t has messages to the end of the $after s window" \
      "jq -ne --argjson l \"\$(bag_last_epoch $bag $TOPIC/$t)\" --argjson c \"\${bag##*_}\" --argjson a \"\$(printf '%.1f' $after)\" '\$l >= \$c / 1000 + \$a - 1'"
  done
  inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": false}}}}"
  wait_for "${DRV_CODE}_OVERHEAT heals (window $after s)" 60 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = HEALED ]"
}
stop_in_window "$DEFAULT_AFTER"
stop_in_window 8.5
stop_in_window 40

# A process of the container that ends takes the container down the way a stop does: an open
# recording finishes, the container exits nonzero and its log names the process.
medkit_cid() { "${SIM[@]}" ps -aq medkit; }
kill_in_window() { # <pattern> <name> <publishers keep running: yes|no>
  local bag cid
  settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"
  KNOWN=$(bag_ids "$DRV_ID")
  raise
  confirmed "$2 killed inside the window"
  cid=$(medkit_cid)
  "${SIM[@]}" exec -T medkit pkill -f "$1" || true
  wait_for "the container exits after the $2 was killed" 90 "[ \"\$(docker inspect -f '{{.State.Status}}' $cid)\" = exited ]"
  check "it exits nonzero" "[ \"\$(docker inspect -f '{{.State.ExitCode}}' $cid)\" -gt 0 ]"
  check "its log names the $2" "docker logs $cid 2>&1 | grep 'the $2 exited with status' >/dev/null"
  "${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
  medkit_back
  wait_for "the recording cut by the $2's end is listed" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
  bag=$(new_bag)
  check "it is served as MCAP ($bag)" "bag_served $DRV_ID $bag"
  if [ "$3" = yes ]; then
    check "it holds driver states to the end of the window" \
      "jq -ne --argjson l \"\$(bag_last_epoch $bag $TOPIC/hardware/robot_driver_state)\" --argjson c \"\${bag##*_}\" --argjson a \"\$(printf '%.1f' $DEFAULT_AFTER)\" '\$l >= \$c / 1000 + \$a - 1'"
  else
    check "it holds driver states" "[ \"\$(bag_count $bag $TOPIC/hardware/robot_driver_state)\" -gt 0 ]"
  fi
  heal
}
kill_in_window '[g]ateway_node' gateway yes
kill_in_window '[v]irtual_ugv.py' 'virtual UGV' no

# The nodes are direct children of PID 1, so a stop reaches them.
check "the fault manager is a direct child of PID 1" \
  "[ \"\$(\"\${SIM[@]}\" exec -T medkit bash -c 'ps -o ppid= -p \$(pgrep -f \"[l]ib/ros2_medkit_fault_manager/fault_manager_node\" | head -1)' | tr -d ' ')\" = 1 ]"
check "the gateway is a direct child of PID 1" \
  "[ \"\$(\"\${SIM[@]}\" exec -T medkit bash -c 'ps -o ppid= -p \$(pgrep -f \"[l]ib/ros2_medkit_gateway/gateway_node\" | head -1)' | tr -d ' ')\" = 1 ]"

# A recording that cannot be written ends without a completion line; a stop after that does not
# wait for one.
write_error_then_stop() {
  local t cid
  settings_up 6 "$DEFAULT_COOLDOWN"
  "${SIM[@]}" exec -T -u root medkit chmod a-w /var/lib/husarion-sim/bags
  raise
  confirmed "write error"
  wait_for "the fault manager logs that the bag could not be created" 60 \
    "\"\${SIM[@]}\" logs medkit 2>&1 | grep 'Failed to create bag file' >/dev/null"
  cid=$(medkit_cid)
  t=$SECONDS
  "${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
  check "the topic check fails while Medkit is down" "! unreadable_topics"
  check "the stop took less than 8 s" "[ $((SECONDS - t)) -lt 8 ]"
  check "it exited 0" "[ \"\$(docker inspect -f '{{.State.ExitCode}}' $cid)\" = 0 ]"
  "${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
  medkit_back
  "${SIM[@]}" exec -T -u root medkit chmod 755 /var/lib/husarion-sim/bags
  heal
}
write_error_then_stop
settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"

# A patch the publisher cannot use is refused: inject.sh exits nonzero and the publisher keeps publishing.
check "a patch with a number in place of a driver is refused" "inject_refused '{\"drivers\": {\"$DRV\": 5}}' 'refused the patch'"
check "a patch with a misspelt field is refused" "inject_refused '{\"drivers\": {\"$DRV\": {\"fault_flagg\": {\"overheat\": true}}}}' 'refused the patch'"
holds "the plugin keeps receiving driver states after the refused patches" 40 "true"
check "a valid patch is still accepted" "inject '{\"drivers\": {\"$DRV\": {\"voltage\": 41.5}}}'"

fi

# What inject.sh does with a patch it cannot hand over.
if ! skipped inject; then
# A driver that the model does not have is refused, and nothing reaches the plugin.
if [ "$MODEL" = panther ]; then OTHER=default; else OTHER=front; fi
check "a patch for the driver '$OTHER', which the $MODEL does not have, is refused" \
  "inject_refused '{\"drivers\": {\"$OTHER\": {\"fault_flag\": {\"overheat\": true}}}}' 'has no driver'"
check "a driver name with a space is refused as a whole" \
  "inject_refused '{\"drivers\": {\"front rear\": {\"fault_flag\": {\"overheat\": true}}}}' 'has no driver'"
check "an empty driver name is refused" "inject_refused '{\"drivers\": {\"\": {\"fault_flag\": {\"overheat\": true}}}}' 'has no driver'"
check "a driver name with a newline is refused as a whole" \
  "inject_refused '{\"drivers\": {\"front\\nrear\": {\"fault_flag\": {\"overheat\": true}}}}' 'has no driver'"
check "a wait of 0.5 s is refused as a wrong use" "INJECT_WAIT_S=0.5 inject_fails 2 '{}' 'whole seconds'"
check "a negative wait is refused as a wrong use" "INJECT_WAIT_S=-1 inject_fails 2 '{}' 'whole seconds'"
check "a wait of 20 digits is refused, whatever its value" "INJECT_WAIT_S=18446744073709551617 inject_fails 2 '{}' 'whole seconds'"
check "a wait of 0 is refused" "INJECT_WAIT_S=0 inject_fails 2 '{}' 'whole seconds'"
check "a wait of 3601 is refused" "INJECT_WAIT_S=3601 inject_fails 2 '{}' 'whole seconds'"
check "a wait of 1 s is accepted" "INJECT_WAIT_S=1 inject '{\"drivers\": {\"$DRV\": {\"voltage\": 41.5}}}'"
check "a wait of 3600 s is accepted" "INJECT_WAIT_S=3600 inject '{\"drivers\": {\"$DRV\": {\"voltage\": 41.5}}}'"
check "a wait of 08 s is accepted as a decimal number" "INJECT_WAIT_S=08 inject '{\"drivers\": {\"$DRV\": {\"voltage\": 41.5}}}'"
holds "the refused patches changed nothing: no message with an unknown driver arrives" 40 \
  "[ \"\$(data_value $RID unknown_driver_messages)\" = 0 ]"

# The virtual UGV follows Gazebo's clock: while the simulation stands still it reads no patch. The
# patch is withdrawn when inject.sh gives up, so it does not apply when the clock runs again.
"${SIM[@]}" pause gazebo >/dev/null 2>&1 || die "the Gazebo container did not pause"
check "a patch is not read while the simulation stands still: inject.sh exits 1" \
  "INJECT_WAIT_S=3 inject_refused '{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}' 'withdrawn'"
"${SIM[@]}" unpause gazebo >/dev/null 2>&1 || die "the Gazebo container did not unpause"
wait_for "the plugin receives driver states after the simulation runs again" 60 \
  "[ \"\$(data_value $RID driver_state_messages)\" -gt 0 ]"
holds "the withdrawn patch does not apply when the simulation runs again" 40 "fault_not $DRV_ID ${DRV_CODE}_OVERHEAT CONFIRMED"

# The publisher claims a patch and is held past the wait of inject.sh: inject.sh reports the patch
# applied once the publisher is released, and the patch applied. A patch is either applied or withdrawn.
"${SIM[@]}" exec -T medkit touch /tmp/ugv_ctl/hold || die "the hold file was not created"
HELD_OUT=$(mktemp)
(
  rc=0
  INJECT_WAIT_S=10 inject "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}" >"$HELD_OUT" 2>&1 || rc=$?
  echo "rc=$rc" >>"$HELD_OUT"
) &
HELD_PID=$!
wait_for "the publisher claimed the patch and holds it" 30 "\"\${SIM[@]}\" exec -T medkit test -e /tmp/ugv_ctl/held"
wait_for "inject.sh is past its wait and knows the publisher has the patch" 30 "grep -q 'has the patch' $HELD_OUT"
HELD_FROM=$(date +%s%N)
check "the claimed patch is not applied while it is held" "fault_not $DRV_ID ${DRV_CODE}_OVERHEAT CONFIRMED"
"${SIM[@]}" exec -T medkit rm /tmp/ugv_ctl/hold || die "the hold file was not removed"
log "hold case: $((($(date +%s%N) - HELD_FROM) / 1000000)) ms from the line \"has the patch\" to the removed hold file, inject.sh waits 10 s"
wait $HELD_PID
check "inject.sh reports the claimed patch as applied and exits 0" "grep -q 'took the patch as the wait ended' $HELD_OUT && grep -qx 'rc=0' $HELD_OUT"
wait_for "the claimed patch applied: ${DRV_CODE}_OVERHEAT is confirmed" 30 "[ \"\$(fault_status $DRV_ID ${DRV_CODE}_OVERHEAT)\" = CONFIRMED ]"
rm -f "$HELD_OUT"
heal

# The control directory is in the container's writable layer. What a restart finds there is not
# applied or held: a patch whose inject.sh died, a hold, and the files of a claim. The files are put in
# while the simulation stands still, the way inject.sh leaves a patch when the publisher takes nothing.
ctl_leftovers() { # <restart|stop>: the files are in the directory when Medkit restarts, or stops and starts
  "${SIM[@]}" pause gazebo >/dev/null 2>&1 || die "the Gazebo container did not pause"
  printf '%s' "{\"drivers\": {\"$DRV\": {\"fault_flag\": {\"overheat\": true}}}}" \
    | "${SIM[@]}" exec -T medkit sh -c 'cat >/tmp/ugv_ctl/0000.json; touch /tmp/ugv_ctl/hold /tmp/ugv_ctl/held /tmp/ugv_ctl/0001.claimed /tmp/ugv_ctl/leftover_marker; echo leftover >/tmp/ugv_ctl/latched_published; mkfifo /tmp/fault_manager.leftover.fifo' \
    || die "the leftover files were not created"
  case "$1" in
    restart)
      "${SIM[@]}" restart medkit >/dev/null 2>&1 || die "medkit did not restart"
      "${SIM[@]}" unpause gazebo >/dev/null 2>&1 || die "the Gazebo container did not unpause"
      ;;
    stop)
      "${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
      # up waits for Gazebo to be healthy, which a paused container is not.
      "${SIM[@]}" unpause gazebo >/dev/null 2>&1 || die "the Gazebo container did not unpause"
      "${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
      ;;
  esac
  medkit_back
}
ctl_has() { "${SIM[@]}" exec -T medkit test -e "/tmp/ugv_ctl/$1"; }
for how in restart stop; do
  ctl_leftovers "$how"
  check "after $how none of the leftover files is in the control directory" \
    "! ctl_has 0000.json && ! ctl_has 0000.claimed && ! ctl_has 0001.claimed && ! ctl_has hold && ! ctl_has held && ! ctl_has leftover_marker && ! \"\${SIM[@]}\" exec -T medkit grep -q leftover /tmp/ugv_ctl/latched_published"
  check "after $how no FIFO of an earlier start remains" "! \"\${SIM[@]}\" exec -T medkit test -e /tmp/fault_manager.leftover.fifo"
  check "after $how a new patch is applied within its wait: nothing holds the publisher" \
    "INJECT_WAIT_S=10 inject '{\"drivers\": {\"$DRV\": {\"voltage\": 41.5}}}'"
  holds "after $how the fault of the leftover patch is not raised" 60 "fault_not $DRV_ID ${DRV_CODE}_OVERHEAT CONFIRMED"
done

# A stop while Medkit waits for /clock judges only a log the fault manager of this run wrote. The log of
# the run before is in the container's writable layer with an open recording; docker cp puts it into the
# stopped container, because a run that ends in a recording that stays open cannot be made on demand.
# The file belongs to the container's user, as the one the fault manager's log copy wrote.
MK_UID=$("${SIM[@]}" exec -T medkit id -u | tr -d '\r')
"${SIM[@]}" pause gazebo >/dev/null 2>&1 || die "the Gazebo container did not pause"
"${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
OLD_DIR=$(mktemp -d)
echo "[fault_manager]: fault 'EARLIER_RUN_FAULT' confirmed, flushing buffer" >"$OLD_DIR/fault_manager.log"
MK_CID=$("${SIM[@]}" ps -aq medkit)
tar -C "$OLD_DIR" --owner="$MK_UID" --group="$MK_UID" -cf - fault_manager.log | docker cp - "$MK_CID:/tmp" \
  || die "the log of the earlier run was not put in"
rm -rf "$OLD_DIR"
MK_SINCE=$(date -u +%Y-%m-%dT%H:%M:%S.%NZ)
docker start "$MK_CID" >/dev/null || die "medkit did not start"
wait_for "medkit waits for /clock with the log of an earlier run in place" 60 \
  "docker logs --since $MK_SINCE $MK_CID 2>&1 | grep -q \"waiting for Gazebo's /clock\""
docker stop -t 60 "$MK_CID" >/dev/null || die "medkit did not stop"
check "a stop during the wait for /clock exits 0" "[ \"\$(docker inspect -f '{{.State.ExitCode}}' $MK_CID)\" = 0 ]"
check "and does not judge the recording of the earlier run" "! docker logs --since $MK_SINCE $MK_CID 2>&1 | grep -q 'did not complete'"
"${SIM[@]}" unpause gazebo >/dev/null 2>&1 || die "the Gazebo container did not unpause"
"${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
medkit_back

# inject.sh takes the drivers from the model of the running container. A container started as a Lynx
# from an env file, with no variable in the caller's environment, accepts default and refuses front.
# The user's .env of the example is not touched: one is seeded when none exists, and it must come out
# of the test byte for byte as it went in.
if [ "$MODEL" = panther ]; then
  env_state() { # type, link text and content of .env
    if [ -L "$SIM_DIR/.env" ]; then
      echo "link $(readlink "$SIM_DIR/.env") $(sha256sum 2>/dev/null <"$SIM_DIR/.env" || echo dangling)"
    elif [ -f "$SIM_DIR/.env" ]; then
      echo "file $(sha256sum <"$SIM_DIR/.env")"
    else
      echo none
    fi
  }
  if [ ! -e "$SIM_DIR/.env" ] && [ ! -L "$SIM_DIR/.env" ]; then
    SEEDED_ENV="$SIM_DIR/.env"
    printf '# sentinel\n' >"$SEEDED_ENV"
  fi
  ENV_STATE=$(env_state)
  ENV_ARGS=()
  [ ! -f "$SIM_DIR/.env" ] || ENV_ARGS=(--env-file "$SIM_DIR/.env")
  LYNX_ENV=$(mktemp)
  printf 'ROBOT_MODEL_NAME=lynx\n' >"$LYNX_ENV"
  env -u ROBOT_MODEL_NAME -u ROBOT_NAMESPACE docker compose ${ENV_ARGS[@]+"${ENV_ARGS[@]}"} --env-file "$LYNX_ENV" "${SIM[@]:2}" up -d --force-recreate --no-deps medkit >/dev/null 2>&1 || die "medkit did not start as a Lynx"
  rm -f "$LYNX_ENV"
  check "the container keeps the settings of the .env: its ROS_DOMAIN_ID is the one of the Gazebo container" \
    "[ \"\$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' \$(\"\${SIM[@]}\" ps -q medkit) | grep '^ROS_DOMAIN_ID=')\" = \"\$(docker inspect -f '{{range .Config.Env}}{{println .}}{{end}}' \$(\"\${SIM[@]}\" ps -q gazebo) | grep '^ROS_DOMAIN_ID=')\" ]"
  check "the container runs as a Lynx" "[ \"\$(\"\${SIM[@]}\" exec -T medkit printenv ROBOT_MODEL_NAME)\" = lynx ]"
  check "with the variable unset, the driver default of the running Lynx is accepted" "inject_unset '{\"drivers\": {\"default\": {\"voltage\": 41.5}}}'"
  check "with the variable unset, the driver front is refused as the Lynx has none" \
    "INJECTOR=inject_unset inject_refused '{\"drivers\": {\"front\": {\"voltage\": 41.5}}}' 'has no driver'"
  check "the .env of the example is as it was" "[ \"\$(env_state)\" = \"\$ENV_STATE\" ]"
  [ -z "${SEEDED_ENV:-}" ] || rm -f "$SEEDED_ENV"
  settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"
fi

fi

# A battery fault from the first reading to the acknowledgement, every step through the gateway's
# SOVD API: the fault, its recording, the e-stop operations, UNKNOWN health as no reading, healing
# and the acknowledgement.
if ! skipped battery; then
BAT_ID=${RID}_battery
BAT_CODE=BATTERY_OVERHEAT
settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"
wait_for "the battery reads GOOD" 120 "[ \"\$(data_value $BAT_ID power_supply_health)\" = 1 ]"
check "the virtual UGV is the only publisher of the battery state" "[ \"\$(battery_publishers)\" = 1 ]"
check "no $BAT_CODE exists yet" "fault_absent $BAT_ID $BAT_CODE"
RESET=$(op_path e_stop_reset) || RESET=""
TRIGGER=$(op_path e_stop_trigger) || TRIGGER=""
check "the e_stop_reset and e_stop_trigger operations are listed ($RESET, $TRIGGER)" "[ -n \"$RESET\" ] && [ -n \"$TRIGGER\" ]"
run_op "$RESET" >/dev/null
wait_for "the e-stop reads off before the battery fault" 30 "[ \"\$(data_value $RID e_stop)\" = false ]"
KNOWN=$(bag_ids "$BAT_ID")

# 1. The health OVERHEAT raises the fault under the battery component.
inject '{"battery": {"power_supply_health": 2}}'
wait_for "$BAT_CODE is CONFIRMED under $BAT_ID" 30 "[ \"\$(fault_status $BAT_ID $BAT_CODE)\" = CONFIRMED ]"
check "its severity is the catalogue's error" "[ \"\$(fault_item $BAT_ID $BAT_CODE | jq -r .severity_label)\" = ERROR ]"

# 2. The recording of the fault is listed under the battery component.
wait_for "the fault has a recording under $BAT_ID" "$(bag_wait)" "[ -n \"\$(bag_ids $BAT_ID | grep -vxF \"\$KNOWN\")\" ]"
BAT_BAG=$(bag_ids "$BAT_ID" | grep -vxF "$KNOWN" | head -1)
check "the recording is MCAP and lists $BAT_CODE" \
  "gw components/$BAT_ID/bulk-data/rosbags | jq -e --arg b $BAT_BAG --arg c $BAT_CODE '.items[] | select(.id == \$b) | .mimetype == \"application/x-mcap\" and (.\"x-medkit\".fault_codes | index(\$c))'"
check "the recording is served" "bag_served $BAT_ID $BAT_BAG"
check "the recording holds the battery topic with messages" "[ \"\$(bag_count $BAT_BAG $TOPIC/battery/battery_status)\" -gt 0 ]"

# 3. The e-stop trigger executes.
check "the e-stop trigger executes" "run_op $TRIGGER"
wait_for "the e-stop reads on after the trigger" 10 "[ \"\$(data_value $RID e_stop)\" = true ]"

# 4. Health UNKNOWN is no reading: the fault is neither healed nor reported again.
inject '{"battery": {"power_supply_health": 0}}'
wait_for "the plugin reads health UNKNOWN" 30 "[ \"\$(data_value $BAT_ID power_supply_health)\" = 0 ]"
LAST_PASSED=$(fault_item "$BAT_ID" "$BAT_CODE" | jq -r '.last_passed')
PASSED_CALLS=$(passed_count "$BAT_CODE")
TICKS=$(passed_count PLATFORM_WRITE_PDO_CMDS_ERROR)
wait_for "six report ticks ran with health UNKNOWN" 30 "[ \"\$(passed_count PLATFORM_WRITE_PDO_CMDS_ERROR)\" -ge $((TICKS + 6)) ]"
check "$BAT_CODE is still CONFIRMED" "[ \"\$(fault_status $BAT_ID $BAT_CODE)\" = CONFIRMED ]"
check "its last_passed did not move" "[ \"\$(fault_item $BAT_ID $BAT_CODE | jq -r '.last_passed')\" = \"$LAST_PASSED\" ]"
check "the plugin made no PASSED call for it" "[ \"\$(passed_count $BAT_CODE)\" = $PASSED_CALLS ]"

# 5. Health GOOD heals the fault, and the acknowledgement removes it from the list.
inject '{"battery": {"power_supply_health": 1}}'
wait_for "$BAT_CODE is HEALED" 60 "[ \"\$(fault_status $BAT_ID $BAT_CODE)\" = HEALED ]"
check "the fault is acknowledged through DELETE" "curl -fsS -X DELETE http://127.0.0.1:$PORT/api/v1/components/$BAT_ID/faults/$BAT_CODE"
wait_for "the acknowledged fault is gone from the list of the faults" 30 \
  "[ \"\$(gw components/$BAT_ID/faults | jq --arg c $BAT_CODE '[.items[] | select(.fault_code == \$c)] | length')\" = 0 ]"

# 6. The e-stop reset executes.
check "the e-stop reset executes" "run_op $RESET"
wait_for "the e-stop reads off after the reset" 30 "[ \"\$(data_value $RID e_stop)\" = false ]"
fi

if ! skipped extra; then
for w in .5 60; do
  settings_up "$w" "$DEFAULT_COOLDOWN"
  KNOWN=$(bag_ids "$DRV_ID")
  raise
  confirmed "window $w s"
  wait_for "the recording of a $w s window is listed" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
  check "the recording of a $w s window is served as MCAP" "bag_served $DRV_ID $(new_bag)"
  heal
done

# A re-raise inside the cooldown gets no new recording; one after it does.
settings_up 2 20 0
KNOWN=$(bag_ids "$DRV_ID")
raise
confirmed "cooldown case, first"
wait_for "the first recording of the cooldown case is listed" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
SEEN=$(bag_ids "$DRV_ID" | sort)
FIRST_BAG_AT=$(date +%s)
bags_after_seen() { bag_ids "$DRV_ID" | sort | comm -13 <(printf '%s\n' "$SEEN") -; }
heal
raise
confirmed "cooldown case, second, inside the cooldown"
heal
wait_for "the cooldown of 20 s is over" 60 "[ \$((\$(date +%s) - $FIRST_BAG_AT)) -ge 25 ]"
KNOWN=$(bag_ids "$DRV_ID")
raise
confirmed "cooldown case, third, after the cooldown"
wait_for "the re-raise after the cooldown has a recording" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
check "the re-raise inside the cooldown has no recording: one recording came after the first" "[ \"\$(bags_after_seen | wc -l)\" = 1 ]"
heal

# Four occurrences with a cap of 3: three recordings stay, the oldest is gone.
settings_up 1 1 3
for n in 1 2 3 4; do
  KNOWN=$(bag_ids "$DRV_ID")
  raise
  confirmed "occurrence $n"
  wait_for "occurrence $n has a recording" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
  [ "$n" != 1 ] || FIRST_OF_FOUR=$(new_bag)
  heal
done
check "exactly 3 recordings are kept after the fourth occurrence" "[ \"\$(bag_ids $DRV_ID | wc -l)\" = 3 ]"
check "the first of the four recordings no longer downloads" \
  "[ \"\$(code_of components/$DRV_ID/bulk-data/rosbags/\$FIRST_OF_FOUR)\" = 404 ]"
settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"
fi

# The recording state that decides how a stop behaves, and the settings as the fault manager reads them.
if ! skipped state; then
# A window of 0 stores the bag at the confirmation; a stop after that does not wait.
settings_up 0 "$DEFAULT_COOLDOWN"
KNOWN=$(bag_ids "$DRV_ID")
raise
confirmed "window 0 s"
wait_for "the recording of a 0 s window is listed" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
check "the recording of a 0 s window is served as MCAP" "bag_served $DRV_ID $(new_bag)"
cid=$("${SIM[@]}" ps -aq medkit)
t=$SECONDS
"${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
check "after a 0 s window the stop took less than 8 s" "[ $((SECONDS - t)) -lt 8 ]"
check "and exited 0" "[ \"\$(docker inspect -f '{{.State.ExitCode}}' $cid)\" = 0 ]"
"${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
medkit_back
heal

# A bag write failure ends its attempt once. Storage that works again, without a new container,
# gives a recording that a stop inside its window waits for.
settings_up 20 "$DEFAULT_COOLDOWN"
"${SIM[@]}" exec -T -u root medkit chmod a-w /var/lib/husarion-sim/bags
raise
confirmed "write error"
wait_for "the fault manager logs that the bag could not be created" 60 \
  "\"\${SIM[@]}\" logs medkit 2>&1 | grep 'Failed to create bag file' >/dev/null"
"${SIM[@]}" exec -T -u root medkit chmod 755 /var/lib/husarion-sim/bags
heal
KNOWN=$(bag_ids "$DRV_ID")
raise
confirmed "after the write error"
t=$SECONDS
"${SIM[@]}" stop medkit >/dev/null 2>&1 || die "medkit did not stop"
check "the stop waited for the post-fault window" "[ $((SECONDS - t)) -ge 8 ]"
"${SIM[@]}" up -d medkit >/dev/null 2>&1 || die "medkit did not start again"
medkit_back
wait_for "the recording after the write error is listed" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
bag=$(new_bag)
check "the recording cut by the stop is served as MCAP ($bag)" "bag_served $DRV_ID $bag"
# The id of a recording ends with the confirmation time in milliseconds.
check "it holds driver states to the end of the 20 s window after the confirmation" \
  "jq -ne --argjson l \"\$(bag_last_epoch $bag $TOPIC/hardware/robot_driver_state)\" --argjson c \"\${bag##*_}\" '\$l >= \$c / 1000 + 20 - 1'"
heal

# The stale and missing faults the README names: a patch of the virtual UGV, and the system monitor stopped
# without ending.
inject '{"publish": {"driver_state": false}}'
wait_for "PLATFORM_DRIVER_STATE_STALE is confirmed when the virtual UGV stops the driver state" 60 \
  "[ \"\$(fault_status $RID PLATFORM_DRIVER_STATE_STALE)\" = CONFIRMED ]"
inject '{"publish": {"driver_state": true}}'
wait_for "PLATFORM_DRIVER_STATE_STALE heals when it publishes again" 60 "[ \"\$(fault_status $RID PLATFORM_DRIVER_STATE_STALE)\" = HEALED ]"
"${SIM[@]}" exec -T medkit pkill -STOP -f 'lib/husarion_ugv_diagnostics/system_monitor' || die "the system monitor was not found"
wait_for "COMPUTER_STATUS_STALE is confirmed while the system monitor is stopped" 60 \
  "[ \"\$(fault_status ${RID}_computer COMPUTER_STATUS_STALE)\" = CONFIRMED ]"
check "the container still runs" "[ \"\$(docker inspect -f '{{.State.Status}}' \"\$(\"\${SIM[@]}\" ps -q medkit)\")\" = running ]"
"${SIM[@]}" exec -T medkit pkill -CONT -f 'lib/husarion_ugv_diagnostics/system_monitor' || die "the system monitor was not found"
wait_for "COMPUTER_STATUS_STALE heals when it runs again" 60 "[ \"\$(fault_status ${RID}_computer COMPUTER_STATUS_STALE)\" = HEALED ]"
if [ "$MODEL" = panther ]; then
  inject '{"drivers": {"rear": null}}'
  wait_for "REAR_DRIVER_STATE_MISSING is confirmed when the rear driver is removed from the messages" 60 \
    "[ \"\$(fault_status ${RID}_rear_driver REAR_DRIVER_STATE_MISSING)\" = CONFIRMED ]"
  settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"
  wait_for "REAR_DRIVER_STATE_MISSING heals when the rear driver is back" 60 \
    "[ \"\$(fault_status ${RID}_rear_driver REAR_DRIVER_STATE_MISSING)\" = HEALED ]"
fi

# The recording settings reach the fault manager as given, also below a tenth.
param_of() { "${SIM[@]}" exec -T medkit bash -c "source /opt/ros/jazzy/setup.bash && ros2 param get /fault_manager $1" | sed -n 's/^Double value is: //p'; }
export HUSARION_SIM_BAG_BEFORE=.04
settings_up .04 .04
check "the fault manager has the pre-fault window .04" "[ \"\$(param_of snapshots.rosbag.duration_sec)\" = 0.04 ]"
check "the fault manager has the post-fault window .04" "[ \"\$(param_of snapshots.rosbag.duration_after_sec)\" = 0.04 ]"
check "the fault manager has the cooldown .04" "[ \"\$(param_of snapshots.recapture_cooldown_sec)\" = 0.04 ]"
# A setting the sim or the fault manager cannot honour is refused at start.
refused() { # <setting> <value>: the container exits 2 and names the setting
  local out rc=0
  out=$(timeout 60 "${SIM[@]}" run --rm -T --name "$PROJECT-refuse" -e "$1=$2" medkit 2>&1) || rc=$?
  docker rm -f "$PROJECT-refuse" >/dev/null 2>&1 || true
  [ "$rc" = 2 ] && grep -q "$1" <<<"$out"
}
check "a window past the upper bound is refused at start" "refused HUSARION_SIM_BAG_AFTER 61"
check "a window that is not a number is refused at start" "refused HUSARION_SIM_BAG_AFTER abc"
check "a pre-fault window of 0 is refused at start" "refused HUSARION_SIM_BAG_BEFORE 0"
check "a window with 7 decimals is refused at start" "refused HUSARION_SIM_BAG_AFTER 1.1234567"
check "a negative cooldown is refused at start" "refused HUSARION_SIM_BAG_COOLDOWN -1"
check "a clock wait of 0 is refused at start" "refused HUSARION_SIM_CLOCK_WAIT_S 0"
check "a clock wait of 3601 is refused at start" "refused HUSARION_SIM_CLOCK_WAIT_S 3601"
check "a clock wait that is not a number is refused at start" "refused HUSARION_SIM_CLOCK_WAIT_S abc"
check "a clock wait of 20 digits is refused at start" "refused HUSARION_SIM_CLOCK_WAIT_S 18446744073709551617"
check "a cooldown past the upper bound is refused at start" "refused HUSARION_SIM_BAG_COOLDOWN 3601"
check "a pre-fault window past the upper bound is refused at start" "refused HUSARION_SIM_BAG_BEFORE 99999999999999999999"
check "a negative bag limit is refused at start" "refused HUSARION_SIM_BAG_MAX_PER_FAULT -1"
check "a fractional bag limit is refused at start" "refused HUSARION_SIM_BAG_MAX_PER_FAULT 3.5"
check "a bag limit that is not a number is refused at start" "refused HUSARION_SIM_BAG_MAX_PER_FAULT abc"
check "a bag limit of 1000000 is refused at start" "refused HUSARION_SIM_BAG_MAX_PER_FAULT 1000000"
check "a bag limit of 20 digits is refused at start" "refused HUSARION_SIM_BAG_MAX_PER_FAULT 18446744073709551617"
# A setting that passes the checks lets the start go on to the wait for /clock (no Gazebo, no network).
accepted() { # <setting> <value>
  (export "$1=$2"; clock_wait_start 3600)
  wait_for "a start with $1=$2 passes the checks and waits for /clock" 60 "docker logs $CLOCK_NAME 2>&1 | grep -q \"waiting for Gazebo's /clock\""
  docker stop -t 20 "$CLOCK_NAME" >/dev/null
  docker rm -f "$CLOCK_NAME" >/dev/null
}
accepted HUSARION_SIM_BAG_MAX_PER_FAULT 0
accepted HUSARION_SIM_BAG_MAX_PER_FAULT 999999
export HUSARION_SIM_BAG_BEFORE=$DEFAULT_BEFORE
settings_up "$DEFAULT_AFTER" "$DEFAULT_COOLDOWN"
fi

# ===========================================================================
# The agent starts with a plain up, opens no connection until it is paired, and one setting
# turns it off. Pairing and the connection to a platform are not run here: they need an
# account.
log "agent: on by default, idle until paired, off with HUSARION_SIM_AGENT=0"
agent_cid() { "${SIM[@]}" ps -q agent; }
agent_cid_all() { "${SIM[@]}" ps -aq agent; }
# True when the list of agent containers was read and is empty.
agent_none() {
  local ids
  ids=$(agent_cid_all) || return 1
  [ -z "$ids" ]
}
# Established TCP sockets (state 01) in the agent container's network namespace.
agent_connections() {
  local sockets
  sockets=$("${SIM[@]}" exec -T agent bash -c 'cat /proc/net/tcp /proc/net/tcp6') || return 1
  awk '$4 == "01"' <<<"$sockets" | wc -l
}
# Processes of the agent binary; the bracket keeps the pattern from matching this command's own line.
agent_processes() { "${SIM[@]}" exec -T agent bash -c "grep -l '[s]elfpatch-agent' /proc/[0-9]*/cmdline 2>/dev/null | wc -l"; }
agent_log() { "${SIM[@]}" logs --no-log-prefix agent 2>&1; }

"${SIM[@]}" up -d >/dev/null 2>&1 || die "a plain up did not start the example"
wait_for "a plain up started the agent" 120 "[ \"\$(docker inspect -f '{{.State.Status}}' \"\$(agent_cid)\")\" = running ]"
wait_for "the agent log says how to pair" 30 "agent_log | grep -q 'agent pair --medkit-url http://medkit:8080'"
check "the agent log says how to turn it off" "agent_log | grep -q 'HUSARION_SIM_AGENT=0 docker compose up -d'"
check "the agent log is those two lines" "[ \"\$(agent_log | grep -c '^selfpatch agent:')\" = 2 ]"
check "the unpaired agent has no established connection" "[ \"\$(agent_connections)\" = 0 ]"
check "the unpaired agent runs no agent process" "[ \"\$(agent_processes)\" = 0 ]"
rc=0
out=$("${SIM[@]}" run --rm -T agent status 2>&1) || rc=$?
check "the agent subcommands reach the agent: status of an unpaired device exits 3" "[ \"$rc\" = 3 ]"
check "and says it is not paired" "grep -q 'not paired' <<<\"\$out\""
check "the idle agent still has no connection and no agent process" \
  "[ \"\$(agent_connections)\" = 0 ] && [ \"\$(agent_processes)\" = 0 ]"

# A stop of the whole stack stops Medkit before Gazebo, so a recording that is open keeps Gazebo's /clock
# to the end of its window.
settings_up 20 "$DEFAULT_COOLDOWN"
KNOWN=$(bag_ids "$DRV_ID")
raise
confirmed "stop of the whole stack"
MEDKIT_CID=$("${SIM[@]}" ps -q medkit)
GAZEBO_CID=$("${SIM[@]}" ps -q gazebo)
"${SIM[@]}" stop >/dev/null 2>&1 || die "the stack did not stop"
finished_at() { date -d "$(docker inspect -f '{{.State.FinishedAt}}' "$1")" +%s%N; }
check "Medkit stopped before Gazebo" "[ \"\$(finished_at $MEDKIT_CID)\" -le \"\$(finished_at $GAZEBO_CID)\" ]"
"${SIM[@]}" up -d >/dev/null 2>&1 || die "the stack did not start again"
medkit_back
wait_for "the recording cut by the stop of the stack is listed" "$(bag_wait)" "[ -n \"\$(new_bag)\" ]"
bag=$(new_bag)
check "it holds driver states to the end of the 20 s window after the confirmation" \
  "jq -ne --argjson l \"\$(bag_last_epoch $bag $TOPIC/hardware/robot_driver_state)\" --argjson c \"\${bag##*_}\" '\$l >= \$c / 1000 + 20 - 1'"
heal

export HUSARION_SIM_AGENT=0
"${SIM[@]}" up -d >/dev/null 2>&1 || die "up with HUSARION_SIM_AGENT=0 failed"
check "with HUSARION_SIM_AGENT=0 the agent container is gone" agent_none
check "the example is still up without it" "gw health"
"${SIM[@]}" up -d >/dev/null 2>&1 || die "the second up with HUSARION_SIM_AGENT=0 failed"
check "a second up with HUSARION_SIM_AGENT=0 starts no agent" agent_none
unset HUSARION_SIM_AGENT

log "$PASSED passed, 0 failed"
