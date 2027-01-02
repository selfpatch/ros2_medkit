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

# Integration suite for the Husarion UGV gateway plugin. Per scenario one
# container runs the real gateway with the plugin loaded and the real fault
# manager; a virtual UGV (test/sim/virtual_ugv.py) runs as its own process in the
# same container and publishes the driver's topics at the driver's rate. Every
# assertion is an HTTP call to the gateway, polled with a deadline. Nothing waits
# a fixed time: a check that something does NOT happen first waits for the sign
# that the plugin processed the message.
#
# Scenarios (stages):
#   1  panther: tree, first-message flag, e-stop and io before start, data values,
#      heal, one FAILED for a held flag, flapping, occurrences, many flags, unknown
#      driver
#   2  no driver traffic: tree exists, "no data yet", stale fault and its heal,
#      stop and resume of the topic
#   3  stale_timeout_ms endpoints, accepted and refused
#   4  default fault manager config: a fault stays CONFIRMED after the flag falls
#   5  lynx
#   6  catalogue overrides
#   7  refused configurations
#   8  namespaced topics and a custom robot id, with a second UGV on the default
#      topics that must not be read
#   9  stale_timeout_ms acts (measured delay at two values), a healthy 20 Hz
#      publisher raises no stale fault at the range minimum
#  10  reporter model: acknowledge while the flag is held, gateway restart with
#      a fallen flag, fault manager restart (memory) and kill (sqlite), the
#      fault manager's own healing and confirmation thresholds
#  11  report_interval_ms: the report period, its range
#  12  requests at the report_fault service, measured by a counting relay
#  13  the virtual UGV refuses a patch that removes a key it needs
#  14  catalogue, panther: every flag of the installed husarion_ugv_msgs raised and
#      cleared on front and rear, code and severity from the design page
#  15  catalogue, lynx: the same for the default driver
#  16  35 flags raised in one message are all CONFIRMED within one ack timeout
#  17  a driver missing from the messages, stale battery and system_status, cached flags of a
#      stale source, the receive time of the data items
#  18  edges are reported at most once per flag and report interval
#  19  a gateway restart while a source is down or a driver is missing heals nothing
#  20  battery health UNKNOWN is no reading: the health flags keep their state and are not reported
#  21  the first message after a stale period decides which drivers are missing
#
# HUSARION_IT_CPUS=<n> limits the CPUs of each box (a slow runner). HUSARION_IT_LATE_READ=first|all
# makes stage 21 read the relay late on its first attempt of a case, or on every attempt.
# HUSARION_IT_DISTRO=jazzy|humble picks the ROS distribution. HUSARION_IT_MUTATE=per_message
# builds a plugin that reports every message and is expected to turn the
# "one FAILED" checks red. HUSARION_IT_KEEP_GOING=1 records a failed check and
# carries on. HUSARION_IT_STAGES="1 3" runs only those stages.
#
# Requires: docker, jq, curl is used inside the containers. Bind mounts are not
# used: files go in with docker cp, output comes out with docker logs.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PLUGIN_DIR="$(dirname "$SCRIPT_DIR")"
REPO_ROOT="$(cd "$PLUGIN_DIR/../../.." && pwd)"
DESIGN="$PLUGIN_DIR/design/index.rst"
T_SUITE_START=$(date +%s)

DISTRO="${HUSARION_IT_DISTRO:-jazzy}"
case "$DISTRO" in
  jazzy | humble) ;;
  *) echo "HUSARION_IT_DISTRO must be jazzy or humble" >&2; exit 2 ;;
esac
MUTATE="${HUSARION_IT_MUTATE:-none}"
RUN_ID="${HUSARION_IT_RUN_ID-$$}"
RUN_TAG=$(printf '%s' "$RUN_ID" | tr -cd 'a-zA-Z0-9_.-')
[ -n "$RUN_TAG" ] || { echo "HUSARION_IT_RUN_ID has no usable character" >&2; exit 2; }
IMAGE="husarion-it:$RUN_TAG-$DISTRO-$MUTATE"
STAGES="${HUSARION_IT_STAGES:-1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21}"
# ROS domain of box number $2 in a run tagged $1: always 1-100, clear of the
# kernel's ephemeral port range and below Fast DDS's limit of 232.
domain_of() { echo $(( 1 + ($(printf '%s' "$1" | cksum | cut -d' ' -f1) + $2) % 100 )); }
if [ "${HUSARION_IT_DOMAIN_SWEEP:-0}" = 1 ]; then
  # Every domain the real function returns, for many tags and box numbers, must lie in 1-100.
  bad=0
  for i in $(seq 1 300); do
    for seq_no in $(seq 1 25); do
      d=$(domain_of "run$i" "$seq_no")
      if [ "$d" -lt 1 ] || [ "$d" -gt 100 ]; then bad=$((bad + 1)); fi
    done
  done
  echo "domain sweep: $bad of 7500 domains outside 1-100"
  [ "$bad" = 0 ]
  exit
fi

PASS=0
FAILS=()
BOX_SEQ=0
C=""
declare -a BOXES=()
BUILD_TMP=""

log() { echo "[husarion-it $RUN_ID] $*"; }
ok() { PASS=$((PASS + 1)); echo "  PASS: $*"; }
dump_logs() {
  [ -n "$C" ] || return 0
  docker ps -a --format '{{.Names}}' | grep -q "^$C\$" || return 0
  echo "--- $C: $(docker inspect -f '{{.State.Status}} exit={{.State.ExitCode}}' "$C") ---" >&2
  docker logs "$C" 2>&1 | tail -40 >&2
}
die() {
  echo "  FAIL: $*" >&2
  if [ "${HUSARION_IT_KEEP_GOING:-0}" = 1 ]; then
    FAILS+=("$*")
    return 0
  fi
  dump_logs
  DIED=1
  exit 1
}
cleanup() {
  local b
  for b in "${BOXES[@]:-}"; do
    if [ -n "$b" ]; then docker rm -f "$b" >/dev/null 2>&1 || true; fi
  done
  [ -z "$BUILD_TMP" ] || rm -rf "$BUILD_TMP"
  if [ "${HUSARION_IT_KEEP_IMAGE:-0}" != 1 ]; then
    docker rmi "$IMAGE" >/dev/null 2>&1 || true
  fi
}
on_exit() {
  local rc=$?
  set +e +o pipefail
  if [ "$rc" -ne 0 ] && [ -z "${DIED:-}" ]; then
    echo "  ABORTED with status $rc" >&2
    dump_logs
  fi
  cleanup
}
trap on_exit EXIT

# ---------------------------------------------------------------------------
# Polling and assertions. The sleep is the polling helper's own. The timeout is wall time,
# whatever one evaluation of the condition costs.
wait_for() {
  local desc="$1" timeout="$2" cmd="$3" end
  end=$(($(date +%s%N) + timeout * 1000000000))
  while :; do
    if eval "$cmd" >/dev/null 2>&1; then
      ok "$desc"
      return 0
    fi
    [ "$(date +%s%N)" -lt "$end" ] || break
    sleep 0.25
  done
  eval "$cmd" || true
  die "$desc (timed out after ${timeout}s)"
}
# True when the command exists and fails: a check of a negative needs the command to run and say no.
fails() { type "$1" >/dev/null 2>&1 && ! "$@"; }
check() {
  if eval "$2" >/dev/null 2>&1; then
    ok "$1"
  else
    die "$1"
  fi
}

# ---------------------------------------------------------------------------
# The rows of the csv-tables in a section of the design page, as "| a | b | c |" lines with
# single backticks. The section ends at the next heading of the same or a higher level.
rst_rows() { # <section title>
  python3 - "$DESIGN" "$1" <<'PY'
import csv
import re
import sys

lines = open(sys.argv[1]).read().split("\n")
RANK = {"=": 0, "-": 1, "~": 2}


def rank(i):
    if i + 1 < len(lines) and lines[i] and not lines[i].startswith(" "):
        m = re.fullmatch(r"([=\-~])\1{2,}", lines[i + 1])
        if m and len(lines[i + 1]) >= len(lines[i]):
            return RANK[m.group(1)]
    return None


start = next(i for i in range(len(lines)) if lines[i] == sys.argv[2] and rank(i) is not None)
level = rank(start)
i = start + 2
in_table = False
while i < len(lines):
    r = rank(i)
    if r is not None and r <= level:
        break
    line = lines[i]
    if line.startswith(".. csv-table::"):
        in_table = True
    elif in_table and line.startswith("   ") and line.strip() and not line.strip().startswith(":"):
        cells = next(csv.reader([line.strip()], skipinitialspace=True))
        print("| " + " | ".join(c.replace("``", "`") for c in cells) + " |")
    elif line and not line.startswith(" "):
        in_table = False
    i += 1
PY
}

# ---------------------------------------------------------------------------
# Image: gateway and fault manager built from this tree + the plugin + the publisher.
build_image() {
  log "build $IMAGE from the tree at $REPO_ROOT (mutation: $MUTATE)"
  BUILD_TMP=$(mktemp -d)
  docker build -q -f "$PLUGIN_DIR/docker/Dockerfile.it" \
    --build-arg ROS_DISTRO_NAME="$DISTRO" \
    --build-arg MUTATE="$MUTATE" -t "$IMAGE" "$REPO_ROOT" >/dev/null || die "image build failed"
  local c
  c=$(docker create "$IMAGE")
  docker cp "$c:/opt/husarion/build.log" "$BUILD_TMP/build.log" >/dev/null
  docker cp "$c:/opt/husarion/dynsyms.txt" "$BUILD_TMP/dynsyms.txt" >/dev/null
  docker rm -f "$c" >/dev/null
  if grep -E '/ros2_medkit_husarion_ugv/(src|include)/[^ ]*: warning:' "$BUILD_TMP/build.log" >/dev/null; then
    grep -E '/ros2_medkit_husarion_ugv/(src|include)/[^ ]*: warning:' "$BUILD_TMP/build.log" | head -5 >&2
    die "the plugin sources compile with warnings"
  else
    ok "the plugin sources compile without a warning on $DISTRO"
  fi
  local sym
  for sym in create_plugin plugin_api_version get_introspection_provider get_data_provider; do
    if grep -Eq " T ${sym}\$" "$BUILD_TMP/dynsyms.txt"; then
      ok "the plugin exports $sym"
    else
      die "the plugin does not export $sym"
    fi
  done
}

# ---------------------------------------------------------------------------
# A box is one container: fault manager + gateway + publishers. Settings are
# read from these variables, reset by box_start.
PLUGIN_CFG=""            # plugin parameter lines, without the plugins.husarion. prefix
FM_ARGS_V="-p healing_enabled:=true -p healing_threshold:=0"
NO_FM_V=0
GO_NOW=1
RELAY_V=0
RELAY_DELAY_V=0

box_start() {
  local name="$1" f
  BOX_SEQ=$((BOX_SEQ + 1))
  C="hit-$RUN_TAG-$BOX_SEQ-$name"
  BOXES+=("$C")
  f=$(mktemp)
  {
    echo "ros2_medkit_gateway:"
    echo "  ros__parameters:"
    echo "    server:"
    echo "      host: \"127.0.0.1\""
    echo "      port: 8080"
    echo "    plugins: [\"husarion\"]"
    echo "    plugins.husarion.path: \"/opt/husarion/libros2_medkit_husarion_ugv.so\""
    # A box with the relay counts requests exactly, so a report must not be resent. The reporter
    # resends a report it has no answer for after ack_timeout_sec (0.5 s by default). On a loaded
    # runner the gateway handles the answers to a burst of reports later than that, and the relay
    # counts the resends as requests. The relay answers at once, so 10 s otherwise only delays the
    # first send of a report that waited for the relay to start, by 10 to 20 s.
    if [ "$RELAY_V" = 1 ]; then
      echo "    fault_reporter.delivery.ack_timeout_sec: 10.0"
    fi
    if [ -n "$PLUGIN_CFG" ]; then
      while IFS= read -r line; do
        [ -n "$line" ] && echo "    plugins.husarion.$line"
      done <<<"$PLUGIN_CFG"
    fi
  } >"$f"
  docker create --name "$C" ${HUSARION_IT_CPUS:+--cpus "$HUSARION_IT_CPUS"} -e ROS_DISTRO_NAME="$DISTRO" -e ROS_DOMAIN_ID="$(domain_of "$RUN_TAG" "$BOX_SEQ")" \
    -e ROS_LOCALHOST_ONLY=1 -e FM_ARGS="$FM_ARGS_V" -e NO_FM="$NO_FM_V" -e RELAY="$RELAY_V" -e RELAY_DELAY_S="$RELAY_DELAY_V" \
    -e RELAY_COUNTS_URL="http://localhost:8080/api/v1/components/$RID/data/fault_report_counts" "$IMAGE" /opt/husarion/entry.sh >/dev/null
  chmod a+r "$f"
  docker cp "$f" "$C:/tmp/gateway_params.yaml" >/dev/null
  rm -f "$f"
  docker start "$C" >/dev/null
  [ "$GO_NOW" = 1 ] && gateway_go
  return 0
}
gateway_go() { docker exec "$C" touch /tmp/go; }
box_reset() {
  PLUGIN_CFG=""
  FM_ARGS_V="-p healing_enabled:=true -p healing_threshold:=0"
  NO_FM_V=0
  GO_NOW=1
  RELAY_V=0
  RELAY_DELAY_V=0
}
box_stop() { [ -z "$C" ] || docker rm -f "$C" >/dev/null 2>&1 || true; }

api() { docker exec "$C" curl -sf --connect-timeout 5 --max-time 10 "localhost:8080/api/v1/$1"; }
api_delete() { docker exec "$C" curl -sf -X DELETE --connect-timeout 5 --max-time 10 "localhost:8080/api/v1/$1"; }
code_of() { docker exec "$C" curl -s -o /dev/null -w '%{http_code}' --connect-timeout 5 --max-time 10 "localhost:8080/api/v1/$1"; }
gw_log() { docker logs "$C" 2>&1; }
# Seconds since the box started.
box_uptime() {
  local started
  started=$(docker inspect -f '{{.State.StartedAt}}' "$C")
  echo $(($(date +%s) - $(date -d "$started" +%s)))
}
gateway_up() { api health >/dev/null; }

# Stop and start the fault manager and the gateway inside the box. Their output
# goes to the container's stdout, so docker logs keeps showing it.
# shellcheck disable=SC2016
SRC_ROS='source /opt/ros/"$ROS_DISTRO_NAME"/setup.bash; source /home/medkit/ws/install/setup.bash'
proc_stop() { docker exec "$C" pkill "-$1" -f "$2" || true; }
# True when the box runs and no process matches.
proc_gone() { [ "$(docker inspect -f '{{.State.Running}}' "$C")" = true ] && ! docker exec "$C" pgrep -f "$1" >/dev/null; }
gateway_stop() {
  proc_stop INT gateway_node
  wait_for "the gateway stopped" 30 "proc_gone gateway_node"
}
gateway_start() {
  docker exec -d "$C" bash -c "$SRC_ROS; exec ros2 run ros2_medkit_gateway gateway_node --ros-args --params-file /tmp/gateway_params.yaml >/proc/1/fd/1 2>&1"
}
fm_stop() { # <signal>
  proc_stop "$1" fault_manager_node
  wait_for "the fault manager stopped" 30 "proc_gone fault_manager_node"
}
fm_start() { # <ros args>
  [ "$RELAY_V" = 1 ] && set -- "$1 -r /fault_manager/report_fault:=/fault_manager_real/report_fault"
  docker exec -d "$C" bash -c "$SRC_ROS; exec ros2 run ros2_medkit_fault_manager fault_manager_node --ros-args $1 >/proc/1/fd/1 2>&1"
}

# Virtual UGV as its own process: ugv_start <label> [publisher args].
ugv_start() {
  local label="$1"
  shift
  docker exec -d "$C" bash -c 'source /opt/ros/"$ROS_DISTRO_NAME"/setup.bash; source /home/medkit/ws/install/setup.bash;
    exec python3 /opt/husarion/virtual_ugv.py --ctl-dir /tmp/ctl_'"$label"' "$@" > /tmp/ugv_'"$label"'.log 2>&1' _ "$@"
  wait_for "virtual UGV '$label' is up" 30 "docker exec $C test -d /tmp/ctl_$label"
}
# Hands a JSON merge patch to the publisher and waits until it consumed it. PATCH_NAME is the patch's file name.
ugv_send() {
  local label="$1" json="$2"
  PATCH_NAME=$(date +%s%N)
  docker exec -i "$C" bash -c 'd=/tmp/ctl_'"$label"'; t=$d/.tmp$$; cat > $t; mv $t $d/'"$PATCH_NAME"'.json' <<<"$json"
  wait_for "patch consumed by '$label'" 10 "[ \"\$(docker exec $C sh -c 'ls /tmp/ctl_$label/*.json /tmp/ctl_$label/*.claimed 2>/dev/null | wc -l')\" = 0 ]"
}
# Prints the reason the publisher gave for the last patch, or REJECTION_NONE when it applied it.
REJECTION_NONE=__applied__
patch_outcome() { # <label>
  docker exec "$C" sh -c "cat /tmp/ctl_$1/$PATCH_NAME.rejected 2>/dev/null || echo $REJECTION_NONE"
}
# Apply a JSON merge patch. The step fails when the publisher refuses the patch.
ugv_patch() {
  local label="$1" outcome
  ugv_send "$@"
  outcome=$(patch_outcome "$label") || { die "reading the outcome of the patch for '$label' failed"; return 0; }
  [ "$outcome" = "$REJECTION_NONE" ] || die "the virtual UGV '$label' refused the patch $2: $outcome"
}
# Send a patch the publisher must refuse.
ugv_patch_refused() {
  local label="$1" outcome
  ugv_send "$@"
  outcome=$(patch_outcome "$label") || { die "reading the outcome of the patch for '$label' failed"; return 0; }
  if [ "$outcome" = "$REJECTION_NONE" ]; then
    die "the virtual UGV '$label' applied the patch $2"
  else
    ok "the virtual UGV '$label' refused the patch $2: $outcome"
  fi
}

# ---------------------------------------------------------------------------
# Entity and fault helpers. RID is the robot id of the scenario.
RID=husarion_ugv
ids() { # <robot id> sets PLAT FRONT REAR DEF BAT COMP
  PLAT="$1"; FRONT="$1_front_driver"; REAR="$1_rear_driver"; DEF="$1_default_driver"
  BAT="$1_battery"; COMP="$1_computer"
}
# Sub-components are not in the top-level list, so the id is addressed directly.
has_component() { [ "$(code_of "components/$1")" = 200 ]; }
no_component() { [ "$(code_of "components/$1")" = 404 ]; }
# True when no component of the plugin is listed, under any robot id: the platform component is named "Husarion <model>".
no_plugin_entity() { api components | jq -e '[.items[] | select(.name | startswith("Husarion"))] | length == 0'; }
# True when the components request succeeded and a component of the plugin is listed.
plugin_entity_listed() { api components | jq -e '[.items[] | select(.name | startswith("Husarion"))] | length > 0'; }
# Prints the fault, or nothing when the list has no such fault. Fails unless the answer is a 200 with an items array.
fault_item() {
  local body
  body=$(api "components/$1/faults?status=all") || return 1
  jq -e '.items | type == "array"' <<<"$body" >/dev/null || return 1
  jq -c --arg c "$2" '[.items[] | select(.fault_code == $c)][0] // empty' <<<"$body"
}
fault_status() {
  local item
  item=$(fault_item "$1" "$2") || { echo unreachable; return 1; }
  [ -n "$item" ] || { echo absent; return 0; }
  jq -r '.status' <<<"$item"
}
fault_is() { [ "$(fault_status "$1" "$2")" = "$3" ]; }
# True when the faults request succeeded and the fault does not have the status (an absent fault does not).
fault_not() { # <component> <code> <status>
  local status
  status=$(fault_status "$1" "$2") || return 1
  [ "$status" != "$3" ]
}
# True when the faults request succeeded and the fault's field is set and differs from the given value.
fault_field_differs() { # <component> <code> <field> <value>
  local item value
  item=$(fault_item "$1" "$2") || return 1
  value=$(jq -r ".$3" <<<"$item") || return 1
  [ -n "$value" ] && [ "$value" != "null" ] && [ "$value" != "$4" ]
}
fault_absent() {
  local item
  item=$(fault_item "$1" "$2") || return 1
  [ -z "$item" ]
}
fault_field() { fault_item "$1" "$2" | jq -r ".$3"; }
# Data value of an item: the single read carries it as .data (the list items carry .value).
data_value() { api "components/$1/data/$2" | jq -c '.data'; }
data_is() { [ "$(data_value "$1" "$2")" = "$3" ]; }
msg_count() { data_value "$PLAT" driver_state_messages; }
# Wait until the plugin processed $2 more driver state messages than now.
wait_messages() {
  local base target
  base=$(msg_count)
  target=$((base + $1))
  wait_for "the plugin processed $1 more driver state messages" 60 "[ \"\$(msg_count)\" -ge $target ]"
}
# Calls of report() the plugin made for a code: its own count, in the platform data.
report_count() { # <FAILED|PASSED> <code>
  local key=failed
  [ "$1" = PASSED ] && key=passed
  data_value "$PLAT" fault_report_counts | jq -r --arg c "$2" --arg k "$key" '.[$c][$k] // 0'
}
# Requests that arrived at the report_fault service (box started with RELAY_V=1).
relay_json() { docker exec "$C" cat /tmp/relay.json; }
relay_total() { # <failed|passed>
  relay_json | jq -r --arg k "$1" '.total[$k]'
}
relay_count() { # <failed|passed> <code>
  relay_json | jq -r --arg k "$1" --arg c "$2" '.codes[$c][$k] // 0'
}
# The reporter's filter holds back the first two PASSED calls of a code. The relay reads the plugin's
# call count of a code when the first PASSED request of it arrives (first_passed_calls); the plugin
# counts a call before its report tick ends and the read waits for the tick, so the value is the
# number of the call that was delivered or later. True when every code the plugin has called three
# times has had a PASSED delivered.
codes_called_thrice_delivered() {
  local relay counts
  relay=$(relay_json) || return 1
  counts=$(data_value "$PLAT" fault_report_counts) || return 1
  jq -en --argjson r "$relay" --argjson p "$counts" '
    [$p | to_entries[] | select(.value.passed >= 3) | .key] as $late
    | ($r.first_passed_calls // {}) as $f
    | ($late | length) > 0 and all($late[]; . as $c | $f | has($c))'
}
# True when no read of the plugin count for a first delivery failed.
first_delivery_reads_ok() {
  relay_json | jq -e '(.first_passed_read_errors // {}) | length == 0' >/dev/null
}
# True when the relay has a read for every code it delivered a PASSED for, and every first delivery
# came at the plugin's call 3 or later.
first_deliveries_after_filter() {
  local relay
  relay=$(relay_json) || return 1
  jq -en --argjson r "$relay" '
    ($r.first_passed_calls // {}) as $f
    | ($f | length) > 0 and all($f[]; . != null and . >= 3)
      and all($r.codes | to_entries[] | select((.value.passed // 0) > 0) | .key; $f[.] != null)'
}
# Delivered requests of the seven battery health codes.
battery_health_delivered() {
  relay_json | jq -r '[.codes | to_entries[] | select(.key | startswith("BATTERY_") and . != "BATTERY_STATE_STALE") | .value | (.failed // 0) + (.passed // 0)] | add // 0'
}
# "<received> <answered>": requests of a code that arrived at the relay, and requests the fault manager
# has answered.
relay_received_answered() { # <failed|passed> <code>
  relay_json | jq -r --arg k "$1" --arg c "$2" '"\(.codes[$c][$k] // 0) \(.answered.codes[$c][$k] // 0)"'
}
# Reads the requests of a code the fault manager has answered, its fault status and the requests again.
# Succeeds, and sets S to "<answered> <status>", only when no request was in flight at either read, the
# count did not move across the status read, is at least <n> and, when a status is given, the fault has it.
delivered_at_least() { # <failed|passed> <code> <component> <n> [status]
  local c1 st c2
  S=""
  c1=$(relay_received_answered "$1" "$2") || return 1
  st=$(fault_status "$3" "$2") || return 1
  c2=$(relay_received_answered "$1" "$2") || return 1
  [ "$c1" = "$c2" ] && [ "${c1%% *}" = "${c1##* }" ] && [ "${c1##* }" -ge "$4" ] || return 1
  [ -z "${5:-}" ] || [ "$st" = "$5" ] || return 1
  S="${c1##* } $st"
}
# The plugin's count of report() calls over all codes.
plugin_total() { # <failed|passed>
  data_value "$PLAT" fault_report_counts | jq -r --arg k "$1" '[.[][$k] // 0] | add // 0'
}
# True when no fault of the battery component is CONFIRMED.
battery_confirmed_none() { api "components/$BAT/faults?status=all" | jq -e '[.items[] | select(.status == "CONFIRMED")] | length == 0'; }
# Reports of a fault code the plugin logged when its state changed, by kind.
reports_logged() {
  local log
  log=$(gw_log) || return 1
  grep -c "report $1 $2\$" <<<"$log" || true
}

# ===========================================================================
stage_1_panther() {
  log "Stage 1: panther, healing fault manager"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000'
  GO_NOW=0
  box_start panther
  ids husarion_ugv
  # Published before the gateway exists: latched e-stop and io, a flag already
  # true in the first message, and known values.
  ugv_start main --model panther --rate 20 --state '{
    "e_stop": true, "io": {"fan": true, "motor_on": true, "aux_power": false},
    "drivers": {"front": {"voltage": 41.5, "current": 2.25, "temperature": 55.5, "heatsink_temperature": 60.25,
                          "fault_flag": {"overheat": true}},
                "rear": {"voltage": 40.5}},
    "battery": {"voltage": 37.5, "current": -2.5, "temperature": 26.5, "percentage": 0.5, "charge": 12.5,
                "power_supply_health": 1},
    "charging": {"charging": true, "current": 1.5, "current_battery_1": 1.0, "charger_type": 1},
    "system": {"cpu_percent": [1.5, 2.5], "cpu_temp": 48.5, "avg_load_percent": 12.5,
               "ram_usage_percent": 33.5, "disc_usage_percent": 44.5}}'
  wait_for "the virtual UGV published its latched topics" 30 "docker exec $C test -e /tmp/ctl_main/latched_published"
  gateway_go
  wait_for "gateway healthy" 60 gateway_up

  # --- tree
  wait_for "the tree has the platform component $PLAT" 30 "has_component $PLAT"
  for c in "$FRONT" "$REAR" "$BAT" "$COMP"; do
    wait_for "the tree has $c" 30 "has_component $c"
  done
  check "panther has no default driver component" "no_component $DEF"
  log "components: $(api components | jq -c '[.items[].id]'), children of $PLAT: $(api "components/$PLAT/subcomponents" | jq -c '[.items[].id]')"
  check "front driver component belongs under the platform" \
    "api components/$FRONT | jq -e --arg p $PLAT '[.. | strings] | any(. | endswith(\"/components/\" + \$p))'"
  check "battery component belongs under the platform" \
    "api components/$BAT | jq -e --arg p $PLAT '[.. | strings] | any(. | endswith(\"/components/\" + \$p))'"

  # --- first message with a flag already true
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED under the front driver" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  check "its severity is the catalogue's error" "[ \"\$(fault_field $FRONT FRONT_DRIVER_OVERHEAT severity_label)\" = ERROR ]"
  check "it is absent under the rear driver" "fault_absent $REAR FRONT_DRIVER_OVERHEAT"
  check "it is absent under the battery" "fault_absent $BAT FRONT_DRIVER_OVERHEAT"

  # --- data equals what was published
  check "e-stop published before the gateway started is visible" "data_is $PLAT e_stop true"
  check "io_state published before the gateway started is visible: fan" "data_is $PLAT fan true"
  check "io_state: aux_power" "data_is $PLAT aux_power false"
  check "front voltage" "data_is $FRONT voltage 41.5"
  check "front current" "data_is $FRONT current 2.25"
  check "front temperature" "data_is $FRONT temperature 55.5"
  check "front heatsink temperature" "data_is $FRONT heatsink_temperature 60.25"
  check "rear voltage" "data_is $REAR voltage 40.5"
  check "front fault flag set" "[ \"\$(data_value $FRONT fault_flag | jq -c '[.overheat, .undervoltage]')\" = '[true,false]' ]"
  check "battery voltage" "data_is $BAT voltage 37.5"
  check "battery current" "data_is $BAT current -2.5"
  check "battery percentage" "data_is $BAT percentage 0.5"
  check "charging status: charging" "data_is $BAT charging true"
  check "charging status: current" "data_is $BAT charging_current 1.5"
  check "charging status: charger type" "data_is $BAT charger_type 1"
  check "computer cpu_percent" "data_is $COMP cpu_percent '[1.5,2.5]'"
  check "computer cpu_temp" "data_is $COMP cpu_temp 48.5"
  check "computer ram" "data_is $COMP ram_usage_percent 33.5"
  check "computer disc" "data_is $COMP disc_usage_percent 44.5"
  check "an unknown data item is 404" "[ \"\$(code_of components/$FRONT/data/nope)\" = 404 ]"

  # --- items carry readable names, ids stay
  item_name() { api "components/$1/data" | jq -r --arg i "$2" '[.items[] | select(.id == $i)][0].name // "absent"'; }
  check "driver item heatsink_temperature is named Heatsink temperature" "[ \"\$(item_name $FRONT heatsink_temperature)\" = 'Heatsink temperature' ]"
  check "driver item fault_flag is named Fault flags" "[ \"\$(item_name $FRONT fault_flag)\" = 'Fault flags' ]"
  check "driver item channel_1_motor_runtime_error is named Channel 1 runtime errors" \
    "[ \"\$(item_name $FRONT channel_1_motor_runtime_error)\" = 'Channel 1 runtime errors' ]"
  check "battery item charge is named Charge" "[ \"\$(item_name $BAT charge)\" = Charge ]"
  check "computer item cpu_percent is named CPU usage per core" "[ \"\$(item_name $COMP cpu_percent)\" = 'CPU usage per core' ]"
  check "platform item e_stop is named E-stop" "[ \"\$(item_name $PLAT e_stop)\" = E-stop ]"
  check "a unitless item has no unit key in the single read" "api components/$PLAT/data/e_stop | jq -e 'has(\"unit\") | not'"
  check "an item with a unit carries it" "[ \"\$(api components/$FRONT/data/voltage | jq -r .unit)\" = V ]"
  names_differ_from_ids() {
    local c
    for c in "$@"; do
      api "components/$c/data" | jq -e '[.items[] | select(.name == .id)] | length == 0' >/dev/null || return 1
    done
  }
  check "no item of any component is named like its id" "names_differ_from_ids $FRONT $REAR $BAT $COMP $PLAT"
  # The design page's data table is the documented list of ids and names.
  design_names() { # <row of the table>: "id<TAB>name" lines
    python3 - "$(rst_rows Data)" "$1" <<'PY'
import re
import sys

for line in sys.argv[1].splitlines():
    if line.startswith("| %s |" % sys.argv[2]):
        for m in re.finditer(r"`([a-z0-9_]+)`: (.+?)(?=, `|\s*$)", line.split("|")[2].strip()):
            print(m.group(1) + "\t" + m.group(2).strip())
PY
  }
  list_names() { api "components/$1/data" | jq -r '.items[] | "\(.id)\t\(.name)"'; }
  design_matches() { [ -n "$(design_names "$1")" ] && [ "$(design_names "$1" | sort)" = "$(list_names "$2" | sort)" ]; }
  check "the names of the driver items on the design page are the data list's" "design_matches driver $FRONT"
  check "the names of the battery items on the design page are the data list's" "design_matches battery $BAT"
  check "the names of the computer items on the design page are the data list's" "design_matches computer $COMP"
  check "the names of the platform items on the design page are the data list's" "design_matches platform $PLAT"
  check "platform item fault_report_counts is named Fault report counts" "[ \"\$(item_name $PLAT fault_report_counts)\" = 'Fault report counts' ]"
  check "driver item can_error is named CAN error" "[ \"\$(item_name $FRONT can_error)\" = 'CAN error' ]"
  check "battery item current_battery_1 is named Battery 1 current" "[ \"\$(item_name $BAT current_battery_1)\" = 'Battery 1 current' ]"
  check "computer item disc_usage_percent is named Disc usage" "[ \"\$(item_name $COMP disc_usage_percent)\" = 'Disc usage' ]"
  check "a single item read answers {id, data} and no value" \
    "api components/$FRONT/data/heatsink_temperature | jq -e '.id == \"heatsink_temperature\" and .data == 60.25 and (has(\"value\") | not)'"
  check "a single item read keeps unit, category and writable" \
    "api components/$FRONT/data/heatsink_temperature | jq -e '.unit == \"degC\" and .category == \"currentData\" and .writable == false'"
  check "the data list keeps value on its items" \
    "api components/$FRONT/data | jq -e '[.items[] | select(.id == \"heatsink_temperature\")][0] | .value == 60.25 and (has(\"data\") | not)'"
  check "a single item read carries the name too" "api components/$FRONT/data/heatsink_temperature | jq -e '.name == \"Heatsink temperature\"'"

  # --- a patch with integers for float fields is applied as floats and the virtual UGV stays up
  ugv_patch main '{"drivers": {"front": {"temperature": 95}}, "system": {"cpu_percent": [3, 4]}}'
  wait_for "an integer patch of a float field is applied (front temperature 95)" 30 "data_value $FRONT temperature | jq -e '. == 95'"
  wait_for "an integer patch of a float array is applied (cpu_percent [3,4])" 30 "data_value $COMP cpu_percent | jq -e '. == [3, 4]'"
  wait_messages 20
  ugv_patch main '{"drivers": {"front": {"temperature": 55.5}}, "system": {"cpu_percent": [1.5, 2.5]}}'
  wait_for "the virtual UGV still applies patches (front temperature 55.5)" 30 "data_value $FRONT temperature | jq -e '. == 55.5'"

  # --- the flag falls: HEALED
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
  wait_for "the fault is HEALED when the flag falls" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT HEALED"

  # --- a flag held over many messages at 20 Hz: one FAILED
  ugv_patch main '{"drivers": {"rear": {"channel_2_motor_runtime_error": {"motor_stall": true}}}}'
  wait_for "REAR_DRIVER_CH2_MOTOR_STALL is CONFIRMED under the rear driver" 30 "fault_is $REAR REAR_DRIVER_CH2_MOTOR_STALL CONFIRMED"
  check "its severity is the catalogue's error" "[ \"\$(fault_field $REAR REAR_DRIVER_CH2_MOTOR_STALL severity_label)\" = ERROR ]"
  wait_messages 100
  check "held over 100 messages: one occurrence in the fault manager" \
    "[ \"\$(fault_field $REAR REAR_DRIVER_CH2_MOTOR_STALL occurrence_count)\" = 1 ]"
  check "held over 100 messages: the plugin reported it once per interval" \
    "[ \"\$(report_count FAILED REAR_DRIVER_CH2_MOTOR_STALL)\" -lt 40 ]"

  # --- flapping: rise, fall, rise
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overvoltage": true}}}}'
  wait_for "FRONT_DRIVER_OVERVOLTAGE rises: CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERVOLTAGE CONFIRMED"
  T1=$(fault_field "$FRONT" FRONT_DRIVER_OVERVOLTAGE last_occurred)
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overvoltage": false}}}}'
  wait_for "it falls: HEALED" 30 "fault_is $FRONT FRONT_DRIVER_OVERVOLTAGE HEALED"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overvoltage": true}}}}'
  wait_for "the second rise is CONFIRMED again" 30 "fault_is $FRONT FRONT_DRIVER_OVERVOLTAGE CONFIRMED"
  check "the second rise moved last_occurred past the first and past last_passed" \
    "fault_item $FRONT FRONT_DRIVER_OVERVOLTAGE | jq -e --argjson t $T1 '.last_occurred > \$t and .last_occurred > .last_passed'"
  check "a re-rise after HEALED is the same occurrence in the fault manager (occurrence_count 1)" \
    "[ \"\$(fault_field $FRONT FRONT_DRIVER_OVERVOLTAGE occurrence_count)\" = 1 ]"
  # An operator acknowledges a fault whose flag is still true: it comes back as
  # a second occurrence with the next report.
  api_delete "components/$FRONT/faults/FRONT_DRIVER_OVERVOLTAGE" >/dev/null || die "acknowledging the fault failed"
  wait_for "an acknowledged fault with its flag still true is CONFIRMED again with occurrence_count 2" 5 \
    "[ \"\$(fault_field $FRONT FRONT_DRIVER_OVERVOLTAGE occurrence_count)\" = 2 ] && fault_is $FRONT FRONT_DRIVER_OVERVOLTAGE CONFIRMED"

  # --- both drivers, several flags at once
  ugv_patch main '{"drivers": {
      "front": {"fault_flag": {"undervoltage": true}, "script_flag": {"encoder_disconnected": true}},
      "rear": {"fault_flag": {"short_circuit": true}, "channel_1_motor_runtime_error": {"amps_limit_active": true},
               "can_error": true}},
    "platform": {"error": true, "write_pdo_cmds_error": true}}'
  wait_for "REAR_DRIVER_SHORT_CIRCUIT is CONFIRMED" 30 "fault_is $REAR REAR_DRIVER_SHORT_CIRCUIT CONFIRMED"
  check "short_circuit is critical" "[ \"\$(fault_field $REAR REAR_DRIVER_SHORT_CIRCUIT severity_label)\" = CRITICAL ]"
  wait_for "FRONT_DRIVER_UNDERVOLTAGE under the front driver" 30 "fault_is $FRONT FRONT_DRIVER_UNDERVOLTAGE CONFIRMED"
  wait_for "FRONT_DRIVER_ENCODER_DISCONNECTED under the front driver" 30 "fault_is $FRONT FRONT_DRIVER_ENCODER_DISCONNECTED CONFIRMED"
  wait_for "REAR_DRIVER_CH1_AMPS_LIMIT_ACTIVE under the rear driver" 30 "fault_is $REAR REAR_DRIVER_CH1_AMPS_LIMIT_ACTIVE CONFIRMED"
  check "amps_limit_active is a warning" "[ \"\$(fault_field $REAR REAR_DRIVER_CH1_AMPS_LIMIT_ACTIVE severity_label)\" = WARN ]"
  wait_for "REAR_DRIVER_CAN_ERROR under the rear driver" 30 "fault_is $REAR REAR_DRIVER_CAN_ERROR CONFIRMED"
  wait_for "PLATFORM_WRITE_PDO_CMDS_ERROR under the platform" 30 "fault_is $PLAT PLATFORM_WRITE_PDO_CMDS_ERROR CONFIRMED"
  check "front-only codes are absent under the rear driver" \
    "fault_absent $REAR FRONT_DRIVER_UNDERVOLTAGE && fault_absent $REAR FRONT_DRIVER_ENCODER_DISCONNECTED"
  check "rear-only codes are absent under the front driver" \
    "fault_absent $FRONT REAR_DRIVER_SHORT_CIRCUIT && fault_absent $FRONT REAR_DRIVER_CAN_ERROR && fault_absent $FRONT REAR_DRIVER_CH1_AMPS_LIMIT_ACTIVE"
  check "the aggregate error flag is true in the data" "data_is $PLAT error true"
  check "the aggregate error flag is not a fault" "fault_absent $PLAT PLATFORM_ERROR"

  # --- unknown driver name: counted, logged once, no entity
  ugv_patch main '{"drivers": {"middle": {"voltage": 12.5, "fault_flag": {"overheat": true}}}}'
  wait_for "messages with an unknown driver name are counted" 30 "[ \"\$(data_value $PLAT unknown_driver_messages)\" -ge 50 ]"
  check "an unknown driver creates no entity" "no_component ${RID}_middle_driver"
  check "an unknown driver raises no fault" "fault_absent $PLAT MIDDLE_DRIVER_OVERHEAT"
  check "the unknown name is logged exactly once" \
    "[ \"\$(gw_log | grep -c \"unknown driver name 'middle'\")\" = 1 ]"
  check "the unknown name is listed in the platform data" "data_value $PLAT unknown_driver_names | jq -e 'index(\"middle\") != null'"
  check "the gateway is still running" "gateway_up"
  box_stop
}

stage_2_stale() {
  log "Stage 2: no driver traffic, stale fault"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1000'
  box_start stale
  ids husarion_ugv
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists with the driver down: $FRONT" 30 "has_component $FRONT"
  check "the tree has the other components" "has_component $REAR && has_component $BAT && has_component $COMP && has_component $PLAT"
  check "a value read before any message is an error" "[ \"\$(code_of components/$FRONT/data/voltage)\" -ge 400 ]"
  check "the error says there is no data yet" "api components/$FRONT/data/voltage; docker exec $C curl -s localhost:8080/api/v1/components/$FRONT/data/voltage | grep -qi 'no data yet'"
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED after the timeout" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  check "its severity is error" "[ \"\$(fault_field $PLAT PLATFORM_DRIVER_STATE_STALE severity_label)\" = ERROR ]"
  ugv_start main --model panther --rate 20
  wait_for "the next message heals it" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE HEALED"
  check "after the first message the front voltage reads" "data_value $FRONT voltage | jq -e 'type == \"number\"'"
  # The topic stops and resumes.
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "the topic stops: stale again" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  ugv_patch main '{"publish": {"driver_state": true}}'
  wait_for "the topic resumes: healed again" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE HEALED"
  box_stop
}

stage_3_stale_range() {
  log "Stage 3: stale_timeout_ms endpoints"
  local v
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 100'
  box_start stale_min
  ids husarion_ugv
  wait_for "gateway healthy (stale_timeout_ms 100)" 60 gateway_up
  wait_for "stale_timeout_ms 100 is accepted and the stale fault rises quickly" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  box_stop

  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 3600000'
  box_start stale_max
  wait_for "gateway healthy (stale_timeout_ms 3600000)" 60 gateway_up
  wait_for "stale_timeout_ms 3600000 is accepted: the tree exists" 30 "has_component $PLAT"
  # The start grace (5 s) alone rules out a stale fault until then, so wait until the plugin
  # ran longer than the grace and the default timeout (2 s).
  wait_for "the plugin ran past its start grace and the default stale timeout" 40 "[ \"\$(box_uptime)\" -ge 12 ]"
  check "stale_timeout_ms 3600000 raises no stale fault" "fault_absent $PLAT PLATFORM_DRIVER_STATE_STALE"
  # A check that something is absent fails when the gateway does not answer.
  gateway_stop
  check "a check for an absent fault fails while the gateway is down" "! fault_absent $PLAT PLATFORM_DRIVER_STATE_STALE"
  check "a check for a fault without a status fails while the gateway is down" "fails fault_not $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  check "a check for a changed fault field fails while the gateway is down" "fails fault_field_differs $PLAT PLATFORM_DRIVER_STATE_STALE first_occurred x"
  check "a check for a listed plugin entity fails while the gateway is down" "fails plugin_entity_listed"
  box_stop
  check "a check for a stopped process fails when the box is gone" "fails proc_gone gateway_node"
  check "a count of log lines fails when the box is gone" "fails reports_logged FAILED PLATFORM_DRIVER_STATE_STALE"

  for v in 99 3600001 0 -5; do
    refused_config "stale_timeout_ms" "stale_timeout_ms: $v" "stale_timeout_ms=$v"
  done
  refused_config "stale_timeout_ms" 'stale_timeout_ms: "soon"' 'stale_timeout_ms="soon"'
}

# A refused configuration: the plugin logs an error that names the key and
# publishes no entity.
refused_config() { # <key that must be named> <config line> <label>
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\n'"$2"
  NO_FM_V=1
  box_start refused
  wait_for "gateway healthy with a refused plugin ($3)" 60 gateway_up
  wait_for "the log names '$1' ($3)" 20 "gw_log | grep -i -E 'husarion|plugin' | grep -E \"configure|Invalid|invalid|refus|Unknown|unknown\" | grep -q -F \"$1\""
  check "a refused configuration publishes no entity ($3)" "no_plugin_entity"
  box_stop
}

stage_4_default_fm() {
  log "Stage 4: default fault manager config (no healing)"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000'
  FM_ARGS_V=""
  box_start nohealing
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
  wait_for "the plugin reports the fallen flag as PASSED, every interval" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_OVERHEAT)\" -ge 3 ]"
  wait_messages 40
  check "with the default config the fault stays CONFIRMED after the flag fell" "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  box_stop
}

stage_5_lynx() {
  log "Stage 5: lynx"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "lynx"\nstale_timeout_ms: 5000'
  box_start lynx
  ids husarion_ugv
  ugv_start main --model lynx --rate 20 --state '{"drivers": {"default": {"voltage": 24.5}}}'
  wait_for "gateway healthy" 60 gateway_up
  wait_for "lynx has the default driver component" 30 "has_component $DEF"
  check "lynx has no front or rear driver" "no_component $FRONT && no_component $REAR"
  check "lynx has battery, computer and platform" "has_component $BAT && has_component $COMP && has_component $PLAT"
  wait_for "the default driver voltage reads" 30 "data_is $DEF voltage 24.5"
  ugv_patch main '{"drivers": {"default": {"can_error": true}}}'
  wait_for "DEFAULT_DRIVER_CAN_ERROR under the default driver" 30 "fault_is $DEF DEFAULT_DRIVER_CAN_ERROR CONFIRMED"
  check "it is absent under the platform component" "fault_absent $PLAT DEFAULT_DRIVER_CAN_ERROR"
  box_stop
}

stage_6_catalogue() {
  log "Stage 6: catalogue overrides"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000
catalogue.fault_flag.overheat: "critical"
catalogue.fault_flag.undervoltage: "none"
catalogue.runtime_error.motor_stall: "info"
catalogue.driver.can_error: "warn"
catalogue.battery.cold: "critical"
catalogue.platform.driver_state_stale: "warn"'
  box_start override
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true, "undervoltage": true},
                                          "channel_1_motor_runtime_error": {"motor_stall": true}},
                               "rear": {"can_error": true}},
                   "battery": {"power_supply_health": 6}}'
  wait_for "overheat is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  check "overheat severity is the override: critical" "[ \"\$(fault_field $FRONT FRONT_DRIVER_OVERHEAT severity_label)\" = CRITICAL ]"
  wait_for "motor_stall CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_CH1_MOTOR_STALL CONFIRMED"
  check "motor_stall severity is the override: info" "[ \"\$(fault_field $FRONT FRONT_DRIVER_CH1_MOTOR_STALL severity_label)\" = INFO ]"
  wait_for "can_error CONFIRMED" 30 "fault_is $REAR REAR_DRIVER_CAN_ERROR CONFIRMED"
  check "can_error severity is the override: warn" "[ \"\$(fault_field $REAR REAR_DRIVER_CAN_ERROR severity_label)\" = WARN ]"
  wait_for "BATTERY_COLD CONFIRMED" 30 "fault_is $BAT BATTERY_COLD CONFIRMED"
  check "battery cold severity is the override: critical" "[ \"\$(fault_field $BAT BATTERY_COLD severity_label)\" = CRITICAL ]"
  # none: the same message carried undervoltage true. The data item shows it was read.
  check "the undervoltage flag is true in the data (the message was read)" \
    "data_value $FRONT fault_flag | jq -e '.undervoltage == true'"
  check "a flag set to none raises no fault" "fault_absent $FRONT FRONT_DRIVER_UNDERVOLTAGE"
  check "a flag set to none is not under the platform either" "fault_absent $PLAT FRONT_DRIVER_UNDERVOLTAGE"
  # The default of an untouched flag is unchanged.
  ugv_patch main '{"drivers": {"rear": {"fault_flag": {"mosfet_failure": true}}}}'
  wait_for "an untouched flag keeps its default: mosfet_failure critical" 30 "fault_is $REAR REAR_DRIVER_MOSFET_FAILURE CONFIRMED"
  check "mosfet_failure is critical by default" "[ \"\$(fault_field $REAR REAR_DRIVER_MOSFET_FAILURE severity_label)\" = CRITICAL ]"
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "the stale override applies: warn" 30 "[ \"\$(fault_field $PLAT PLATFORM_DRIVER_STATE_STALE severity_label)\" = WARN ]"
  box_stop
}

stage_7_refused() {
  log "Stage 7: refused configurations"
  refused_config "catalogue.fault_flag.overheating" 'catalogue.fault_flag.overheating: "error"' "unknown flag key"
  refused_config "catalogue.fault_flag.overheat" 'catalogue.fault_flag.overheat: "fatal"' "invalid severity"
  refused_config "catalogue.fault_flag.overheat" 'catalogue.fault_flag.overheat: 3' "severity is not a string"
  refused_config "catalogue.nonsense" 'catalogue.nonsense.overheat: "error"' "unknown group"
  refused_config "model" 'model: "husky"' "unknown model"
  refused_config "robot_id" 'robot_id: "has space"' "bad robot id"
  refused_config "robot_id" 'robot_id: "ugv-7"' "robot id with a hyphen"
  refused_config "namespace" 'namespace: "ugv-7"' "namespace with a hyphen"
  refused_config "namespace" 'namespace: "7ugv"' "namespace with a leading digit"
  refused_config "namespace" 'namespace: "has space"' "namespace with a space"
  refused_config "namespace" 'namespace: "a//b"' "namespace with an empty segment"
  # The gateway caps an entity id at 256 characters. The longest id of a panther
  # is <robot_id>_front_driver, of a lynx <robot_id>_default_driver.
  local longest tooLong
  longest=$(printf 'r%.0s' $(seq 1 243))
  tooLong=${longest}r
  refused_config "robot_id" "robot_id: \"$tooLong\"" "panther robot id 244 characters"
  box_reset
  PLUGIN_CFG=$'robot_id: "'"$longest"$'"\nmodel: "panther"\nstale_timeout_ms: 5000'
  box_start longid
  ids "$longest"
  wait_for "gateway healthy (robot id of 243 characters)" 60 gateway_up
  for c in "$PLAT" "$FRONT" "$REAR" "$BAT" "$COMP"; do
    wait_for "the longest valid robot id: the entity of ${#c} characters exists" 30 "has_component $c"
  done
  box_stop
  longest=$(printf 'r%.0s' $(seq 1 241))
  refused_config "robot_id" "robot_id: \"${longest}r\"
model: \"lynx\"" "lynx robot id 242 characters"
  refused_config "wheels" 'wheels: 4' "unknown option"
}

stage_8_namespace() {
  log "Stage 8: namespaced topics, custom robot id, a second UGV on the default topics"
  box_reset
  PLUGIN_CFG=$'robot_id: "ugv7"\nmodel: "panther"\nnamespace: "ugv7"\nstale_timeout_ms: 5000'
  box_start namespaced
  ids ugv7
  ugv_start own --model panther --rate 20 --namespace ugv7 \
    --state '{"drivers": {"front": {"voltage": 11.5}}, "e_stop": true, "battery": {"voltage": 12.5}}'
  # A second UGV on the driver's default topics: must not be read.
  ugv_start other --model panther --rate 20 --state '{"drivers": {"front": {"voltage": 33.5}}, "e_stop": false, "battery": {"voltage": 34.5}}'
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree uses the custom robot id: $FRONT" 30 "has_component $FRONT"
  check "the default robot id is absent" "no_component husarion_ugv"
  check "the check for a plugin entity sees the accepted plugin" "plugin_entity_listed"
  wait_for "the namespaced front voltage is read" 30 "data_is $FRONT voltage 11.5"
  check "the namespaced battery voltage is read" "data_is $BAT voltage 12.5"
  check "the namespaced latched e-stop is read" "data_is $PLAT e_stop true"
  ugv_patch other '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  ugv_patch own '{"drivers": {"rear": {"fault_flag": {"overheat": true}}}}'
  wait_for "the namespaced UGV's flag raises its fault" 30 "fault_is $REAR REAR_DRIVER_OVERHEAT CONFIRMED"
  check "the UGV on the default topics raised nothing" "fault_absent $FRONT FRONT_DRIVER_OVERHEAT"
  box_stop
}

# CLOCK_MONOTONIC seconds read in the box, the clock the plugin's timers run on.
# The wall clock of a host can step while a stage waits.
box_now() { docker exec "$C" python3 -c 'import time; print(f"{time.monotonic():.6f}")'; }

# A plugin configuration for the stages below.
CFG_BASE=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000'

# The fault manager decides, the plugin reports the state of each flag.
stage_10_reporter_model() {
  log "Stage 10: the plugin reports state, the fault manager decides"
  local t_before

  # Acknowledge while the flag is held: the fault comes back as a new occurrence.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  FM_ARGS_V=""
  box_start ack
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  api_delete "components/$FRONT/faults/FRONT_DRIVER_OVERHEAT" >/dev/null || die "acknowledging the fault failed"
  wait_for "an acknowledged fault whose flag is still true is back as occurrence 2 within two report intervals" 4 \
    "[ \"\$(fault_field $FRONT FRONT_DRIVER_OVERHEAT occurrence_count)\" = 2 ] && fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  box_stop

  # Gateway restart while the flag falls.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  box_start gwrestart
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  gateway_stop
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
  gateway_start
  wait_for "gateway healthy after the restart" 60 gateway_up
  wait_for "the flag fell while the gateway was down: the fault heals" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT HEALED"
  box_stop

  # Fault manager restart, memory storage: a held fault is reported again.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  FM_ARGS_V="-p storage_type:=memory -p healing_enabled:=true -p healing_threshold:=0"
  box_start fmmem
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  t_before=$(fault_field "$FRONT" FRONT_DRIVER_OVERHEAT first_occurred)
  fm_stop TERM
  fm_start "$FM_ARGS_V"
  wait_for "the restarted fault manager holds the held fault again, as a new record" 40 \
    "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED && fault_field_differs $FRONT FRONT_DRIVER_OVERHEAT first_occurred \"$t_before\""
  box_stop

  # Fault manager killed, a flag rises during the outage, sqlite storage.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  FM_ARGS_V="-p storage_type:=sqlite -p database_path:=/tmp/it_fm.db -p healing_enabled:=true -p healing_threshold:=0"
  box_start fmsqlite
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  t_before=$(fault_field "$FRONT" FRONT_DRIVER_OVERHEAT first_occurred)
  fm_stop KILL
  ugv_patch main '{"drivers": {"rear": {"can_error": true}}}'
  wait_for "the plugin read the flag during the outage" 30 "data_is $REAR can_error true"
  fm_start "$FM_ARGS_V"
  wait_for "a flag that rose during the outage is CONFIRMED once the fault manager is back" 40 "fault_is $REAR REAR_DRIVER_CAN_ERROR CONFIRMED"
  check "the fault stored before the kill is still there, with its first occurrence" \
    "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED && [ \"\$(fault_field $FRONT FRONT_DRIVER_OVERHEAT first_occurred)\" = \"$t_before\" ]"
  box_stop

  # The fault manager's own thresholds: healing after 3 PASSED.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  FM_ARGS_V="-p healing_enabled:=true -p healing_threshold:=3"
  box_start healing3
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
  wait_for "healing_threshold 3: the fault heals once the plugin has reported PASSED often enough" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT HEALED"
  check "at least 3 PASSED were reported" "[ \"\$(report_count PASSED FRONT_DRIVER_OVERHEAT)\" -ge 3 ]"
  box_stop

  # The fault manager's own thresholds: confirmation after 3 reports of a WARN flag.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  FM_ARGS_V="-p confirmation_threshold:=-3 -p healing_enabled:=true -p healing_threshold:=0"
  box_start confirm3
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"script_flag": {"amp_limiter": true}}}}'
  wait_for "confirmation_threshold -3: the WARN flag is CONFIRMED" 40 "fault_is $FRONT FRONT_DRIVER_AMP_LIMITER CONFIRMED"
  check "at least 3 reports were made for it" "[ \"\$(report_count FAILED FRONT_DRIVER_AMP_LIMITER)\" -ge 3 ]"
  check "its severity is the catalogue's warn" "[ \"\$(fault_field $FRONT FRONT_DRIVER_AMP_LIMITER severity_label)\" = WARN ]"
  box_stop
}

# report_interval_ms is honoured: the reports of a held flag come once per
# interval. The plugin's count of report() calls is the instrument; the window
# is about 8 s at every interval so the polling error stays small.
report_rate_check() { # <interval ms> <check messages per report: 0|1>
  local ms="$1" n=$((8000 / $1)) c0 c1 m0 m1 t0 t1
  box_reset
  PLUGIN_CFG=$CFG_BASE$'\nreport_interval_ms: '"$ms"
  box_start "rate$ms"
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy (report_interval_ms $ms)" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED (report_interval_ms $ms)" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  c0=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  m0=$(msg_count)
  t0=$(box_now)
  wait_for "$n more reports (report_interval_ms $ms)" 60 "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -ge $((c0 + n)) ]"
  t1=$(box_now)
  c1=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  m1=$(msg_count)
  log "report_interval_ms $ms: $((c1 - c0)) reports and $((m1 - m0)) messages in $(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }') s"
  check "report_interval_ms $ms: the mean report period is the interval" \
    "awk -v a=$t0 -v b=$t1 -v n=$((c1 - c0)) -v ms=$ms 'BEGIN { p = (b - a) / n * 1000; exit !(p >= ms * 0.8 && p <= ms * 1.25) }'"
  if [ "$2" = 1 ]; then
    check "report_interval_ms $ms: many messages per report" "[ $((m1 - m0)) -ge $((3 * (c1 - c0))) ]"
  fi
  check "report_interval_ms $ms: still one occurrence" "[ \"\$(fault_field $FRONT FRONT_DRIVER_OVERHEAT occurrence_count)\" = 1 ]"
  box_stop
}

stage_11_report_interval() {
  log "Stage 11: report_interval_ms"
  report_rate_check 100 0
  report_rate_check 500 1
  report_rate_check 2000 1
  box_reset
  PLUGIN_CFG=$CFG_BASE$'\nreport_interval_ms: 3000'
  box_start rate3000
  wait_for "gateway healthy (report_interval_ms 3000)" 60 gateway_up
  wait_for "report_interval_ms 3000 is accepted: the tree exists" 30 "has_component husarion_ugv"
  box_stop
  local v
  for v in 99 3001 0 -5; do
    refused_config "report_interval_ms" "report_interval_ms: $v" "report_interval_ms=$v"
  done
  refused_config "report_interval_ms" 'report_interval_ms: "often"' 'report_interval_ms="often"'
}

# Counts of the held flag read between two report ticks (the plugin's count is
# the same before and after the relay's): sets COUNT_P and COUNT_R.
counts_read() {
  local a b
  a=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  COUNT_R=$(relay_count failed FRONT_DRIVER_OVERHEAT)
  b=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  COUNT_P=$a
  [ "$a" = "$b" ]
}
# Since the base read, the relay received one request per FAILED call of the plugin.
counts_meet() {
  counts_read && [ $((COUNT_R - BASE_R)) = $((COUNT_P - BASE_P)) ]
}
# The relay drops nothing itself: with the interval at its maximum a report
# tick is far apart from the next, so the plugin's count of FAILED calls of a
# held ERROR flag (every call is a request) and the relay's count must meet.
relay_exact_case() {
  box_reset
  PLUGIN_CFG=$CFG_BASE$'\nreport_interval_ms: 3000'
  RELAY_V=1
  box_start relay_exact
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  # A report made before the reporter has found the service waits for it: start counting after the first
  # request got through (the reporter's filter lets the first PASSED reach the service with the third interval).
  wait_for "the reporter has reached the service" 40 "[ \"\$(relay_total passed)\" -ge 1 ]"
  BASE_P=0
  BASE_R=0
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  wait_for "the plugin made 6 reports of the held flag" 60 "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -ge 6 ]"
  wait_for "the relay's request count of the held flag equals the plugin's report count" 10 "counts_meet"
  log "held flag: plugin FAILED $(report_count FAILED FRONT_DRIVER_OVERHEAT), relay failed $(relay_count failed FRONT_DRIVER_OVERHEAT)"
  gw_log | grep -E "report FAILED FRONT_DRIVER_OVERHEAT|relay failed FRONT_DRIVER_OVERHEAT" | sed 's/^/    /' || true
  box_stop
}
# What reaches the fault manager service, measured by a counting relay, against
# what the plugin hands to the reporter.
stage_12_service_load() { # [early|idle]: only the first box, or only the idle robot
  log "Stage 12: requests at the report_fault service"
  local r0 p0 r1 p1 r2 p2 rc0 base d

  # The first two PASSED calls of each code never reach the service.
  box_reset
  PLUGIN_CFG=$CFG_BASE$'\nreport_interval_ms: 3000'
  RELAY_V=1
  box_start load_early
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "every code the plugin called three times has had a PASSED delivered" 90 codes_called_thrice_delivered
  check "every read of the plugin count at a first delivery succeeded" first_delivery_reads_ok
  check "every first PASSED delivery came at the plugin's call 3 or later" first_deliveries_after_filter
  box_stop
  [ "${1:-}" != early ] || return 0

  # All flags false at 20 Hz: the reporter's local filter holds PASSED back for
  # the first reports of each code.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  RELAY_V=1
  box_start load_idle
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  wait_for "the plugin has reported its catalogued codes once" 30 "[ \"\$(plugin_total passed)\" -ge 50 ]"
  p0=$(plugin_total passed)
  r0=$(relay_total passed)
  wait_for "the plugin made 3 more intervals of reports" 30 "[ \"\$(plugin_total passed)\" -ge $((p0 + 150)) ]"
  r1=$(relay_total passed)
  p1=$(plugin_total passed)
  wait_for "the plugin made 10 more intervals of reports" 40 "[ \"\$(plugin_total passed)\" -ge $((p1 + 550)) ]"
  r2=$(relay_total passed)
  p2=$(plugin_total passed)
  log "idle panther, report_interval_ms 1000: first intervals: plugin $p0 PASSED calls, service $r0 requests; next $((p1 - p0)) calls: $((r1 - r0)) requests; steady state $((p2 - p1)) calls: $((r2 - r1)) requests (10 intervals)"
  # Every code of the design page tables, expanded for the Panther's drivers and channels, is reported, each
  # with the same number of calls, and the reporter's filter holds back exactly two calls of each.
  expand_codes() { # <codes with <DRIVER> and CH<n>>: one expanded code per line, for the Panther
    local code out d n
    while IFS= read -r code; do
      for d in FRONT REAR; do
        for n in 1 2; do
          out=${code//<DRIVER>/$d}
          out=${out//CH<n>/CH$n}
          echo "$out"
        done
      done
    done | sort -u
  }
  reported_codes() { data_value "$PLAT" fault_report_counts | jq -r 'keys[]' | sort; }
  check "the idle panther reports exactly the codes of the design page tables" \
    "[ \"\$(reported_codes)\" = \"\$(design_codes | expand_codes)\" ] && [ -n \"\$(reported_codes)\" ]"
  log "idle panther: $(reported_codes | wc -l) codes reported"
  # Codes start with the messages of their sources, so the lifetime counts can differ; compare the
  # growth between two snapshots with every code present.
  SNAP1=$(data_value "$PLAT" fault_report_counts)
  count_deltas() { jq -n --argjson a "$SNAP1" --argjson b "$(data_value "$PLAT" fault_report_counts)" \
    '[$b | to_entries[] | .value.passed - ($a[.key].passed // 0)]'; }
  wait_for "every code was reported 3 more times" 30 "count_deltas | jq -e 'min >= 3'"
  check "every code grew by the same number of calls" "count_deltas | jq -e 'min == max'"
  held_back() { # min and max over the codes of (plugin calls - service requests)
    jq -rn --argjson a "$(data_value "$PLAT" fault_report_counts)" --argjson b "$(relay_json)" \
      '[$a | to_entries[] | .value.passed - ($b.codes[.key].passed // 0)] | "\(min) \(max)"'
  }
  # Prints the value, so a timeout names what the last read saw.
  held_back_two() { local v; v=$(held_back) || return 1; echo "held back (min max): $v"; [ "$v" = '2 2' ]; }
  wait_for "the reporter's filter holds back exactly 2 calls of each code" 30 held_back_two
  # The two counters are read a moment apart, so a burst of one interval can fall between the reads.
  check "steady state: the PASSED calls of the plugin reach the service, within one burst of 60 at the window ends" \
    "[ $((r2 - r1)) -ge $(((p2 - p1) * 8 / 10)) ] && [ $((r2 - r1)) -le $((p2 - p1 + 60)) ]"
  check "no FAILED request arrives while all flags are false" "[ \"\$(relay_total failed)\" = 0 ]"
  box_stop
  [ "${1:-}" != idle ] || return 0

  # One held ERROR flag: every report is a request; the rest of the codes stay as above.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  RELAY_V=1
  box_start load_held
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  rc0=$(relay_count failed FRONT_DRIVER_OVERHEAT)
  base=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  wait_for "10 more reports of the held flag" 30 "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -ge $((base + 10)) ]"
  d=$(( $(relay_count failed FRONT_DRIVER_OVERHEAT) - rc0 ))
  log "held ERROR flag: plugin calls grew by at least 10, service requests had grown by $d when the plugin reached them"
  wait_for "a held ERROR flag bypasses the local filter: all 10 calls arrive at the service as requests" 30 \
    "[ \"\$(relay_count failed FRONT_DRIVER_OVERHEAT)\" -ge $((rc0 + 10)) ]"
  box_stop

  relay_exact_case

  # Healing needs healing_threshold minus the counter at confirmation events:
  # 3 - (-1) = 4 delivered PASSED. The interval is 3000 ms so each delivery can be looked at.
  box_reset
  PLUGIN_CFG=$CFG_BASE$'\nreport_interval_ms: 3000'
  FM_ARGS_V="-p healing_enabled:=true -p healing_threshold:=3"
  RELAY_V=1
  RELAY_DELAY_V=0.5
  box_start heal4
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  base=$(relay_count passed FRONT_DRIVER_OVERHEAT)
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
  wait_for "3 PASSED delivered to the fault manager since the flag fell" 60 "delivered_at_least passed FRONT_DRIVER_OVERHEAT $FRONT $((base + 3))"
  check "after 3 delivered PASSED the fault is not healed yet" "[ \"$S\" = \"$((base + 3)) CONFIRMED\" ]"
  wait_for "the 4th delivered PASSED heals it" 20 "delivered_at_least passed FRONT_DRIVER_OVERHEAT $FRONT $((base + 4)) HEALED"
  check "it healed at 4 delivered PASSED: healing_threshold 3 minus the counter -1" "[ \"$S\" = \"$((base + 4)) HEALED\" ]"

  # A rise after HEALED: the counter sits at healing_threshold, so the fault is CONFIRMED again at the
  # 4th delivered FAILED, and a shorter rise leaves it HEALED.
  base=$(relay_count failed FRONT_DRIVER_OVERHEAT)
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "3 FAILED delivered to the fault manager since the flag rose" 60 "delivered_at_least failed FRONT_DRIVER_OVERHEAT $FRONT $((base + 3))"
  check "after 3 delivered FAILED the fault is still HEALED" "[ \"$S\" = \"$((base + 3)) HEALED\" ]"
  wait_for "the 4th delivered FAILED confirms it" 20 "delivered_at_least failed FRONT_DRIVER_OVERHEAT $FRONT $((base + 4)) CONFIRMED"
  check "it was confirmed at 4 delivered FAILED: healing_threshold 3 minus the counter -1" "[ \"$S\" = \"$((base + 4)) CONFIRMED\" ]"

  # A CRITICAL flag confirms the fault again at its first FAILED.
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"short_circuit": true}}}}'
  wait_for "FRONT_DRIVER_SHORT_CIRCUIT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_SHORT_CIRCUIT CONFIRMED"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"short_circuit": false}}}}'
  wait_for "FRONT_DRIVER_SHORT_CIRCUIT is HEALED" 60 "fault_is $FRONT FRONT_DRIVER_SHORT_CIRCUIT HEALED"
  base=$(relay_count failed FRONT_DRIVER_SHORT_CIRCUIT)
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"short_circuit": true}}}}'
  wait_for "a CRITICAL flag confirms the healed fault at its first delivered FAILED" 20 \
    "delivered_at_least failed FRONT_DRIVER_SHORT_CIRCUIT $FRONT $((base + 1)) CONFIRMED"
  check "and it was the first delivered FAILED" "[ \"$S\" = \"$((base + 1)) CONFIRMED\" ]"
  box_stop
}

# The virtual UGV refuses a patch that removes a key it needs and keeps publishing.
stage_13_simulator() {
  log "Stage 13: virtual UGV refuses a patch that removes a needed key"
  box_reset
  PLUGIN_CFG=$CFG_BASE
  box_start sim
  ids husarion_ugv
  ugv_start main --model panther --rate 20 --state '{"e_stop": null}'
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  wait_messages 20
  check "the refused initial patch is reported in the simulator log" "docker exec $C grep -qi refused /tmp/ugv_main.log"
  ugv_patch main '{"e_stop": true}'
  wait_for "a valid patch still applies" 30 "data_is $PLAT e_stop true"
  ugv_patch_refused main '{"e_stop": null}'
  wait_messages 20
  check "the simulator is alive after a null for e_stop" "docker exec $C pgrep -f virtual_ugv.py"
  check "the null patch was refused: e_stop keeps its value" "data_is $PLAT e_stop true"
  ugv_patch_refused main '{"drivers": null}'
  wait_messages 20
  check "a null for drivers is refused too and driver state still flows" "docker exec $C pgrep -f virtual_ugv.py"
  box_stop
}

# stale_timeout_ms acts: with a 200 Hz publisher (the last message is at most 5 ms old when the topic
# stops), stop the driver state topic and measure when the stale fault first occurred. It must not come
# before the configured time and must come within a quarter of it past the time, plus the slack for the
# poll that sees the stop. The probe polls every 20 ms, so a late detection cannot hide an early one.
stale_delay() { # <timeout ms>
  local ms="$1" mono
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: '"$ms"
  box_start "stale$ms"
  ids husarion_ugv
  ugv_start main --model panther --rate 200
  wait_for "gateway healthy (stale_timeout_ms $ms)" 60 gateway_up
  wait_for "the tree exists (stale_timeout_ms $ms)" 30 "has_component $PLAT"
  wait_messages 20
  # stale_probe.py stops the topic and times the fault in the box, both ends on CLOCK_MONOTONIC.
  docker exec -d "$C" python3 /opt/husarion/stale_probe.py --ctl-dir /tmp/ctl_main \
    --patch '{"publish": {"driver_state": false}}' --component "$PLAT" --code PLATFORM_DRIVER_STATE_STALE \
    --poll-s 0.02 --out /tmp/stale_probe.json
  wait_for "the stale fault rises (stale_timeout_ms $ms)" 70 "docker exec $C test -e /tmp/stale_probe.json"
  mono=$(docker exec "$C" cat /tmp/stale_probe.json)
  log "stale_timeout_ms $ms: monotonic $mono, delay $(jq -r '.first_seen - .t0' <<<"$mono") s"
  check "stale_timeout_ms $ms: the fault was seen" "jq -e '.first_seen' <<<'$mono'"
  check "stale_timeout_ms $ms: not before the timeout" \
    "jq -e --argjson m $ms '.first_seen >= .t0 + \$m / 1000 - 0.03' <<<'$mono'"
  # The documented bound: the timeout plus one check period, P = clamp(timeout / 4, 50, 500) ms.
  check "stale_timeout_ms $ms: within the timeout plus one check period" \
    "jq -e --argjson m $ms '(\$m / 4 | if . < 50 then 50 elif . > 500 then 500 else . end) as \$p | .first_seen <= .t1 + (\$m + \$p) / 1000 + 0.5' <<<'$mono'"
  box_stop
}

stage_9_stale_acts() {
  log "Stage 9: stale_timeout_ms acts"
  stale_delay 300
  stale_delay 6000
  # A healthy publisher at the driver's rate, already running when the gateway
  # starts, raises no stale fault at the range minimum.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 100'
  GO_NOW=0
  box_start healthy_min
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  gateway_go
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $PLAT"
  wait_messages 40
  check "a healthy 20 Hz publisher raised no stale fault at stale_timeout_ms 100" "fault_absent $PLAT PLATFORM_DRIVER_STATE_STALE"
  check "the plugin sent no stale report" "[ \"\$(reports_logged FAILED PLATFORM_DRIVER_STATE_STALE)\" = 0 ]"
  box_stop
}

# ---------------------------------------------------------------------------
# Catalogue stage: every flag of the installed husarion_ugv_msgs is raised and
# cleared. The expected code and severity come from the design page tables, the flag
# list from the message definitions in the box.
declare -A SEV=()
# shellcheck disable=SC2016
# Fills SEV[<group>.<flag>] from the design page "Default catalogue" table.
design_severities() {
  local line group flags sev f
  while IFS= read -r line; do
    group=$(sed -n 's/^| `\([a-z_]*\)`.*/\1/p' <<<"$line")
    flags=$(cut -d'|' -f3 <<<"$line" | grep -o '`[a-z_0-9]*`' | tr -d '`')
    sev=$(cut -d'|' -f4 <<<"$line" | tr -d ' ')
    [ -n "$group" ] || continue
    for f in $flags; do SEV["$group.$f"]=$sev; done
  done < <(rst_rows "Default catalogue" | grep '^| `')
}
# shellcheck disable=SC2016
# Codes of the design page "What it reports" tables, <DRIVER> and CH<n> unexpanded.
design_codes() {
  rst_rows "What it reports" | grep '^| `' |
    cut -d'|' -f2 | grep -o '`[A-Z<][A-Za-z<>_0-9]*`' | tr -d '`' | sort -u
}
msg_file() { # <package> <type>
  docker exec "$C" cat "/opt/ros/$DISTRO/share/$1/msg/$2.msg"
}
msg_bools() { # <type> -> names of the bool fields of a husarion_ugv_msgs message
  msg_file husarion_ugv_msgs "$1" | sed -n 's/^bool \([a-z_0-9]*\)\([ \t].*\)\?$/\1/p'
}
battery_healths() { # -> "<NAME> <value>" per POWER_SUPPLY_HEALTH_ constant
  msg_file sensor_msgs BatteryState | sed -n 's/^uint8 POWER_SUPPLY_HEALTH_\([A-Z_]*\) *= *\([0-9]*\).*/\1 \2/p'
}
declare -A EXPECT=()
PROVEN=()
# Raises one flag, checks its code under the component, clears it.
# prove_flag <group.flag> <entity> <code> <patch true> <patch false> <data check on the raised flag>
prove_flag() {
  local key="$1" entity="$2" code="$3" up="$4" down="$5" seen="$6" sev base now
  sev=${SEV[$key]:-}
  if [ -z "$sev" ]; then
    die "$code: the design page default catalogue has no row for $key"
    return 0
  fi
  ugv_patch main "$up"
  if [ "$sev" = none ]; then
    wait_for "$code: the flag $key is read (data shows it true)" 30 "$seen"
    base=$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)
    wait_for "$code: a report tick passed after the flag was read" 30 "[ \"\$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)\" -gt $base ]"
    check "$code: default severity none raises no fault under $entity" "fault_absent $entity $code"
    check "$code: default severity none raises no fault under the platform" "fault_absent $PLAT $code"
  else
    wait_for "$code: CONFIRMED under $entity" 30 "fault_is $entity $code CONFIRMED"
    now=$(fault_field "$entity" "$code" severity_label)
    check "$code: severity $now is the design page default ${sev^^}" "[ \"$now\" = \"${sev^^}\" ]"
    EXPECT[$entity]+=" $code"
    PROVEN+=("$code")
  fi
  ugv_patch main "$down"
}
catalogue_stage() { # <model> <drivers>
  local model="$1" drivers="$2" d ent ch f name val code
  log "Catalogue stage: $model"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "'"$model"$'"\nstale_timeout_ms: 600000'
  box_start "cat$model"
  ids husarion_ugv
  ugv_start main --model "$model" --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $PLAT"
  wait_messages 20
  design_severities
  for f in FaultFlag ScriptFlag RuntimeError DriverState RobotDriverState; do
    check "the message definition of $f lists bool fields" "[ -n \"\$(msg_bools $f)\" ]"
  done
  check "the message definition of BatteryState lists health constants" "[ -n \"\$(battery_healths)\" ]"
  EXPECT=()
  PROVEN=()
  for d in $drivers; do
    ent="${RID}_${d}_driver"
    wait_for "the tree has $ent" 30 "has_component $ent"
    local up_d="${d^^}_DRIVER_"
    for f in $(msg_bools FaultFlag); do
      prove_flag "fault_flag.$f" "$ent" "${up_d}${f^^}" \
        "$(jq -nc --arg d "$d" --arg f "$f" '{drivers: {($d): {fault_flag: {($f): true}}}}')" \
        "$(jq -nc --arg d "$d" --arg f "$f" '{drivers: {($d): {fault_flag: {($f): false}}}}')" \
        "data_value $ent fault_flag | jq -e '.$f == true'"
    done
    for f in $(msg_bools ScriptFlag); do
      prove_flag "script_flag.$f" "$ent" "${up_d}${f^^}" \
        "$(jq -nc --arg d "$d" --arg f "$f" '{drivers: {($d): {script_flag: {($f): true}}}}')" \
        "$(jq -nc --arg d "$d" --arg f "$f" '{drivers: {($d): {script_flag: {($f): false}}}}')" \
        "data_value $ent script_flag | jq -e '.$f == true'"
    done
    for ch in 1 2; do
      for f in $(msg_bools RuntimeError); do
        prove_flag "runtime_error.$f" "$ent" "${up_d}CH${ch}_${f^^}" \
          "$(jq -nc --arg d "$d" --arg c "channel_${ch}_motor_runtime_error" --arg f "$f" '{drivers: {($d): {($c): {($f): true}}}}')" \
          "$(jq -nc --arg d "$d" --arg c "channel_${ch}_motor_runtime_error" --arg f "$f" '{drivers: {($d): {($c): {($f): false}}}}')" \
          "data_value $ent channel_${ch}_motor_runtime_error | jq -e '.$f == true'"
      done
    done
    for f in $(msg_bools DriverState); do
      prove_flag "driver.$f" "$ent" "${up_d}${f^^}" \
        "$(jq -nc --arg d "$d" --arg f "$f" '{drivers: {($d): {($f): true}}}')" \
        "$(jq -nc --arg d "$d" --arg f "$f" '{drivers: {($d): {($f): false}}}')" \
        "data_is $ent $f true"
    done
  done
  for f in $(msg_bools RobotDriverState | grep -vx error); do
    prove_flag "platform.$f" "$PLAT" "PLATFORM_${f^^}" \
      "$(jq -nc --arg f "$f" '{platform: {($f): true}}')" "$(jq -nc --arg f "$f" '{platform: {($f): false}}')" \
      "data_is $PLAT $f true"
  done
  while read -r name val; do
    prove_flag "battery.${name,,}" "$BAT" "BATTERY_$name" \
      "{\"battery\": {\"power_supply_health\": $val}}" '{"battery": {"power_supply_health": 1}}' \
      "data_is $BAT power_supply_health $val"
  done < <(battery_healths | grep -vx 'GOOD 1\|UNKNOWN 0')
  # GOOD and UNKNOWN raise nothing: the design page says so, no table row exists. UNKNOWN clears
  # nothing, so the last fault of the loop above is healed by GOOD before UNKNOWN arrives.
  wait_for "the last battery fault is healed by GOOD" 30 "battery_confirmed_none"
  for val in 0 1; do
    ugv_patch main "{\"battery\": {\"power_supply_health\": $val}}"
    wait_for "battery health $val is read" 30 "data_is $BAT power_supply_health $val"
    # The HEALED report of the previous flag can wait for the next report interval.
    wait_for "battery health $val: no BATTERY fault is CONFIRMED any more" 30 "battery_confirmed_none"
    base=$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)
    wait_for "two report intervals passed" 30 "[ \"\$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)\" -ge $((base + 2)) ]"
    check "battery health $val raises no BATTERY fault" "battery_confirmed_none"
  done
  ugv_patch main '{"battery": {"power_supply_health": 1}}'

  # --- every flag cleared: every raised code heals
  wait_for "every code the stage raised is HEALED" 90 "all_healed"
  for code in "${PROVEN[@]}"; do
    ent=$(owner_of "$code")
    check "$code: HEALED under $ent after the flag was cleared" "fault_is $ent $code HEALED"
  done
  # --- each component lists exactly the codes the stage proved for it
  local want got
  for ent in $(for d in $drivers; do echo "${RID}_${d}_driver"; done) $BAT $PLAT; do
    want=$(tr ' ' '\n' <<<"${EXPECT[$ent]:-}" | sed '/^$/d' | sort | tr '\n' ' ')
    got=$(api "components/$ent/faults?status=all" | jq -r '[.items[].fault_code] | sort | join(" ")' || true)
    check "$ent lists exactly the codes raised for it (got [$got])" "[ \"$got \" = \"$want\" ] || [ \"$got\" = \"${want% }\" ]"
  done
  design_vs_proven
  log "$model: ${#PROVEN[@]} codes raised, confirmed and healed: ${PROVEN[*]}"
  box_stop
}
owner_of() { # <code> -> the component that must list it
  local e
  for e in "${!EXPECT[@]}"; do
    case " ${EXPECT[$e]} " in *" $1 "*) echo "$e"; return 0 ;; esac
  done
}
all_healed() {
  local code
  for code in "${PROVEN[@]}"; do
    fault_is "$(owner_of "$code")" "$code" HEALED || return 1
  done
}
# The design page lists exactly the codes this stage proved. The stale and missing codes are
# proved by stages 9 and 17 and are not message fields.
design_vs_proven() {
  local proven readme extra missing
  proven=$(printf '%s\n' "${PROVEN[@]}" PLATFORM_DRIVER_STATE_STALE BATTERY_STATE_STALE COMPUTER_STATUS_STALE \
    FRONT_DRIVER_STATE_MISSING REAR_DRIVER_STATE_MISSING DEFAULT_DRIVER_STATE_MISSING |
    sed -E 's/^(FRONT|REAR|DEFAULT)_DRIVER_/<DRIVER>_DRIVER_/; s/_CH[12]_/_CH<n>_/' | sort -u)
  readme=$(design_codes)
  extra=$(comm -13 <(echo "$proven") <(echo "$readme") | tr '\n' ' ')
  missing=$(comm -23 <(echo "$proven") <(echo "$readme") | tr '\n' ' ')
  check "the design page lists no code this stage did not prove [$extra]" "[ -z \"$extra\" ]"
  check "the design page lists every code this stage proved [$missing]" "[ -z \"$missing\" ]"
}
stage_14_catalogue_panther() { catalogue_stage panther "front rear"; }
stage_15_catalogue_lynx() { catalogue_stage lynx "default"; }

# A flag rise reaches the fault manager without a retry: many flags raised in one
# message are all CONFIRMED within one ack timeout (0.5 s) of the patch, on CLOCK_MONOTONIC.
# The stage measures the path from the plugin to the fault manager. The fault manager keeps
# its faults in memory, so no disk write sets the timing.
stage_16_burst() {
  log "Stage burst: many flags raised in one message reach the fault manager at once"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000'
  FM_ARGS_V="-p storage_type:=memory -p healing_enabled:=true -p healing_threshold:=0"
  box_start burst
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $PLAT"
  # Past the reporter's local filter: PASSED re-reports of every code reach the fault manager.
  wait_for "four report intervals passed" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_OVERHEAT)\" -ge 4 ]"
  local flags='"fault_flag": {"overheat": true, "overvoltage": true, "undervoltage": true, "short_circuit": true,
      "mosfet_failure": true, "motor_or_sensor_setup_fault": true},
    "script_flag": {"loop_error": true, "encoder_disconnected": true},
    "channel_1_motor_runtime_error": {"motor_stall": true, "loop_error": true},
    "channel_2_motor_runtime_error": {"motor_stall": true, "loop_error": true},
    "motor_states_data_timed_out": true, "driver_state_data_timed_out": true, "can_error": true, "heartbeat_timeout": true'
  local patch="{\"drivers\": {\"front\": {$flags}, \"rear\": {$flags}},
    \"platform\": {\"write_pdo_cmds_error\": true, \"read_pdo_motor_states_error\": true, \"read_pdo_driver_state_error\": true}}"
  local codes="" d f
  for d in FRONT REAR; do
    for f in OVERHEAT OVERVOLTAGE UNDERVOLTAGE SHORT_CIRCUIT MOSFET_FAILURE MOTOR_OR_SENSOR_SETUP_FAULT LOOP_ERROR \
      ENCODER_DISCONNECTED CH1_MOTOR_STALL CH1_LOOP_ERROR CH2_MOTOR_STALL CH2_LOOP_ERROR MOTOR_STATES_DATA_TIMED_OUT \
      DRIVER_STATE_DATA_TIMED_OUT CAN_ERROR HEARTBEAT_TIMEOUT; do
      codes+="${d}_DRIVER_$f,"
    done
  done
  codes+="PLATFORM_WRITE_PDO_CMDS_ERROR,PLATFORM_READ_PDO_MOTOR_STATES_ERROR,PLATFORM_READ_PDO_DRIVER_STATE_ERROR"
  docker exec -d "$C" python3 /opt/husarion/burst_probe.py --ctl-dir /tmp/ctl_main --patch "$patch" \
    --components "$FRONT,$REAR,$PLAT" --codes "$codes" --out /tmp/burst_probe.json
  wait_for "the burst probe finished" 60 "docker exec $C test -e /tmp/burst_probe.json"
  local res; res=$(docker exec "$C" cat /tmp/burst_probe.json)
  log "burst: $(jq -c '{t_all, missing, slowest: ([.seen | to_entries | sort_by(.value) | reverse | .[0:5][] | "\(.key)=\(.value)"])}' <<<"$res")"
  check "all 35 raised flags are CONFIRMED" "jq -e '.missing == []' <<<'$res'"
  check "all 35 raised flags are CONFIRMED within one ack timeout of the patch" "jq -e '.t_all != null and .t_all <= 0.45' <<<'$res'"
  box_stop
}


# ---------------------------------------------------------------------------
# A source that stops or never shows up: faults of their own, no cached flags, receive times.
stage_17_sources() {
  log "Stage 17: missing driver, stale battery and system_status, cached flags, receive times"
  local base missing_before t1 t2

  # A Lynx publishes the 'default' driver while the plugin expects a Panther.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1500'
  box_start lynx_for_panther
  ids husarion_ugv
  ugv_start main --model lynx --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "FRONT_DRIVER_STATE_MISSING is CONFIRMED under the front driver" 40 "fault_is $FRONT FRONT_DRIVER_STATE_MISSING CONFIRMED"
  wait_for "REAR_DRIVER_STATE_MISSING is CONFIRMED under the rear driver" 40 "fault_is $REAR REAR_DRIVER_STATE_MISSING CONFIRMED"
  check "its severity is error" "[ \"\$(fault_field $FRONT FRONT_DRIVER_STATE_MISSING severity_label)\" = ERROR ]"
  check "messages arrive, so the driver state is not stale" "fault_absent $PLAT PLATFORM_DRIVER_STATE_STALE"
  box_stop

  # A Panther whose rear driver drops out.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1500'
  box_start rear_drops
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $REAR"
  ugv_patch main '{"drivers": {"rear": {"fault_flag": {"overheat": true}}}}'
  wait_for "REAR_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $REAR REAR_DRIVER_OVERHEAT CONFIRMED"
  check "both drivers present: no missing fault" "fault_absent $FRONT FRONT_DRIVER_STATE_MISSING && fault_absent $REAR REAR_DRIVER_STATE_MISSING"
  ugv_patch main '{"drivers": {"rear": null}}'
  wait_for "REAR_DRIVER_STATE_MISSING is CONFIRMED" 40 "fault_is $REAR REAR_DRIVER_STATE_MISSING CONFIRMED"
  check "the front driver is not missing" "fault_absent $FRONT FRONT_DRIVER_STATE_MISSING"
  # The last rear flags are no longer reported as current: an acknowledged fault stays gone.
  api_delete "components/$REAR/faults/REAR_DRIVER_OVERHEAT" >/dev/null || die "acknowledging the fault failed"
  base=$(report_count PASSED FRONT_DRIVER_OVERHEAT)
  wait_for "four report intervals passed after the acknowledge" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_OVERHEAT)\" -ge $((base + 4)) ]"
  check "the cached rear flag did not come back" "fault_not $REAR REAR_DRIVER_OVERHEAT CONFIRMED"
  ugv_patch main '{"drivers": {"rear": {"voltage": 40.5}}}'
  wait_for "the rear driver is back: REAR_DRIVER_STATE_MISSING heals" 30 "fault_is $REAR REAR_DRIVER_STATE_MISSING HEALED"
  box_stop

  # The whole driver topic stops while the rear driver is missing: the stale fault speaks for all drivers.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1500'
  box_start missing_then_stale
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $REAR"
  ugv_patch main '{"drivers": {"rear": null}}'
  wait_for "REAR_DRIVER_STATE_MISSING is CONFIRMED" 40 "fault_is $REAR REAR_DRIVER_STATE_MISSING CONFIRMED"
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  base=$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)
  missing_before=$(report_count FAILED REAR_DRIVER_STATE_MISSING)
  api_delete "components/$REAR/faults/REAR_DRIVER_STATE_MISSING" >/dev/null || die "acknowledging the fault failed"
  wait_for "two report ticks ran with the driver topic stale" 30 "[ \"\$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)\" -ge $((base + 2)) ]"
  check "the acknowledged missing fault does not come back while the whole topic is stale" "fault_not $REAR REAR_DRIVER_STATE_MISSING CONFIRMED"
  check "the missing flag was not reported while the whole topic is stale" "[ \"\$(report_count FAILED REAR_DRIVER_STATE_MISSING)\" = $missing_before ]"
  ugv_patch main '{"publish": {"driver_state": true}}'
  wait_for "the topic is back with the rear driver absent: REAR_DRIVER_STATE_MISSING is CONFIRMED again" 40 "fault_is $REAR REAR_DRIVER_STATE_MISSING CONFIRMED"
  ugv_patch main '{"drivers": {"rear": {"voltage": 40.5}}}'
  wait_for "the rear driver is back: REAR_DRIVER_STATE_MISSING heals" 30 "fault_is $REAR REAR_DRIVER_STATE_MISSING HEALED"
  box_stop

  # An edge sent just before the source turned stale does not delay the first report after it came back.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 100\nreport_interval_ms: 3000'
  box_start latch_cached
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  base=$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)
  wait_for "a report tick ran" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)\" -gt $base ]"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "the edge of FRONT_DRIVER_OVERHEAT was sent" 30 "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -ge 1 ]"
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  base=$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)
  wait_for "a report tick ran while the driver topic is stale" 30 "[ \"\$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)\" -gt $base ]"
  api_delete "components/$FRONT/faults/FRONT_DRIVER_OVERHEAT" >/dev/null || die "acknowledging the fault failed"
  t1=$(api "components/$FRONT/data/voltage" | jq -r '.["x-medkit"].received_at')
  ugv_patch main '{"publish": {"driver_state": true}}'
  wait_for "a driver data item shows a receive time after the resume" 30 "[ \"\$(api components/$FRONT/data/voltage | jq -r '.[\"x-medkit\"].received_at')\" != '$t1' ]"
  base=$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)
  missing_before=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  wait_for "the next report tick ran" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)\" -gt $base ]"
  check "the flag that is still true is reported at the first tick after the topic came back" \
    "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -gt $missing_before ]"
  box_stop

  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 100\nreport_interval_ms: 3000'
  box_start latch_short
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  base=$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)
  wait_for "a report tick ran" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)\" -gt $base ]"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "the edge of FRONT_DRIVER_OVERHEAT was sent" 30 "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -ge 1 ]"
  t1=$(api "components/$FRONT/data/voltage" | jq -r '.["x-medkit"].received_at')
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  api_delete "components/$FRONT/faults/FRONT_DRIVER_OVERHEAT" >/dev/null || die "acknowledging the fault failed"
  missing_before=$(report_count FAILED FRONT_DRIVER_OVERHEAT)
  ugv_patch main '{"publish": {"driver_state": true}}'
  wait_for "a driver data item shows a receive time after the resume" 30 "[ \"\$(api components/$FRONT/data/voltage | jq -r '.[\"x-medkit\"].received_at')\" != '$t1' ]"
  base=$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)
  wait_for "two report ticks ran after the topic came back" 40 "[ \"\$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)\" -ge $((base + 2)) ]"
  check "the flag is reported again by the second tick after the topic came back inside the edge's interval" \
    "[ \"\$(report_count FAILED FRONT_DRIVER_OVERHEAT)\" -gt $missing_before ]"
  box_stop

  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 100\nreport_interval_ms: 3000'
  box_start latch_missing
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $REAR"
  base=$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)
  wait_for "a report tick ran" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)\" -gt $base ]"
  ugv_patch main '{"drivers": {"rear": null}}'
  wait_for "the edge of REAR_DRIVER_STATE_MISSING was sent" 30 "[ \"\$(report_count FAILED REAR_DRIVER_STATE_MISSING)\" -ge 1 ]"
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  base=$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)
  wait_for "a report tick ran while the driver topic is stale" 30 "[ \"\$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)\" -gt $base ]"
  api_delete "components/$REAR/faults/REAR_DRIVER_STATE_MISSING" >/dev/null || die "acknowledging the fault failed"
  t1=$(api "components/$FRONT/data/voltage" | jq -r '.["x-medkit"].received_at')
  ugv_patch main '{"publish": {"driver_state": true}}'
  wait_for "a driver data item shows a receive time after the resume" 30 "[ \"\$(api components/$FRONT/data/voltage | jq -r '.[\"x-medkit\"].received_at')\" != '$t1' ]"
  base=$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)
  missing_before=$(report_count FAILED REAR_DRIVER_STATE_MISSING)
  wait_for "the next report tick ran" 30 "[ \"\$(report_count PASSED FRONT_DRIVER_HEARTBEAT_TIMEOUT)\" -gt $base ]"
  check "the missing driver is reported at the first tick after the topic came back" \
    "[ \"\$(report_count FAILED REAR_DRIVER_STATE_MISSING)\" -gt $missing_before ]"
  box_stop

  # The driver topic stops with a flag set; the battery and system_status topics stop too.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1500'
  box_start stale_sources
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  ugv_patch main '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
  wait_for "FRONT_DRIVER_OVERHEAT is CONFIRMED" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  ugv_patch main '{"publish": {"driver_state": false}}'
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  t1=$(api "components/$FRONT/data/voltage" | jq -r '.["x-medkit"].received_at')
  check "a data read carries x-medkit.received_at ($t1)" "jq -en --arg t '$t1' '\$t | test(\"^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9:.]+Z\$\")'"
  check "the data list carries it too" "api components/$FRONT/data | jq -e '[.items[] | select(.id == \"voltage\")][0][\"x-medkit\"].received_at == \"$t1\"'"
  api_delete "components/$FRONT/faults/FRONT_DRIVER_OVERHEAT" >/dev/null || die "acknowledging the fault failed"
  base=$(report_count PASSED BATTERY_COLD)
  wait_for "four report intervals passed with the driver topic stale" 30 "[ \"\$(report_count PASSED BATTERY_COLD)\" -ge $((base + 4)) ]"
  check "the cached flag is not reported again after the acknowledge" "fault_not $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  t2=$(api "components/$FRONT/data/voltage" | jq -r '.["x-medkit"].received_at')
  check "the receive time stopped moving with the source" "[ '$t1' = '$t2' ]"
  ugv_patch main '{"publish": {"driver_state": true}}'
  wait_for "the topic is back: the stale fault heals" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE HEALED"
  wait_for "the flag that is still true is reported again" 30 "fault_is $FRONT FRONT_DRIVER_OVERHEAT CONFIRMED"
  ugv_patch main '{"publish": {"battery": false, "system": false}}'
  wait_for "BATTERY_STATE_STALE is CONFIRMED under the battery" 30 "fault_is $BAT BATTERY_STATE_STALE CONFIRMED"
  wait_for "COMPUTER_STATUS_STALE is CONFIRMED under the computer" 30 "fault_is $COMP COMPUTER_STATUS_STALE CONFIRMED"
  ugv_patch main '{"publish": {"battery": true, "system": true}}'
  wait_for "BATTERY_STATE_STALE heals" 30 "fault_is $BAT BATTERY_STATE_STALE HEALED"
  wait_for "COMPUTER_STATUS_STALE heals" 30 "fault_is $COMP COMPUTER_STATUS_STALE HEALED"
  box_stop
}

# A flag that flips on every message is reported at most once per report interval.
stage_18_edge_rate() {
  log "Stage 18: edges are reported at most once per flag and report interval"
  local t0 t1 elapsed bound plugin relay logged b0 r0 l0 edge
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000\nreport_interval_ms: 500'
  RELAY_V=1
  box_start edge_rate
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  wait_messages 20
  b0=$(( $(report_count FAILED FRONT_DRIVER_OVERVOLTAGE) + $(report_count PASSED FRONT_DRIVER_OVERVOLTAGE) ))
  r0=$(( $(relay_count failed FRONT_DRIVER_OVERVOLTAGE) + $(relay_count passed FRONT_DRIVER_OVERVOLTAGE) ))
  l0=$(( $(reports_logged FAILED FRONT_DRIVER_OVERVOLTAGE) + $(reports_logged PASSED FRONT_DRIVER_OVERVOLTAGE) ))
  t0=$(date +%s.%N)
  ugv_patch main '{"flap": ["drivers.front.fault_flag.overvoltage"]}'
  wait_messages 100
  ugv_patch main '{"flap": []}'
  plugin=$(( $(report_count FAILED FRONT_DRIVER_OVERVOLTAGE) + $(report_count PASSED FRONT_DRIVER_OVERVOLTAGE) - b0 ))
  logged=$(( $(reports_logged FAILED FRONT_DRIVER_OVERVOLTAGE) + $(reports_logged PASSED FRONT_DRIVER_OVERVOLTAGE) - l0 ))
  relay=$(( $(relay_count failed FRONT_DRIVER_OVERVOLTAGE) + $(relay_count passed FRONT_DRIVER_OVERVOLTAGE) - r0 ))
  t1=$(date +%s.%N)
  elapsed=$(jq -n --argjson a "$t0" --argjson b "$t1" '$b - $a')
  # One report per interval of 0.5 s; the window can touch one interval more than it is long.
  bound=$(jq -n --argjson e "$elapsed" '($e / 0.5 | floor) + 2')
  log "flapping for ${elapsed}s: bound $bound, plugin calls $plugin, relay requests $relay, log lines $logged"
  check "the plugin made at most $bound reports of the flapping flag (made $plugin)" "[ $plugin -le $bound ]"
  check "at most $bound requests reached the service (got $relay)" "[ $relay -le $bound ]"
  check "at most $bound log lines were written (got $logged)" "[ $logged -le $bound ]"
  check "the flapping flag was reported at all" "[ $plugin -ge 1 ]"
  box_stop

  # A single real edge is reported at once, before the next tick of a long interval.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 5000\nreport_interval_ms: 3000'
  box_start edge_single
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  wait_messages 20
  # edge_probe.py puts the patch in right after a report tick and reads the counts in the box.
  docker exec -d "$C" python3 /opt/husarion/edge_probe.py --ctl-dir /tmp/ctl_main \
    --patch '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}' --component "$PLAT" \
    --code FRONT_DRIVER_OVERHEAT --witness FRONT_DRIVER_HEARTBEAT_TIMEOUT --out /tmp/edge_probe.json
  wait_for "the edge probe finished" 40 "docker exec $C test -e /tmp/edge_probe.json"
  edge=$(docker exec "$C" cat /tmp/edge_probe.json)
  log "single edge at a 3 s interval: $edge"
  check "the edge of a single flag was reported" "jq -e '.failed >= 1' <<<'$edge'"
  check "the edge was reported before the next report tick (no tick ran between the patch and the edge)" \
    "jq -e '.at_edge == .before' <<<'$edge'"
  box_stop
}

# ---------------------------------------------------------------------------
# A check of a source reports only what it has evidence for.
# The state of a fault of a source that is still down, read after the gateway restarted: the plugin
# reported FAILED for each code, never PASSED, and the fault's last_passed did not move.
restarted_plugin_kept() { # <component> <code> <last_passed before the restart>
  check "$2: the restarted plugin made no PASSED call" "[ \"\$(report_count PASSED $2)\" = 0 ]"
  check "$2: the fault is still CONFIRMED" "fault_is $1 $2 CONFIRMED"
  check "$2: last_passed did not move" "[ \"\$(fault_field $1 $2 last_passed)\" = \"$3\" ]"
}
stage_19_restart_sources() {
  log "Stage 19: a gateway restart does not heal the fault of a source that is still down"
  local lp_driver lp_battery lp_system lp_missing interval

  # The three stale codes, all sources down.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1000'
  box_start restart_stale
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  wait_messages 20
  ugv_patch main '{"publish": {"driver_state": false, "battery": false, "system": false}}'
  wait_for "PLATFORM_DRIVER_STATE_STALE is CONFIRMED" 30 "fault_is $PLAT PLATFORM_DRIVER_STATE_STALE CONFIRMED"
  wait_for "BATTERY_STATE_STALE is CONFIRMED" 30 "fault_is $BAT BATTERY_STATE_STALE CONFIRMED"
  wait_for "COMPUTER_STATUS_STALE is CONFIRMED" 30 "fault_is $COMP COMPUTER_STATUS_STALE CONFIRMED"
  lp_driver=$(fault_field "$PLAT" PLATFORM_DRIVER_STATE_STALE last_passed)
  lp_battery=$(fault_field "$BAT" BATTERY_STATE_STALE last_passed)
  lp_system=$(fault_field "$COMP" COMPUTER_STATUS_STALE last_passed)
  gateway_stop
  gateway_start
  wait_for "gateway healthy after the restart" 60 gateway_up
  # The first FAILED of a code is the sign that the start-up grace and the timeout ran out.
  wait_for "the restarted plugin reported FAILED for all three stale codes" 60 \
    "[ \"\$(report_count FAILED PLATFORM_DRIVER_STATE_STALE)\" -ge 1 ] && [ \"\$(report_count FAILED BATTERY_STATE_STALE)\" -ge 1 ] && [ \"\$(report_count FAILED COMPUTER_STATUS_STALE)\" -ge 1 ]"
  restarted_plugin_kept "$PLAT" PLATFORM_DRIVER_STATE_STALE "$lp_driver"
  restarted_plugin_kept "$BAT" BATTERY_STATE_STALE "$lp_battery"
  restarted_plugin_kept "$COMP" COMPUTER_STATUS_STALE "$lp_system"
  box_stop

  # A driver that is not in the messages, at the default report interval and at the range minimum.
  for interval in default 100; do
    box_reset
    PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 1500'
    [ "$interval" = default ] || PLUGIN_CFG+=$'\nreport_interval_ms: '"$interval"
    box_start "restart_missing_$interval"
    ids husarion_ugv
    ugv_start main --model panther --rate 20
    wait_for "gateway healthy (report interval $interval)" 60 gateway_up
    wait_for "the tree exists" 30 "has_component $REAR"
    wait_messages 20
    ugv_patch main '{"drivers": {"rear": null}}'
    wait_for "REAR_DRIVER_STATE_MISSING is CONFIRMED (report interval $interval)" 40 "fault_is $REAR REAR_DRIVER_STATE_MISSING CONFIRMED"
    lp_missing=$(fault_field "$REAR" REAR_DRIVER_STATE_MISSING last_passed)
    gateway_stop
    gateway_start
    wait_for "gateway healthy after the restart (report interval $interval)" 60 gateway_up
    wait_for "the restarted plugin reported FAILED for the missing driver" 60 "[ \"\$(report_count FAILED REAR_DRIVER_STATE_MISSING)\" -ge 1 ]"
    restarted_plugin_kept "$REAR" REAR_DRIVER_STATE_MISSING "$lp_missing"
    box_stop
  done

  # Sources up: the checks start with PASSED at the first message, long before the grace could end.
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 3600000'
  box_start sources_up
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $FRONT"
  wait_for "every check of a source reported PASSED" 30 \
    "[ \"\$(report_count PASSED PLATFORM_DRIVER_STATE_STALE)\" -ge 1 ] && [ \"\$(report_count PASSED BATTERY_STATE_STALE)\" -ge 1 ] && [ \"\$(report_count PASSED COMPUTER_STATUS_STALE)\" -ge 1 ] && [ \"\$(report_count PASSED FRONT_DRIVER_STATE_MISSING)\" -ge 1 ] && [ \"\$(report_count PASSED REAR_DRIVER_STATE_MISSING)\" -ge 1 ]"
  check "none of them reported FAILED" \
    "[ \"\$(plugin_total failed)\" = 0 ]"
  box_stop
}

# UNKNOWN battery health is no reading: the BATTERY_<health> flags keep their last state and are not reported.
stage_20_battery_unknown() {
  log "Stage 20: battery health UNKNOWN is no reading"
  local lp passed failed base rd
  battery_health_codes() { # the codes of the seven health flags the plugin reported
    data_value "$PLAT" fault_report_counts | jq -r '[keys[] | select(startswith("BATTERY_") and . != "BATTERY_STATE_STALE")] | length'
  }
  box_reset
  PLUGIN_CFG=$CFG_BASE
  RELAY_V=1
  box_start unknown_after_dead
  ids husarion_ugv
  ugv_start main --model panther --rate 20
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $BAT"
  ugv_patch main '{"battery": {"power_supply_health": 3}}'
  wait_for "BATTERY_DEAD is CONFIRMED" 30 "fault_is $BAT BATTERY_DEAD CONFIRMED"
  ugv_patch main '{"battery": {"power_supply_health": 0}}'
  wait_for "health UNKNOWN is read" 30 "data_is $BAT power_supply_health 0"
  lp=$(fault_field "$BAT" BATTERY_DEAD last_passed)
  passed=$(report_count PASSED BATTERY_DEAD)
  failed=$(report_count FAILED BATTERY_DEAD)
  base=$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)
  wait_for "a report tick ran with health UNKNOWN" 30 "[ \"\$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)\" -ge $((base + 1)) ]"
  rd=$(battery_health_delivered)
  wait_for "four more report ticks ran with health UNKNOWN" 30 "[ \"\$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)\" -ge $((base + 5)) ]"
  check "no request for a battery health code reached the fault manager over the four ticks" "[ \"\$(battery_health_delivered)\" = $rd ]"
  check "UNKNOWN heals nothing: BATTERY_DEAD is still CONFIRMED" "fault_is $BAT BATTERY_DEAD CONFIRMED"
  check "its last_passed did not move" "[ \"\$(fault_field $BAT BATTERY_DEAD last_passed)\" = \"$lp\" ]"
  check "the plugin made no PASSED call for BATTERY_DEAD" "[ \"\$(report_count PASSED BATTERY_DEAD)\" = $passed ]"
  check "the plugin made no FAILED call for BATTERY_DEAD" "[ \"\$(report_count FAILED BATTERY_DEAD)\" = $failed ]"
  ugv_patch main '{"battery": {"power_supply_health": 1}}'
  wait_for "health GOOD heals BATTERY_DEAD" 30 "fault_is $BAT BATTERY_DEAD HEALED"
  ugv_patch main '{"battery": {"power_supply_health": 0}}'
  wait_for "health UNKNOWN is read again" 30 "data_is $BAT power_supply_health 0"
  ugv_patch main '{"battery": {"power_supply_health": 3}}'
  wait_for "a fault health after UNKNOWN raises BATTERY_DEAD again" 30 "fault_is $BAT BATTERY_DEAD CONFIRMED"
  box_stop

  # UNKNOWN from the start: none of the seven codes is reported.
  box_reset
  PLUGIN_CFG=$CFG_BASE
  RELAY_V=1
  box_start unknown_first
  ids husarion_ugv
  ugv_start main --model panther --rate 20 --state '{"battery": {"power_supply_health": 0}}'
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $BAT"
  wait_for "health UNKNOWN is read" 30 "data_is $BAT power_supply_health 0"
  base=$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)
  wait_for "four report ticks ran with health UNKNOWN" 30 "[ \"\$(report_count PASSED PLATFORM_WRITE_PDO_CMDS_ERROR)\" -ge $((base + 4)) ]"
  check "no BATTERY_<health> code was reported" "[ \"\$(battery_health_codes)\" = 0 ]"
  check "no request for a battery health code reached the fault manager" "[ \"\$(battery_health_delivered)\" = 0 ]"
  ugv_patch main '{"battery": {"power_supply_health": 1}}'
  wait_for "health GOOD: the seven codes are reported" 30 "[ \"\$(battery_health_codes)\" = 7 ]"
  box_stop
}

# The driver topic stops while both drivers are present and comes back without the rear driver. The
# message that ends the gap decides which drivers are missing, before a report tick can send the
# state the rear driver had before it. The plugin's check tick (every 500 ms at a stale timeout of
# 2000 ms) is the only observer of a stopped source, so resume_probe.py counts time from a check
# tick that shows as the first FAILED call of a stale code, and puts the end of the gap in right
# after a report tick (every 150 ms; the virtual UGV publishes at 200 Hz):
#  - the gap ends before the next check tick, which has not seen the stale topic yet (the
#    battery topic stops first, and its stale code marks the tick; the driver topic stops 0.05 s
#    later and comes back after the report tick that follows 2.07 s);
#  - the check tick has seen the stale topic (its own stale code marks the tick; the topic comes
#    back after the report tick that follows 0.05 s).
# The report tick is marked by COMPUTER_STATUS_STALE, a code of another source that the resumed
# message does not silence. The report tick sends its codes in the order of their names, so the
# request of REAR_DRIVER_UNDERVOLTAGE is the last of the tick: the probe puts the patch in after
# it, in the case with a rear driver to report. It reads the relay 20 ms after the first message,
# 150 ms before the next report tick would send, and records the count of the marker at the tick
# and at the read, which must be equal. After the read nothing for the rear driver, except the
# FAILED of its missing code, may reach the fault manager's service. The check period is 500 ms,
# so the report interval must stay below it for a report tick to fit between the message and the
# next check tick.
STEADY_CODE=COMPUTER_STATUS_STALE
RESUME='{"drivers": {"rear": null}, "publish": {"driver_state": true}}'
REAR_BACK='{"publish": {"battery": true, "driver_state": true}, "drivers": {"rear": {"voltage": 40.5, "fault_flag": {"overheat": true}}}}'
# The rear driver is back, its flag and its present state reach the service, and the battery is not stale.
rear_present() { # <label>
  local pm fo bp
  ugv_patch main "$REAR_BACK"
  pm=$(relay_count passed REAR_DRIVER_STATE_MISSING)
  fo=$(relay_count failed REAR_DRIVER_OVERHEAT)
  bp=$(report_count PASSED BATTERY_STATE_STALE)
  wait_for "$1: both drivers are present and the rear driver's state reaches the service" 40 \
    "[ \"\$(relay_count passed REAR_DRIVER_STATE_MISSING)\" -gt $pm ] && [ \"\$(relay_count failed REAR_DRIVER_OVERHEAT)\" -gt $fo ] && [ \"\$(report_count PASSED BATTERY_STATE_STALE)\" -gt $bp ]"
}
# Runs the probe and leaves its result in PROBE_RESULT.
run_probe() { # <label> <event code or empty> <steps> <tail code or empty>
  local settle=0.02
  case "${HUSARION_IT_LATE_READ:-}" in
    all) settle=0.4 ;;
    first) [ "$ATTEMPT_N" != 1 ] || settle=0.4 ;;
  esac
  docker exec "$C" rm -f /tmp/resume_probe.json
  docker exec -d "$C" python3 /opt/husarion/resume_probe.py --ctl-dir /tmp/ctl_main --component "$PLAT" \
    --event-code "$2" --steady-code "$STEADY_CODE" --tail-code "$4" --steps "$3" \
    --codes '["REAR_DRIVER_STATE_MISSING", "REAR_DRIVER_OVERHEAT", "COMPUTER_STATUS_STALE"]' \
    --prefix REAR_DRIVER_ --quiet-s 0.3 --settle-s "$settle" --out /tmp/resume_probe.json
  wait_for "$1: the probe ended" 60 "docker exec $C test -e /tmp/resume_probe.json"
  PROBE_RESULT=$(docker exec "$C" cat /tmp/resume_probe.json)
  log "$1: $PROBE_RESULT"
}
# True when no request, FAILED or PASSED, for a rear driver code other than the missing code arrived
# since the probe's read (argument: the probe's relay counts as JSON).
no_other_rear_request() {
  relay_json | jq -e --argjson s "$1" '
    def total: (.failed // 0) + (.passed // 0);
    def other: with_entries(select(.key | startswith("REAR_DRIVER_") and . != "REAR_DRIVER_STATE_MISSING"));
    ([.codes | other | to_entries[] | {(.key): (.value | total)}] | add // {})
      == ([$s | other | to_entries[] | {(.key): (.value | total)}] | add // {})' >/dev/null
}
# An attempt of a case measures one cycle. It is conclusive when its timing held: the gap or the
# absence ended in the window the case is about and, for a gap, no report tick fell between the
# message and the read. A slow runner can delay the relay by more than a report interval, so an
# attempt that was not conclusive is discarded with its times, and the case runs attempts until it
# has 3 conclusive cycles, at most 10. The checks of behaviour run on every attempt.
ATTEMPT_N=0
CONCLUSIVE=0
DISCARD_WHY=""
conclusive_cycles() { # <label> <attempt function> <arguments of the attempt>
  local label="$1" fn="$2" ok=0
  shift 2
  ATTEMPT_N=0
  while [ "$ok" -lt 3 ] && [ "$ATTEMPT_N" -lt 10 ]; do
    ATTEMPT_N=$((ATTEMPT_N + 1))
    CONCLUSIVE=0
    DISCARD_WHY=""
    "$fn" "$label, attempt $ATTEMPT_N" "$@"
    if [ "$CONCLUSIVE" = 1 ]; then
      ok=$((ok + 1))
    else
      log "$label, attempt $ATTEMPT_N: not counted, $DISCARD_WHY"
    fi
  done
  check "$label: 3 conclusive cycles in 10 attempts (got $ok conclusive cycles)" "[ $ok = 3 ]"
}
resume_attempt() { # <label> <tick code> <setup patch> <steps> <jq condition on the probe result> <tail code or empty>
  local label="$1" res why=""
  rear_present "$label"
  ugv_patch main "$3"
  run_probe "$label" "$2" "$4" "$6"
  res=$PROBE_RESULT
  jq -e "$5" <<<"$res" >/dev/null || why="the gap did not end in the window ($5)"
  jq -e '.steady_at_read == .steady_at_tick and .plugin_at_read == .plugin_at_patch' <<<"$res" >/dev/null ||
    why="$why a report tick fell between the patch and the read"
  if [ -z "$why" ]; then
    CONCLUSIVE=1
  else
    DISCARD_WHY="$why; tick at $(jq -r '.tick' <<<"$res") s, patch at $(jq -r '.steps[-1]' <<<"$res") s, message at $(jq -r '.message' <<<"$res") s, read at $(jq -r '.snapshot' <<<"$res") s, gap $(jq -r '.gap' <<<"$res") s, relay marker count $(jq -r '.steady_at_tick' <<<"$res") at the tick and $(jq -r '.steady_at_read' <<<"$res") at the read, plugin marker count $(jq -r '.plugin_at_patch' <<<"$res") at the patch and $(jq -r '.plugin_at_read' <<<"$res") at the read"
  fi
  wait_for "$label: the rear driver's missing code reaches the service as FAILED" 40 \
    "[ \"\$(relay_count failed REAR_DRIVER_STATE_MISSING)\" -gt $(jq -r '.relay.REAR_DRIVER_STATE_MISSING.failed' <<<"$res") ]"
  # A report tick between the patch and the message sends the rear driver's state from before the gap,
  # and a slow relay can deliver it after the read: the next two checks hold for a conclusive attempt.
  [ "$CONCLUSIVE" = 1 ] || return 0
  check "$label: no PASSED for the rear driver's missing code reached the service after the first message" \
    "[ \"\$(relay_count passed REAR_DRIVER_STATE_MISSING)\" = $(jq -r '.relay.REAR_DRIVER_STATE_MISSING.passed' <<<"$res") ]"
  check "$label: no request for any other rear driver code reached the service after the first message" \
    "no_other_rear_request '$(jq -c '.relay' <<<"$res")'"
}
# Messages keep coming and the rear driver is left out for 1 s, a half of the stale timeout: it is not
# missing, and its flag keeps being reported at every report tick of the absence. Both counts pass
# through the relay, so its lag cancels: the flag's FAILED requests inside the absence are compared
# with the requests of the tick marker inside the same window.
absence_attempt() { # <label>
  local label="$1" res fm st why=""
  rear_present "$label"
  fm=$(relay_count failed REAR_DRIVER_STATE_MISSING)
  run_probe "$label" "" "$(jq -nc --arg out '{"drivers": {"rear": null}}' --arg back "$REAR_BACK" '[[0, $out], [1.0, $back]]')" ""
  res=$PROBE_RESULT
  jq -e '(.steps[1] - .steps[0]) > 0.9 and (.steps[1] - .steps[0]) < 1.5' <<<"$res" >/dev/null ||
    why="the rear driver was not left out for about half the stale timeout"
  jq -e '(.at_steps[1].COMPUTER_STATUS_STALE.passed - .at_steps[0].COMPUTER_STATUS_STALE.passed) >= 3' <<<"$res" >/dev/null ||
    why="$why fewer than 3 report ticks reached the relay inside the absence"
  if [ -z "$why" ]; then
    CONCLUSIVE=1
  else
    DISCARD_WHY="$why; $(jq -c '{steps, marker: [.at_steps[].COMPUTER_STATUS_STALE.passed], flag: [.at_steps[].REAR_DRIVER_OVERHEAT.failed]}' <<<"$res")"
  fi
  st=$(relay_count passed "$STEADY_CODE")
  wait_for "$label: three report ticks ran after the rear driver came back" 20 \
    "[ \"\$(relay_count passed $STEADY_CODE)\" -ge $((st + 3)) ]"
  check "$label: no FAILED for the rear driver's missing code reached the service" \
    "[ \"\$(relay_count failed REAR_DRIVER_STATE_MISSING)\" = $fm ]"
  check "$label: the flag was reported at every report tick inside the absence, minus one" \
    "jq -e '(.at_steps[1].REAR_DRIVER_OVERHEAT.failed - .at_steps[0].REAR_DRIVER_OVERHEAT.failed) >= ((.at_steps[1].COMPUTER_STATUS_STALE.passed - .at_steps[0].COMPUTER_STATUS_STALE.passed) - 1)' <<<'$res'"
}
stage_21_stale_resume() {
  log "Stage 21: every driver state message decides which drivers are missing"
  box_reset
  PLUGIN_CFG=$'robot_id: "husarion_ugv"\nmodel: "panther"\nstale_timeout_ms: 2000\nreport_interval_ms: 150'
  RELAY_V=1
  box_start resume_missing
  ids husarion_ugv
  ugv_start main --model panther --rate 200
  wait_for "gateway healthy" 60 gateway_up
  wait_for "the tree exists" 30 "has_component $REAR"
  conclusive_cycles "gap ends before the next check tick" resume_attempt BATTERY_STATE_STALE \
    '{"publish": {"battery": false}}' \
    "$(jq -nc --arg off '{"publish": {"driver_state": false}}' --arg res "$RESUME" '[[0.05, $off], [2.07, $res, true]]')" \
    '.gap > 2.01 and .message < 2.34' REAR_DRIVER_UNDERVOLTAGE
  conclusive_cycles "gap ends after a check tick saw the stale topic" resume_attempt PLATFORM_DRIVER_STATE_STALE \
    '{"publish": {"driver_state": false}}' \
    "$(jq -nc --arg res "$RESUME" '[[0.05, $res, true]]')" \
    '.message < 1.5' ""
  conclusive_cycles "rear driver left out for half the timeout" absence_attempt
  box_stop
}

# ---------------------------------------------------------------------------
build_image
for s in $STAGES; do
  case "$s" in
    1) stage_1_panther ;;
    2) stage_2_stale ;;
    3) stage_3_stale_range ;;
    4) stage_4_default_fm ;;
    5) stage_5_lynx ;;
    6) stage_6_catalogue ;;
    7) stage_7_refused ;;
    8) stage_8_namespace ;;
    9) stage_9_stale_acts ;;
    10) stage_10_reporter_model ;;
    11) stage_11_report_interval ;;
    12) stage_12_service_load ;;
    12e) stage_12_service_load early ;;
    12i) stage_12_service_load idle ;;
    12r) relay_exact_case ;;
    13) stage_13_simulator ;;
    14) stage_14_catalogue_panther ;;
    15) stage_15_catalogue_lynx ;;
    16) stage_16_burst ;;
    17) stage_17_sources ;;
    18) stage_18_edge_rate ;;
    19) stage_19_restart_sources ;;
    20) stage_20_battery_unknown ;;
    21) stage_21_stale_resume ;;
    *) die "unknown stage $s" ;;
  esac
done

secs=$(( $(date +%s) - T_SUITE_START ))
log "$PASS checks passed, ${#FAILS[@]} failed, wall time ${secs}s"
if [ "${#FAILS[@]}" -gt 0 ]; then
  printf '  FAILED: %s\n' "${FAILS[@]}" >&2
  DIED=1
  exit 1
fi
