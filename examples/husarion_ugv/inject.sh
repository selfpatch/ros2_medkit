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

# Hands a JSON merge patch to the virtual UGV of the running example. The keys are listed
# in the plugin's design page (section "Virtual UGV"). The driver names are those of the
# model the example runs (ROBOT_MODEL_NAME, default panther): front and rear, or default.
# Exit status: 0 the patch was applied, 1 it was refused, withdrawn or not finished, 2 wrong use.
#
#   examples/husarion_ugv/inject.sh '{"drivers": {"front": {"fault_flag": {"overheat": true}}}}'
#   examples/husarion_ugv/inject.sh '{"drivers": {"front": {"fault_flag": {"overheat": false}}}}'
set -eu
if [ $# -ne 1 ]; then
  echo "usage: $0 '<json merge patch>'" >&2
  exit 2
fi
if ! command -v jq >/dev/null; then
  echo "inject.sh needs jq" >&2
  exit 2
fi
if ! jq -e 'type == "object"' >/dev/null 2>&1 <<<"$1"; then
  echo "not a JSON object: $1" >&2
  exit 2
fi
model=${ROBOT_MODEL_NAME:-panther}
case "$model" in
  panther) valid="front rear" ;;
  lynx) valid=default ;;
  *) echo "ROBOT_MODEL_NAME must be panther or lynx" >&2; exit 2 ;;
esac
for name in $(jq -r '.drivers | if type == "object" then keys[] else empty end' <<<"$1"); do
  case " $valid " in
    *" $name "*) ;;
    *) echo "the $model has no driver '$name': the drivers are $valid" >&2; exit 1 ;;
  esac
done
# The publisher reads only *.json files, so the patch is renamed once complete. The publisher claims it
# by renaming it to <name>.claimed and deletes that file when it is done; it leaves <name>.rejected with
# the reason when it refused the patch.
# The publisher creates the directory when it starts, after the gateway.
printf '%s' "$1" | docker compose -f "$(dirname "$0")/compose.yaml" exec -T medkit sh -c '
  i=0
  until [ -d /tmp/ugv_ctl ]; do
    i=$((i + 1))
    [ "$i" -le 240 ] || { echo "the virtual UGV is not running" >&2; exit 1; }
    sleep 0.5
  done
  f=/tmp/ugv_ctl/$(date +%s%N)
  cat > "$f.part" && mv "$f.part" "$f.json" || exit 1
  # The publisher claims a patch by renaming it to .claimed and deletes that file after the outcome
  # is written; this script withdraws a patch by renaming it too. The rename that comes first decides.
  i=0
  late=0
  while [ -e "$f.json" ] || [ -e "$f.claimed" ]; do
    i=$((i + 1))
    if [ "$i" -gt 200 ] && [ "$late" = 0 ]; then
      # The publisher follows the simulation clock, so it takes nothing while the simulation stands still.
      if mv "$f.json" "$f.withdrawn" 2>/dev/null; then
        rm -f "$f.withdrawn"
        echo "the virtual UGV did not read the patch: it is withdrawn" >&2
        exit 1
      fi
      late=1
      i=0
    fi
    if [ "$i" -gt 200 ]; then
      echo "the virtual UGV claimed the patch and did not finish: the outcome is unknown" >&2
      exit 1
    fi
    sleep 0.05
  done
  if [ -e "$f.rejected" ]; then
    echo "the virtual UGV refused the patch: $(cat "$f.rejected")" >&2
    rm -f "$f.rejected"
    exit 1
  fi
  [ "$late" = 0 ] || echo "the virtual UGV took the patch as the wait ended: it is applied" >&2'
