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
# in the plugin's design page (section "Virtual UGV").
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
# The publisher reads only *.json files, so the patch is renamed once complete. It deletes the
# file when it has read it, and leaves <name>.rejected with the reason when it refused the patch.
printf '%s' "$1" | docker compose -f "$(dirname "$0")/compose.yaml" exec -T medkit sh -c '
  f=/tmp/ugv_ctl/$(date +%s%N)
  cat > "$f.part" && mv "$f.part" "$f.json" || exit 1
  i=0
  while [ -e "$f.json" ]; do
    i=$((i + 1))
    [ "$i" -le 200 ] || { echo "the virtual UGV did not read the patch" >&2; exit 1; }
    sleep 0.05
  done
  if [ -e "$f.rejected" ]; then
    echo "the virtual UGV refused the patch: $(cat "$f.rejected")" >&2
    rm -f "$f.rejected"
    exit 1
  fi'
