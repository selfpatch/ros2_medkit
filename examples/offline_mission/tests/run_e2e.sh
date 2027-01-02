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

# Starts the example without a window and checks it.
#   run_e2e.sh mission    a mission on the short route
#   run_e2e.sh drive      a drive up row 17, then missions that have to stop
#   run_e2e.sh            both, one after the other
# It has its own compose project, so a running example is not touched. Set KEEP=1 to leave it
# running.
set -e
cd "$(dirname "$0")/.."
part=${1:-all}
case $part in
  mission | drive | all) ;;
  *) echo "usage: run_e2e.sh [mission|drive]" >&2; exit 2 ;;
esac
export COMPOSE_PROJECT_NAME=offline-mission-e2e-$part

finish() {
  status=$?
  if [ $status -ne 0 ]; then
    docker compose logs --no-color --tail 60 || true
  fi
  if [ -z "$KEEP" ]; then
    docker compose down --timeout 5
  fi
  exit $status
}
trap finish EXIT

# A robot of an earlier run with KEEP=1 is not at the depot any more.
docker compose down --timeout 5
docker compose up --build --detach --wait sim robot

check() {
  echo "== $*"
  docker compose exec -T robot /entrypoint.sh python3 - "${@:2}" < "tests/$1"
}
if [ "$part" != drive ]; then
  check check_mission.py restarts
  check check_mission.py healthy
fi
if [ "$part" != mission ]; then
  check check_drive.py
  check check_mission.py stops
fi
