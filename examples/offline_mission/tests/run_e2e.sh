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
#   run_e2e.sh ready      the check before a mission, and a start from the REST API
#   run_e2e.sh offline    the network loss in the field, and a fault from there
#   run_e2e.sh fault      a mission with a loose camera cable, and the reset
#   run_e2e.sh mission    a mission on the short route, without a network
#   run_e2e.sh drive      a drive up row 17, then missions that have to stop
#   run_e2e.sh            all, one after the other
# It has its own compose project, so a running example is not touched. Set KEEP=1 to leave it
# running, and BUILD=false to test the image that is there already.
set -e
cd "$(dirname "$0")/.."
part=${1:-all}
case $part in
  ready | offline | fault | mission | drive | all) ;;
  *) echo "usage: run_e2e.sh [ready|offline|fault|mission|drive]" >&2; exit 2 ;;
esac
export COMPOSE_PROJECT_NAME=offline-mission-e2e-$part
export COMPOSE_FILE=${COMPOSE_FILE:-compose.yaml}:tests/small_disk.yaml
# Any free port. Most checks run inside of the container, check_offline.py asks for the port.
export MEDKIT_PORT=0
export NETWORK=depot

finish() {
  status=$?
  if [ $status -ne 0 ]; then
    docker compose logs --no-color --tail 60 || true
  fi
  if [ -z "$KEEP" ]; then
    docker compose down --volumes --timeout 5
  fi
  exit $status
}
trap finish EXIT

# A robot of an earlier run with KEEP=1 is not at the depot any more.
docker compose down --volumes --timeout 5

if [ "$BUILD" != false ]; then
  docker compose build sim
fi

check() {
  echo "== $*"
  docker compose exec -T robot /entrypoint.sh python3 - "${@:2}" < "tests/$1"
}
if [ "$part" = ready ] || [ "$part" = all ]; then
  RECORDING=false docker compose up --detach --wait sim robot
  check check_ready.py recorder_off
fi
docker compose up --detach --wait sim robot
if [ "$part" = ready ] || [ "$part" = all ]; then
  check check_ready.py all
fi
if [ "$part" = offline ] || [ "$part" = all ]; then
  echo "== check_offline.py"
  python3 tests/check_offline.py
fi
if [ "$part" = fault ] || [ "$part" = all ]; then
  check check_fault.py
fi
if [ "$part" = mission ] || [ "$part" = all ]; then
  check check_mission.py restarts
  check check_mission.py healthy
fi
if [ "$part" = drive ] || [ "$part" = all ]; then
  check check_drive.py
  check check_mission.py stops
fi
