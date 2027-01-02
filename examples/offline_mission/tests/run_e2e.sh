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

# Starts the example without a window, drives up row 17 and checks the result. It uses its own
# compose project, so a running example is not touched. Set KEEP=1 to leave it running.
set -e
cd "$(dirname "$0")/.."
export COMPOSE_PROJECT_NAME=offline-mission-e2e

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
docker compose exec -T robot /entrypoint.sh python3 - < tests/check_drive.py
