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

# Start script of the agent container. Every subcommand except `run` goes to the agent as it
# is (`pair`, `status`). `run` waits until the state directory holds a pairing, then replaces
# this script with the agent. While it waits, nothing connects anywhere.
set -u
AGENT=/usr/local/bin/selfpatch-agent
STATE="${SELFPATCH_AGENT_STATE:-/data}"

if [ "${1:-run}" != run ]; then
  exec "$AGENT" "$@"
fi
[ $# -eq 0 ] || shift

if [ ! -s "$STATE/agent.toml" ] || [ ! -s "$STATE/credential.json" ]; then
  echo "selfpatch agent: not paired, no connection open. Pair with a code from app.selfpatch.ai:" \
    "docker compose run --rm agent pair --medkit-url http://medkit:8080"
  echo "selfpatch agent: to turn it off, run: HUSARION_SIM_AGENT=0 docker compose up -d"
  trap 'exit 0' TERM INT
  until [ -s "$STATE/agent.toml" ] && [ -s "$STATE/credential.json" ]; do
    sleep 2 &
    wait $!
  done
fi
exec "$AGENT" run "$@"
