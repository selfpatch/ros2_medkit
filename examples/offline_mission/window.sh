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

# Starts the example with the window of the simulation. The options go to "docker compose up".
set -e
cd "$(dirname "$0")"
if [[ "$DISPLAY" != :* && "$DISPLAY" != unix:* ]]; then
  echo "window.sh needs an X11 display of this computer, DISPLAY is \"$DISPLAY\"" >&2
  exit 1
fi
# A copy of the key of this display that also works inside of the container, readable only for you.
export XCOOKIE=${XDG_RUNTIME_DIR:-/tmp}/offline-mission.xcookie
(umask 077 && : > "$XCOOKIE")
if command -v xauth > /dev/null; then
  xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$XCOOKIE" nmerge - 2> /dev/null
fi
if [ ! -s "$XCOOKIE" ]; then
  echo "no key for the display found (is xauth installed?), the window may be refused" >&2
fi
exec docker compose --profile window up "$@"
