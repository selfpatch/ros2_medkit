#!/bin/bash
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
#
# Checks that every shared library a built image ships can be loaded in it. The
# image takes only the colcon install tree from the builder stage, so a plugin
# whose dependency is missing from the runtime stage builds, ships and then fails
# at its first load.
#
# Usage: scripts/smoke_image_plugins.sh <image reference>

set -euo pipefail

IMAGE="${1:?usage: $0 <image reference>}"

# Detached, then `docker logs`: the output of an attached run can be cut short.
cid=$(docker run -d --entrypoint bash "$IMAGE" -c '
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
  source "${COLCON_WS}/install/setup.bash"
  libs=0 bad=0
  while IFS= read -r so; do
    libs=$((libs + 1))
    if missing=$(ldd "$so" | grep "not found"); then
      bad=$((bad + 1))
      echo "error: ${so#"${COLCON_WS}/install/"} cannot be loaded:"
      echo "$missing"
    fi
  done < <(find "${COLCON_WS}/install" -type f -name "*.so")
  echo "$libs libraries checked, $bad cannot be loaded"
  [ "$libs" -gt 0 ] && [ "$bad" -eq 0 ]
')
trap 'docker rm -f "$cid" >/dev/null' EXIT

rc=$(docker wait "$cid")
docker logs "$cid" 2>&1
exit "$rc"
