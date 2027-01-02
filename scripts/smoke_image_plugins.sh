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
# Checks that no library or executable a built image ships misses a shared
# library. The image takes only the colcon install tree from the builder stage,
# so a binary whose dependency is missing from the runtime stage builds, ships
# and then fails at its first load or start. Undefined symbols and libraries
# opened at run time (rosbag2 storage plugins, RMW implementations) are not checked.
#
# Usage: scripts/smoke_image_plugins.sh <image reference>

set -euo pipefail

IMAGE="${1:?usage: $0 <image reference>}"

# Detached, then `docker logs`: the output of an attached run can be cut short.
cid=$(docker run -d --entrypoint bash "$IMAGE" -c '
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
  source "${COLCON_WS}/install/setup.bash"
  libs=0 exes=0 bad=0
  while IFS= read -r file; do
    case "$file" in
      *.so | *.so.*) libs=$((libs + 1)) ;;
      *)
        # An executable file without the ELF magic is a script.
        head -c 4 "$file" | grep -qa "^.ELF" || continue
        exes=$((exes + 1))
        ;;
    esac
    name=${file#"${COLCON_WS}/install/"}
    if ! out=$(ldd "$file" 2>&1); then
      bad=$((bad + 1))
      echo "error: ldd cannot read $name:"
      echo "$out"
    elif missing=$(grep "not found" <<< "$out"); then
      bad=$((bad + 1))
      echo "error: $name misses a shared library:"
      echo "$missing"
    fi
  done < <(find "${COLCON_WS}/install" -type f \( -name "*.so" -o -name "*.so.*" -o -perm /111 \))
  echo "$libs libraries and $exes executables checked, $bad failed"
  [ "$libs" -gt 0 ] && [ "$exes" -gt 0 ] && [ "$bad" -eq 0 ]
')
trap 'docker rm -f "$cid" >/dev/null' EXIT

rc=$(docker wait "$cid")
docker logs "$cid" 2>&1
exit "$rc"
