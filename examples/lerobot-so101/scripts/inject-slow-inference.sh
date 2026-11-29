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

# Add a delay to each model inference of the next attempts, until
# ./scripts/restore-normal.sh. lerobot-medkit raises INFERENCE_SLOW on the policy app
# (so101-lerobot-policy) once the mean of two inferences is above 300 ms.
# Usage: ./scripts/inject-slow-inference.sh [delay_ms]   (default 500)
set -eu
DELAY="${1:-500}"
CONTAINER="${EXAMPLE_CONTAINER:-lerobot_so101_example}"
ROS="source /opt/example_ws/install/setup.bash"
docker exec "$CONTAINER" bash -c "$ROS && ros2 param set /episode_runner inference_delay_ms $DELAY"
echo "Each model inference takes $DELAY ms more, from the next attempt on. Undo with ./scripts/restore-normal.sh"
