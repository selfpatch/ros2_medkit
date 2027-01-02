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

# Writes the world and starts the simulator without a window.
set -e
python3 /sim/make_world.py /tmp/farm.sdf --detail "${DETAIL:-high}"
helpers=$(ros2 pkg prefix offmission_sim)/lib/offmission_sim
export GZ_SIM_SYSTEM_PLUGIN_PATH=$helpers
"$helpers/status_light" &
# The clock starts at the time of the computer. If it started at zero, a restart of the simulator
# would send the robot back in time, and its controllers would wait for the old time to come.
exec gz sim -s -r -v 2 --headless-rendering --initial-sim-time "$(date +%s)" /tmp/farm.sdf
