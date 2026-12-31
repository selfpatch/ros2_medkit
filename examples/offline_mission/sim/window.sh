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

# The window of the simulation. The camera follows the robot.
ask() {
  gz service -s "$1" --reqtype "$2" --reptype gz.msgs.Boolean --timeout 2000 --req "$3" 2>/dev/null |
    grep -q true
}
follow_robot() {
  until ask /gui/follow gz.msgs.StringMsg 'data: "robot"'; do sleep 2; done
  ask /gui/follow/offset gz.msgs.Vector3d 'x: 5.0, y: -3.2, z: 2.4'
}
follow_robot &
exec gz sim -g --gui-config /sim/window.config
