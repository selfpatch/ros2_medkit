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

# Starts the network loss, plugs in the inspection camera and starts the software of the robot.
#
# The cable has to be there first: the processes of ROS recognise each other as being on the same
# computer by their network addresses. With a cable that comes later, the images do not go
# through shared memory and some of them get lost.
set -e
if [ -z "$GZ_IP" ]; then
  echo "the simulator is not running" >&2
  exit 1
fi
case $NETWORK in
  depot)
    dock=$(PYTHONPATH=/assets python3 -c 'from field import DOCK; print(*DOCK)')
    # shellcheck disable=SC2086  # two numbers
    {
      "$(ros2 pkg prefix offmission_sim)/lib/offmission_sim/uplink" $dock || true
      # Better no robot than one that has a network in the field, or none at the depot. "ros2 launch"
      # has the process id of this script.
      echo "the network loss has stopped, so the robot stops too" >&2
      kill $$
    } &
    ;;
  everywhere) ;;
  *) echo "NETWORK is depot or everywhere, not \"$NETWORK\"" >&2; exit 1 ;;
esac
"$(ros2 pkg prefix offmission_camera)/lib/offmission_camera/camera_device" &
for _ in $(seq 50); do
  if [ "$(cat /sys/class/net/cam0/carrier 2> /dev/null)" = 1 ]; then
    exec ros2 launch offmission_robot robot.launch.py
  fi
  sleep 0.1
done
echo "the cable of the inspection camera is not there after 5 s" >&2
exit 1
