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

# The simulator and the robot use the same image. The gateway and the fault manager of ros2_medkit
# are built from this repository, so the build needs its root:
#   docker build -f examples/offline_mission/Dockerfile .
# Dockerfile.dockerignore lists what the build gets to see.

# The ground and the grass are large files, so they are made here and not kept in the repository.
# The map for Nav2 comes from the same numbers.
FROM ubuntu:24.04 AS terrain
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-numpy python3-pil \
 && rm -rf /var/lib/apt/lists/*
COPY examples/offline_mission/assets/*.py /assets/
COPY examples/offline_mission/assets/textures /assets/textures
RUN python3 /assets/terrain.py /terrain && python3 /assets/ground_texture.py /terrain \
 && python3 /assets/farm_map.py /map

FROM ros:jazzy-ros-base AS base
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim \
      ros-jazzy-ros2-control ros-jazzy-diff-drive-controller ros-jazzy-gpio-controllers \
      ros-jazzy-joint-state-broadcaster \
      ros-jazzy-robot-state-publisher ros-jazzy-xacro \
      ros-jazzy-nav2-bt-navigator ros-jazzy-nav2-controller ros-jazzy-nav2-lifecycle-manager \
      ros-jazzy-nav2-map-server ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-planner \
      ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-robot-localization \
      iproute2 \
      ros-jazzy-rosbag2-cpp ros-jazzy-rosbag2-storage-default-plugins \
      ros-jazzy-rosbag2-storage-mcap ros-jazzy-yaml-cpp-vendor libsqlite3-0 libssl3t64 \
 && rm -rf /var/lib/apt/lists/*

# Before the example, so that a change there does not compile the gateway again.
FROM base AS medkit
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      libsqlite3-dev libssl-dev nlohmann-json3-dev pkg-config \
 && rm -rf /var/lib/apt/lists/*
COPY src/ros2_medkit_cmake /ws/src/ros2_medkit_cmake
COPY src/ros2_medkit_msgs /ws/src/ros2_medkit_msgs
COPY src/ros2_medkit_serialization /ws/src/ros2_medkit_serialization
COPY src/ros2_medkit_fault_detection /ws/src/ros2_medkit_fault_detection
COPY src/ros2_medkit_fault_manager /ws/src/ros2_medkit_fault_manager
COPY src/ros2_medkit_gateway /ws/src/ros2_medkit_gateway
RUN . /opt/ros/jazzy/setup.sh && cd /ws \
 && MAKEFLAGS=-j2 colcon build --executor sequential --merge-install \
      --install-base /opt/medkit --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log \
 && strip /opt/medkit/lib/ros2_medkit_*/*_node

FROM base AS build
COPY examples/offline_mission/src /ws/src
RUN . /opt/ros/jazzy/setup.sh && cd /ws \
 && MAKEFLAGS=-j2 colcon build --executor sequential --merge-install \
      --install-base /opt/offmission --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM base
# Only for the network loss in the field, see src/offmission_sim/src/uplink.cpp.
RUN apt-get update \
 && apt-get install -y --no-install-recommends nftables \
 && rm -rf /var/lib/apt/lists/*
COPY --from=medkit /opt/medkit /opt/medkit
COPY --from=build /opt/offmission /opt/offmission
COPY examples/offline_mission/assets/meshes /assets/meshes
COPY --from=terrain /terrain /assets/meshes
COPY --from=terrain /map /assets/map
COPY examples/offline_mission/assets/field.py /assets/
COPY examples/offline_mission/sim /sim
COPY examples/offline_mission/entrypoint.sh examples/offline_mission/robot.sh /
ENTRYPOINT ["/entrypoint.sh"]
