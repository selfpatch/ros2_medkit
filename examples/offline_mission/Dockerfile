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

# The simulator and the robot use the same image.

# The ground and the grass are large files, so they are made here and not kept in the repository.
# The map for Nav2 comes from the same numbers.
FROM ubuntu:24.04 AS terrain
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-numpy python3-pil \
 && rm -rf /var/lib/apt/lists/*
COPY assets/*.py /assets/
COPY assets/textures /assets/textures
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
 && rm -rf /var/lib/apt/lists/*

FROM base AS build
COPY src /ws/src
RUN . /opt/ros/jazzy/setup.sh && cd /ws \
 && MAKEFLAGS=-j2 colcon build --executor sequential --merge-install \
      --install-base /opt/offmission --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

FROM base
COPY --from=build /opt/offmission /opt/offmission
COPY assets/meshes /assets/meshes
COPY --from=terrain /terrain /assets/meshes
COPY --from=terrain /map /assets/map
COPY assets/field.py /assets/
COPY sim /sim
COPY entrypoint.sh robot.sh /
ENTRYPOINT ["/entrypoint.sh"]
