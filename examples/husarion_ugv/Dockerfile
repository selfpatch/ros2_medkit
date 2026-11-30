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

# Medkit side of the Gazebo example, on top of the image that the plugin's integration tests
# use: the gateway, the fault manager and the Husarion plugin built from this tree, the
# virtual UGV publisher and the medkit user. compose.yaml builds that image first and passes
# it in as the build context "base". This layer adds the Husarion system monitor and the
# message packages of Gazebo's topics. Build context: the repository root.
FROM base
ARG HUSARION_UGV_ROS_TAG=2.3.2
# Host of the Ubuntu archive; set it when archive.ubuntu.com is not reachable.
ARG UBUNTU_MIRROR=archive.ubuntu.com
USER root
# hadolint ignore=DL3008
RUN sed -i "s#archive.ubuntu.com#${UBUNTU_MIRROR}#" /etc/apt/sources.list.d/ubuntu.sources \
 && apt-get update -qq >/dev/null \
 && apt-get install -y -qq --no-install-recommends libyaml-cpp-dev \
      ros-jazzy-husarion-ugv-msgs ros-jazzy-generate-parameter-library ros-jazzy-diagnostic-updater \
      ros-jazzy-realtime-tools >/dev/null \
 && rm -rf /var/lib/apt/lists/*
# Message packages of the topics Gazebo's ros2_control publishes: controller_manager_msgs
# (controller_manager/activity), pal_statistics_msgs (statistics and introspection_data),
# control_msgs (dynamic_joint_states). The gateway and the fault manager need them to decode.
# hadolint ignore=DL3008
RUN apt-get update -qq >/dev/null \
 && apt-get install -y -qq --no-install-recommends ros-jazzy-controller-manager-msgs \
      ros-jazzy-pal-statistics-msgs ros-jazzy-control-msgs >/dev/null \
 && rm -rf /var/lib/apt/lists/*
# The system monitor is not in the Gazebo image and not released as a package, so it is built
# from husarion_ugv_ros at the tag of the Gazebo image.
RUN mkdir -p /opt/husarion_ws/src \
 && curl -fsSL "https://github.com/husarion/husarion_ugv_ros/archive/refs/tags/${HUSARION_UGV_ROS_TAG}.tar.gz" \
    | tar -xz -C /opt/husarion_ws/src \
 && bash -c 'set -eo pipefail; source /opt/ros/jazzy/setup.bash; cd /opt/husarion_ws; \
    colcon build --packages-select husarion_ugv_utils husarion_ugv_diagnostics \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF > build.log 2>&1 \
      || { tail -40 build.log; exit 1; }' \
 && rm -rf /opt/husarion_ws/build /opt/husarion_ws/src
COPY examples/husarion_ugv/entry.sh /opt/husarion/entry.sh
RUN chmod -R a+rX /opt/husarion /opt/husarion_ws && chmod a+x /opt/husarion/entry.sh \
 && mkdir -p /var/lib/husarion-sim/bags && chown -R medkit /var/lib/husarion-sim
USER medkit
ENTRYPOINT ["/opt/husarion/entry.sh"]
