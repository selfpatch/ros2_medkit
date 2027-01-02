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

cmake_minimum_required(VERSION 3.22)
project(offmission_sim)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-sim REQUIRED)
find_package(gz-transport REQUIRED)

add_executable(status_light src/status_light.cpp)
target_link_libraries(status_light gz-msgs::core gz-transport::core)

add_executable(uplink src/uplink.cpp)
target_link_libraries(uplink gz-msgs::core gz-transport::core)

# Plugins that Gazebo loads.
foreach(plugin drive_watchdog tyre_grip)
  add_library(${plugin} SHARED src/${plugin}.cpp)
  target_link_libraries(${plugin} gz-plugin::register gz-sim::core)
endforeach()

install(TARGETS drive_watchdog status_light tyre_grip uplink DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS src/simulator.py DESTINATION lib/${PROJECT_NAME})

ament_package()
