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

cmake_minimum_required(VERSION 3.8)
project(ros2_medkit_husarion_ugv)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ros2_medkit_cmake REQUIRED)
include(ROS2MedkitCompat)
include(ROS2MedkitCcache)
include(ROS2MedkitSanitizers)
include(ROS2MedkitCoverage)
include(ROS2MedkitLinting)
include(ROS2MedkitWarnings)

find_package(ament_cmake REQUIRED)

# husarion_ugv_msgs is released for Humble and Jazzy only. Without it the
# package builds nothing.
find_package(husarion_ugv_msgs QUIET)
if(NOT husarion_ugv_msgs_FOUND)
  message(STATUS "ros2_medkit_husarion_ugv: husarion_ugv_msgs not found, nothing is built")
  ament_package()
  return()
endif()

find_package(ros2_medkit_gateway REQUIRED)
find_package(ros2_medkit_msgs REQUIRED)
find_package(ros2_medkit_fault_reporter REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

# Symbols from ros2_medkit_gateway are resolved from the host process at runtime.
add_library(ros2_medkit_husarion_ugv MODULE
  src/catalogue.cpp
  src/husarion_plugin.cpp
  src/plugin_entry.cpp
)
target_include_directories(ros2_medkit_husarion_ugv PRIVATE include)
medkit_target_dependencies(ros2_medkit_husarion_ugv
  ros2_medkit_gateway ros2_medkit_msgs rclcpp std_msgs sensor_msgs husarion_ugv_msgs)
target_link_libraries(ros2_medkit_husarion_ugv
  nlohmann_json::nlohmann_json
  ros2_medkit_fault_reporter::fault_reporter_lib)
target_link_options(ros2_medkit_husarion_ugv PRIVATE -Wl,--unresolved-symbols=ignore-all)

install(TARGETS ros2_medkit_husarion_ugv LIBRARY DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # uncrustify and cpplint conflict with the project-wide clang-format.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_clang_format
    ament_cmake_pep257
  )
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_clang_format QUIET)
  if(ament_cmake_clang_format_FOUND)
    file(GLOB_RECURSE _format_files "include/*.hpp" "src/*.cpp")
    medkit_lint_config(.clang-format _clang_format_config)
    ament_clang_format(${_format_files}
      CONFIG_FILE "${_clang_format_config}")
  endif()
endif()

ament_package()
