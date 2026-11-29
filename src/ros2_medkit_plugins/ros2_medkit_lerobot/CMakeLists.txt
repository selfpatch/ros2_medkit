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

cmake_minimum_required(VERSION 3.8)
project(ros2_medkit_lerobot)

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
find_package(ros2_medkit_gateway REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

# Only gateway headers (plugin interface, entity models): no gateway sources are
# compiled in, so the package builds from its own release repository.
add_library(ros2_medkit_lerobot MODULE
  src/lerobot_plugin.cpp
  src/lerobot_plugin_exports.cpp
  src/setup_registry.cpp)
target_include_directories(ros2_medkit_lerobot PRIVATE include)
medkit_target_dependencies(ros2_medkit_lerobot ros2_medkit_gateway rclcpp std_msgs)
target_link_libraries(ros2_medkit_lerobot nlohmann_json::nlohmann_json)
install(TARGETS ros2_medkit_lerobot LIBRARY DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  include(ROS2MedkitTestDomain)

  find_package(ament_lint_auto REQUIRED)
  # uncrustify/cpplint conflict with the project-wide clang-format (120 columns).
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_clang_format
  )
  ament_lint_auto_find_test_dependencies()

  # The build-and-test job skips the ament_cmake_clang_format rosdep key (linters
  # run in the quality job), so a missing package must not fail the configure.
  find_package(ament_cmake_clang_format QUIET)
  if(ament_cmake_clang_format_FOUND)
    file(GLOB_RECURSE _format_files "include/*.hpp" "src/*.cpp" "test/*.cpp")
    medkit_lint_config(.clang-format _clang_format_config)
    ament_clang_format(${_format_files}
      CONFIG_FILE "${_clang_format_config}")
  endif()

  find_package(ament_cmake_gtest REQUIRED)

  medkit_add_gtest(test_setup_registry test/test_setup_registry.cpp src/setup_registry.cpp)
  target_include_directories(test_setup_registry PRIVATE include)
  medkit_target_dependencies(test_setup_registry ros2_medkit_gateway)
  target_link_libraries(test_setup_registry nlohmann_json::nlohmann_json)

  medkit_add_gtest(test_lerobot_plugin_state
    test/test_lerobot_plugin_state.cpp src/lerobot_plugin.cpp src/setup_registry.cpp)
  target_include_directories(test_lerobot_plugin_state PRIVATE include)
  medkit_target_dependencies(test_lerobot_plugin_state ros2_medkit_gateway rclcpp std_msgs)
  target_link_libraries(test_lerobot_plugin_state nlohmann_json::nlohmann_json)

  # The launch file's params merge. Loads the launch file only: no ROS node.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_lerobot_launch test/test_lerobot_launch.py TIMEOUT 60)
  set_tests_properties(test_lerobot_launch PROPERTIES LABELS "unit")
  medkit_test_needs_no_domain(test_lerobot_launch)

  ros2_medkit_relax_vendor_warnings()
endif()

ament_package()
