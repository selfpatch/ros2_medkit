# Copyright 2025-2026 mfaferek93, bburda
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
project(ros2_medkit_fault_reporter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ros2_medkit_cmake REQUIRED)
include(ROS2MedkitCcache)
include(ROS2MedkitSanitizers)
include(ROS2MedkitCoverage)
include(ROS2MedkitLinting)
include(ROS2MedkitWarnings)

find_package(ament_cmake REQUIRED)

include(ROS2MedkitCompat)

find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(ros2_medkit_fault_detection REQUIRED)
find_package(ros2_medkit_msgs REQUIRED)

# ROS-free core: filter and reporting logic
include(cmake/fault_reporter_core.cmake)

# Library target
add_library(fault_reporter_lib SHARED
  src/fault_reporter.cpp
)

# The core is linked into the library and not installed on its own.
target_link_libraries(fault_reporter_lib $<BUILD_INTERFACE:fault_reporter_core>
  ros2_medkit_fault_detection::ros2_medkit_fault_detection)

target_include_directories(fault_reporter_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

medkit_target_dependencies(fault_reporter_lib
  rclcpp
  rclcpp_lifecycle
  ros2_medkit_msgs
)

# Install library
install(TARGETS fault_reporter_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Export for downstream packages
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle ros2_medkit_fault_detection ros2_medkit_msgs)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  medkit_lint_config(.clang-format ament_cmake_clang_format_CONFIG_FILE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify ament_cmake_cpplint ament_cmake_clang_tidy)
  ament_lint_auto_find_test_dependencies()

  ros2_medkit_clang_tidy()

  include(ROS2MedkitTestDomain)

  # Unit tests
  medkit_add_gtest(test_local_filter test/test_local_filter.cpp)
  target_link_libraries(test_local_filter fault_reporter_lib)
  medkit_target_dependencies(test_local_filter rclcpp rclcpp_lifecycle ros2_medkit_msgs)

  medkit_add_gtest(test_fault_reporter_construction test/test_fault_reporter_construction.cpp)
  target_link_libraries(test_fault_reporter_construction fault_reporter_lib)
  medkit_target_dependencies(test_fault_reporter_construction rclcpp rclcpp_lifecycle ros2_medkit_msgs)

  # Pure logic: links the ROS-free core only, creates no node.
  medkit_add_gtest(test_validate_filter_params test/test_validate_filter_params.cpp)
  target_link_libraries(test_validate_filter_params fault_reporter_core)
  medkit_test_needs_no_domain(test_validate_filter_params)

  medkit_add_gtest(test_reporter_core test/test_reporter_core.cpp)
  target_link_libraries(test_reporter_core fault_reporter_core)
  medkit_test_needs_no_domain(test_reporter_core)

  medkit_add_gtest(test_resend_wait test/test_resend_wait.cpp)
  target_link_libraries(test_resend_wait fault_reporter_core)
  medkit_test_needs_no_domain(test_resend_wait)

  # The shared C++ test poll of ros2_medkit_cmake, which compiles nothing itself.
  medkit_add_gtest(test_wait_until test/test_wait_until.cpp)
  medkit_test_needs_no_domain(test_wait_until)

  # Test node of the delivery tests.
  add_executable(delivery_probe_node test/delivery_probe_node.cpp)
  target_link_libraries(delivery_probe_node fault_reporter_lib)
  medkit_test_use_helpers(delivery_probe_node)
  medkit_target_dependencies(delivery_probe_node rclcpp ros2_medkit_msgs)
  # A report_fault server that never answers, or accepts everything, at once or late.
  add_executable(silent_manager_node test/silent_manager_node.cpp)
  medkit_target_dependencies(silent_manager_node rclcpp ros2_medkit_msgs)
  install(TARGETS delivery_probe_node silent_manager_node DESTINATION lib/${PROJECT_NAME})

  # Integration tests
  install(DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )

  medkit_add_launch_test(test_integration test/test_integration.test.py TIMEOUT 60)

  medkit_add_launch_test(test_delivery test/test_delivery.test.py TIMEOUT 300)

  # A launch test and its children on one domain. It lives here rather than in
  # ros2_medkit_cmake because that package is declared NONE, and on Humble
  # launch_testing_ament_cmake reaches the deprecated FindPythonLibs, which
  # cannot find libpython without a language enabled. This package compiles and
  # already runs a launch test on every distro.
  medkit_add_launch_test(test_domain_launch test/test_domain_launch.test.py TIMEOUT 300
    LABELS "integration")

  ros2_medkit_relax_vendor_warnings()
endif()

ament_package()
