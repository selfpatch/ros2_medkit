# Copyright 2026 mfaferek93, bburda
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
project(ros2_medkit_log_bridge)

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
find_package(rcl_interfaces REQUIRED)
find_package(ros2_medkit_msgs REQUIRED)
find_package(ros2_medkit_fault_reporter REQUIRED)

# Library target (for testing)
add_library(log_bridge_lib SHARED
  src/log_bridge_node.cpp
  src/node_name_resolver.cpp
)

target_include_directories(log_bridge_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

medkit_target_dependencies(log_bridge_lib
  rclcpp
  rcl_interfaces
  ros2_medkit_msgs
  ros2_medkit_fault_reporter
)

# Executable
add_executable(log_bridge_node src/main.cpp)
target_link_libraries(log_bridge_node log_bridge_lib)
medkit_target_dependencies(log_bridge_node rclcpp)

install(TARGETS log_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS log_bridge_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rcl_interfaces ros2_medkit_msgs ros2_medkit_fault_reporter)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  medkit_lint_config(.clang-format ament_cmake_clang_format_CONFIG_FILE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify ament_cmake_cpplint ament_cmake_clang_tidy)
  ament_lint_auto_find_test_dependencies()

  ros2_medkit_clang_tidy()

  include(ROS2MedkitTestDomain)

  medkit_add_gtest(test_log_bridge test/test_log_bridge.cpp)
  target_link_libraries(test_log_bridge log_bridge_lib)
  medkit_target_dependencies(test_log_bridge rclcpp rcl_interfaces ros2_medkit_msgs)

  medkit_add_gtest(test_node_name_resolver test/test_node_name_resolver.cpp)
  target_link_libraries(test_node_name_resolver log_bridge_lib)

  # Integration test (launch_testing): fault_manager + bridge + synthetic /rosout
  install(DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )
  # TIMEOUT is above the worst case, every wait in the file running out, so a
  # stuck wait fails with its own message instead of a CTest kill: params check
  # 2 x 30 s, setUpClass 10 + 15 s, test_01 25 s, test_02 15 + 5 + 12 s,
  # test_03 15 + 5 s, test_04 25 s, test_05 25 s, one 5 s list_faults call past
  # each deadline (8 x 5 s), shutdown 30 + 15 s: about 300 s.
  medkit_add_launch_test(test_integration test/test_integration.test.py TIMEOUT 320)
  medkit_add_launch_test(test_heal_quiet test/test_heal_quiet.test.py TIMEOUT 150)

  ros2_medkit_relax_vendor_warnings()
endif()

ament_package()
