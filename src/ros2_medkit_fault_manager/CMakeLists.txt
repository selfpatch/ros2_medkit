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

cmake_minimum_required(VERSION 3.14)
project(ros2_medkit_fault_manager)

option(POSTGRES_SUPPORT "Enable PostgreSQL support" OFF)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Shared cmake modules (multi-distro compat, ccache, linting)
find_package(ros2_medkit_cmake REQUIRED)
include(ROS2MedkitCompat)
include(ROS2MedkitCcache)
include(ROS2MedkitSanitizers)
include(ROS2MedkitCoverage)
include(ROS2MedkitLinting)
include(ROS2MedkitWarnings)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_yaml_param_parser REQUIRED)
find_package(ros2_medkit_fault_detection REQUIRED)
find_package(ros2_medkit_msgs REQUIRED)
find_package(ros2_medkit_serialization REQUIRED)
if(POSTGRES_SUPPORT)
  find_package(PostgreSQL REQUIRED)
  include(FetchContent)

  # EXCLUDE_FROM_ALL keeps libpqxx out of this package's install. CMake < 3.28 has no such
  # option in fetchcontent_declare, so the subdirectory is added by hand below.
  set(_pqxx_exclude_from_all "")
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.28)
    set(_pqxx_exclude_from_all EXCLUDE_FROM_ALL)
  endif()
  fetchcontent_declare(pqxx
    GIT_REPOSITORY https://github.com/jtv/libpqxx.git
    GIT_TAG        7.10.7
    GIT_SHALLOW    TRUE
    ${_pqxx_exclude_from_all}
  )

  # Save medkit flags to restore them later. Not required per-se, but doesn't hurt to handle them either
  set(_medkit_saved_cxx_flags "${CMAKE_CXX_FLAGS}")
  get_directory_property(_medkit_saved_opts COMPILE_OPTIONS)
  string(REGEX REPLACE "(^|[ ])-W[^ ]*" " " CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
  set_directory_properties(PROPERTIES COMPILE_OPTIONS "")

  # No warnings-as-errors, include-what-you-use or clang-tidy for pqxx. An empty normal variable
  # hides a cache value from -D; unset() would expose it. Restored after pqxx.
  set(_medkit_saved_warning_as_error "${CMAKE_COMPILE_WARNING_AS_ERROR}")
  set(CMAKE_COMPILE_WARNING_AS_ERROR OFF)
  set(CMAKE_CXX_INCLUDE_WHAT_YOU_USE "")
  set(CMAKE_CXX_CLANG_TIDY "")
  # Keep the libpqxx tests out of this build. Its BUILD_DOC is OFF by default; setting it here makes
  # CMake 3.22 warn about CMP0077.
  set(SKIP_BUILD_TEST ON)

  # libpqxx must be static: it is not installed. ament on Lyrical defaults BUILD_SHARED_LIBS to ON.
  set(_medkit_saved_build_shared_libs "${BUILD_SHARED_LIBS}")
  set(BUILD_SHARED_LIBS OFF)
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.28)
    fetchcontent_makeavailable(pqxx)
  else()
    fetchcontent_getproperties(pqxx)
    if(NOT pqxx_POPULATED)
      fetchcontent_populate(pqxx)
      add_subdirectory(${pqxx_SOURCE_DIR} ${pqxx_BINARY_DIR} EXCLUDE_FROM_ALL)
    endif()
  endif()
  set(BUILD_SHARED_LIBS "${_medkit_saved_build_shared_libs}")
  set(CMAKE_COMPILE_WARNING_AS_ERROR "${_medkit_saved_warning_as_error}")
  unset(CMAKE_CXX_INCLUDE_WHAT_YOU_USE)
  unset(CMAKE_CXX_CLANG_TIDY)

  # Restore medkit flags now that pqxx is compiled
  set(CMAKE_CXX_FLAGS "${_medkit_saved_cxx_flags}")
  set_directory_properties(PROPERTIES COMPILE_OPTIONS "${_medkit_saved_opts}")

  # Make headers available to SYSTEM
  # Once CMake3.25 is globally supported (Ubuntu 22.04 ships with CMake3.22)
  # the snippet below could be replaced with fetchcontent_declare(pqxx ... SYSTEM)
  foreach(_pqxx_tgt pqxx pqxx_shared pqxx_static)
    if(TARGET ${_pqxx_tgt})
      target_compile_options(${_pqxx_tgt} PRIVATE -w)
      get_target_property(_pqxx_inc ${_pqxx_tgt} INTERFACE_INCLUDE_DIRECTORIES)
      if(_pqxx_inc)
        set_target_properties(${_pqxx_tgt} PROPERTIES
          INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_pqxx_inc}")
      endif()
    endif()
  endforeach()
endif()

find_package(SQLite3 REQUIRED)
find_package(nlohmann_json REQUIRED)
# OpenSSL EVP SHA-256 for the tamper-evident audit log hash chain
find_package(OpenSSL REQUIRED)
# yaml-cpp is required as transitive dependency from ros2_medkit_serialization
medkit_find_yaml_cpp()
# rosbag2 for time-window snapshot recording
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)

medkit_detect_compat_defs()

# ROS-free core: storage, threshold resolver, correlation engine and audit log
include(cmake/fault_manager_core.cmake)

# Library target (shared between executable and tests)
set(FAULT_MANAGER_FILES
    src/capture_thread_pool.cpp
    src/fault_manager_node.cpp
    src/pending_topic_watcher.cpp
    src/retention_worker.cpp
    src/snapshot_capture.cpp
    src/rosbag_capture.cpp
    src/ros2/fault_msg_conversions.cpp
    src/ros2/ros_event_sink.cpp
    src/ros2/ros_log_sink.cpp
)
add_library(fault_manager_lib STATIC
  ${FAULT_MANAGER_FILES}
)

target_include_directories(fault_manager_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

medkit_target_dependencies(fault_manager_lib PUBLIC
  rclcpp
  rcl_yaml_param_parser
  ros2_medkit_msgs
  ros2_medkit_serialization
  rosbag2_cpp
  rosbag2_storage
)

target_link_libraries(fault_manager_lib PUBLIC
  fault_manager_core
  ros2_medkit_fault_detection::ros2_medkit_fault_detection
)

medkit_apply_compat_defs(fault_manager_lib)

# Executable target
add_executable(fault_manager_node src/main.cpp)
target_link_libraries(fault_manager_node fault_manager_lib)

# Install targets
install(TARGETS fault_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(std_msgs REQUIRED)

  medkit_lint_config(.clang-format ament_cmake_clang_format_CONFIG_FILE)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_uncrustify ament_cmake_cpplint ament_cmake_clang_tidy)
  ament_lint_auto_find_test_dependencies()

  ros2_medkit_clang_tidy()

  include(ROS2MedkitTestDomain)

  # Manifest test: the storage plugins declared as exec/test dependencies.
  # Creates no ROS node, so it needs no domain.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_rosbag_storage_dependency test/test_rosbag_storage_dependency.py
    TIMEOUT 60)
  set_tests_properties(test_rosbag_storage_dependency PROPERTIES LABELS "unit")
  medkit_test_needs_no_domain(test_rosbag_storage_dependency)

  # Unit tests
  # Each GTest target that instantiates ROS 2 nodes takes a ROS_DOMAIN_ID from this
  # package's pool so it cannot interfere with launch_testing integration tests that run
  # concurrently in the same CTest invocation and launch their own fault_manager_node
  # subprocess.
  medkit_add_gtest(test_fault_manager test/test_fault_manager.cpp)
  target_link_libraries(test_fault_manager fault_manager_lib)
  medkit_target_dependencies(test_fault_manager rclcpp ros2_medkit_msgs std_msgs)

  # SQLite storage tests
  medkit_add_gtest(test_sqlite_storage test/test_sqlite_storage.cpp)
  target_link_libraries(test_sqlite_storage fault_manager_lib)
  medkit_target_dependencies(test_sqlite_storage rclcpp ros2_medkit_msgs)

  # PostgreSQL storage tests
if(POSTGRES_SUPPORT)
  medkit_add_gtest(test_postgres_storage test/test_postgres_storage.cpp)
  target_link_libraries(test_postgres_storage fault_manager_lib)
  medkit_target_dependencies(test_postgres_storage rclcpp ros2_medkit_msgs)
endif()

  # Rosbag retention parity: every assertion runs against both storage backends.
  medkit_add_gtest(test_rosbag_storage_parity test/test_rosbag_storage_parity.cpp)
  target_link_libraries(test_rosbag_storage_parity fault_manager_lib)
  medkit_target_dependencies(test_rosbag_storage_parity rclcpp ros2_medkit_msgs)

  # Severity contract of a fault record, run against both storage backends.
  medkit_add_gtest(test_fault_severity test/test_fault_severity.cpp)
  target_link_libraries(test_fault_severity fault_manager_lib)
  medkit_target_dependencies(test_fault_severity rclcpp ros2_medkit_msgs)

  # Rosbag retention decisions under failing and gated storage. Creates no ROS node.
  medkit_add_gtest(test_rosbag_retention test/test_rosbag_retention.cpp)
  target_link_libraries(test_rosbag_retention fault_manager_lib)
  medkit_test_needs_no_domain(test_rosbag_retention)

  # Retention rule parsing and resolution. Plain C++ core, no ROS node.
  # Which per-source records share one snapshot capture. Plain C++ core, no ROS node.
  medkit_add_gtest(test_capture_groups test/test_capture_groups.cpp)
  target_link_libraries(test_capture_groups fault_manager_core)
  medkit_test_needs_no_domain(test_capture_groups)

  medkit_add_gtest(test_retention_policy test/test_retention_policy.cpp)
  target_link_libraries(test_retention_policy fault_manager_core)
  medkit_test_needs_no_domain(test_retention_policy)

  # Fault audit log tests (hash chain, verify, rotation, reopen)
  medkit_add_gtest(test_fault_audit_log test/test_fault_audit_log.cpp)
  target_link_libraries(test_fault_audit_log fault_manager_lib)

  # Recording manifest (file list, sizes, sha256). Plain C++ core, no ROS node.
  medkit_add_gtest(test_recording_manifest test/test_recording_manifest.cpp)
  target_link_libraries(test_recording_manifest fault_manager_core)
  medkit_test_needs_no_domain(test_recording_manifest)

  # Snapshot capture tests
  medkit_add_gtest(test_snapshot_capture test/test_snapshot_capture.cpp)
  target_link_libraries(test_snapshot_capture fault_manager_lib)
  medkit_target_dependencies(test_snapshot_capture rclcpp ros2_medkit_msgs std_msgs)

  # Pending topic watcher tests (topics a capture waits for until they appear)
  medkit_add_gtest(test_pending_topic_watcher test/test_pending_topic_watcher.cpp)
  target_link_libraries(test_pending_topic_watcher fault_manager_lib)
  medkit_target_dependencies(test_pending_topic_watcher rclcpp std_msgs)

  # Rosbag capture tests. The suite drives real post-roll windows (multi-second
  # buffer fills and timer waits), so it needs more than the 60s default.
  medkit_add_gtest(test_rosbag_capture test/test_rosbag_capture.cpp TIMEOUT 180)
  target_link_libraries(test_rosbag_capture fault_manager_lib)
  medkit_target_dependencies(test_rosbag_capture rclcpp ros2_medkit_msgs std_msgs)

  # Correlation config parser tests
  medkit_add_gtest(test_correlation_config_parser test/test_correlation_config_parser.cpp)
  target_link_libraries(test_correlation_config_parser fault_manager_lib)

  # Pattern matcher tests
  medkit_add_gtest(test_pattern_matcher test/test_pattern_matcher.cpp)
  target_link_libraries(test_pattern_matcher fault_manager_lib)

  # Correlation engine tests
  medkit_add_gtest(test_correlation_engine test/test_correlation_engine.cpp)
  target_link_libraries(test_correlation_engine fault_manager_lib)

  # Entity threshold resolver tests
  medkit_add_gtest(test_entity_thresholds test/test_entity_thresholds.cpp)
  target_link_libraries(test_entity_thresholds fault_manager_lib)
  medkit_target_dependencies(test_entity_thresholds rclcpp ros2_medkit_msgs)

  # Fault-code threshold resolver tests
  medkit_add_gtest(test_fault_code_thresholds test/test_fault_code_thresholds.cpp)
  target_link_libraries(test_fault_code_thresholds fault_manager_lib)
  medkit_target_dependencies(test_fault_code_thresholds rclcpp ros2_medkit_msgs)

  # Integration tests
  install(DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )

  medkit_add_launch_test(test_integration test/integration/test_integration.test.py TIMEOUT 60
    LABELS "integration")

  medkit_add_launch_test(test_rosbag_integration test/integration/test_rosbag_integration.test.py TIMEOUT 150
    LABELS "integration")

  # Rosbag retention pins: a real fault_manager_node, sized payloads, SQLite file.
  # The probe is preloaded into the node, so a sanitizer build, whose runtime has to come first, has none.
  set(_stop_order_probe_env "")
  if(NOT SANITIZER)
    find_package(rcl REQUIRED)
    add_library(stop_order_probe MODULE test/stop_order_probe.cpp)
    medkit_target_dependencies(stop_order_probe rcl)
    target_link_libraries(stop_order_probe ${CMAKE_DL_LIBS})
    set(_stop_order_probe_env ENV "STOP_ORDER_PROBE=$<TARGET_FILE:stop_order_probe>")
  endif()
  medkit_add_launch_test(test_rosbag_quota test/integration/test_rosbag_quota.test.py TIMEOUT 600
    LABELS "integration" ${_stop_order_probe_env})

  # max_bags and keep_first per retention rule: the cap, the clear and the eviction order.
  medkit_add_launch_test(test_rosbag_max_bags test/integration/test_rosbag_max_bags.test.py TIMEOUT 600
    LABELS "integration")

  # on_healed and on_cleared per retention rule: the heal, the clear, the delete generation and the
  # startup reclassification.
  medkit_add_launch_test(test_rosbag_status_actions test/integration/test_rosbag_status_actions.test.py
    TIMEOUT 600 LABELS "integration")

  # max_age_sec per retention rule and the age sweep: each status, a new FAILED report, a shared
  # recording, a time in the future, the invalid values.
  medkit_add_launch_test(test_rosbag_max_age test/integration/test_rosbag_max_age.test.py
    TIMEOUT 600 LABELS "integration")

  # min_free_disk_mb: the floor pass after a store and in the periodic job, the open-time check, a
  # storage path not created yet, the invalid values. The cases set the free space with the test
  # capacity file; one case measures the real filesystem.
  medkit_add_launch_test(test_rosbag_free_space test/integration/test_rosbag_free_space.test.py
    TIMEOUT 600 LABELS "integration")

  # The startup check of the recorded directories: rows of missing recordings, an unavailable storage
  # path (no recorded directory found), its recovery and an empty store. Two runs per case.
  medkit_add_launch_test(test_rosbag_storage_availability test/integration/test_rosbag_storage_availability.test.py
    TIMEOUT 300 LABELS "integration")

  # The capture queue by retention priority: the pick order, the full-queue drop and its WARN, without
  # rules and with an invalid configuration.
  medkit_add_launch_test(test_capture_queue_priority test/integration/test_capture_queue_priority.test.py
    TIMEOUT 300 LABELS "integration")

  if(POSTGRES_SUPPORT)
    medkit_add_launch_test(test_rosbag_quota_pg test/integration/test_rosbag_quota_pg.test.py TIMEOUT 300
      LABELS "integration")

    # An invalid retention configuration is reported, and a stored report cleared, once a server that
    # was unreachable at start answers.
    medkit_add_launch_test(test_retention_config_pg test/integration/test_retention_config_pg.test.py TIMEOUT 300
      LABELS "integration")

    # A connection lost during the rosbag store transaction, cut by a protocol-aware proxy.
    medkit_add_launch_test(test_rosbag_commit_in_doubt_pg test/integration/test_rosbag_commit_in_doubt_pg.test.py
      TIMEOUT 300 LABELS "integration")

    # A heal whose read in its transaction loses the connection deletes when it is written again; a connection lost
    # right after the heal commits keeps the recordings until the next heal.
    medkit_add_launch_test(test_heal_reread_lost_pg test/integration/test_heal_reread_lost_pg.test.py
      TIMEOUT 300 LABELS "integration")

    # DeleteRosbag refuses a recording while a report of its linked fault waits on a row the test holds.
    medkit_add_launch_test(test_rosbag_delete_pg test/integration/test_rosbag_delete_pg.test.py
      TIMEOUT 300 LABELS "integration")

    # A full capture queue decides its drop without reading the queued faults, at any queue depth.
    medkit_add_launch_test(test_capture_queue_priority_pg test/integration/test_capture_queue_priority_pg.test.py
      TIMEOUT 300 LABELS "integration")

    # A runtime retention change whose apply fails while the server is unreachable, and the same value set
    # again once it answers.
    medkit_add_launch_test(test_retention_runtime_pg test/integration/test_retention_runtime_pg.test.py
      TIMEOUT 300 LABELS "integration")
  endif()

  # Launches without snapshots.rosbag.format, so the parameter default (mcap)
  # is what is under test rather than an operator's explicit choice.
  medkit_add_launch_test(test_rosbag_default_format test/integration/test_rosbag_default_format.test.py TIMEOUT 150
    LABELS "integration")

  medkit_add_launch_test(test_entity_thresholds_integration test/integration/test_entity_thresholds_integration.test.py
    TIMEOUT 60 LABELS "integration")

  medkit_add_launch_test(test_fault_code_thresholds_integration
    test/integration/test_fault_code_thresholds_integration.test.py TIMEOUT 60 LABELS "integration")

  medkit_add_launch_test(test_fault_code_healing_restart
    test/integration/test_fault_code_healing_restart.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_identity
    test/integration/test_fault_identity.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_correlation_owners
    test/integration/test_fault_correlation_owners.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_correlation_clear
    test/integration/test_fault_correlation_clear.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_cluster_muting
    test/integration/test_fault_cluster_muting.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_muting_relations
    test/integration/test_fault_muting_relations.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_identity_restart
    test/integration/test_fault_identity_restart.test.py TIMEOUT 180 LABELS "integration")

  medkit_add_launch_test(test_fault_shared_events
    test/integration/test_fault_shared_events.test.py TIMEOUT 120 LABELS "integration")

  medkit_add_launch_test(test_fault_audit_rows
    test/integration/test_fault_audit_rows.test.py TIMEOUT 180 LABELS "integration")

  medkit_add_launch_test(test_fault_snapshot_grouping
    test/integration/test_fault_snapshot_grouping.test.py TIMEOUT 200 LABELS "integration")
  medkit_add_launch_test(test_fault_snapshot_grouping_rosbag
    test/integration/test_fault_snapshot_grouping_rosbag.test.py TIMEOUT 200 LABELS "integration")

  medkit_add_launch_test(test_fault_snapshot_queue
    test/integration/test_fault_snapshot_queue.test.py TIMEOUT 330 LABELS "integration")

  medkit_add_launch_test(test_fault_snapshot_cap
    test/integration/test_fault_snapshot_cap.test.py TIMEOUT 120 LABELS "integration")

  # Drives healing with the event counts a one-event-per-transition reporter
  # actually sends: one FAILED per raise, one PASSED per clear. Parametrized over
  # healing_threshold, so the node launches twice, and one case holds a settled
  # fault for a quiet period - hence the timeout.
  medkit_add_launch_test(test_debounce_and_healing test/integration/test_debounce_and_healing.test.py
    TIMEOUT 120 LABELS "integration")

  # Time-based confirmation has to reach the event stream, not just the store:
  # the SSE feed and the trigger subscribers key off the published event, and
  # black-box capture is enqueued alongside it.
  medkit_add_launch_test(test_auto_confirm_visibility test/integration/test_auto_confirm_visibility.test.py
    TIMEOUT 120 LABELS "integration")

  # Restarts the node twice on one SQLite database.
  medkit_add_launch_test(test_severity_consistency test/integration/test_severity_consistency.test.py
    TIMEOUT 300 LABELS "integration")

  medkit_add_launch_test(test_rosbag_entity_scope test/integration/test_rosbag_entity_scope.test.py TIMEOUT 120
    LABELS "integration")

  # A stop while the node starts exits 0; a bad database path still exits 1.
  medkit_add_launch_test(test_stop_during_startup test/integration/test_stop_during_startup.test.py TIMEOUT 120
    LABELS "integration")

  # A schema setup that fails part way exits 1 and leaves the database as it was.
  medkit_add_launch_test(test_schema_setup_failed test/integration/test_schema_setup_failed.test.py TIMEOUT 120
    LABELS "integration")

  # A write the SQLite storage refuses delays the report, and a timer pass retries; the node keeps running.
  medkit_add_launch_test(test_storage_write_refused test/integration/test_storage_write_refused.test.py
    TIMEOUT 120 LABELS "integration")

  # Resends of reports that wait for a refused write count once.
  medkit_add_launch_test(test_report_burst_slow_write test/integration/test_report_burst_slow_write.test.py
    TIMEOUT 120 LABELS "integration")

  # Reports past report_fault_queue_depth are resent and stored once. Two launches, and depth 1
  # stores about two codes per client resend round.
  medkit_add_launch_test(test_report_queue_bound test/integration/test_report_queue_bound.test.py
    TIMEOUT 240 LABELS "integration")

  # Reads answer while a write waits for the lock.
  medkit_add_launch_test(test_reads_during_refused_write test/integration/test_reads_during_refused_write.test.py
    TIMEOUT 90 LABELS "integration")

  # A report the storage refuses for its content fails alone.
  medkit_add_launch_test(test_report_refused_content test/integration/test_report_refused_content.test.py
    TIMEOUT 90 LABELS "integration")

  # A ClearFault never overtakes an earlier report and is never applied after its answer.
  medkit_add_launch_test(test_clear_order test/integration/test_clear_order.test.py
    TIMEOUT 90 LABELS "integration")

  # SIGKILL right after an accepted answer loses nothing. Starts the node twice.
  medkit_add_launch_test(test_answer_implies_committed test/integration/test_answer_implies_committed.test.py
    TIMEOUT 90 LABELS "integration")

  # SIGINT while a batch waits for the lock ends the node; a restart stores each report once.
  # SIGINT during a slow commit answers it. A constructor that throws exits 1. Starts the node seven times.
  medkit_add_launch_test(test_writer_shutdown test/integration/test_writer_shutdown.test.py
    TIMEOUT 240 LABELS "integration")

  # A resend merges into the same client's newest request; a waiting report keeps its arrival time.
  # Seven tests, each failing at one 30 s deadline, plus the node start and its stop.
  medkit_add_launch_test(test_report_merge test/integration/test_report_merge.test.py
    TIMEOUT 300 LABELS "integration")

  # Reads during a slow commit wait for that commit only; a resend during it counts once; a clear past its
  # deadline is not applied. Four tests, each failing at one 30 s deadline, plus the node start and its stop.
  medkit_add_launch_test(test_slow_commit test/integration/test_slow_commit.test.py
    TIMEOUT 210 LABELS "integration")

  # Only a write ends a storage outage; a read-only timer pass does not.
  medkit_add_launch_test(test_outage_ends_on_a_write test/integration/test_outage_ends_on_a_write.test.py
    TIMEOUT 90 LABELS "integration")

  # A tick queued before a refresh does not confirm the refreshed fault.
  medkit_add_launch_test(test_tick_order test/integration/test_tick_order.test.py
    TIMEOUT 90 LABELS "integration")

  # clear_timeout_sec default, lowest value and clamping. Starts the node five times.
  medkit_add_launch_test(test_clear_timeout_range test/integration/test_clear_timeout_range.test.py
    TIMEOUT 150 LABELS "integration")

  if(POSTGRES_SUPPORT)
    # Against the server in ROS2_MEDKIT_TEST_PG_CONN, each in a schema or database of its own. The role
    # needs CREATEDB: test_postgres_outage and test_postgres_capture_seed create a database.
    medkit_add_launch_test(test_postgres_connection_cut test/integration/test_postgres_connection_cut.test.py
      TIMEOUT 90 LABELS "integration")
    medkit_add_launch_test(test_report_refused_content_postgres
      test/integration/test_report_refused_content.test.py
      TIMEOUT 90 LABELS "integration" ENV "FAULT_TEST_STORAGE=postgres")
    # Starts the node three times.
    medkit_add_launch_test(test_postgres_lock_wait test/integration/test_postgres_lock_wait.test.py
      TIMEOUT 210 LABELS "integration")
    # Two tests, each failing at one 60 s deadline, plus the node start and its stop.
    medkit_add_launch_test(test_postgres_outage test/integration/test_postgres_outage.test.py
      TIMEOUT 240 LABELS "integration")
    # Six tests, each up to 30 s plus about 5 s of lock, each with a node start of its own.
    medkit_add_launch_test(test_postgres_capture_lock test/integration/test_postgres_capture_lock.test.py
      TIMEOUT 300 LABELS "integration")
    # One test: a 30 s deadline, the node start and a 10 s stop.
    medkit_add_launch_test(test_postgres_capture_seed test/integration/test_postgres_capture_seed.test.py
      TIMEOUT 120 LABELS "integration")
  endif()

  # A read that fails at sqlite3_step answers a storage failure, never "not found".
  medkit_add_launch_test(test_storage_read_failed test/integration/test_storage_read_failed.test.py
    TIMEOUT 60 LABELS "integration")

  # A report whose read in its own transaction fails commits nothing, and is written again once.
  if(POSTGRES_SUPPORT)
    # A database written before the owner column is migrated through the node, every row kept.
    medkit_add_launch_test(test_fault_migration_pg test/integration/test_fault_migration_pg.test.py
      TIMEOUT 180 LABELS "integration")
    medkit_add_launch_test(test_report_read_failed_pg test/integration/test_report_read_failed_pg.test.py
      TIMEOUT 120 LABELS "integration")
    # No write comes between a report's change and its read, nor before the decision of a report of unknown outcome.
    # Each case with an unknown commit outcome waits out the 5 s reconnection backoff.
    medkit_add_launch_test(test_report_changed_before_read_pg test/integration/test_report_changed_before_read_pg.test.py
      TIMEOUT 180 LABELS "integration")
    # A report whose commit outcome is unknown is announced only when a later read shows the commit.
    # Each cut waits out the 5 s reconnection backoff, hence the timeout.
    medkit_add_launch_test(test_report_commit_in_doubt_pg test/integration/test_report_commit_in_doubt_pg.test.py
      TIMEOUT 180 LABELS "integration")
    # A symptom whose commit outcome is unknown is correlated as of its commit.
    medkit_add_launch_test(test_report_correlation_late_pg test/integration/test_report_correlation_late_pg.test.py
      TIMEOUT 120 LABELS "integration")
    # A clear whose commit outcome is unknown is announced only when the storage says it committed.
    medkit_add_launch_test(test_clear_commit_in_doubt_pg test/integration/test_clear_commit_in_doubt_pg.test.py
      TIMEOUT 180 LABELS "integration")
  endif()

  # A read of the audit log that fails at sqlite3_step stops the start, never resumes from genesis.
  medkit_add_launch_test(test_audit_log_read_failed test/integration/test_audit_log_read_failed.test.py
    TIMEOUT 120 LABELS "integration")

  # A committed clear gets its audit record and event; a clear whose read failed commits nothing.
  medkit_add_launch_test(test_clear_storage_failed test/integration/test_clear_storage_failed.test.py
    TIMEOUT 120 LABELS "integration")

  # The only suite running above max_bags_per_fault=1: drives confirm / clear /
  # confirm on one code and asserts both recordings survive and stay separately
  # addressable. Six occurrences plus their post-roll windows, hence the timeout.
  medkit_add_launch_test(test_rosbag_history test/integration/test_rosbag_history.test.py TIMEOUT 240
    LABELS "integration")

  # Parametrized over both storage formats (sqlite3 + mcap), so the launch
  # runs twice inside one ctest invocation.
  medkit_add_launch_test(test_rosbag_boundary test/integration/test_rosbag_boundary.test.py TIMEOUT 240
    LABELS "integration")

  # Drives the DEFAULT "entity" topic mode, where a boundary recording carries a
  # filter, over two full post-fault windows plus discovery.
  medkit_add_launch_test(test_rosbag_boundary_scope test/integration/test_rosbag_boundary_scope.test.py TIMEOUT 180
    LABELS "integration")

  # Retention configuration against a real fault_manager_node: a shifted key, every error class,
  # the fault the node reports about itself, and the read-only parameters.
  medkit_add_launch_test(test_retention_config test/integration/test_retention_config.test.py TIMEOUT 600
    LABELS "integration")

  # Core orchestration under parallel callers. Plain C++ core, no ROS node.
  medkit_add_gtest(test_fault_manager_core_concurrency test/test_fault_manager_core_concurrency.cpp)
  target_link_libraries(test_fault_manager_core_concurrency fault_manager_core)
  medkit_test_needs_no_domain(test_fault_manager_core_concurrency)

  # CaptureThreadPool unit tests
  medkit_add_gtest(test_capture_thread_pool test/test_capture_thread_pool.cpp)
  target_link_libraries(test_capture_thread_pool fault_manager_lib)
  medkit_target_dependencies(test_capture_thread_pool rclcpp)

  ros2_medkit_relax_vendor_warnings()
endif()

# Defined only when ON: the sources test it with #ifdef.
if(POSTGRES_SUPPORT)
  target_compile_definitions(fault_manager_lib PUBLIC POSTGRES_SUPPORT)
endif()
ament_package()
