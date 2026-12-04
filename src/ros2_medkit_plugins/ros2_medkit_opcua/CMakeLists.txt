# Copyright 2026 mfaferek93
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

cmake_minimum_required(VERSION 3.16)
project(ros2_medkit_opcua)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Shared cmake modules (multi-distro compat)
find_package(ros2_medkit_cmake REQUIRED)
include(ROS2MedkitCompat)
include(ROS2MedkitCcache)
include(ROS2MedkitSanitizers)
include(ROS2MedkitCoverage)
include(ROS2MedkitLinting)
include(ROS2MedkitWarnings)

find_package(ament_cmake REQUIRED)
find_package(ros2_medkit_gateway REQUIRED)
find_package(ros2_medkit_fault_detection REQUIRED)
find_package(ros2_medkit_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)

# yaml-cpp via the medkit compat helper: jazzy exports the native
# ``yaml-cpp::yaml-cpp`` cmake target via ``yaml_cpp_vendor``; humble may fall
# back to the system library. The macro handles both cases and fails with a
# clear error if ``yaml_cpp_vendor`` is missing.
medkit_find_yaml_cpp()

# ---- open62541pp via FetchContent ----
# open62541pp v0.16.0 is MPLv2 licensed. Linking from Apache 2.0 code to MPLv2
# libraries is permitted - MPLv2 is a weak per-file copyleft that only requires
# source disclosure for modifications to the MPLv2 files themselves. We ship
# the library unmodified via FetchContent pinned to a specific upstream tag.
include(FetchContent)
fetchcontent_declare(
  open62541pp
  GIT_REPOSITORY https://github.com/open62541pp/open62541pp.git
  GIT_TAG 122ea4c842193918b97fd2f2def4fbecabb33ffe  # v0.16.0 pinned by SHA
  GIT_SUBMODULES_RECURSE ON
)
# Build open62541 as part of open62541pp, with -fPIC for shared library
set(UAPP_INTERNAL_OPEN62541 ON CACHE BOOL "" FORCE)
set(CMAKE_POSITION_INDEPENDENT_CODE ON CACHE BOOL "" FORCE)

# Enable the OpenSSL encryption backend so the client can negotiate signed /
# encrypted SecureChannels (SecurityPolicy Basic256Sha256 etc.) and present a
# client application-instance certificate. Without this open62541 is built
# SecurityPolicy=None only and the encrypted ClientConfig overloads compile out.
set(UA_ENABLE_ENCRYPTION "OPENSSL" CACHE STRING "" FORCE)

# open62541 + open62541pp are third-party code pulled via FetchContent.
# ROS2MedkitWarnings promotes -Wswitch-enum, -Wnull-dereference, and other
# warnings to errors project-wide, and those fire on upstream C sources that
# we do not maintain. Temporarily clear directory-level COMPILE_OPTIONS before
# the FetchContent add_subdirectory so the third-party subdir inherits none of
# the strict flags, then restore them for our own targets defined below.
get_directory_property(_medkit_saved_compile_options COMPILE_OPTIONS)
set_directory_properties(PROPERTIES COMPILE_OPTIONS "")
fetchcontent_makeavailable(open62541pp)
set_directory_properties(PROPERTIES COMPILE_OPTIONS "${_medkit_saved_compile_options}")
unset(_medkit_saved_compile_options)

# Mark the interface include directories of open62541pp AND the bundled
# open62541 target as SYSTEM so consumers (our plugin and tests) do not
# propagate strict warnings into third-party header code. CMake propagates
# SYSTEM-ness only when the interface property is explicitly marked. The
# open62541 target matters for clang-tidy: its headers (e.g.
# client_highlevel.h) contain old-style casts that -Werror=old-style-cast
# turns into hard errors when reached through a plain -I path.
foreach(_op62_target open62541pp open62541)
  if(TARGET ${_op62_target})
    get_target_property(_op62_includes ${_op62_target} INTERFACE_INCLUDE_DIRECTORIES)
    if(_op62_includes)
      set_target_properties(${_op62_target} PROPERTIES
        INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_op62_includes}")
    endif()
    unset(_op62_includes)
  endif()
endforeach()

# One section per function and per object in the vendored library, so
# --gc-sections on the module below can drop the ones nothing here reaches.
# Without it the library arrives as a handful of large sections the collector
# cannot take apart, and the read-only object keeps carrying open62541's own
# Write service primitives - __UA_Client_writeAttribute and the rest - even
# though no route in the plugin reaches them.
#
# The list names the OBJECT libraries, not just `open62541`: upstream compiles
# its C sources in open62541-object and open62541-plugins and assembles
# `open62541` from $<TARGET_OBJECTS:...>, so options set on `open62541` reach no
# compilation at all. Upstream does add the same two flags itself, but only for
# Release and MinSizeRel (its CMakeLists.txt, "Strip release builds"), so a
# default-type build got neither - measurably: twelve UA_*_write* symbols in the
# read-only object there against none in Release. Setting them here makes the
# property independent of CMAKE_BUILD_TYPE; where upstream already set them the
# repetition is harmless.
foreach(_op62_target open62541pp open62541 open62541-object open62541-plugins)
  if(TARGET ${_op62_target})
    target_compile_options(${_op62_target} PRIVATE -ffunction-sections -fdata-sections)
  endif()
endforeach()

# ---- Read-only build ----
# Whether this box can change a controller is a property of the binary, not of
# a configuration file: ON compiles the OPC-UA value-write path out entirely,
# so no symbol able to put a value on the wire is emitted and no data point can
# be marked writable. A write-capable build exists for development and is
# selected explicitly.
option(MEDKIT_OPCUA_READ_ONLY
  "Build the OPC-UA plugin without any controller write path" ON)
if(MEDKIT_OPCUA_READ_ONLY)
  set(_medkit_opcua_read_only 1)
  set(_medkit_opcua_variant "read-only")
else()
  set(_medkit_opcua_read_only 0)
  set(_medkit_opcua_variant "write-capable")
endif()
message(STATUS "ros2_medkit_opcua: ${_medkit_opcua_variant} build "
  "(MEDKIT_OPCUA_READ_ONLY=${MEDKIT_OPCUA_READ_ONLY})")

# Directory scope, and placed after the FetchContent block above: the macro
# guards headers shared by the plugin and every test target, so all of them
# must compile against one value or the one-definition rule is broken, while
# open62541pp - added as a subdirectory before this point - must not see it.
# Always defined to 0 or 1 so `#if MEDKIT_OPCUA_READ_ONLY` cannot silently read
# as false because of a misspelt macro name.
add_compile_definitions(MEDKIT_OPCUA_READ_ONLY=${_medkit_opcua_read_only})

# ---- MODULE target: loaded via dlopen at runtime by PluginManager ----
# Symbols from ros2_medkit_gateway are resolved from the host process at runtime.
add_library(ros2_medkit_opcua_plugin MODULE
  src/opcua_plugin.cpp
  src/opcua_plugin_exports.cpp
  src/opcua_client.cpp
  src/device_identity.cpp
  src/node_map.cpp
  src/opcua_poller.cpp
  src/detection_pipeline.cpp
  src/network_discovery.cpp
  src/network_discovery_io.cpp
  src/address_space_browser.cpp
)

target_include_directories(ros2_medkit_opcua_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Hide every symbol by default; only the extern "C" entry points tagged
# GATEWAY_PLUGIN_EXPORT (create_plugin, plugin_api_version, get_*_provider)
# stay visible. The final gateway dlopens ALL plugins into one process, so an
# unhidden weak/inline symbol here (e.g. a duplicated struct method) could
# interpose one from another plugin - the exact class of ODR collision that
# drove the DiscoveryConfig -> OpcuaDiscoveryConfig rename. Hidden visibility
# gives each plugin its own copy and closes that whole failure mode.
target_compile_options(ros2_medkit_opcua_plugin PRIVATE
  -fvisibility=hidden
  -fvisibility-inlines-hidden
  # Paired with --gc-sections on the link, so an unreachable function is not
  # merely hidden but absent.
  -ffunction-sections
  -fdata-sections
)

medkit_target_dependencies(ros2_medkit_opcua_plugin
  ros2_medkit_msgs
  ros2_medkit_gateway
  ros2_medkit_fault_detection
  rclcpp
  std_msgs
)

target_link_options(ros2_medkit_opcua_plugin PRIVATE
  # Allow unresolved symbols - they resolve from the host process at runtime.
  # GNU ld only; Apple ld rejects these, see the Darwin equivalents below.
  "$<$<NOT:$<PLATFORM_ID:Darwin>>:-Wl$<COMMA>--unresolved-symbols=ignore-all>"
  # -fvisibility=hidden covers the sources compiled into this module, but not
  # the static archives it links. Without this, every global in the vendored
  # open62541 lands in the module's dynamic symbol table, so the read-only
  # object exported the library's own Write primitives and dlsym reached them
  # even though no route did. ALL, not a list: the same holds for every archive
  # the module happens to pull in. The plugin's extern "C" entry points come
  # from object files, not archives, and keep their GATEWAY_PLUGIN_EXPORT
  # visibility.
  "$<$<NOT:$<PLATFORM_ID:Darwin>>:-Wl$<COMMA>--exclude-libs$<COMMA>ALL>"
  # Then actually drop what nothing reaches. Retention starts from the dynamic
  # symbol table, so this only becomes effective once --exclude-libs has emptied
  # it of the library's globals - the two belong together.
  "$<$<NOT:$<PLATFORM_ID:Darwin>>:-Wl$<COMMA>--gc-sections>"
  # Apple ld equivalents. ld64 has no --exclude-libs but does export archive globals, so
  # load the two vendored archives with -load_hidden instead.
  "$<$<PLATFORM_ID:Darwin>:-Wl$<COMMA>-undefined$<COMMA>dynamic_lookup>"
  "$<$<PLATFORM_ID:Darwin>:-Wl$<COMMA>-load_hidden$<COMMA>$<TARGET_FILE:open62541>>"
  "$<$<PLATFORM_ID:Darwin>:-Wl$<COMMA>-load_hidden$<COMMA>$<TARGET_FILE:open62541pp>>"
  "$<$<PLATFORM_ID:Darwin>:-Wl$<COMMA>-dead_strip>"
)

target_link_libraries(ros2_medkit_opcua_plugin
  open62541pp::open62541pp
  nlohmann_json::nlohmann_json
  yaml-cpp::yaml-cpp
  OpenSSL::SSL OpenSSL::Crypto
)

install(TARGETS ros2_medkit_opcua_plugin
  LIBRARY DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# ---- Tests ----
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # uncrustify/cpplint conflict with project-wide clang-format (120 cols vs 100)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_clang_format
  )
  ament_lint_auto_find_test_dependencies()

  # ci.yml skips the ament_cmake_clang_format rosdep key in the build-and-test
  # job (linters only run in the Jazzy quality job), so QUIET + FOUND check
  # avoids hard-failing when the package is not installed.
  find_package(ament_cmake_clang_format QUIET)
  if(ament_cmake_clang_format_FOUND)
    file(GLOB_RECURSE _format_files RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
      "include/*.hpp" "src/*.cpp" "test/*.cpp"
    )
    medkit_lint_config(.clang-format _clang_format_config)
    ament_clang_format(${_format_files}
      CONFIG_FILE "${_clang_format_config}")
  endif()

  find_package(ament_cmake_gtest REQUIRED)

  include(ROS2MedkitTestDomain)

  # ---- Build inspection: does the object match the variant it declares? ----
  # The acceptance for a read-only build is the built object, not a setting, so
  # this reads the object with nm. It runs in BOTH variants with opposite
  # expectations: asserting only "no write symbols" would also pass for a
  # symbol list that matches nothing at all, and the write-capable direction is
  # what catches that. The .so comes from a generator expression - a hard-coded
  # build path would let the check pass against a stale file.
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_opcua_build_variant
    COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/test/inspect_build_variant.py"
            "$<TARGET_FILE:ros2_medkit_opcua_plugin>"
            --expect "${_medkit_opcua_variant}")
  set_tests_properties(test_opcua_build_variant PROPERTIES TIMEOUT 60)
  # Reads a file with nm; starts no ROS node.
  medkit_test_needs_no_domain(test_opcua_build_variant)

  # A test of that test: it links an object exporting
  # __UA_Client_writeAttribute alongside the plugin entry points - what a
  # version script or a visibility slip on the vendored library produces - and
  # requires the export rule to reject it. The leading underscores are what makes
  # it worth asserting: a rule matching the prefix "UA_" lets that spelling
  # through.
  add_test(NAME test_opcua_build_variant_self_check
    COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/test/inspect_build_variant.py"
            --self-check)
  set_tests_properties(test_opcua_build_variant_self_check PROPERTIES TIMEOUT 60)
  medkit_test_needs_no_domain(test_opcua_build_variant_self_check)

  # Each test connects to a non-existent OPC UA host and waits ~3.8s for the
  # DNS / TCP failure path; with 13 tests in the suite the run requires ~90s.
  # The default ament_add_gtest timeout (60s) is too tight, causing the runner
  # to abort mid-suite and emit "missing_result" under heavy parallelism.
  medkit_add_gtest(test_opcua_plugin
    test/test_opcua_plugin.cpp
    src/opcua_plugin.cpp
    src/opcua_client.cpp
    src/device_identity.cpp
    src/node_map.cpp
    src/opcua_poller.cpp
    src/detection_pipeline.cpp
    src/network_discovery.cpp
    src/network_discovery_io.cpp
    src/address_space_browser.cpp
    TIMEOUT 240
  )
  target_include_directories(test_opcua_plugin PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_opcua_plugin
    ros2_medkit_msgs
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
    std_msgs
  )
  target_link_libraries(test_opcua_plugin
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
    OpenSSL::SSL OpenSSL::Crypto
  )

  # The plugin on a gateway whose context is private, with the default context never initialised
  medkit_add_gtest(test_opcua_private_context
    test/test_opcua_private_context.cpp
    src/opcua_plugin.cpp
    src/opcua_client.cpp
    src/device_identity.cpp
    src/node_map.cpp
    src/opcua_poller.cpp
    src/detection_pipeline.cpp
    src/network_discovery.cpp
    src/network_discovery_io.cpp
    src/address_space_browser.cpp
  )
  target_include_directories(test_opcua_private_context PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_opcua_private_context
    ros2_medkit_msgs
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
    std_msgs
  )
  target_link_libraries(test_opcua_private_context
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
    OpenSSL::SSL OpenSSL::Crypto
  )

  medkit_add_gtest(test_fault_code_lanes
    test/test_fault_code_lanes.cpp
  )
  target_include_directories(test_fault_code_lanes PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  # Plain C++, no ROS node in it.
  medkit_test_needs_no_domain(test_fault_code_lanes)

  medkit_add_gtest(test_node_map
    test/test_node_map.cpp
    src/node_map.cpp
  )
  target_include_directories(test_node_map PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_node_map
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
  )
  target_link_libraries(test_node_map
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
  )

  # The polled detection path between the poller's cached values and the fault
  # callbacks: sample counting, raise qualifiers and outages, no server needed.
  medkit_add_gtest(test_detection_pipeline
    test/test_detection_pipeline.cpp
    src/detection_pipeline.cpp
    src/node_map.cpp
  )
  target_include_directories(test_detection_pipeline PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_detection_pipeline
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
  )
  target_link_libraries(test_detection_pipeline
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
  )

  medkit_add_gtest(test_opcua_client
    test/test_opcua_client.cpp
    src/opcua_client.cpp
  )
  target_include_directories(test_opcua_client PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  # rclcpp needed because opcua_client.cpp uses RCLCPP_DEBUG_STREAM for the
  # per-event diagnostics (bburda review on PR #387). The unit tests only
  # call public methods that never touch the trace path under test, so the
  # dep is link-only - no rclcpp::init / Node spin-up in the suite.
  medkit_target_dependencies(test_opcua_client
    ros2_medkit_gateway
    rclcpp
  )
  target_link_libraries(test_opcua_client
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
  )

  # Zero-config native A&C (auto_alarms): pure-function coverage of the
  # subscription-source precedence rule (effective_alarm_sources) and the
  # system-message filter (is_condition_event) - no live server needed.
  medkit_add_gtest(test_opcua_poller
    test/test_opcua_poller.cpp
    src/opcua_poller.cpp
    src/detection_pipeline.cpp
    src/opcua_client.cpp
    src/node_map.cpp
  )
  target_include_directories(test_opcua_poller PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_opcua_poller
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
  )
  target_link_libraries(test_opcua_poller
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
  )

  # Issue #386: pure-function state machine tests. Header-only target -
  # no opcua dependency at link time so it runs fast and is sanitizer
  # clean independent of the open62541pp build flavour.
  medkit_add_gtest(test_alarm_state_machine
    test/test_alarm_state_machine.cpp
  )
  target_include_directories(test_alarm_state_machine PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )

  # INV2: device-info -> AssetIdentity mapping + identity trust-gate tests.
  # No server; opcua_client.cpp is link-only (requires_secure_channel).
  medkit_add_gtest(test_device_identity
    test/test_device_identity.cpp
    src/device_identity.cpp
    src/opcua_client.cpp
  )
  target_include_directories(test_device_identity PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_device_identity
    ros2_medkit_gateway
    rclcpp
  )
  target_link_libraries(test_device_identity
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
  )

  # Read-only PLC/OPC-UA network discovery: CIDR expansion, config parse +
  # validation, dedup / URL-preference / classification, and auto-endpoint
  # selection. Links only the pure orchestrator (network_discovery.cpp) with
  # injected fake scan/identify - no network, no open62541, no I/O source.
  medkit_add_gtest(test_network_discovery
    test/test_network_discovery.cpp
    src/network_discovery.cpp
  )
  target_include_directories(test_network_discovery PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_link_libraries(test_network_discovery
    nlohmann_json::nlohmann_json
  )

  # auto_browse: recursive address-space walker tests, against an injected
  # fake AutoBrowseSource - no network, no server. node_map.cpp is link-only
  # (NodeMapEntry / NodeMap::parse_node_id). opcua_client.cpp is link-only too:
  # OpcuaClientBrowseSource (address_space_browser.hpp) is a polymorphic type
  # with every override defined inline, so its vtable is emitted in any TU
  # that uses it (Itanium ABI key-function rule) and needs OpcuaClient's
  # symbols to resolve, even though the tests exercise AutoBrowser only
  # through the injected fake and never construct an OpcuaClientBrowseSource.
  medkit_add_gtest(test_address_space_browser
    test/test_address_space_browser.cpp
    src/address_space_browser.cpp
    src/node_map.cpp
    src/opcua_client.cpp
  )
  target_include_directories(test_address_space_browser PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_address_space_browser
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
  )
  target_link_libraries(test_address_space_browser
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
  )

  medkit_add_gtest(test_browse_path
    test/test_browse_path.cpp
    src/address_space_browser.cpp
    src/node_map.cpp
    src/opcua_client.cpp
  )
  target_include_directories(test_browse_path PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  medkit_target_dependencies(test_browse_path
    ros2_medkit_gateway
    ros2_medkit_fault_detection
    rclcpp
  )
  target_link_libraries(test_browse_path
    open62541pp::open62541pp
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
  )

  # ---- test_alarm_server fixture ------------------------------------------
  # Standalone OPC-UA server emitting AlarmConditionType events for
  # integration testing of native alarm subscriptions (issue #386).
  #
  # The plugin's main open62541pp build is configured with
  # UA_NAMESPACE_ZERO=REDUCED and UA_ENABLE_SUBSCRIPTIONS_ALARMS_CONDITIONS=OFF
  # because the runtime client path uses neither. Re-enabling alarms there
  # would force every consumer of open62541pp to pull in the full namespace 0
  # (~5MB of generated source) and the EXPERIMENTAL A&C subsystem.
  #
  # Instead we build a second open62541 statically via ExternalProject_Add
  # using the source already on disk from FetchContent, pinned to FULL ns0
  # and alarms ON. The fixture binary links only against this private copy.
  # Defaults ON because the fixture is part of the standard test suite for
  # issue #386. The earlier `-j` race on open62541 namespace0_generated.c is
  # fixed by forcing a serial sub-build (BUILD_COMMAND below).
  option(MEDKIT_OPCUA_BUILD_ALARM_SERVER
    "Build the OPC-UA AlarmCondition test fixture server (issue #386)" ON)
  if(MEDKIT_OPCUA_BUILD_ALARM_SERVER)
    find_package(Threads REQUIRED)
    include(ExternalProject)
    set(_alarm_o62_src "${open62541pp_SOURCE_DIR}/3rdparty/open62541")
    set(_alarm_o62_install "${CMAKE_BINARY_DIR}/_alarm_open62541")
    externalproject_add(alarm_open62541_ep
      SOURCE_DIR "${_alarm_o62_src}"
      PREFIX "${CMAKE_BINARY_DIR}/_alarm_open62541_ep"
      INSTALL_DIR "${_alarm_o62_install}"
      CMAKE_ARGS
        -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_INSTALL_PREFIX=${_alarm_o62_install}
        -DBUILD_SHARED_LIBS=OFF
        -DUA_ENABLE_SUBSCRIPTIONS_EVENTS=ON
        -DUA_ENABLE_SUBSCRIPTIONS_ALARMS_CONDITIONS=ON
        # Secured A&C test (issue #477): the fixture also serves an
        # encryption-only endpoint (Basic256Sha256 Sign/SignAndEncrypt) so the
        # gateway's apply_security_config() success path can be exercised
        # against a real SecureChannel. Requires the OpenSSL backend.
        -DUA_ENABLE_ENCRYPTION=OPENSSL
        -DUA_NAMESPACE_ZERO=FULL
        -DUA_BUILD_EXAMPLES=OFF
        -DUA_BUILD_TOOLS=OFF
        -DUA_FORCE_WERROR=OFF
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON
        -DCMAKE_C_FLAGS=-w
      # Serial build avoids a -j race in open62541's Ninja-style codegen
      # where a parallel writer can clobber namespace0_generated.c.o.d
      # before the .d file is materialized. The build is one-shot, the
      # 30-60s overhead is well worth predictability.
      BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR>
      BUILD_BYPRODUCTS "${_alarm_o62_install}/lib/libopen62541.a"
      UPDATE_DISCONNECTED 1
    )
    set(_alarm_o62_lib "${_alarm_o62_install}/lib/libopen62541.a")
    set(_alarm_o62_include "${_alarm_o62_install}/include")
    file(MAKE_DIRECTORY "${_alarm_o62_include}")

    add_executable(test_alarm_server
      test/fixtures/test_alarm_server/test_alarm_server.cpp)
    add_dependencies(test_alarm_server alarm_open62541_ep)
    target_include_directories(test_alarm_server SYSTEM PRIVATE
      "${_alarm_o62_include}")
    # The static open62541 above is built with UA_ENABLE_ENCRYPTION=OPENSSL, so
    # the fixture links OpenSSL for the secured-endpoint code path.
    target_link_libraries(test_alarm_server PRIVATE
      "${_alarm_o62_lib}" OpenSSL::SSL OpenSSL::Crypto Threads::Threads)
    set_target_properties(test_alarm_server PROPERTIES
      RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
    target_compile_options(test_alarm_server PRIVATE -w)

    install(TARGETS test_alarm_server
      RUNTIME DESTINATION lib/${PROJECT_NAME})

    # OpcuaClient across a blackholed or cut link and back, against the
    # fixture above behind an in-test TCP proxy.
    medkit_add_gtest(test_opcua_client_reconnect
      test/test_opcua_client_reconnect.cpp
      src/opcua_client.cpp
      TIMEOUT 120
    )
    add_dependencies(test_opcua_client_reconnect test_alarm_server)
    target_compile_definitions(test_opcua_client_reconnect PRIVATE
      TEST_ALARM_SERVER_BIN="$<TARGET_FILE:test_alarm_server>"
      GEN_TEST_CERTS_SH="${CMAKE_CURRENT_SOURCE_DIR}/test/integration/gen_test_certs.sh")
    target_include_directories(test_opcua_client_reconnect PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    medkit_target_dependencies(test_opcua_client_reconnect
      ros2_medkit_gateway
      rclcpp
    )
    target_link_libraries(test_opcua_client_reconnect
      open62541pp::open62541pp
      nlohmann_json::nlohmann_json
    )
    install(PROGRAMS
      test/fixtures/test_alarm_server/smoke_test.py
      test/fixtures/test_alarm_server/run_ctest.py
      DESTINATION lib/${PROJECT_NAME})
    # Start helper the installed scripts import; they sit in the same directory.
    install(FILES
      test/fixtures/test_alarm_server/alarm_fixture.py
      DESTINATION lib/${PROJECT_NAME})

    # CTest wrapper that boots test_alarm_server on an ephemeral port and runs
    # the asyncua-based smoke test against it. Skips with CTest exit 77 when
    # asyncua is not installed, so iterating on plugin code without the python
    # dep does not fail the suite. CI installs asyncua and observes a real
    # pass / fail.
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME test_alarm_server_smoke
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/test_alarm_server/run_ctest.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/test_alarm_server/smoke_test.py")
    set_tests_properties(test_alarm_server_smoke PROPERTIES
      LABELS "integration"
      SKIP_RETURN_CODE 77
      TIMEOUT 60)
    # OPC UA over TCP end to end, with no ROS node anywhere in it. AFTER the
    # LABELS assignment above, which would otherwise replace the declaration.
    medkit_test_needs_no_domain(test_alarm_server_smoke)

    # The fixture on a port another process listens on prints no READY and
    # exits; start_fixture then moves to a new port. Plain TCP, no ROS node.
    add_test(NAME test_alarm_server_held_port
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/test_alarm_server/held_port_test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_alarm_server_held_port PROPERTIES
      LABELS "integration"
      TIMEOUT 120)
    medkit_test_needs_no_domain(test_alarm_server_held_port)

    # ---- Secured A&C integration test (issue #477) ------------------------
    # Drives the gateway's apply_security_config() success path against the
    # encryption-enabled fixture above: negotiates a Basic256Sha256 +
    # SignAndEncrypt SecureChannel with a username token, asserts a secured
    # read + a CONFIRMED alarm, and that a wrong password fails closed.
    #
    # Skips with CTest exit 77 unless ROS2_MEDKIT_OPCUA_SECURE_REQUIRE is set
    # (mirrors the asyncua smoke-test skip). It also needs gateway_node +
    # fault_manager_node + openssl on PATH, so the default unit-tests job (which
    # does not build fault_manager) skips cleanly while the dedicated secured CI
    # job runs it for real.
    install(PROGRAMS
      test/integration/gen_test_certs.sh
      test/integration/test_opcua_secured.test.py
      test/integration/test_opcua_read_only.test.py
      test/integration/test_opcua_subscription_values.test.py
      test/integration/test_opcua_raise_qualifier.test.py
      test/integration/test_opcua_state_gates.test.py
      test/integration/test_opcua_fault_order.test.py
      test/integration/fault_service_stub.py
      test/integration/test_opcua_browse_path.test.py
      test/fixtures/robot_server/robot_server.py
      test/integration/test_opcua_comms_lost.test.py
      test/integration/test_opcua_per_source_clear.test.py
      test/integration/test_opcua_startup_sweep_signal.test.py
      DESTINATION lib/${PROJECT_NAME})
    # The fault manager client the installed scripts import from their directory.
    install(FILES
      test/integration/fault_manager_client.py
      DESTINATION lib/${PROJECT_NAME})

    # ---- Read-only / write-capable behaviour over real HTTP ----------------
    # The build-inspection test proves the write symbols are gone; this proves
    # what the running system then does with a node that the fixture server
    # genuinely permits writing. The variant is passed from CMake so the test
    # cannot be told at run time which build it is looking at.
    medkit_add_wrapped_test(test_opcua_read_only
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_read_only.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server"
              "${_medkit_opcua_variant}")
    # Four gateways, each waiting on an OPC-UA connect, plus a server restart;
    # the timeout has to exceed the sum of the script's own wait deadlines so a
    # slow failing run still reaches its own diagnostics.
    set_tests_properties(test_opcua_read_only PROPERTIES
      LABELS "integration"
      TIMEOUT 900)
    # Subscription mode with plain nodes and no event_alarms: values reach the
    # plugin and its faults reach a real fault manager, over real HTTP against
    # the fixture server. TIMEOUT stays above the sum of the script's waits.
    medkit_add_wrapped_test(test_opcua_subscription_values
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_subscription_values.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_opcua_subscription_values PROPERTIES
      LABELS "integration"
      TIMEOUT 300)
    # raise_after_samples / raise_after_ms through a real gateway and fault
    # manager: a poll leg, a subscription leg and a subscription leg with a
    # 60 s poll. Worst case of the subscription leg: fault manager 30 s, ready
    # 90 s, checks and sleeps 40 s, 38 fixture writes at 2 s each 76 s, process
    # stops 32 s, so about 268 s. The poll leg adds the frozen server: the 1
    # seen 5 s, 1.5 s, link down 15 s, reconnect 30 s, the raise 8 s and 2
    # writes 4 s, so about 332 s. The third: 30 + 90 + 8 s of waits, 2 writes
    # 4 s, stops 32 s, so about 164 s. With the server (25 s start, 8 s stop)
    # that is about 797 s.
    medkit_add_wrapped_test(test_opcua_raise_qualifier
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_raise_qualifier.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_opcua_raise_qualifier PROPERTIES
      LABELS "integration"
      TIMEOUT 900)
    # State-register gates (ok_values, inhibit_when, only_when): raise, hold
    # and clear decisions reach a real fault manager over real HTTP, by polling
    # and then by subscription. Waits: fixture 25 s, fault manager 30 s, two
    # gateways 90 s each, 13 polled checks 10 s each, 5 subscribed checks 25 s
    # each, stops 24 s, so about 515 s.
    medkit_add_wrapped_test(test_opcua_state_gates
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_state_gates.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_opcua_state_gates PROPERTIES
      LABELS "integration"
      TIMEOUT 600)
    # browse_path entries against an asyncua server with the DI and Robotics
    # namespaces, through six server restarts: a failed first connect, the
    # namespaces in another order, a lost link, and sessions without the
    # paths, where nothing may be read from or written to a NodeId the live
    # session did not resolve. Skips with CTest exit 77 when asyncua is not
    # installed, unless ROS2_MEDKIT_OPCUA_SMOKE_REQUIRE is set. The waits add
    # up to about 1050 s.
    medkit_add_wrapped_test(test_opcua_browse_path
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_browse_path.test.py"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures/robot_server/robot_server.py"
              "${_medkit_opcua_variant}")
    set_tests_properties(test_opcua_browse_path PROPERTIES
      LABELS "integration"
      SKIP_RETURN_CODE 77
      TIMEOUT 1200)
    # ReportFault and ClearFault of one code against a stub that answers a
    # report late and never answers another: the clear must leave after the
    # answer, or after the report went stale. Waits: fixture 25 s, stub 30 s,
    # gateway 90 s, the late code 52 s, the unanswered code 60 s, stops 24 s.
    medkit_add_wrapped_test(test_opcua_fault_order
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_fault_order.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_opcua_fault_order PROPERTIES
      LABELS "integration"
      TIMEOUT 300)
    # This one boots a real gateway and fault manager, so it needs a domain, and
    # it builds its own command line - hence the generic wrapper rather than an
    # ament test runner.
    medkit_add_wrapped_test(test_opcua_secured
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_secured.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/gen_test_certs.sh")
    # TIMEOUT must exceed the sum of the script's internal wait deadlines so a
    # slow failing run still reaches its own FAIL diagnostics instead of being
    # killed by CTest. The waits add up to 760 s (two server starts 40 s, the
    # good gateway 240 s, the catch-all gateway 210 s, the wrong password 90 s,
    # the three other refusals 60 s each), the fault manager start is about
    # 22 s and seven process stops are at most 8 s each: about 840 s.
    set_tests_properties(test_opcua_secured PROPERTIES
      LABELS "integration"
      SKIP_RETURN_CODE 77
      TIMEOUT 900)

    # PLC_COMMS_LOST decisions against a real gateway and fault manager. The
    # timeout exceeds the sum of the script's wait deadlines. Discovery binds
    # TCP 4840, as test_opcua_identity does.
    medkit_add_wrapped_test(test_opcua_comms_lost
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_comms_lost.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_opcua_comms_lost PROPERTIES
      LABELS "integration"
      RESOURCE_LOCK opcua_tcp_4840
      TIMEOUT 1200)

    # A device alarm of a per-source code clears the gateway's own record only.
    medkit_add_wrapped_test(test_opcua_per_source_clear
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_per_source_clear.test.py"
              "${CMAKE_BINARY_DIR}/test_alarm_server")
    set_tests_properties(test_opcua_per_source_clear PROPERTIES
      LABELS "integration"
      TIMEOUT 300)

    # A signal during the startup discovery sweep ends the sweep and the gateway.
    # Two cases, each bounded by its own 60 s start and 21 s exit deadlines.
    # The silent listener binds TCP 4840.
    medkit_add_wrapped_test(test_opcua_startup_sweep_signal
      COMMAND "${Python3_EXECUTABLE}"
              "${CMAKE_CURRENT_SOURCE_DIR}/test/integration/test_opcua_startup_sweep_signal.test.py")
    set_tests_properties(test_opcua_startup_sweep_signal PROPERTIES
      LABELS "integration"
      RESOURCE_LOCK opcua_tcp_4840
      TIMEOUT 240)

    # INV2: end-to-end identity test. Boots test_alarm_server as a subprocess and
    # proves connect -> device-info read -> AssetIdentity via both OpcuaClient and
    # OpcuaPlugin::introspect(). GTEST_SKIP when the fixture binary is missing.
    #
    # TIMEOUT arithmetic. A passing run of this binary is 111 s on an idle
    # runner: 94 s for the 27 older E2Es (18 s of them fixed settle sleeps the
    # tests carry) and 17 s for the blackholed-link alarm test, most of it the
    # read timeout and the reconnect backoff. A failing test runs its whole wait
    # budget before it reports; the largest is
    # TheBridgeStaysBoundToItsOwnServerAcrossAddressAndSwap at 180 s (six 30 s
    # waits) against 11 s when it passes. Twice the idle pace for a loaded or
    # sanitizer runner (222 s) plus that one budget net of its passing time
    # (169 s) is 391 s, so 400 lets one stuck test reach its own FAIL
    # diagnostics before CTest kills the run.
    medkit_add_gtest(test_opcua_identity
      test/test_opcua_identity.cpp
      src/opcua_plugin.cpp
      src/opcua_client.cpp
      src/device_identity.cpp
      src/node_map.cpp
      src/opcua_poller.cpp
      src/detection_pipeline.cpp
      src/network_discovery.cpp
      src/network_discovery_io.cpp
      src/address_space_browser.cpp
      TIMEOUT 400
    )
    add_dependencies(test_opcua_identity test_alarm_server)
    set_tests_properties(test_opcua_identity PROPERTIES RESOURCE_LOCK opcua_tcp_4840)
    target_include_directories(test_opcua_identity PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    target_compile_definitions(test_opcua_identity PRIVATE
      MEDKIT_ALARM_SERVER_BIN="${CMAKE_BINARY_DIR}/test_alarm_server")
    medkit_target_dependencies(test_opcua_identity
      ros2_medkit_msgs
      ros2_medkit_gateway
      ros2_medkit_fault_detection
      rclcpp
      std_msgs
    )
    target_link_libraries(test_opcua_identity
      open62541pp::open62541pp
      nlohmann_json::nlohmann_json
      yaml-cpp::yaml-cpp
      OpenSSL::SSL OpenSSL::Crypto
    )
  endif()

  ros2_medkit_relax_vendor_warnings()
endif()

ament_package()
