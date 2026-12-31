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

include_guard(GLOBAL)

# ---------------------------------------------------------------------------
# medkit_find_yaml_cpp()
# ---------------------------------------------------------------------------
# Jazzy's and Lyrical's yaml_cpp_vendor export a namespaced yaml-cpp::yaml-cpp
# cmake target (Jazzy directly; Lyrical via its Findyaml-cpp.cmake module that
# aliases the upstream yaml-cpp 0.8+ target). Humble's yaml_cpp_vendor bundles
# yaml-cpp but does NOT export the cmake target. This macro wraps the legacy target
# or creates an imported interface from the system library and headers.
#
# Prerequisite: find_package(yaml_cpp_vendor REQUIRED) must be called before.
# ---------------------------------------------------------------------------
macro(medkit_find_yaml_cpp)
  find_package(yaml-cpp QUIET)
  if(NOT TARGET yaml-cpp::yaml-cpp AND TARGET yaml-cpp)
    add_library(yaml-cpp::yaml-cpp IMPORTED INTERFACE)
    set_property(TARGET yaml-cpp::yaml-cpp PROPERTY INTERFACE_LINK_LIBRARIES yaml-cpp)
  elseif(NOT TARGET yaml-cpp::yaml-cpp)
    find_library(_MEDKIT_YAML_CPP_LIB yaml-cpp)
    find_path(_MEDKIT_YAML_CPP_INCLUDE yaml-cpp/yaml.h)
    if(_MEDKIT_YAML_CPP_LIB AND _MEDKIT_YAML_CPP_INCLUDE)
      add_library(yaml-cpp::yaml-cpp IMPORTED INTERFACE)
      set_target_properties(yaml-cpp::yaml-cpp PROPERTIES
        INTERFACE_LINK_LIBRARIES "${_MEDKIT_YAML_CPP_LIB}"
        INTERFACE_INCLUDE_DIRECTORIES "${_MEDKIT_YAML_CPP_INCLUDE}"
      )
      message(STATUS "[MedkitCompat] yaml-cpp: created target from system library (${_MEDKIT_YAML_CPP_LIB})")
    else()
      message(FATAL_ERROR "[MedkitCompat] Could not find yaml-cpp library. "
        "Ensure yaml_cpp_vendor is installed: apt install ros-${ROS_DISTRO}-yaml-cpp-vendor")
    endif()
    unset(_MEDKIT_YAML_CPP_LIB)
    unset(_MEDKIT_YAML_CPP_INCLUDE)
  else()
    message(STATUS "[MedkitCompat] yaml-cpp: using native cmake target")
  endif()
endmacro()
