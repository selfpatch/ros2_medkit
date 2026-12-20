// Copyright 2026 mfaferek93
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ROS2_MEDKIT_FAULT_MANAGER__YAML_UTILS_HPP_
#define ROS2_MEDKIT_FAULT_MANAGER__YAML_UTILS_HPP_

#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace ros2_medkit_fault_manager::yaml_utils {

/// Read an optional scalar, propagating conversion errors for invalid values.
template <typename T>
T get_scalar(const YAML::Node & node, const std::string & key, const T & default_value = T{}) {
  const auto value = node[key];
  if (value && value.IsScalar()) {
    return value.as<T>();
  }
  return default_value;
}

enum class StringItems { kConvertAll, kScalarsOnly };

/// Append in order so callers retain values read before any conversion error.
inline void append_strings(const YAML::Node & node, std::vector<std::string> & output, StringItems items) {
  for (const auto & item : node) {
    if (items == StringItems::kConvertAll || item.IsScalar()) {
      output.push_back(item.as<std::string>());
    }
  }
}

}  // namespace ros2_medkit_fault_manager::yaml_utils

#endif  // ROS2_MEDKIT_FAULT_MANAGER__YAML_UTILS_HPP_
