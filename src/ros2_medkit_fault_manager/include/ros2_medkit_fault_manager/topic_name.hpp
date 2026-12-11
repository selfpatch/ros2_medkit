// Copyright 2026 taylanisleyici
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

#pragma once

#include <exception>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace ros2_medkit_fault_manager {

/// @p topic as the graph names it (namespace and remaps applied), or unchanged if invalid.
inline std::string resolve_topic_name(rclcpp::Node & node, const std::string & topic) {
  try {
    return node.get_node_topics_interface()->resolve_topic_name(topic);
  } catch (const std::exception &) {
    return topic;
  }
}

}  // namespace ros2_medkit_fault_manager
