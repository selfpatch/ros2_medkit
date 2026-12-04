// Copyright 2026 Selfpatch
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

#include <nlohmann/json.hpp>
#include <vector>

#include "ros2_medkit_serialization/serialization_error.hpp"

namespace ros2_medkit_gateway::ros2 {

/// The fields of a write that do not fit its type, as the `fields` array of an
/// error response: [{"field": "<path>", "message": "<what does not fit>"}].
inline nlohmann::json field_errors_json(const std::vector<ros2_medkit_serialization::FieldError> & errors) {
  nlohmann::json out = nlohmann::json::array();
  for (const auto & error : errors) {
    out.push_back({{"field", error.field}, {"message", error.message}});
  }
  return out;
}

}  // namespace ros2_medkit_gateway::ros2
