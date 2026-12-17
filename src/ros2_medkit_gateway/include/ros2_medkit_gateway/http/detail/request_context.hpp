// Copyright 2026 bburda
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

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/auth/caller_identity.hpp"

namespace httplib {
struct Request;
}

namespace ros2_medkit_gateway::http::detail {

struct RequestContext {
  const httplib::Request * request{nullptr};
  std::optional<CallerIdentity> caller;
  bool audit_eligible{false};
  bool audit_entry_complete{true};
  std::vector<std::string> cleared_fault_codes;
  std::vector<std::string> auto_cleared_codes;
  std::size_t audit_cascade_bytes_left{0};
};

/// One request per cpp-httplib worker. Opened before routing and consumed by the response hook.
/// Check the request address as plugins can also be called with synthetic requests on this thread.
extern thread_local RequestContext request_context;

const CallerIdentity * verified_caller(const httplib::Request & request);

}  // namespace ros2_medkit_gateway::http::detail
