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

#include "ros2_medkit_gateway/http/detail/request_context.hpp"

#include <utility>

#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

namespace ros2_medkit_gateway::http::detail {

thread_local RequestContext request_context;

const CallerIdentity * verified_caller(const httplib::Request & request) {
  return request_context.request == &request && request_context.caller ? &*request_context.caller : nullptr;
}

}  // namespace ros2_medkit_gateway::http::detail

namespace ros2_medkit_gateway::http {
namespace {

bool collect_audit_code(std::vector<std::string> & codes, std::string_view code, std::size_t & bytes_left) {
  constexpr auto overhead = sizeof(std::string) + 1;
  if (bytes_left < overhead || code.size() > bytes_left - overhead) {
    return false;
  }
  codes.emplace_back(code);
  bytes_left -= overhead + code.size();
  return true;
}

bool collect_cascade_code(std::vector<std::string> & codes, std::string_view code, std::size_t & bytes_left) {
  return code.empty() || collect_audit_code(codes, code, bytes_left);
}

class ForwardedCascadeReader final : public nlohmann::json_sax<nlohmann::json> {
 public:
  explicit ForwardedCascadeReader(std::size_t budget) : bytes_left(budget) {
  }

  std::vector<std::string> codes;
  std::size_t bytes_left;
  bool budget_exceeded{false};

  bool start_object(std::size_t) override {
    ++depth_;
    return true;
  }

  bool key(string_t & name) override {
    if (depth_ == 1) {
      cascade_member_ = name == "auto_cleared_codes";
      if (cascade_member_ && std::exchange(seen_cascade_, true)) {
        return false;
      }
    }
    return true;
  }

  bool end_object() override {
    --depth_;
    return true;
  }

  bool start_array(std::size_t) override {
    if (depth_ == 0) {
      return false;
    }
    if (depth_ == 1) {
      cascade_array_ = cascade_member_;
    }
    ++depth_;
    return true;
  }

  bool end_array() override {
    --depth_;
    if (depth_ == 1) {
      cascade_array_ = false;
    }
    return true;
  }

  bool string(string_t & value) override {
    if (depth_ == 2 && cascade_array_ && !budget_exceeded) {
      budget_exceeded = !collect_cascade_code(codes, value, bytes_left);
    }
    return depth_ != 0;
  }
  bool null() override {
    return depth_ != 0;
  }
  bool boolean(bool) override {
    return depth_ != 0;
  }
  bool number_integer(number_integer_t) override {
    return depth_ != 0;
  }
  bool number_unsigned(number_unsigned_t) override {
    return depth_ != 0;
  }
  bool number_float(number_float_t, const string_t &) override {
    return depth_ != 0;
  }
#if NLOHMANN_JSON_VERSION_MAJOR > 3 || (NLOHMANN_JSON_VERSION_MAJOR == 3 && NLOHMANN_JSON_VERSION_MINOR >= 8)
  bool binary(binary_t &) override {
    return false;
  }
#endif
  bool parse_error(std::size_t, const std::string &, const nlohmann::json::exception &) override {
    return false;
  }

 private:
  std::size_t depth_{0};
  bool cascade_member_{false};
  bool cascade_array_{false};
  bool seen_cascade_{false};
};

void discard_fault_audit(detail::RequestContext & context) {
  context.audit_entry_complete = false;
  std::vector<std::string>{}.swap(context.cleared_fault_codes);
  std::vector<std::string>{}.swap(context.auto_cleared_codes);
}

}  // namespace

bool TypedRequest::fault_audit_active() const noexcept {
  const auto & context = detail::request_context;
  return context.request == &req_ && context.audit_eligible && context.audit_entry_complete;
}

void TypedRequest::record_fault_clear(std::optional<std::string_view> confirmed_code,
                                      const nlohmann::json & clear_result) const noexcept {
  if (!fault_audit_active()) {
    return;
  }
  auto & context = detail::request_context;
  try {
    auto & bytes_left = context.audit_cascade_bytes_left;
    if (confirmed_code && !collect_audit_code(context.cleared_fault_codes, *confirmed_code, bytes_left)) {
      discard_fault_audit(context);
      return;
    }
    const auto cascade = clear_result.find("auto_cleared_codes");
    if (cascade == clear_result.end() || !cascade->is_array()) {
      return;
    }
    for (const auto & code : *cascade) {
      if (const auto * value = code.get_ptr<const std::string *>();
          value && !collect_cascade_code(context.auto_cleared_codes, *value, bytes_left)) {
        discard_fault_audit(context);
        return;
      }
    }
  } catch (...) {
    discard_fault_audit(context);
  }
}

void TypedRequest::record_forwarded_fault_clear(const httplib::Response & answer) const noexcept {
  if (!fault_audit_active() || answer.status != 200) {
    return;
  }
  auto & context = detail::request_context;
  try {
    if (!is_json_media_type(answer.get_header_value("Content-Type"))) {
      return;
    }
    ForwardedCascadeReader reader(context.audit_cascade_bytes_left);
    if (!nlohmann::json::sax_parse(answer.body, &reader)) {
      return;
    }
    if (reader.budget_exceeded) {
      discard_fault_audit(context);
      return;
    }
    context.auto_cleared_codes = std::move(reader.codes);
    context.audit_cascade_bytes_left = reader.bytes_left;
  } catch (...) {
    discard_fault_audit(context);
  }
}

}  // namespace ros2_medkit_gateway::http
