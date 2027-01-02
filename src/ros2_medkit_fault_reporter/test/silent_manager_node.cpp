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

// Test node for the delivery tests: serves ~/report_fault. For each request it takes it prints
// TAKEN <fault_code>, EVENT <fault_code> <FAILED|PASSED> <severity> <description> and AT <fault_code>
// <steady clock seconds>. It answers only the warm-up reports (WARM_...), or every request when its
// parameter `answer` is true. It accepts what it answers, `answer_delay_sec` after it took the request.

#include <chrono>
#include <cstdio>
#include <deque>
#include <memory>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"
#include "ros2_medkit_msgs/srv/report_fault.hpp"

namespace {

using Clock = std::chrono::steady_clock;
using ReportFault = ros2_medkit_msgs::srv::ReportFault;

/// Deep enough that no request is overwritten before the node takes it.
constexpr size_t kRequestDepth = 1000;

auto request_qos() {
#if defined(RCLCPP_VERSION_MAJOR) && RCLCPP_VERSION_MAJOR >= 28
  return rclcpp::ServicesQoS().keep_last(kRequestDepth);
#else
  rmw_qos_profile_t qos = rmw_qos_profile_services_default;
  qos.depth = kRequestDepth;
  return qos;
#endif
}

}  // namespace

int run(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("silent_manager");
  const bool answer = node->declare_parameter<bool>("answer", false);
  const std::chrono::duration<double> delay(node->declare_parameter<double>("answer_delay_sec", 0.0));
  // The deferred-response signature: rclcpp sends no response when the callback returns.
  rclcpp::Service<ReportFault>::SharedPtr service;
  std::deque<std::pair<Clock::time_point, std::shared_ptr<rmw_request_id_t>>> late;
  const auto accept = [&service](rmw_request_id_t & header) {
    ReportFault::Response response;
    response.accepted = true;
    service->send_response(header, response);
  };
  service = node->create_service<ReportFault>(
      "~/report_fault",
      [&](const std::shared_ptr<rmw_request_id_t> & header, const std::shared_ptr<ReportFault::Request> & request) {
        const auto now = Clock::now();
        const char * code = request->fault_code.c_str();
        std::printf("TAKEN %s\n", code);
        std::printf("EVENT %s %s %u %s\n", code,
                    request->event_type == ReportFault::Request::EVENT_PASSED ? "PASSED" : "FAILED",
                    static_cast<unsigned>(request->severity), request->description.c_str());
        std::printf("AT %s %.6f\n", code, std::chrono::duration<double>(now.time_since_epoch()).count());
        std::fflush(stdout);
        if (!answer && request->fault_code.rfind("WARM_", 0) != 0) {
          return;
        }
        if (delay.count() > 0.0) {
          late.emplace_back(now, header);
        } else {
          accept(*header);
        }
      },
      request_qos());
  const auto timer = node->create_wall_timer(std::chrono::milliseconds(5), [&]() {
    while (!late.empty() && Clock::now() - late.front().first >= delay) {
      accept(*late.front().second);
      late.pop_front();
    }
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

int main(int argc, char * argv[]) {
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "silent_manager_node: %s\n", e.what());
    return 1;
  }
}
