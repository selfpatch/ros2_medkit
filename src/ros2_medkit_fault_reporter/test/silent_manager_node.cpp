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

// Test node for the delivery tests: serves ~/report_fault and never answers. It prints
// TAKEN <fault_code> for each request it takes.

#include <cstdio>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"
#include "ros2_medkit_msgs/srv/report_fault.hpp"

namespace {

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
  // The deferred-response signature: rclcpp sends no response when the callback returns.
  auto service = node->create_service<ReportFault>(
      "~/report_fault",
      [](const std::shared_ptr<rmw_request_id_t> &, const std::shared_ptr<ReportFault::Request> & request) {
        std::printf("TAKEN %s\n", request->fault_code.c_str());
        std::fflush(stdout);
      },
      request_qos());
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
