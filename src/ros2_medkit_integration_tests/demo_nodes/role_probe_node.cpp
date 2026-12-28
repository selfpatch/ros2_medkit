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

/**
 * @file role_probe_node.cpp
 * @brief Fixture for role-list tests: awkward topic names, many parameters, one service.
 *
 * Topics: `data/faults/operations`, `peer_gateway__probe` and `battery` next to `battery/cell/voltage`.
 * Parameter `param_count` (0 to 5000) declares that many integers `probe_param_<i>`.
 * Parameters `gain.p`, `gainXp` and `gain+(p)` differ only in characters a pattern could read as special.
 */

#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "ros2_medkit_integration_tests/demo_node_main.hpp"

class RoleProbeNode : public rclcpp::Node {
 public:
  static constexpr int64_t kMaxParamCount = 5000;

  RoleProbeNode() : Node("role_probe") {
    const int64_t param_count = this->declare_parameter("param_count", static_cast<int64_t>(0));
    if (param_count < 0 || param_count > kMaxParamCount) {
      throw std::invalid_argument("param_count must be between 0 and " + std::to_string(kMaxParamCount) + ", got " +
                                  std::to_string(param_count));
    }
    for (const char * name : {"gain.p", "gainXp", "gain+(p)"}) {
      this->declare_parameter(name, static_cast<int64_t>(1));
    }
    for (int64_t i = 0; i < param_count; ++i) {
      this->declare_parameter("probe_param_" + std::to_string(i), static_cast<int64_t>(i));
    }

    for (const char * topic : {"data/faults/operations", "battery", "battery/cell/voltage", "peer_gateway__probe"}) {
      publishers_.push_back(this->create_publisher<std_msgs::msg::Int32>(topic, 10));
    }
    ping_ = this->create_service<std_srvs::srv::Trigger>(
        "probe_ping", [](const std::shared_ptr<std_srvs::srv::Trigger::Request> &,
                         const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) {
          response->success = true;
          response->message = "pong";
        });
    timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() {
      std_msgs::msg::Int32 message;
      message.data = ++counter_;
      for (const auto & publisher : publishers_) {
        publisher->publish(message);
      }
    });
  }

  RoleProbeNode(const RoleProbeNode &) = delete;
  RoleProbeNode & operator=(const RoleProbeNode &) = delete;
  RoleProbeNode(RoleProbeNode &&) = delete;
  RoleProbeNode & operator=(RoleProbeNode &&) = delete;

  ~RoleProbeNode() override {
    timer_.reset();
    ping_.reset();
    publishers_.clear();
  }

 private:
  std::vector<rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr> publishers_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ping_;
  rclcpp::TimerBase::SharedPtr timer_;
  int32_t counter_{0};
};

int main(int argc, char * argv[]) {
  return ros2_medkit_integration_tests::run_demo_node(argc, argv, []() -> std::shared_ptr<rclcpp::Node> {
    return std::make_shared<RoleProbeNode>();
  });
}
