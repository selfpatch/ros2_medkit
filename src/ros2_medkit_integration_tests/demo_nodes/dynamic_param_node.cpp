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
 * @file dynamic_param_node.cpp
 * @brief A node whose parameters are dynamically typed.
 *
 * A dynamically typed parameter accepts a value of any type, so the node itself never rejects a write
 * that changes the type. Used by test_configuration_api.test.py to check what type a write sends.
 */

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "ros2_medkit_integration_tests/demo_node_main.hpp"

class DynamicParamNode : public rclcpp::Node {
 public:
  DynamicParamNode() : Node("dynamic_params") {
    rcl_interfaces::msg::ParameterDescriptor dynamic;
    dynamic.dynamic_typing = true;
    declare_parameter("ints", std::vector<int64_t>{1, 2, 3}, dynamic);
    declare_parameter("doubles", std::vector<double>{1.5, 2.5}, dynamic);
    declare_parameter("flags", std::vector<bool>{true, false}, dynamic);
    declare_parameter("names", std::vector<std::string>{"a", "b"}, dynamic);
    declare_parameter("bytes", std::vector<uint8_t>{1, 2}, dynamic);
    declare_parameter("label", std::string("x"), dynamic);
  }
};

int main(int argc, char * argv[]) {
  return ros2_medkit_integration_tests::run_demo_node(argc, argv, []() -> std::shared_ptr<rclcpp::Node> {
    return std::make_shared<DynamicParamNode>();
  });
}
