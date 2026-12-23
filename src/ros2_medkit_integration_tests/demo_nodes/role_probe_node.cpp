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
 * Parameter `extra_params` (string array, read at start and not kept) declares one string parameter per name,
 * its value the name. Parameter `text` (string, read at start and not kept), when not empty, is published on
 * topic `text` as `std_msgs/msg/String`.
 *
 * The built-in parameter services are off. The node serves the six parameter services itself and counts
 * the calls of `list_parameters` and `get_parameters`. Service `probe_param_calls` returns the counts as
 * `<list calls> <get calls>`. Service `probe_declare` declares one more parameter, `probe_late`.
 * Services `ns_a/executions`, `ns_b/executions` and `ns_c/executions/run42` and `ns_d/executions/run42` have operation
 * ids that are paths. Service `probe_exit` stops the node after it answers.
 */

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rcl_interfaces/srv/describe_parameters.hpp>
#include <rcl_interfaces/srv/get_parameter_types.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/list_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "ros2_medkit_integration_tests/demo_node_main.hpp"

class RoleProbeNode : public rclcpp::Node {
 public:
  static constexpr int64_t kMaxParamCount = 5000;

  RoleProbeNode() : Node("role_probe", rclcpp::NodeOptions().start_parameter_services(false)) {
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
    // Undeclared again so the parameter list of every other probe stays as it is. Only a dynamically
    // typed parameter can be undeclared.
    rcl_interfaces::msg::ParameterDescriptor dynamic;
    dynamic.dynamic_typing = true;
    const auto extra =
        this->declare_parameter("extra_params", rclcpp::ParameterValue(std::vector<std::string>{""}), dynamic)
            .get<std::vector<std::string>>();
    this->undeclare_parameter("extra_params");
    const auto text =
        this->declare_parameter("text", rclcpp::ParameterValue(std::string()), dynamic).get<std::string>();
    this->undeclare_parameter("text");
    for (const auto & name : extra) {
      if (!name.empty()) {
        this->declare_parameter(name, name);
      }
    }

    for (const char * topic : {"data/faults/operations", "battery", "battery/cell/voltage", "peer_gateway__probe"}) {
      publishers_.push_back(this->create_publisher<std_msgs::msg::Int32>(topic, 10));
    }
    serve_parameters();
    for (const char * name : {"ns_a/executions", "ns_b/executions", "ns_c/executions/run42", "ns_d/executions/run42"}) {
      same_name_.push_back(this->create_service<std_srvs::srv::Trigger>(
          name, [](const std::shared_ptr<std_srvs::srv::Trigger::Request> &,
                   const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) {
            response->success = true;
          }));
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
    if (!text.empty()) {
      text_publisher_ = this->create_publisher<std_msgs::msg::String>("text", 10);
      text_timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this, text]() {
        std_msgs::msg::String message;
        message.data = text;
        text_publisher_->publish(message);
      });
    }
  }

  RoleProbeNode(const RoleProbeNode &) = delete;
  RoleProbeNode & operator=(const RoleProbeNode &) = delete;
  RoleProbeNode(RoleProbeNode &&) = delete;
  RoleProbeNode & operator=(RoleProbeNode &&) = delete;

  ~RoleProbeNode() override {
    text_timer_.reset();
    text_publisher_.reset();
    timer_.reset();
    ping_.reset();
    same_name_.clear();
    calls_.reset();
    declare_.reset();
    exit_.reset();
    exit_timer_.reset();
    list_parameters_.reset();
    get_parameters_.reset();
    describe_parameters_.reset();
    get_parameter_types_.reset();
    set_parameters_.reset();
    set_parameters_atomically_.reset();
    publishers_.clear();
  }

 private:
  // The service callback signatures are fixed by rclcpp.
  // NOLINTBEGIN(performance-unnecessary-value-param)
  void serve_parameters() {
    const std::string base = std::string(this->get_fully_qualified_name()) + "/";
    list_parameters_ = this->create_service<rcl_interfaces::srv::ListParameters>(
        base + "list_parameters", [this](const std::shared_ptr<rcl_interfaces::srv::ListParameters::Request> request,
                                         std::shared_ptr<rcl_interfaces::srv::ListParameters::Response> response) {
          ++list_calls_;
          const auto listed = this->list_parameters(request->prefixes, request->depth);
          response->result.names = listed.names;
          response->result.prefixes = listed.prefixes;
        });
    get_parameters_ = this->create_service<rcl_interfaces::srv::GetParameters>(
        base + "get_parameters", [this](const std::shared_ptr<rcl_interfaces::srv::GetParameters::Request> request,
                                        std::shared_ptr<rcl_interfaces::srv::GetParameters::Response> response) {
          ++get_calls_;
          for (const auto & name : request->names) {
            response->values.push_back(this->has_parameter(name)
                                           ? this->get_parameter(name).get_parameter_value().to_value_msg()
                                           : rclcpp::ParameterValue().to_value_msg());
          }
        });
    describe_parameters_ = this->create_service<rcl_interfaces::srv::DescribeParameters>(
        base + "describe_parameters",
        [this](const std::shared_ptr<rcl_interfaces::srv::DescribeParameters::Request> request,
               std::shared_ptr<rcl_interfaces::srv::DescribeParameters::Response> response) {
          response->descriptors = this->describe_parameters(request->names);
        });
    get_parameter_types_ = this->create_service<rcl_interfaces::srv::GetParameterTypes>(
        base + "get_parameter_types",
        [this](const std::shared_ptr<rcl_interfaces::srv::GetParameterTypes::Request> request,
               std::shared_ptr<rcl_interfaces::srv::GetParameterTypes::Response> response) {
          for (const auto & name : request->names) {
            response->types.push_back(this->has_parameter(name) ? this->get_parameter(name).get_type()
                                                                : rclcpp::PARAMETER_NOT_SET);
          }
        });
    set_parameters_ = this->create_service<rcl_interfaces::srv::SetParameters>(
        base + "set_parameters", [this](const std::shared_ptr<rcl_interfaces::srv::SetParameters::Request> request,
                                        std::shared_ptr<rcl_interfaces::srv::SetParameters::Response> response) {
          for (const auto & parameter : request->parameters) {
            response->results.push_back(this->set_parameter(rclcpp::Parameter::from_parameter_msg(parameter)));
          }
        });
    set_parameters_atomically_ = this->create_service<rcl_interfaces::srv::SetParametersAtomically>(
        base + "set_parameters_atomically",
        [this](const std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Request> request,
               std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Response> response) {
          std::vector<rclcpp::Parameter> parameters;
          for (const auto & parameter : request->parameters) {
            parameters.push_back(rclcpp::Parameter::from_parameter_msg(parameter));
          }
          response->result = this->set_parameters_atomically(parameters);
        });
    calls_ = this->create_service<std_srvs::srv::Trigger>(
        "probe_param_calls", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> &,
                                    const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) {
          response->success = true;
          response->message = std::to_string(list_calls_.load()) + " " + std::to_string(get_calls_.load());
        });
    exit_ = this->create_service<std_srvs::srv::Trigger>(
        "probe_exit", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> &,
                             const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) {
          response->success = true;
          response->message = "exiting";
          // run_demo_node stops on SIGINT or SIGTERM only.
          exit_timer_ = this->create_wall_timer(std::chrono::milliseconds(300), []() {
            kill(getpid(), SIGTERM);
          });
        });
    declare_ = this->create_service<std_srvs::srv::Trigger>(
        "probe_declare", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request> &,
                                const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) {
          if (!this->has_parameter("probe_late")) {
            this->declare_parameter("probe_late", static_cast<int64_t>(7));
          }
          response->success = true;
          response->message = "declared";
        });
  }
  // NOLINTEND(performance-unnecessary-value-param)

  std::vector<rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr> publishers_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr text_publisher_;
  rclcpp::TimerBase::SharedPtr text_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr ping_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> same_name_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr calls_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr declare_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr exit_;
  rclcpp::TimerBase::SharedPtr exit_timer_;
  rclcpp::Service<rcl_interfaces::srv::ListParameters>::SharedPtr list_parameters_;
  rclcpp::Service<rcl_interfaces::srv::GetParameters>::SharedPtr get_parameters_;
  rclcpp::Service<rcl_interfaces::srv::DescribeParameters>::SharedPtr describe_parameters_;
  rclcpp::Service<rcl_interfaces::srv::GetParameterTypes>::SharedPtr get_parameter_types_;
  rclcpp::Service<rcl_interfaces::srv::SetParameters>::SharedPtr set_parameters_;
  rclcpp::Service<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr set_parameters_atomically_;
  std::atomic<int64_t> list_calls_{0};
  std::atomic<int64_t> get_calls_{0};
  rclcpp::TimerBase::SharedPtr timer_;
  int32_t counter_{0};
};

int main(int argc, char * argv[]) {
  return ros2_medkit_integration_tests::run_demo_node(argc, argv, []() -> std::shared_ptr<rclcpp::Node> {
    return std::make_shared<RoleProbeNode>();
  });
}
