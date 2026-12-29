// Copyright 2025 mfaferek93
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

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/node_interfaces/node_timers_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros2_medkit_fault_reporter/core/reporter_core.hpp"
#include "ros2_medkit_fault_reporter/local_filter.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"

namespace ros2_medkit_fault_reporter {

/// Client library for reporting faults to the central FaultManager
///
/// Provides a simple API for ROS 2 nodes to report faults with optional
/// local filtering to reduce noise from repeated fault occurrences.
///
/// Example usage:
/// @code
/// class MyNode : public rclcpp::Node {
///  public:
///   MyNode() : Node("my_node") {
///     reporter_ = std::make_unique<FaultReporter>(
///         shared_from_this(), get_fully_qualified_name());
///   }
///
///   void on_error() {
///     reporter_->report("SENSOR_FAILURE", Fault::SEVERITY_ERROR, "Sensor timeout");
///   }
///
///  private:
///   std::unique_ptr<FaultReporter> reporter_;
/// };
/// @endcode
///
/// Inside a lifecycle node, construct it from the node directly (no shared_from_this needed):
/// @code
/// class MyLifecycleNode : public rclcpp_lifecycle::LifecycleNode {
///  public:
///   MyLifecycleNode() : LifecycleNode("my_node") {}
///
///   rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
///   on_configure(const rclcpp_lifecycle::State &) override {
///     reporter_ = std::make_unique<FaultReporter>(*this, get_fully_qualified_name());
///     return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
///   }
/// };
/// @endcode
class FaultReporter {
 public:
  /// Base Constructor for FaultReporter
  ///
  /// @param node_base ROS2 Node Base Interface for creating the service client
  /// @param node_graph ROS2 Node Graph Interface for creating the service client
  /// @param node_services ROS2 Node Services Interface for creating the service client
  /// @param node_params ROS2 Node Parameters Interface for loading parameters
  /// @param logger ROS2 Node Logger for reporting logs
  /// @param source_id Identifier for this reporter (typically node's FQN)
  /// @param service_name Name of the ReportFault service (default: /fault_manager/report_fault)
  ///
  /// The retry timer goes to the node's default callback group, as with the overloads that take a node.
  FaultReporter(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_base,
                const rclcpp::node_interfaces::NodeGraphInterface::SharedPtr & node_graph,
                const rclcpp::node_interfaces::NodeServicesInterface::SharedPtr & node_services,
                const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                const rclcpp::Logger & logger, const std::string & source_id,
                const std::string & service_name = "/fault_manager/report_fault");

  /// Base Constructor with a timers interface for the timer that retries a request with no response.
  ///
  /// @param node_timers ROS2 Node Timers Interface for the retry timer; null uses the node's default
  /// callback group
  FaultReporter(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_base,
                const rclcpp::node_interfaces::NodeGraphInterface::SharedPtr & node_graph,
                const rclcpp::node_interfaces::NodeServicesInterface::SharedPtr & node_services,
                const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                const rclcpp::node_interfaces::NodeTimersInterface::SharedPtr & node_timers,
                const rclcpp::Logger & logger, const std::string & source_id,
                const std::string & service_name = "/fault_manager/report_fault");

  /// Reports still waiting for a response are kept and sent until confirmed or dropped, as many as fit
  /// this reporter's max_pending together with the reports the context holds for destroyed reporters
  /// already. At context shutdown the ones left are dropped with a warning per fault code.
  ~FaultReporter();
  FaultReporter(const FaultReporter &) = delete;
  FaultReporter & operator=(const FaultReporter &) = delete;
  FaultReporter(FaultReporter &&) = delete;
  FaultReporter & operator=(FaultReporter &&) = delete;

  /// Construct a FaultReporter via Node Shared Ptr (maintain backwards compatibility)
  ///
  /// @param node The ROS 2 node to use for service client and parameters
  /// @param source_id Identifier for this reporter (typically node's FQN)
  /// @param service_name Name of the ReportFault service (default: /fault_manager/report_fault)
  FaultReporter(const rclcpp::Node::SharedPtr & node, const std::string & source_id,
                const std::string & service_name = "/fault_manager/report_fault");

  /// Construct a FaultReporter via Node
  ///
  /// @param node The ROS 2 node to use for service client and parameters
  /// @param source_id Identifier for this reporter (typically node's FQN)
  /// @param service_name Name of the ReportFault service (default: /fault_manager/report_fault)
  FaultReporter(rclcpp::Node & node, const std::string & source_id,
                const std::string & service_name = "/fault_manager/report_fault");

  /// Construct a FaultReporter via Lifecycle Node
  ///
  /// The node reference is non-const because the ROS 2 node interface getters
  /// (get_node_base_interface() and friends) are non-const member functions.
  ///
  /// @param node The ROS 2 node to use for service client and parameters
  /// @param source_id Identifier for this reporter (typically node's FQN)
  /// @param service_name Name of the ReportFault service (default: /fault_manager/report_fault)
  FaultReporter(rclcpp_lifecycle::LifecycleNode & node, const std::string & source_id,
                const std::string & service_name = "/fault_manager/report_fault");

  /// Construct a FaultReporter via Lifecycle Node Shared Ptr
  ///
  /// @param node The ROS 2 node to use for service client and parameters
  /// @param source_id Identifier for this reporter (typically node's FQN)
  /// @param service_name Name of the ReportFault service (default: /fault_manager/report_fault)
  FaultReporter(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & source_id,
                const std::string & service_name = "/fault_manager/report_fault");

  /// Report a FAILED event (fault occurrence)
  ///
  /// The fault will be forwarded to the FaultManager if local filtering
  /// allows it (threshold met within time window, or high severity).
  /// While the FaultManager is absent the report waits for it.
  ///
  /// @param fault_code Global fault identifier (e.g., "MOTOR_OVERHEAT")
  /// @param severity Severity level (use Fault::SEVERITY_* constants)
  /// @param description Human-readable fault description
  void report(const std::string & fault_code, uint8_t severity, const std::string & description);

  /// Report a PASSED event (fault condition cleared)
  ///
  /// PASSED events are filtered by the same threshold and window as FAILED events.
  /// Use this when the condition that caused a fault is no longer present.
  ///
  /// @param fault_code Global fault identifier (must match a previously reported fault)
  void report_passed(const std::string & fault_code);

  /// Report one PASSED event now, past the local filter, and clear the filter's FAILED and
  /// PASSED counts for this code, so its next occurrence is counted from zero.
  ///
  /// For a caller that decides itself when a condition has cleared and sends one PASSED for it
  /// (the log bridge heals a log line that stopped). Like every report, it waits while the FaultManager
  /// is absent, and it is dropped when max_pending reports already wait and none of them is a repeat.
  ///
  /// @param fault_code Global fault identifier (must match a previously reported fault)
  /// @return true when the PASSED was queued for delivery; false when it was dropped, so the
  ///         caller can keep its condition and send the PASSED again later
  bool report_passed_unfiltered(const std::string & fault_code);

  /// Check if the FaultManager service is available
  bool is_service_ready() const;

  /// Reports that wait for a response or for the FaultManager, all fault codes together.
  size_t pending_reports() const;

  /// Delivery settings in effect, after validation.
  const core::DeliveryConfig & delivery_config() const {
    return delivery_config_;
  }

  /// Get read-only access to the local filter (for testing)
  const LocalFilter & filter() const {
    return core_.filter();
  }

 private:
  /// Load filter configuration from ROS parameters
  static FilterConfig load_parameters(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                                      const rclcpp::Logger & logger);

  static core::DeliveryConfig
  load_delivery_config(const rclcpp::node_interfaces::NodeParametersInterface::SharedPtr & node_params,
                       const rclcpp::Logger & logger);

  /// Hand the report to the delivery queue: it is sent once the FaultManager is there, and sent again
  /// until a response arrives.
  bool send_report(const ros2_medkit::fault_detection::FaultReport & report);

  struct Delivery;

  std::string source_id_;
  rclcpp::Client<ros2_medkit_msgs::srv::ReportFault>::SharedPtr client_;
  rclcpp::Logger logger_;
  core::DeliveryConfig delivery_config_;
  std::shared_ptr<Delivery> delivery_;
  core::ReporterCore core_;
};

}  // namespace ros2_medkit_fault_reporter
