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

#include "ros2_medkit_husarion_ugv/catalogue.hpp"

#include <ros2_medkit_fault_reporter/fault_reporter.hpp>

#include <ros2_medkit_gateway/core/plugins/gateway_plugin.hpp>
#include <ros2_medkit_gateway/core/providers/data_provider.hpp>
#include <ros2_medkit_gateway/core/providers/introspection_provider.hpp>
#include <ros2_medkit_gateway/plugins/ros_plugin_context.hpp>

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <husarion_ugv_msgs/msg/charging_status.hpp>
#include <husarion_ugv_msgs/msg/io_state.hpp>
#include <husarion_ugv_msgs/msg/robot_driver_state.hpp>
#include <husarion_ugv_msgs/msg/system_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>

namespace ros2_medkit_husarion_ugv {

/// Shows a Husarion UGV as SOVD components, fed by the topics of husarion_ugv_ros.
///
/// The platform component is the robot; the drivers, the battery and the computer
/// are its sub-components. Data is the latest message per item. Faults come from
/// the flags of RobotDriverState and the battery health. Like any Medkit reporter,
/// the plugin reports the current state of every catalogued flag to the fault
/// manager every report_interval_ms and at once when a flag changes: FAILED while
/// it is true, PASSED while it is false. A check of a source reports nothing until
/// its source delivered a message or the timeout ran out. Debounce, confirmation
/// and healing are the fault manager's.
class HusarionPlugin : public ros2_medkit_gateway::GatewayPlugin,
                       public ros2_medkit_gateway::IntrospectionProvider,
                       public ros2_medkit_gateway::DataProvider {
 public:
  HusarionPlugin() = default;
  ~HusarionPlugin() override;
  HusarionPlugin(const HusarionPlugin &) = delete;
  HusarionPlugin & operator=(const HusarionPlugin &) = delete;
  HusarionPlugin(HusarionPlugin &&) = delete;
  HusarionPlugin & operator=(HusarionPlugin &&) = delete;

  // GatewayPlugin
  std::string name() const override {
    return "husarion";
  }
  /// Throws std::invalid_argument naming the key of an unknown or invalid option.
  void configure(const nlohmann::json & config) override;
  void set_context(ros2_medkit_gateway::PluginContext & context) override;
  void shutdown() override;

  // IntrospectionProvider
  ros2_medkit_gateway::IntrospectionResult introspect(const ros2_medkit_gateway::IntrospectionInput & input) override;

  // DataProvider
  tl::expected<ros2_medkit_gateway::dto::DataListResult, ros2_medkit_gateway::DataProviderErrorInfo>
  list_data(const std::string & entity_id) override;
  tl::expected<ros2_medkit_gateway::dto::DataValue, ros2_medkit_gateway::DataProviderErrorInfo>
  read_data(const std::string & entity_id, const std::string & resource_name) override;
  tl::expected<ros2_medkit_gateway::dto::DataWriteResult, ros2_medkit_gateway::DataProviderErrorInfo>
  write_data(const std::string & entity_id, const std::string & resource_name, const nlohmann::json & value) override;
  bool has_data(const std::string & entity_id) const override;

 private:
  enum class Kind { kPlatform, kDriver, kBattery, kComputer };

  std::string driver_entity(const std::string & driver) const;
  std::string entity_id_of(Kind kind) const;
  /// Kind of an entity id, or false when the plugin does not own it.
  bool kind_of(const std::string & entity_id, Kind & kind) const;
  std::vector<std::string> item_names(const std::string & entity_id) const;

  void on_driver_state(const husarion_ugv_msgs::msg::RobotDriverState & msg);
  void on_io_state(const husarion_ugv_msgs::msg::IOState & msg);
  void on_e_stop(const std_msgs::msg::Bool & msg);
  void on_battery(const sensor_msgs::msg::BatteryState & msg);
  void on_charging(const husarion_ugv_msgs::msg::ChargingStatus & msg);
  void on_system(const husarion_ugv_msgs::msg::SystemStatus & msg);
  void on_tick();
  void update_missing_drivers(std::chrono::steady_clock::time_point now);
  void on_report_tick();

  /// Sets an item value and its receive time. Caller holds state_mutex_.
  void set_item(const std::string & entity_id, const std::string & item, nlohmann::json value);
  /// The source topic of a flag: what makes its cached state stale. kDriverMissing is the missing-driver flag:
  /// only a stale driver topic silences it. kBattery flags are silent while the battery topic is stale or the
  /// health is UNKNOWN.
  enum class Group { kDriverTopic, kDriverMissing, kBattery, kMeta };
  /// What the plugin knows about one catalogued flag.
  struct FlagState {
    std::string source_id;
    std::string message;
    Severity severity{Severity::kNone};
    bool active{false};
    Group group{Group::kMeta};
    /// The driver a kDriverTopic flag belongs to; empty for a platform flag.
    std::string driver;
    bool reported_known{false};
    bool reported_active{false};
    /// An edge or a deferred change was sent in the current report interval.
    bool sent_in_period{false};
  };
  /// Records the state of a flag and reports an edge at once, at most once per report interval.
  /// Caller holds state_mutex_.
  void observe(const std::string & source_id, const std::string & code, bool active, Severity severity,
               const std::string & message, Group group = Group::kMeta, const std::string & driver = "");
  /// Hands the current state of a flag to its reporter. Caller holds state_mutex_.
  void send(const std::string & code, FlagState & flag, bool log_it);
  /// True while the cached state of the flag is not to be reported: its topic is stale or its driver is missing.
  bool suppressed(const FlagState & flag) const;

  // Configuration, fixed after configure().
  bool configured_{false};
  std::string robot_id_{"husarion_ugv"};
  std::string model_{"panther"};
  std::string topic_prefix_{"/"};
  std::chrono::milliseconds stale_timeout_{2000};
  std::chrono::milliseconds report_interval_{1000};
  std::vector<std::string> drivers_;
  Catalogue catalogue_;

  ros2_medkit_gateway::RosPluginContext * ctx_{nullptr};

  std::atomic<bool> shutdown_requested_{false};

  // Guards the data, the flag states, the reporters, the unknown-driver set, the
  // message counters and the last driver state time: ROS callbacks write them,
  // HTTP threads read them. The subscription and timer handles are set in
  // set_context() and reset in shutdown().
  mutable std::mutex state_mutex_;
  std::map<std::string, std::map<std::string, nlohmann::json>> data_;
  std::map<std::string, FlagState> flags_;
  std::map<std::string, std::unique_ptr<ros2_medkit_fault_reporter::FaultReporter>> reporters_;
  std::set<std::string> unknown_drivers_;
  int64_t driver_state_messages_{0};
  int64_t unknown_driver_messages_{0};
  std::chrono::steady_clock::time_point last_driver_state_;
  std::chrono::steady_clock::time_point last_battery_;
  std::chrono::steady_clock::time_point last_system_;
  int64_t battery_messages_{0};
  int64_t system_messages_{0};
  bool driver_stale_{false};
  bool battery_stale_{false};
  /// The last battery message carried health UNKNOWN: no reading.
  bool battery_health_unknown_{false};
  /// Drivers that appeared in a driver state message since the plugin started.
  std::set<std::string> drivers_seen_;
  std::map<std::string, std::chrono::steady_clock::time_point> driver_last_seen_;
  std::set<std::string> missing_drivers_;
  /// Receive time (ISO 8601 UTC) of the last message that set an item, by entity and item.
  std::map<std::string, std::map<std::string, std::string>> received_at_;
  /// Receive time of the message being handled.
  std::string stamp_;

  rclcpp::Subscription<husarion_ugv_msgs::msg::RobotDriverState>::SharedPtr driver_sub_;
  rclcpp::Subscription<husarion_ugv_msgs::msg::IOState>::SharedPtr io_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<husarion_ugv_msgs::msg::ChargingStatus>::SharedPtr charging_sub_;
  rclcpp::Subscription<husarion_ugv_msgs::msg::SystemStatus>::SharedPtr system_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr report_timer_;
};

}  // namespace ros2_medkit_husarion_ugv
