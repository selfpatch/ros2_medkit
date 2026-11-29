// Copyright 2026 ahmedsleem109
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

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "ros2_medkit_gateway/core/plugins/gateway_plugin.hpp"
#include "ros2_medkit_gateway/core/providers/introspection_provider.hpp"
#include "ros2_medkit_gateway/plugins/ros_plugin_context.hpp"
#include "ros2_medkit_lerobot/setup_registry.hpp"

namespace ros2_medkit_lerobot {

/// Gateway plugin "lerobot": puts each LeRobot that lerobot-medkit watches in
/// the entity tree, as an external component with external apps (the policy,
/// the monitor). lerobot-medkit describes its setup on `topic`
/// (std_msgs/String JSON, reliable, transient local), so a gateway that starts
/// later still hears it. The entities stay after the monitor's process ends,
/// with their apps offline, so the faults reported for them stay reachable.
/// With `state_file`, the descriptions are kept there and read back at start,
/// so the entities also stay across a gateway restart.
///
/// `DELETE /components/{id}/x-medkit-lerobot` forgets a setup that is no
/// longer used (a robot renamed, an arm taken away), unless its monitor still
/// runs.
class LeRobotPlugin : public ros2_medkit_gateway::GatewayPlugin, public ros2_medkit_gateway::IntrospectionProvider {
 public:
  LeRobotPlugin() = default;
  ~LeRobotPlugin() noexcept override;
  LeRobotPlugin(const LeRobotPlugin &) = delete;
  LeRobotPlugin & operator=(const LeRobotPlugin &) = delete;
  LeRobotPlugin(LeRobotPlugin &&) = delete;
  LeRobotPlugin & operator=(LeRobotPlugin &&) = delete;

  std::string name() const override;
  void configure(const nlohmann::json & config) override;
  void set_context(ros2_medkit_gateway::PluginContext & context) override;
  void shutdown() override;
  ros2_medkit_gateway::IntrospectionResult introspect(const ros2_medkit_gateway::IntrospectionInput & input) override;
  std::vector<PluginRoute> get_routes() override;

  /// Forget the setup of `component_id` (the DELETE route): kOnline while the
  /// node that described it is in the graph. A removed setup also leaves the
  /// state file (kNotSaved when it cannot be rewritten), and the entity tree is
  /// refreshed.
  SetupRegistry::RemoveOutcome remove_setup(const std::string & component_id);

  /// For tests: handle one description as the subscription would.
  void on_description(const std::string & text);
  const SetupRegistry & registry() const {
    return *registry_;
  }

 private:
  void load_state();
  /// False when state_file is set and could not be rewritten (logged).
  bool save_state();
  /// Fully qualified names of the nodes in the graph now (empty before set_context or after shutdown).
  std::set<std::string> running_nodes() const;

  std::string topic_{"/lerobot_medkit/setup"};
  std::string state_file_;  ///< empty: setups are kept in memory only
  std::mutex state_mutex_;  ///< one writer of state_file_ at a time
  std::unique_ptr<SetupRegistry> registry_{std::make_unique<SetupRegistry>()};
  rclcpp::Node * node_{nullptr};
  ros2_medkit_gateway::PluginContext * context_{nullptr};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::atomic<bool> shutdown_requested_{false};
  // The last rejection logged per component (or "" for an unparsable one), so a
  // description sent again is not logged again.
  std::mutex log_mutex_;
  std::map<std::string, std::string> last_rejection_;
};

}  // namespace ros2_medkit_lerobot
