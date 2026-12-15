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

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#include "ros2_medkit_gateway/core/discovery/service_action_resolver.hpp"
#include "ros2_medkit_gateway/core/operations/operation_types.hpp"
#include "ros2_medkit_gateway/core/transports/action_transport.hpp"
#include "ros2_medkit_gateway/core/transports/service_transport.hpp"

namespace ros2_medkit_gateway {

class ResourceChangeNotifier;

using json = nlohmann::json;

/**
 * @brief Application service for ROS 2 service / action operations.
 *
 * Pure C++; ROS-side I/O is performed by the injected ServiceTransport and
 * ActionTransport adapters. Ros2ActionTransport generates the goal UUID.
 * Goal tracking, type validation and component-namespace resolution remain
 * in the manager body.
 */
class OperationManager {
 public:
  /// Severity used by the OperationManager's log_sink callback. Numeric values
  /// match rcl/rcutils log levels (30=WARN, 40=ERROR) so an adapter can
  /// forward to RCLCPP_* macros without translation. Mirrors LogManager's
  /// kLogLevelWarn / kLogLevelError contract.
  static constexpr int kLogLevelWarn = 30;
  static constexpr int kLogLevelError = 40;

  /// Sink for internal diagnostics (stuck-goal eviction, etc.). Keeps
  /// OperationManager middleware-neutral while preserving observability when
  /// the gateway adapter forwards to /rosout. May be null - the sink is then
  /// a no-op, which is the production behaviour today.
  using LogSink = std::function<void(int level, std::string_view message)>;

  /**
   * @brief Configure the transports and discovery service used to execute operations.
   * @param service_transport Concrete ServiceTransport adapter (typically Ros2ServiceTransport).
   * @param action_transport Concrete ActionTransport adapter (typically Ros2ActionTransport).
   * @param resolver Service / action lookup interface (DiscoveryManager implements it).
   *                 Must outlive this manager. May be nullptr in tests that do not exercise
   *                 the component-name resolution paths.
   * @param service_call_timeout_sec Response timeout in seconds for service and action calls.
   *                                 See service_call_timeout_sec() for availability waits.
   * @param log_sink Optional sink for internal diagnostics. Pass nullptr to silence
   *                 stuck-goal eviction warnings (default).
   */
  OperationManager(std::shared_ptr<ServiceTransport> service_transport,
                   std::shared_ptr<ActionTransport> action_transport, ServiceActionResolver * resolver,
                   int service_call_timeout_sec = 10, LogSink log_sink = nullptr);

  /// @brief Call shutdown() to release subscriptions and goal records.
  ~OperationManager();

  OperationManager(const OperationManager &) = delete;
  OperationManager & operator=(const OperationManager &) = delete;
  OperationManager(OperationManager &&) = delete;
  OperationManager & operator=(OperationManager &&) = delete;

  /// @brief Idempotent teardown.
  ///
  /// Clears tracked goals and unsubscribes from
  /// status topics. Subsequent calls are no-ops. Transport teardown is
  /// owned by the transport destructors.
  void shutdown();

  /// @brief Set optional notifier for broadcasting operation status changes to trigger subsystem.
  /// @param notifier Borrowed notifier that must remain valid while attached, or nullptr to disable notifications.
  void set_notifier(ResourceChangeNotifier * notifier);

  /// @brief Call a ROS 2 service synchronously through the ServiceTransport.
  /// @param service_path Fully qualified service name.
  /// @param service_type ROS 2 service type in `package/srv/Type` form.
  /// @param request JSON fields of the service request.
  /// @return The service response on success, or a call outcome and error details on failure.
  ServiceCallResult call_service(const std::string & service_path, const std::string & service_type,
                                 const json & request);

  /// @brief Find and call a service by component and operation name.
  /// Resolves the path / type via the ServiceActionResolver when type is unset.
  /// @param component_ns ROS 2 namespace of the component.
  /// @param operation_name Service name relative to the component namespace.
  /// @param service_type Service type for `component_ns/operation_name`. Leave empty to discover the path and type.
  /// @param request JSON fields of the service request.
  /// @return The result of call_service(), or an error if lookup or type validation fails.
  ServiceCallResult call_component_service(const std::string & component_ns, const std::string & operation_name,
                                           const std::optional<std::string> & service_type, const json & request);

  /// @brief Validate message type format (package/srv/Type or package/action/Type or package/msg/Type).
  /// @param type Interface type to check.
  /// @return True for `package/srv/Type`, `package/action/Type` or `package/msg/Type` with valid identifiers.
  static bool is_valid_message_type(const std::string & type);

  /// @brief Validate UUID hex string format (32 hex characters).
  /// @param uuid_hex Candidate UUID without separators.
  /// @return True if the string contains exactly 32 hexadecimal digits.
  static bool is_valid_uuid_hex(const std::string & uuid_hex);

  /// @brief Check if type is a service type (contains /srv/).
  /// @param type ROS 2 interface type.
  /// @return True if the string contains `/srv/`.
  static bool is_service_type(const std::string & type);

  /// @brief Check if type is an action type (contains /action/).
  /// @param type ROS 2 interface type.
  /// @return True if the string contains `/action/`.
  static bool is_action_type(const std::string & type);

  // ==================== ACTION OPERATIONS ====================

  /// @brief Send a goal to an action server through the ActionTransport, tracked as
  /// started through the entity of `entity_type` and `entity_id`, whose member
  /// `owner_id` owns the action (empty for an entity that is no grouping; see
  /// ActionGoalInfo::owner_id).
  /// @param action_path Fully qualified action name.
  /// @param action_type ROS 2 action type in `package/action/Type` form.
  /// @param goal JSON fields of the goal request.
  /// @param entity_id ID of the SOVD entity through which the goal was started.
  /// @param entity_type Type of that entity, or SovdEntityType::UNKNOWN for an unscoped goal.
  /// @param owner_id Member owning the operation for a grouping entity, otherwise empty.
  /// @return On a successful request, `goal_accepted` records the server's decision.
  ///         Only accepted goals have a `goal_id`. Rejection leaves `success` true.
  ///         Check both `success` and `goal_accepted` before using the ID.
  ActionSendGoalResult send_action_goal(const std::string & action_path, const std::string & action_type,
                                        const json & goal, const std::string & entity_id = "",
                                        SovdEntityType entity_type = SovdEntityType::UNKNOWN,
                                        const std::string & owner_id = "");

  /// @brief Send a goal using component namespace + operation name. Resolves through
  /// the ServiceActionResolver when type is unset.
  /// @param component_ns ROS 2 namespace of the component.
  /// @param operation_name Action name relative to the component namespace.
  /// @param action_type Action type for `component_ns/operation_name`. Leave empty to discover the path and type.
  /// @param goal JSON fields of the goal request.
  /// @param entity_id ID of the SOVD entity through which the goal was started.
  /// @param entity_type Type of that entity, or SovdEntityType::UNKNOWN for an unscoped goal.
  /// @param owner_id Member owning the operation for a grouping entity, otherwise empty.
  /// @return The result of send_action_goal(), or an error if lookup or type validation fails.
  ActionSendGoalResult send_component_action_goal(const std::string & component_ns, const std::string & operation_name,
                                                  const std::optional<std::string> & action_type, const json & goal,
                                                  const std::string & entity_id = "",
                                                  SovdEntityType entity_type = SovdEntityType::UNKNOWN,
                                                  const std::string & owner_id = "");

  /// @brief Cancel a running action goal.
  ///
  /// PRECONDITION: the caller has already resolved `goal_id` through
  /// get_tracked_goal() and taken `action_path` from the resulting
  /// ActionGoalInfo. Both HTTP entry points do exactly that and answer 404
  /// themselves when the lookup fails, so the only guard below that a
  /// contract-respecting caller can trip is the tracked-goal re-check - and
  /// only by racing the cleanup timer, which is why that one alone carries a
  /// wire classification (CancelOutcome::kNotTracked -> 404). A malformed
  /// goal_id cannot reach here at all: every key in the tracking map comes
  /// from uuid_bytes_to_hex().
  ///
  /// @param action_path Fully qualified action name from ActionGoalInfo.
  /// @param goal_id Goal UUID as 32 hexadecimal digits.
  /// @return The cancellation outcome. CancelOutcome::kTimeout leaves acceptance unknown.
  ActionCancelResult cancel_action_goal(const std::string & action_path, const std::string & goal_id);

  /// @brief Get the result of a completed action.
  /// @param action_path Fully qualified action name.
  /// @param action_type ROS 2 action type in `package/action/Type` form.
  /// @param goal_id Goal UUID as 32 hexadecimal digits.
  /// @return The goal status and result payload, or an error if the request fails.
  ActionGetResultResult get_action_result(const std::string & action_path, const std::string & action_type,
                                          const std::string & goal_id);

  /// @brief Get tracked goal info by goal_id.
  /// @param goal_id Goal ID returned by the action transport.
  /// @return A copy of the goal record, or std::nullopt if the goal is unknown.
  std::optional<ActionGoalInfo> get_tracked_goal(const std::string & goal_id) const;

  /// @brief List all tracked goals.
  /// @return Active and completed goals still in the tracking map.
  std::vector<ActionGoalInfo> list_tracked_goals() const;

  /// @brief Get all goals for a specific action path, sorted by created_at (newest first).
  /// @param action_path Fully qualified action name.
  /// @return Matching records ordered by creation time, newest first.
  std::vector<ActionGoalInfo> get_goals_for_action(const std::string & action_path) const;

  /// @brief Get the most recent goal for a specific action path.
  /// @param action_path Fully qualified action name.
  /// @return The newest matching record, or std::nullopt if none is tracked.
  std::optional<ActionGoalInfo> get_latest_goal_for_action(const std::string & action_path) const;

  /// @brief Update goal status in tracking. No-op if the goal is unknown.
  /// @param goal_id ID of the tracked goal.
  /// @param status Status reported by the operation.
  void update_goal_status(const std::string & goal_id, ActionGoalStatus status);

  /// @brief Update goal feedback in tracking. No-op if the goal is unknown.
  /// @param goal_id ID of the tracked goal.
  /// @param feedback Latest JSON feedback from the action server.
  void update_goal_feedback(const std::string & goal_id, const json & feedback);

  /// @brief Remove completed goals older than max_age. Forwards the unsubscribe
  /// request to the action transport for each path that becomes empty.
  /// @param max_age Time since the last update after which a completed goal expires.
  ///        A goal with no terminal status expires after twice this interval.
  void cleanup_old_goals(std::chrono::seconds max_age = std::chrono::seconds(300));

  // ==================== FORWARDED GOALS ====================

  /// Most forwarded-goal records kept. The oldest is dropped first.
  static constexpr size_t kMaxForwardedGoals = 1024;

  /// @brief Record the member a grouping forwarded a goal's start to. A record for
  /// the same goal id is replaced. The record only routes a follow-up to the
  /// member, which answers it, so a record of a goal the member has since
  /// dropped is answered by the member's 404.
  /// @param info Routing record identifying the goal, its grouping entity and the destination member.
  void record_forwarded_goal(ForwardedGoalInfo info);

  /// @brief The record of a forwarded goal, by goal id.
  /// @param goal_id ID returned by the peer.
  /// @return A copy of the routing record, or std::nullopt if none is stored.
  std::optional<ForwardedGoalInfo> get_forwarded_goal(const std::string & goal_id) const;

  /// @brief The records of forwarded goals, oldest first.
  /// @return Routing records in insertion order, oldest first.
  std::vector<ForwardedGoalInfo> list_forwarded_goals() const;

  /// @brief Subscribe (idempotently) to action status updates.
  ///
  /// The transport calls `on_status_callback()` on its executor thread to update
  /// the tracking map directly for a matching action path and goal ID.
  /// RPC completions use update_goal_status() to avoid overwriting a terminal status.
  /// @param action_path Fully qualified action name to monitor.
  void subscribe_to_action_status(const std::string & action_path);

  /// @brief Unsubscribe from action status updates. Idempotent, and a no-op while
  /// any goal for the path is still tracked.
  ///
  /// Postcondition (the property that matters, and the one that is testable):
  /// on return, every path with a tracked goal has a live status stream. That
  /// is stated as a postcondition rather than as atomicity on purpose - a goal
  /// sent while the transport call is in flight does briefly race it, and this
  /// method repairs that pair before returning instead of holding a lock
  /// across rclcpp. A tracked goal without its status stream can never be
  /// reconciled by the cancel-timeout path, so the repair is not optional.
  ///
  /// @param action_path Fully qualified action name to stop monitoring.
  void unsubscribe_from_action_status(const std::string & action_path);

  /// @brief Get the response timeout for service and action calls.
  ///
  /// The ROS 2 transports wait separately for service availability before waiting
  /// for a response. Service calls and `send_goal` use this timeout for each wait.
  /// `cancel_goal` and `get_result` wait up to two seconds for availability.
  /// @return The response timeout in seconds, independent of total goal execution time.
  int service_call_timeout_sec() const {
    return service_call_timeout_sec_;
  }

  /// @brief Test-only helper: inject a fully-formed ActionGoalInfo directly into the
  /// tracking map. Used by unit tests to exercise paths (e.g. stuck-goal
  /// eviction) without driving real action server traffic. Not part of the
  /// production API.
  /// @param info Complete goal record, including timestamps for expiry tests.
  void inject_tracked_goal_for_testing(ActionGoalInfo info);

 private:
  /// Convert UUID hex string to JSON array of byte values.
  static json uuid_hex_to_json_array(const std::string & uuid_hex);

  /// Generate a random version-4 UUID (16 bytes).
  std::array<uint8_t, 16> generate_uuid();

  /// Convert UUID bytes to JSON array.
  static json uuid_bytes_to_json_array(const std::array<uint8_t, 16> & uuid);

  /// Convert UUID bytes to lowercase hex string (no separators).
  static std::string uuid_bytes_to_hex(const std::array<uint8_t, 16> & uuid);

  /// Track a new goal in the local map.
  void track_goal(const std::string & goal_id, const std::string & action_path, const std::string & action_type,
                  const std::string & entity_id, SovdEntityType entity_type, const std::string & owner_id);

  /// True while at least one goal for `action_path` is tracked. Cheaper than
  /// get_goals_for_action (no copy, no sort) and safe to call while holding
  /// subscriptions_mutex_ - nothing takes goals_mutex_ before that one.
  bool has_goals_for_action(const std::string & action_path) const;

  /// Propagate a goal status change observed via the action transport into
  /// the tracking map, firing the resource-change notifier on transitions.
  void on_status_callback(const std::string & action_path, const std::string & goal_id, ActionGoalStatus status);

  /// Forward an internal diagnostic to the injected log_sink (if any).
  void emit_log(int level, std::string_view msg) const {
    if (log_sink_) {
      log_sink_(level, msg);
    }
  }

  std::shared_ptr<ServiceTransport> service_transport_;
  std::shared_ptr<ActionTransport> action_transport_;
  ServiceActionResolver * resolver_;
  ResourceChangeNotifier * notifier_ = nullptr;
  LogSink log_sink_;

  /// RNG for UUID generation. Guarded by rng_mutex_.
  std::mutex rng_mutex_;
  std::mt19937 rng_;

  /// Service / action call timeout in seconds.
  int service_call_timeout_sec_;

  /// Map of goal_id -> ActionGoalInfo for tracking active goals.
  mutable std::mutex goals_mutex_;
  std::map<std::string, ActionGoalInfo> tracked_goals_;

  /// Set of action paths the manager has asked the transport to subscribe to.
  /// Used so cleanup_old_goals can issue a single unsubscribe per path.
  mutable std::mutex subscriptions_mutex_;
  std::map<std::string, bool> subscribed_paths_;

  /// Records of forwarded goals by goal id, and their ids oldest first.
  /// Guarded by forwarded_goals_mutex_, which no other lock is taken under.
  mutable std::mutex forwarded_goals_mutex_;
  std::map<std::string, ForwardedGoalInfo> forwarded_goals_;
  std::deque<std::string> forwarded_goal_order_;
};

}  // namespace ros2_medkit_gateway
