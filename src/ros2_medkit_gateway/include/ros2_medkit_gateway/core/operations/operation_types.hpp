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

#include <chrono>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>

#include "ros2_medkit_gateway/core/models/entity_types.hpp"

namespace ros2_medkit_gateway {

using json = nlohmann::json;

/// Why a synchronous round-trip to a ROS 2 endpoint produced no answer.
///
/// The same distinction `CancelOutcome` draws for the cancel path: a call that
/// ran out of time is not a call that failed. The endpoint may be working on it
/// still, so the two cannot share a status, and a client should not have to
/// match on the text in `details` to tell them apart.
enum class CallOutcome : uint8_t {
  kOk,                  ///< The endpoint answered.
  kTimeout,             ///< No answer inside the budget - the work may still be running.
  kServiceUnavailable,  ///< The endpoint is not discoverable on the graph.
  kTransportError,      ///< Null response, unknown type, serialization failure, exception.
  kInvalidRequest,      ///< The request does not fit its type; nothing was sent (see field_errors).
};

/// Result of a synchronous service call.
struct ServiceCallResult {
  bool success;
  json response;
  /// Defaults to kTransportError so an exit path that forgets to classify
  /// itself reads as a transport failure, never as a timeout - the same
  /// defensive default `ActionCancelResult::outcome` carries.
  CallOutcome outcome = CallOutcome::kTransportError;
  std::string error_message;
  /// With kInvalidRequest: [{"field": "<path>", "message": "<what does not fit>"}].
  json field_errors = json::array();
};

/// Action goal status (matches ROS 2 action_msgs/msg/GoalStatus enum values
/// but is a neutral C++ enum that does not require action_msgs include).
enum class ActionGoalStatus : int8_t {
  UNKNOWN = 0,
  ACCEPTED = 1,
  EXECUTING = 2,
  CANCELING = 3,
  SUCCEEDED = 4,
  CANCELED = 5,
  ABORTED = 6
};

/// Convert status enum to lowercase string ("succeeded", "canceled", etc.).
std::string action_status_to_string(ActionGoalStatus status);

/// Return true when @p status is terminal in the ROS 2 action protocol.
inline bool is_terminal_status(ActionGoalStatus status) {
  return status == ActionGoalStatus::SUCCEEDED || status == ActionGoalStatus::CANCELED ||
         status == ActionGoalStatus::ABORTED;
}

/// Result of sending an action goal.
struct ActionSendGoalResult {
  bool success;
  std::string goal_id;  ///< UUID hex string
  bool goal_accepted;
  /// Meaningful only when `success` is false; see CallOutcome.
  CallOutcome outcome = CallOutcome::kTransportError;
  std::string error_message;
  /// With kInvalidRequest: [{"field": "<path>", "message": "<what does not fit>"}].
  json field_errors = json::array();
};

/// Outcome of a CancelGoal round-trip (issue #576). Distinguishes "the
/// server answered" from "no answer arrived in time": a timed-out cancel has
/// an UNKNOWN outcome (the request may well have been accepted) and must not
/// be reported as a definitive rejection.
enum class CancelOutcome : uint8_t {
  kOk,                  ///< Server answered with return_code 0 (cancel accepted).
  kTimeout,             ///< No response within the budget - outcome unknown.
  kServiceUnavailable,  ///< cancel_goal service not discoverable (server gone).
  kTransportError,      ///< Null response / unknown type / exception / precondition failure.
  kErrorResponse,       ///< Server answered with return_code 1/2/3 (definitive).
  /// The execution is not (or no longer) tracked - the cancel never left the
  /// gateway. Reachable over HTTP when the cleanup timer evicts the goal
  /// between the handler's lookup and the manager's own re-check; the
  /// truthful answer is "no such execution", not "action server unavailable".
  kNotTracked,
};

/// Result of canceling an action goal.
struct ActionCancelResult {
  bool success = false;
  int8_t return_code = 0;  ///< 0=accepted, 1=rejected, 2=unknown_id, 3=terminated
  /// Defaults to kTransportError so any early-return path that forgets to
  /// classify itself reads as a transport failure, never as a rejection.
  CancelOutcome outcome = CancelOutcome::kTransportError;
  std::string error_message;
};

/// Result of getting an action result.
struct ActionGetResultResult {
  bool success;
  ActionGoalStatus status;
  json result;
  std::string error_message;
};

/// Tracked action goal info (stored locally).
struct ActionGoalInfo {
  std::string goal_id;
  std::string action_path;  ///< e.g., /powertrain/engine/long_calibration
  std::string action_type;  ///< e.g., example_interfaces/action/Fibonacci
  std::string entity_id;    ///< SOVD entity ID (e.g., engine) for trigger notifications
  /// The type of the entity the goal was started through. An Area and a
  /// Function may share an id, so the goal is the entity's only when type and
  /// id both match; a goal tracked without one (UNKNOWN) belongs to no route.
  SovdEntityType entity_type{SovdEntityType::UNKNOWN};
  /// The member of that entity which owns the goal's operation, when the
  /// entity is a grouping one (an Area, a Function, a Component with Apps):
  /// the member a qualified operation id names. Recorded when the goal is
  /// sent, because the grouping stops listing the operation once its server
  /// has gone, and the goal's qualified Location still has to answer.
  std::string owner_id;
  ActionGoalStatus status;
  json last_feedback;
  json result;
  bool result_fetched{false};
  std::chrono::system_clock::time_point created_at;
  std::chrono::system_clock::time_point last_update;
};

/// A goal whose start a grouping entity forwarded to a member another gateway
/// owns. That gateway tracks the goal; this record names the member, so a bare
/// operation id through the grouping still reaches the goal once the grouping
/// stops listing the operation.
struct ForwardedGoalInfo {
  std::string goal_id;
  /// The grouping the goal was started through, by type and id.
  SovdEntityType entity_type{SovdEntityType::UNKNOWN};
  std::string entity_id;
  std::string member_id;  ///< The member the start was forwarded to.
  /// The type of that member: an App and a Component may share an id.
  SovdEntityType member_type{SovdEntityType::UNKNOWN};
  std::string operation_name;  ///< Short name of the operation.
  std::string action_path;     ///< ROS path of the action; empty when the start named none.
  /// Where the member is served on its peer: the peer's name, `apps` or
  /// `components`, and the member's id there. A runtime peer's App leaves this
  /// gateway's cache with its node, and its goal is still on that peer.
  std::string peer_name;
  std::string peer_collection;
  std::string peer_member_id;
};

}  // namespace ros2_medkit_gateway
