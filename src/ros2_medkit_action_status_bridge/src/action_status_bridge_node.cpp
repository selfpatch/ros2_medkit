// Copyright 2026 mfaferek93, bburda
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

#include "ros2_medkit_action_status_bridge/action_status_bridge_node.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <thread>
#include <vector>

#include "action_msgs/msg/goal_status.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"

namespace ros2_medkit_action_status_bridge {

namespace {

constexpr char kStatusSuffix[] = "/_action/status";
constexpr char kStatusType[] = "action_msgs/msg/GoalStatusArray";

// Total fault-code length clamp (medkit rule). Reserve room for the status
// suffix so a long action name cannot let the clamp eat "_ABORTED"/"_CANCELED".
constexpr size_t kMaxCodeLen = 64;
constexpr size_t kMaxActionPart = 48;
// Longest status suffix that may follow the action part, "_CANCELED".
constexpr size_t kMaxStatusSuffix = 9;

// How long a first report waits for the action server's node name to resolve
// before it falls back to the action name as source.
constexpr std::chrono::seconds kSourceResolveGrace{5};

// Longest wait of the graph watch thread for a graph change, and so the longest it delays shutdown.
constexpr std::chrono::milliseconds kGraphWatchPeriod{100};

bool contains_substr(const std::vector<std::string> & list, const std::string & value) {
  for (const auto & item : list) {
    if (!item.empty() && value.find(item) != std::string::npos) {
      return true;
    }
  }
  return false;
}

void strip_trailing_underscore(std::string & s) {
  while (!s.empty() && s.back() == '_') {
    s.pop_back();
  }
}

// Longest period a timer is given: rclcpp keeps a period in nanoseconds and
// throws on one that does not fit.
constexpr double kMaxPeriodSec = 9.0e9;

// True when a timer can run at `seconds`. A positive range test: every
// comparison against NaN is false, so "refuse what is <= 0.0" lets NaN through
// to create_wall_timer, which throws on it.
bool timer_can_run_at(double seconds) {
  return std::isfinite(seconds) && seconds > 0.0 && seconds <= kMaxPeriodSec;
}

// True when the failing state is caused solely by CANCELED goals (no ABORTED),
// so the emitted code matches the description. ABORTED dominates if both occur.
bool describe_failure_is_cancel(const action_msgs::msg::GoalStatusArray & msg, bool canceled_is_fault) {
  using GoalStatus = action_msgs::msg::GoalStatus;
  bool saw_canceled = false;
  for (const auto & gs : msg.status_list) {
    if (gs.status == GoalStatus::STATUS_ABORTED) {
      return false;
    }
    if (gs.status == GoalStatus::STATUS_CANCELED && canceled_is_fault) {
      saw_canceled = true;
    }
  }
  return saw_canceled;
}

// Runs a node callback unless the context is shut down. A graph or entity call
// racing with shutdown throws; that ends the callback quietly.
template <typename F>
void run_unless_shutdown(F && fn) {
  if (!rclcpp::ok()) {
    return;
  }
  try {
    fn();
  } catch (const std::exception &) {
    if (rclcpp::ok()) {
      throw;
    }
  }
}

}  // namespace

ActionStatusBridgeNode::ActionStatusBridgeNode(const rclcpp::NodeOptions & options)
  : Node("action_status_bridge", options) {
  load_parameters();

  // Fast retry timer, created up front but kept disarmed (cancelled) until a
  // report is actually deferred, so an idle bridge does no periodic work.
  retry_timer_ = create_wall_timer(std::chrono::duration<double>(retry_period_sec_), [this]() {
    run_unless_shutdown([this]() {
      reconcile_pending();
    });
  });
  retry_timer_->cancel();

  rescan_actions();
  rescan_timer_ = create_wall_timer(std::chrono::duration<double>(rescan_period_sec_), [this]() {
    run_unless_shutdown([this]() {
      rescan_actions();
    });
  });

  pre_shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback([this]() {
    std::lock_guard<std::mutex> lock(graph_event_mutex_);
    context_shutting_down_ = true;
  });
  graph_watch_thread_ = std::thread([this]() {
    watch_graph();
  });

  RCLCPP_INFO(get_logger(), "ActionStatusBridge started (prefix=%s, aborted_severity=%u, rescan=%.1fs, retry=%.0fms)",
              code_prefix_.c_str(), static_cast<unsigned>(aborted_severity_), rescan_period_sec_,
              retry_period_sec_ * 1000.0);
}

ActionStatusBridgeNode::~ActionStatusBridgeNode() {
  // Stop the graph watch and the rescan timer first so no new subscription is created
  // during teardown, then drop all status subscriptions. Their callbacks capture
  // `this`; letting them fire on a partially destroyed node causes SIGABRT
  // (subscription destructor pattern). subs_ is only mutated from the (now
  // stopped) rescan path, so no lock is needed here.
  stop_graph_watch_ = true;
  if (graph_watch_thread_.joinable()) {
    graph_watch_thread_.join();
  }
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(pre_shutdown_handle_);
  rescan_timer_.reset();
  retry_timer_.reset();
  subs_.clear();
}

void ActionStatusBridgeNode::load_parameters() {
  // Read as int64 and checked before narrowing. A ROS parameter is an int64, so
  // declaring this as int narrowed first and a value above INT_MAX wrapped back
  // into [0,3] and was accepted in silence: 4294967298 becomes 2.
  const int64_t aborted_severity =
      declare_parameter<int64_t>("aborted_severity", ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR);
  if (aborted_severity < ros2_medkit_msgs::msg::Fault::SEVERITY_INFO ||
      aborted_severity > ros2_medkit_msgs::msg::Fault::SEVERITY_CRITICAL) {
    RCLCPP_WARN(get_logger(), "aborted_severity %" PRId64 " out of range [0,3]; clamping to ERROR", aborted_severity);
    aborted_severity_ = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  } else {
    aborted_severity_ = static_cast<uint8_t>(aborted_severity);
  }

  canceled_is_fault_ = declare_parameter<bool>("canceled_is_fault", false);
  heal_on_succeeded_ = declare_parameter<bool>("heal_on_succeeded", true);
  rescan_period_sec_ = declare_parameter<double>("rescan_period_sec", 2.0);
  if (!timer_can_run_at(rescan_period_sec_)) {
    RCLCPP_WARN(get_logger(), "rescan_period_sec %.3f must be a finite value in (0, %.1e]; using 2.0",
                rescan_period_sec_, kMaxPeriodSec);
    rescan_period_sec_ = 2.0;
  }

  // Fast retry cadence for delivering reports deferred while the FaultManager
  // service was undiscovered. Kept short (default 50 ms) so the FaultManager
  // freeze-frame snapshot is taken as close to the event as the discovery floor
  // allows; the timer is armed only while a delivery is pending.
  retry_period_sec_ = declare_parameter<double>("retry_period_sec", 0.05);
  if (!timer_can_run_at(retry_period_sec_)) {
    RCLCPP_WARN(get_logger(), "retry_period_sec %.3f must be a finite value in (0, %.1e]; using 0.05",
                retry_period_sec_, kMaxPeriodSec);
    retry_period_sec_ = 0.05;
  }

  code_prefix_ = to_upper_snake(declare_parameter<std::string>("code_prefix", "ACTION"), kMaxActionPart);
  if (code_prefix_.empty()) {
    RCLCPP_WARN(get_logger(), "code_prefix empty after normalization; using ACTION");
    code_prefix_ = "ACTION";
  }

  exclude_actions_ = declare_parameter<std::vector<std::string>>("exclude_actions", std::vector<std::string>{});
  include_only_actions_ =
      declare_parameter<std::vector<std::string>>("include_only_actions", std::vector<std::string>{});

  // Same reason as aborted_severity: checked as int64, narrowed afterwards.
  const int64_t dedup_capacity = declare_parameter<int64_t>("dedup_capacity", 4096);
  if (dedup_capacity <= 0 || dedup_capacity > std::numeric_limits<int>::max()) {
    RCLCPP_WARN(get_logger(), "dedup_capacity %" PRId64 " out of range; using 4096", dedup_capacity);
    logged_capacity_ = 4096;
  } else {
    logged_capacity_ = static_cast<size_t>(dedup_capacity);
  }

  // Action terminal states are discrete, authoritative events. The action-level
  // state model only transitions on a net-state change, so it does not flap;
  // retries that issue a fresh goal_id each attempt do not re-raise while the
  // action stays failed. Pre-declare the FaultReporter LocalFilter as disabled
  // so a raise reports immediately and, crucially, PASSED (healing on a later
  // SUCCEEDED) is not throttled by the default occurrence threshold. The
  // reporter ctor's has_parameter guard honours this value. Override via
  // fault_reporter.local_filtering.enabled.
  if (!has_parameter("fault_reporter.local_filtering.enabled")) {
    declare_parameter("fault_reporter.local_filtering.enabled", false);
  }
}

void ActionStatusBridgeNode::rescan_actions() {
  const auto topics = get_topic_names_and_types();
  // Action status QoS is reliable + transient_local + keep_last; match it so we
  // receive the latched terminal status of a goal.
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local();

  // Warn (don't silently drop faults) when a server publishes a non-standard
  // (volatile/best-effort) status QoS that is incompatible with our request.
  rclcpp::SubscriptionOptions sub_options;
  sub_options.event_callbacks.incompatible_qos_callback = [this](rclcpp::QOSRequestedIncompatibleQoSInfo & info) {
    RCLCPP_WARN(get_logger(),
                "Incompatible action status QoS (policy %d); faults may be missed for a non-standard server",
                static_cast<int>(info.last_policy_kind));
  };

  // Track which eligible status topics exist this scan, to prune the rest.
  std::map<std::string, std::string> present;

  for (const auto & [topic, types] : topics) {
    const std::string action_name = action_name_from_status_topic(topic);
    if (action_name.empty()) {
      continue;
    }
    if (std::find(types.begin(), types.end(), kStatusType) == types.end()) {
      continue;
    }
    if (!action_is_eligible(action_name)) {
      continue;
    }
    present.emplace(topic, action_name);
    if (subs_.find(topic) != subs_.end()) {
      continue;  // already subscribed
    }
    auto sub = create_subscription<action_msgs::msg::GoalStatusArray>(
        topic, qos,
        [this, action_name](const action_msgs::msg::GoalStatusArray::ConstSharedPtr & msg) {
          run_unless_shutdown([&]() {
            status_callback(action_name, msg);
          });
        },
        sub_options);
    {
      std::lock_guard<std::mutex> lock(subs_mutex_);
      subs_.emplace(topic, sub);
    }
    RCLCPP_INFO(get_logger(), "Watching action '%s' (topic %s)", action_name.c_str(), topic.c_str());
  }

  prune_vanished(present);

  // Backstop the fast retry timer: re-attempt any deferred delivery and clean up
  // healed-and-vanished actions on the (slow) rescan tick too, so a missed timer
  // arming can never strand a pending report. The fast timer is what keeps the
  // FaultManager freeze-frame contemporaneous; this is just belt-and-suspenders.
  reconcile_pending();
}

void ActionStatusBridgeNode::prune_vanished(const std::map<std::string, std::string> & present_topics) {
  for (auto it = subs_.begin(); it != subs_.end();) {
    const std::string topic = it->first;
    if (present_topics.find(topic) != present_topics.end()) {
      ++it;
      continue;
    }
    const std::string action_name = action_name_from_status_topic(topic);
    // Out of subs_ before shared_sources_ is cleared, so the graph watch cannot record it again.
    {
      std::lock_guard<std::mutex> lock(subs_mutex_);
      it = subs_.erase(it);
    }

    bool was_failed = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      auto sit = last_reported_state_.find(action_name);
      was_failed = sit != last_reported_state_.end() && sit->second == ActionState::kFailed;
    }
    {
      std::lock_guard<std::mutex> lock(reporters_mutex_);
      // If a still-failed action vanishes (e.g. Nav2 lifecycle deactivate), heal
      // its fault before forgetting it - otherwise the fault stays stuck active
      // in the FaultManager and the bridge can no longer clear it. Gate the heal
      // on service readiness: unlike a live heal, a vanished action cannot be
      // retried (its state is dropped here), so if the FaultManager service is
      // not discovered at this instant the heal cannot be delivered. Surface that
      // narrow case with a warning instead of dropping it silently. See the
      // delivery-latency note in the README.
      auto rit = reporters_.find(action_name);
      if (was_failed && heal_on_succeeded_ && rit != reporters_.end()) {
        if (rit->second->is_service_ready()) {
          rit->second->report_passed(fault_code_for(action_name, false));
          if (canceled_is_fault_) {
            rit->second->report_passed(fault_code_for(action_name, true));
          }
          RCLCPP_INFO(get_logger(), "Action '%s' vanished while failed; healed before dropping", action_name.c_str());
        } else {
          RCLCPP_WARN(get_logger(),
                      "Action '%s' vanished while failed but FaultManager service is not ready; its heal could not be "
                      "delivered and the fault may remain active",
                      action_name.c_str());
        }
      }
      reporters_.erase(action_name);
      source_wait_since_.erase(action_name);
      shared_sources_.erase(action_name);
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      last_reported_state_.erase(action_name);
      desired_state_.erase(action_name);
      seen_terminal_.erase(action_name);
    }
    RCLCPP_INFO(get_logger(), "Action '%s' vanished; dropped (topic %s)", action_name.c_str(), topic.c_str());
  }
}

ActionStatusBridgeNode::ActionState ActionStatusBridgeNode::derive_state(const action_msgs::msg::GoalStatusArray & msg,
                                                                         bool canceled_is_fault) {
  using GoalStatus = action_msgs::msg::GoalStatus;

  bool any_terminal = false;
  for (const auto & gs : msg.status_list) {
    const bool failing =
        gs.status == GoalStatus::STATUS_ABORTED || (gs.status == GoalStatus::STATUS_CANCELED && canceled_is_fault);
    if (failing) {
      return ActionState::kFailed;  // any failing goal fails the action (order-independent)
    }
    // SUCCEEDED, or CANCELED when it is not a fault, is a non-failing terminal.
    if (gs.status == GoalStatus::STATUS_SUCCEEDED || gs.status == GoalStatus::STATUS_CANCELED) {
      any_terminal = true;
    }
  }
  return any_terminal ? ActionState::kHealthy : ActionState::kUnknown;
}

namespace {
bool is_terminal(int8_t status) {
  using GoalStatus = action_msgs::msg::GoalStatus;
  return status == GoalStatus::STATUS_SUCCEEDED || status == GoalStatus::STATUS_ABORTED ||
         status == GoalStatus::STATUS_CANCELED;
}
}  // namespace

action_msgs::msg::GoalStatusArray
ActionStatusBridgeNode::new_terminal_goals(const action_msgs::msg::GoalStatusArray & msg,
                                           const std::unordered_set<std::string> & seen_terminal) {
  action_msgs::msg::GoalStatusArray out;
  for (const auto & gs : msg.status_list) {
    if (!is_terminal(gs.status)) {
      continue;
    }
    std::array<uint8_t, 16> uuid{};
    std::copy(gs.goal_info.goal_id.uuid.begin(), gs.goal_info.goal_id.uuid.end(), uuid.begin());
    if (seen_terminal.count(uuid_to_hex(uuid)) == 0) {
      out.status_list.push_back(gs);
    }
  }
  return out;
}

ActionStatusBridgeNode::ActionState
ActionStatusBridgeNode::record_desired(const std::string & action_name, const action_msgs::msg::GoalStatusArray & msg) {
  // Judge only the goals that finished since the last message. A goal already
  // judged stays in the server's array for its result_timeout and must not vote
  // again, or one abort keeps the action failed through every later success.
  // The first message of an action (the latched array) has nothing seen yet, so
  // a goal that aborted before the bridge started is still reported.
  std::lock_guard<std::mutex> lock(state_mutex_);
  auto & seen = seen_terminal_[action_name];
  const action_msgs::msg::GoalStatusArray fresh = new_terminal_goals(msg, seen);
  // Remember exactly the terminal goals of this message. A goal leaves the
  // server's array only once (after its result_timeout) and never comes back,
  // so the set is bounded by what the server keeps and needs no capacity.
  std::unordered_set<std::string> terminal_now;
  for (const auto & gs : msg.status_list) {
    if (is_terminal(gs.status)) {
      std::array<uint8_t, 16> uuid{};
      std::copy(gs.goal_info.goal_id.uuid.begin(), gs.goal_info.goal_id.uuid.end(), uuid.begin());
      terminal_now.insert(uuid_to_hex(uuid));
    }
  }
  seen = std::move(terminal_now);

  const ActionState net = derive_state(fresh, canceled_is_fault_);
  if (net == ActionState::kUnknown) {
    return ActionState::kUnknown;  // no goal finished since the last message
  }

  // Record the latest observed action-level state as the desired state, then
  // reconcile it against what the FaultManager was last told. A SUCCEEDED while
  // healing is disabled leaves the desired state untouched, so a prior failure
  // stays failed (the no-heal contract).
  auto & desired = desired_state_[action_name];
  if (net == ActionState::kFailed) {
    desired.net = ActionState::kFailed;
    desired.canceled = describe_failure_is_cancel(fresh, canceled_is_fault_);
  } else if (heal_on_succeeded_) {  // net == kHealthy
    desired.net = ActionState::kHealthy;
  }
  return net;
}

ActionStatusBridgeNode::ActionState
ActionStatusBridgeNode::apply_message(const std::string & action_name, const action_msgs::msg::GoalStatusArray & msg,
                                      ros2_medkit_fault_reporter::FaultReporter * reporter) {
  if (record_desired(action_name, msg) == ActionState::kUnknown) {
    return ActionState::kUnknown;
  }

  const ActionState delivered = reconcile(action_name, reporter);
  update_retry_timer();  // arm the fast retry if this could not be delivered yet
  return delivered;
}

ActionStatusBridgeNode::ActionState
ActionStatusBridgeNode::reconcile(const std::string & action_name,
                                  ros2_medkit_fault_reporter::FaultReporter * reporter) {
  // state_mutex_ is held across the gate, the report() call and the commit so a
  // second caller (the status callback and the retry timer both reconcile)
  // cannot pass the gate concurrently and double-report under a multi-threaded
  // executor. report()/report_passed() are async (fire-and-forget), so the
  // critical section stays short. Callers must NOT hold state_mutex_.
  std::lock_guard<std::mutex> lock(state_mutex_);

  auto dit = desired_state_.find(action_name);
  if (dit == desired_state_.end() || dit->second.net == ActionState::kUnknown) {
    return ActionState::kUnknown;  // nothing desired yet
  }
  const DesiredState desired = dit->second;
  auto rit = last_reported_state_.find(action_name);
  // Absent reported state is treated as healthy: a first SUCCEEDED must not heal
  // a fault that was never raised.
  const ActionState reported = (rit == last_reported_state_.end()) ? ActionState::kHealthy : rit->second;

  if (desired.net == reported) {
    return ActionState::kUnknown;  // already in sync, nothing to report
  }

  // A real reporter can only deliver once the FaultManager service is
  // discovered; until then keep the transition pending (the fast retry timer
  // re-attempts it) instead of dropping it. A null reporter is the unit-test
  // decision-only seam: delivery is a no-op that still commits the transition.
  const bool deliverable = (reporter == nullptr) || reporter->is_service_ready();
  if (!deliverable) {
    RCLCPP_DEBUG(get_logger(), "FaultManager service not ready; deferring %s for action %s",
                 desired.net == ActionState::kFailed ? "fault" : "heal", action_name.c_str());
    return ActionState::kUnknown;
  }

  if (desired.net == ActionState::kFailed) {
    if (reporter != nullptr) {
      const std::string code = fault_code_for(action_name, desired.canceled);
      reporter->report(code, aborted_severity_,
                       std::string("Action ") + action_name + (desired.canceled ? " canceled" : " aborted"));
      RCLCPP_INFO(get_logger(), "Action %s -> fault %s", action_name.c_str(), code.c_str());
    }
    last_reported_state_[action_name] = ActionState::kFailed;
    return ActionState::kFailed;
  }

  // desired.net == kHealthy, and healing was enabled when it was set.
  if (reporter != nullptr) {
    // Heal both possible codes; only the one previously raised exists.
    reporter->report_passed(fault_code_for(action_name, false));
    if (canceled_is_fault_) {
      reporter->report_passed(fault_code_for(action_name, true));
    }
    RCLCPP_INFO(get_logger(), "Action %s healed", action_name.c_str());
  }
  last_reported_state_[action_name] = ActionState::kHealthy;
  return ActionState::kHealthy;
}

void ActionStatusBridgeNode::reconcile_pending() {
  // Collect actions whose desired state has not been delivered to the
  // FaultManager, then reconcile each outside the lock (reconcile() takes
  // state_mutex_ itself). reporter_for() is only called for actions with a real
  // pending transition, so this never creates reporters speculatively.
  std::vector<std::string> pending;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto & [action_name, desired] : desired_state_) {
      if (desired.net == ActionState::kUnknown) {
        continue;
      }
      auto rit = last_reported_state_.find(action_name);
      const ActionState reported = (rit == last_reported_state_.end()) ? ActionState::kHealthy : rit->second;
      if (desired.net != reported) {
        pending.push_back(action_name);
      }
    }
  }
  for (const auto & action_name : pending) {
    if (source_pending(action_name)) {
      continue;  // the retry timer stays armed and tries again
    }
    reconcile(action_name, reporter_for(action_name));
  }

  update_retry_timer();
}

void ActionStatusBridgeNode::update_retry_timer() {
  if (!retry_timer_) {
    return;
  }
  bool any_pending = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto & [action_name, desired] : desired_state_) {
      if (desired.net == ActionState::kUnknown) {
        continue;
      }
      auto rit = last_reported_state_.find(action_name);
      const ActionState reported = (rit == last_reported_state_.end()) ? ActionState::kHealthy : rit->second;
      if (desired.net != reported) {
        any_pending = true;
        break;
      }
    }
  }
  // Arm only on the no-pending -> pending edge so an already-running timer is not
  // restarted (which would push out its next fire); disarm once drained.
  if (any_pending) {
    if (retry_timer_->is_canceled()) {
      retry_timer_->reset();
    }
  } else {
    retry_timer_->cancel();
  }
}

void ActionStatusBridgeNode::status_callback(const std::string & action_name,
                                             const action_msgs::msg::GoalStatusArray::ConstSharedPtr & msg) {
  using GoalStatus = action_msgs::msg::GoalStatus;

  // Per-goal dedup is LOG-only here; it must not gate the state transition.
  for (const auto & gs : msg->status_list) {
    if (gs.status != GoalStatus::STATUS_ABORTED && gs.status != GoalStatus::STATUS_CANCELED &&
        gs.status != GoalStatus::STATUS_SUCCEEDED) {
      continue;
    }
    std::array<uint8_t, 16> uuid{};
    std::copy(gs.goal_info.goal_id.uuid.begin(), gs.goal_info.goal_id.uuid.end(), uuid.begin());
    const std::string uuid_hex = uuid_to_hex(uuid);
    const std::string key = uuid_hex + ":" + std::to_string(static_cast<int>(gs.status));
    if (mark_logged(key)) {
      RCLCPP_DEBUG(get_logger(), "Action %s goal %s status %d", action_name.c_str(), uuid_hex.substr(0, 8).c_str(),
                   static_cast<int>(gs.status));
    }
  }

  // Single-threaded rclcpp::spin (see main.cpp): status callbacks and the rescan
  // timer run on the same thread, so the raw FaultReporter* returned here stays
  // valid for this call - prune_vanished() only erases reporters_ from that same
  // thread, never concurrently. This invariant must hold if a multi-threaded
  // executor is ever introduced.
  if (source_pending(action_name)) {
    record_desired(action_name, *msg);
    update_retry_timer();
    return;
  }
  apply_message(action_name, *msg, reporter_for(action_name));
}

bool ActionStatusBridgeNode::source_pending(const std::string & action_name) {
  {
    std::lock_guard<std::mutex> lock(reporters_mutex_);
    if (reporters_.find(action_name) != reporters_.end()) {
      return false;
    }
  }
  bool shared = false;
  if (!server_fqn_for_action(action_name, shared).empty()) {
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(reporters_mutex_);
  // Two publishers: no later read can name the sender, so the report goes now, on the action name.
  if (shared) {
    shared_sources_.insert(action_name);
  }
  if (shared_sources_.count(action_name) > 0) {
    return false;
  }
  const auto since = source_wait_since_.emplace(action_name, now).first->second;
  return now - since < kSourceResolveGrace;
}

ros2_medkit_fault_reporter::FaultReporter * ActionStatusBridgeNode::reporter_for(const std::string & action_name) {
  std::lock_guard<std::mutex> lock(reporters_mutex_);
  auto it = reporters_.find(action_name);
  if (it != reporters_.end()) {
    return it->second.get();  // created on the first report; source is fixed thereafter
  }
  // First report for this action: attribute it to the action SERVER's node FQN so
  // the gateway can resolve the fault to its SOVD entity. During DDS discovery the
  // FQN may be unresolved (rcl reports placeholders); fall back to the action name
  // so the fault still fires on time. Reporting the fault on time takes priority
  // over entity attribution when discovery is slow.
  //
  // The source is NOT re-attributed later: reporting_sources is append-only on the
  // manager side and the per-entity /faults scope filter is strict-AND, so a
  // provisional action-name source cannot be swapped for the FQN afterwards.
  // Correct attribution for the slow-discovery case is a separate concern (it
  // needs a way to supersede a provisional source).
  bool shared = false;
  std::string fqn = server_fqn_for_action(action_name, shared);
  if (shared_sources_.erase(action_name) > 0 || shared) {
    fqn.clear();
  }
  const std::string & source_id = fqn.empty() ? action_name : fqn;
  if (fqn.empty()) {
    RCLCPP_WARN(get_logger(),
                "Action %s: the status topic has no single resolved publisher node; faults use the action name "
                "as source",
                action_name.c_str());
  }
  auto reporter = std::make_unique<ros2_medkit_fault_reporter::FaultReporter>(this->shared_from_this(), source_id);
  auto * raw = reporter.get();
  reporters_[action_name] = std::move(reporter);
  source_wait_since_.erase(action_name);
  return raw;
}

bool ActionStatusBridgeNode::has_subscription(const std::string & topic) {
  std::lock_guard<std::mutex> lock(subs_mutex_);
  return subs_.find(topic) != subs_.end();
}

void ActionStatusBridgeNode::watch_graph() {
  const auto graph = get_node_graph_interface();
  // One event for the life of the thread: it stays set until read, so no change is missed.
  // The first call starts rclcpp's graph listener, which needs a valid context.
  rclcpp::Event::SharedPtr event;
  {
    std::lock_guard<std::mutex> lock(graph_event_mutex_);
    if (!context_shutting_down_) {
      run_unless_shutdown([&]() {
        event = graph->get_graph_event();
      });
    }
  }
  if (!event) {
    return;
  }
  bool check = true;
  while (!stop_graph_watch_ && rclcpp::ok()) {
    if (check) {
      run_unless_shutdown([this]() {
        note_shared_publishers();
      });
    }
    try {
      graph->wait_for_graph_change(event, kGraphWatchPeriod);
    } catch (const std::exception &) {
      if (rclcpp::ok()) {
        throw;
      }
    }
    check = event->check_and_clear();
  }
}

void ActionStatusBridgeNode::note_shared_publishers() {
  std::vector<std::string> topics;
  {
    std::lock_guard<std::mutex> lock(subs_mutex_);
    for (const auto & entry : subs_) {
      topics.push_back(entry.first);
    }
  }
  for (const auto & topic : topics) {
    const std::string action_name = action_name_from_status_topic(topic);
    {
      std::lock_guard<std::mutex> lock(reporters_mutex_);
      if (reporters_.find(action_name) != reporters_.end() || shared_sources_.count(action_name) > 0) {
        continue;
      }
    }
    bool shared = false;
    server_fqn_for_action(action_name, shared);
    if (!shared) {
      continue;
    }
    std::lock_guard<std::mutex> lock(reporters_mutex_);
    if (reporters_.find(action_name) == reporters_.end() && has_subscription(topic) &&
        shared_sources_.insert(action_name).second) {
      RCLCPP_INFO(get_logger(),
                  "Action %s: more than one publisher on the status topic; faults use the action name as source",
                  action_name.c_str());
    }
  }
}

std::string ActionStatusBridgeNode::server_fqn_from_endpoint(const std::string & node_name,
                                                             const std::string & node_namespace) {
  // During DDS discovery the participant is known before its node name/namespace
  // propagate; rcl reports these placeholders meanwhile. Treat them (and an
  // empty name) as unresolved so a fault is never attributed to the placeholder.
  constexpr const char * kUnknownName = "_NODE_NAME_UNKNOWN_";
  constexpr const char * kUnknownNamespace = "_NODE_NAMESPACE_UNKNOWN_";
  if (node_name.empty() || node_name == kUnknownName || node_namespace == kUnknownNamespace) {
    return "";
  }
  return (node_namespace.empty() || node_namespace == "/") ? "/" + node_name : node_namespace + "/" + node_name;
}

std::string ActionStatusBridgeNode::server_fqn_for_action(const std::string & action_name, bool & shared) {
  // The action server publishes <action>/_action/status, so its node FQN is the
  // publisher's. A message does not say which publisher sent it (CycloneDDS
  // reports no graph GID for the sender). A departing node can stay listed
  // without its name for a moment, and a joining one can be matched before the
  // graph lists it, so the matched count is read next to the graph.
  const std::string topic = action_name + kStatusSuffix;
  const auto pubs = get_publishers_info_by_topic(topic);
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr sub;
  {
    std::lock_guard<std::mutex> lock(subs_mutex_);
    const auto it = subs_.find(topic);
    if (it != subs_.end()) {
      sub = it->second;
    }
  }
  const size_t matched = sub ? sub->get_publisher_count() : 0;
  std::string server;
  bool one_node = true;
  bool unresolved = false;
  for (const auto & p : pubs) {
    const std::string fqn = server_fqn_from_endpoint(p.node_name(), p.node_namespace());
    if (fqn.empty()) {
      unresolved = true;
    } else if (server.empty()) {
      server = fqn;
    } else if (fqn != server) {
      one_node = false;
    }
  }
  const bool all_listed = pubs.size() >= matched;
  shared = (pubs.size() > 1 || matched > 1) && (!one_node || unresolved || !all_listed);
  return (shared || unresolved || !one_node || !all_listed) ? "" : server;
}

bool ActionStatusBridgeNode::mark_logged(const std::string & goal_status_key) {
  std::lock_guard<std::mutex> lock(logged_mutex_);
  if (logged_.find(goal_status_key) != logged_.end()) {
    return false;
  }
  logged_.insert(goal_status_key);
  logged_order_.push_back(goal_status_key);
  while (logged_order_.size() > logged_capacity_) {
    logged_.erase(logged_order_.front());
    logged_order_.pop_front();
  }
  return true;
}

bool ActionStatusBridgeNode::action_is_eligible(const std::string & action_name) const {
  if (!include_only_actions_.empty() && !contains_substr(include_only_actions_, action_name)) {
    return false;
  }
  if (contains_substr(exclude_actions_, action_name)) {
    return false;
  }
  return true;
}

std::string ActionStatusBridgeNode::action_name_from_status_topic(const std::string & topic) {
  const std::string suffix = kStatusSuffix;
  if (topic.size() <= suffix.size()) {
    return "";
  }
  if (topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) != 0) {
    return "";
  }
  return topic.substr(0, topic.size() - suffix.size());
}

std::string ActionStatusBridgeNode::uuid_to_hex(const std::array<uint8_t, 16> & uuid) {
  std::string out;
  out.reserve(32);
  char buf[3];
  for (uint8_t b : uuid) {
    std::snprintf(buf, sizeof(buf), "%02x", static_cast<unsigned>(b));
    out += buf;
  }
  return out;
}

std::string ActionStatusBridgeNode::to_upper_snake(const std::string & in, size_t max_len) {
  std::string result;
  result.reserve(in.size());
  bool last_sep = true;
  for (char c : in) {
    const auto uc = static_cast<unsigned char>(c);
    if (std::isalnum(uc)) {
      result += static_cast<char>(std::toupper(uc));
      last_sep = false;
    } else if (!last_sep) {
      result += '_';
      last_sep = true;
    }
  }
  strip_trailing_underscore(result);
  if (result.size() > max_len) {
    // Truncate but reserve room for a stable disambiguator so two action names
    // sharing the same `max_len` prefix do not collide.
    constexpr size_t kDisambigLen = 5;  // '_' + 4 hex
    const size_t keep = (max_len > kDisambigLen) ? (max_len - kDisambigLen) : 0;
    const std::string full = result;
    result.resize(keep);
    strip_trailing_underscore(result);
    const uint16_t h = static_cast<uint16_t>(std::hash<std::string>{}(full));
    char buf[6];
    std::snprintf(buf, sizeof(buf), "_%04X", static_cast<unsigned>(h));
    result += buf;
  }
  return result;
}

std::string ActionStatusBridgeNode::fault_code_for(const std::string & action_name, bool canceled) const {
  const char * suffix = canceled ? "_CANCELED" : "_ABORTED";
  // Budget the action part so the status suffix always survives the 64-char clamp.
  const size_t suffix_budget = kMaxStatusSuffix + 1;  // suffix + leading '_' to action part
  const size_t prefix_len = code_prefix_.size() + 1;  // prefix + '_'
  size_t action_budget = kMaxActionPart;
  if (prefix_len + action_budget + suffix_budget > kMaxCodeLen) {
    action_budget = (kMaxCodeLen > prefix_len + suffix_budget) ? (kMaxCodeLen - prefix_len - suffix_budget) : 0;
  }
  const std::string action_part = to_upper_snake(action_name, action_budget);

  std::string code = code_prefix_;
  if (!action_part.empty()) {
    code += '_';
    code += action_part;
  }
  code += suffix;
  if (code.size() > kMaxCodeLen) {
    code.resize(kMaxCodeLen);
    strip_trailing_underscore(code);
  }
  return code;
}

void ActionStatusBridgeTestAccess::add_watched(const std::string & action_name) {
  // nullptr subscription is sufficient: prune keys off the topic name only.
  // Under subs_mutex_ like every other write: the graph watch thread reads subs_.
  {
    std::lock_guard<std::mutex> subs_lock(node_->subs_mutex_);
    node_->subs_.emplace(action_name + kStatusSuffix, nullptr);
  }
  std::lock_guard<std::mutex> lock(node_->state_mutex_);
  node_->last_reported_state_[action_name] = ActionStatusBridgeNode::ActionState::kFailed;
}

void ActionStatusBridgeTestAccess::prune_to(const std::vector<std::string> & present_action_names) {
  std::map<std::string, std::string> present;
  for (const auto & a : present_action_names) {
    present.emplace(a + kStatusSuffix, a);
  }
  node_->prune_vanished(present);
}

bool ActionStatusBridgeTestAccess::is_watched(const std::string & action_name) const {
  // Under subs_mutex_: the executor thread writes subs_ while a test reads it here.
  std::lock_guard<std::mutex> subs_lock(node_->subs_mutex_);
  return node_->subs_.find(action_name + kStatusSuffix) != node_->subs_.end();
}

bool ActionStatusBridgeTestAccess::has_state(const std::string & action_name) const {
  std::lock_guard<std::mutex> lock(node_->state_mutex_);
  return node_->last_reported_state_.find(action_name) != node_->last_reported_state_.end();
}

size_t ActionStatusBridgeTestAccess::seen_terminal_count(const std::string & action_name) const {
  std::lock_guard<std::mutex> lock(node_->state_mutex_);
  auto it = node_->seen_terminal_.find(action_name);
  return it == node_->seen_terminal_.end() ? 0 : it->second.size();
}

bool ActionStatusBridgeTestAccess::reported_failed(const std::string & action_name) const {
  std::lock_guard<std::mutex> lock(node_->state_mutex_);
  auto it = node_->last_reported_state_.find(action_name);
  return it != node_->last_reported_state_.end() && it->second == ActionStatusBridgeNode::ActionState::kFailed;
}

bool ActionStatusBridgeTestAccess::pending_failed(const std::string & action_name) const {
  std::lock_guard<std::mutex> lock(node_->state_mutex_);
  auto dit = node_->desired_state_.find(action_name);
  if (dit == node_->desired_state_.end() || dit->second.net != ActionStatusBridgeNode::ActionState::kFailed) {
    return false;
  }
  auto rit = node_->last_reported_state_.find(action_name);
  const auto reported =
      (rit == node_->last_reported_state_.end()) ? ActionStatusBridgeNode::ActionState::kHealthy : rit->second;
  return reported != ActionStatusBridgeNode::ActionState::kFailed;
}

ros2_medkit_fault_reporter::FaultReporter *
ActionStatusBridgeTestAccess::reporter_for(const std::string & action_name) {
  return node_->reporter_for(action_name);
}

void ActionStatusBridgeTestAccess::run_reconcile_pending() {
  node_->reconcile_pending();
}

ActionStatusBridgeNode::ActionState
ActionStatusBridgeTestAccess::reconcile_deliverable(const std::string & action_name) {
  return node_->reconcile(action_name, nullptr);
}

const void * ActionStatusBridgeTestAccess::reporter_identity(const std::string & action_name) {
  return node_->reporter_for(action_name);
}

double ActionStatusBridgeTestAccess::rescan_period_sec() const {
  return node_->rescan_period_sec_;
}

double ActionStatusBridgeTestAccess::retry_period_sec() const {
  return node_->retry_period_sec_;
}

}  // namespace ros2_medkit_action_status_bridge
