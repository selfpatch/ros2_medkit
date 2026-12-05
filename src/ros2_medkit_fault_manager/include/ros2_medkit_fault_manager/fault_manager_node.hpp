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

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_manager/capture_thread_pool.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/retention_policy.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_retention.hpp"
#include "ros2_medkit_fault_manager/correlation/correlation_engine.hpp"
#include "ros2_medkit_fault_manager/fault_audit_log.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/retention_worker.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_capture_hooks.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_event_sink.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_log_sink.hpp"
#include "ros2_medkit_fault_manager/ros2/system_wall_clock.hpp"
#include "ros2_medkit_fault_manager/rosbag_capture.hpp"
#include "ros2_medkit_fault_manager/snapshot_capture.hpp"
#include "ros2_medkit_fault_manager/threshold_resolver.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"
#include "ros2_medkit_msgs/srv/clear_fault.hpp"
#include "ros2_medkit_msgs/srv/delete_rosbag.hpp"
#include "ros2_medkit_msgs/srv/get_fault.hpp"
#include "ros2_medkit_msgs/srv/get_rosbag.hpp"
#include "ros2_medkit_msgs/srv/get_snapshots.hpp"
#include "ros2_medkit_msgs/srv/list_faults.hpp"
#include "ros2_medkit_msgs/srv/list_faults_for_entity.hpp"
#include "ros2_medkit_msgs/srv/list_rosbags.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"

namespace ros2_medkit_fault_manager {

/// Central fault manager node
///
/// Provides service interfaces for fault reporting, querying, and clearing.
/// Supports configurable storage backends (memory or SQLite) via ROS parameters.
///
/// Parameters:
/// - storage_type (string): "memory" or "sqlite" (default: "sqlite")
/// - database_path (string): Path to SQLite database file (default: "/var/lib/ros2_medkit/faults.db")
///   Use ":memory:" for in-memory SQLite database (useful for testing)
class FaultManagerNode : public rclcpp::Node {
 public:
  explicit FaultManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~FaultManagerNode() override;
  FaultManagerNode(const FaultManagerNode &) = delete;
  FaultManagerNode & operator=(const FaultManagerNode &) = delete;
  FaultManagerNode(FaultManagerNode &&) = delete;
  FaultManagerNode & operator=(FaultManagerNode &&) = delete;

  /// Get read-only access to fault storage (for testing)
  const FaultStorage & get_storage() const {
    return *storage_;
  }

  /// Get mutable access to fault storage (for testing only).
  FaultStorage & get_storage_for_test() {
    return *storage_;
  }

  /// Get the tamper-evident audit log (nullptr when disabled), for testing only.
  const FaultAuditLog * get_audit_log_for_test() const {
    return core_->audit_log();
  }

  /// Health signal: number of audit transitions that failed to append (and were
  /// therefore lost from the chain). 0 when the audit is healthy or disabled.
  /// IN-PROCESS ONLY: this is a C++ getter, not exposed over any service/REST/
  /// health surface yet, so an operator cannot read it at runtime in this
  /// revision (a runtime read/verify/health surface is future work).
  uint64_t audit_dropped_writes() const {
    return core_->audit_dropped_writes();
  }

  /// Health signal: false once any audit append has failed. A compliance-strict
  /// deployment should treat a false here (or a non-zero audit_dropped_writes())
  /// as the audit chain being incomplete. IN-PROCESS ONLY (see above): not yet
  /// observable at runtime by an operator.
  bool audit_healthy() const {
    return core_->audit_healthy();
  }

  /// Test-only: drive one audit append through the same failure-handling path the
  /// service handlers use. Throws when audit_log.fail_closed is set and the append
  /// fails; otherwise observe audit_dropped_writes()/audit_healthy().
  void audit_transition_for_test(const char * transition, const fd::FaultRecord & fault) {
    audit_transition(transition, fault, "test", 0);
  }

  /// Get the storage type being used
  const std::string & get_storage_type() const {
    return storage_type_;
  }

  int capture_pool_size_for_test() const {
    return capture_pool_size_;
  }
  int capture_queue_depth_for_test() const {
    return capture_queue_depth_;
  }
  QueueFullPolicy capture_queue_full_policy_for_test() const {
    return capture_queue_full_policy_;
  }

  /// Check if entity matches any reporting source
  /// @param reporting_sources List of reporting sources from fault
  /// @param entity_id Entity ID to match (exact match or as suffix of FQN)
  /// @return true if entity_id matches any source
  static bool matches_entity(const std::vector<std::string> & reporting_sources, const std::string & entity_id) {
    return core::FaultManagerCore::matches_entity(reporting_sources, entity_id);
  }

 private:
  /// Handle ReportFault service request
  void handle_report_fault(const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> & request,
                           const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & response);

  /// Handle ListFaults service request
  void handle_list_faults(const std::shared_ptr<ros2_medkit_msgs::srv::ListFaults::Request> & request,
                          const std::shared_ptr<ros2_medkit_msgs::srv::ListFaults::Response> & response);

  /// Handle GetFault service request (single fault with environment_data)
  void handle_get_fault(const std::shared_ptr<ros2_medkit_msgs::srv::GetFault::Request> & request,
                        const std::shared_ptr<ros2_medkit_msgs::srv::GetFault::Response> & response);

  /// Handle ClearFault service request
  void handle_clear_fault(const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & request,
                          const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & response);

  /// Handle GetSnapshots service request
  void handle_get_snapshots(const std::shared_ptr<ros2_medkit_msgs::srv::GetSnapshots::Request> & request,
                            const std::shared_ptr<ros2_medkit_msgs::srv::GetSnapshots::Response> & response);

  /// Handle GetRosbag service request
  void handle_get_rosbag(const std::shared_ptr<ros2_medkit_msgs::srv::GetRosbag::Request> & request,
                         const std::shared_ptr<ros2_medkit_msgs::srv::GetRosbag::Response> & response);

  /// Handle ListRosbags batch service request
  void handle_list_rosbags(const std::shared_ptr<ros2_medkit_msgs::srv::ListRosbags::Request> & request,
                           const std::shared_ptr<ros2_medkit_msgs::srv::ListRosbags::Response> & response);

  /// Handle DeleteRosbag: delete one recording once every linked fault is CLEARED or HEALED.
  ///
  /// Three steps: RosbagRetention::decide_delete() under the retention mutex, the audit events under the core
  /// mutex, then RosbagRetention::delete_recording() under the retention mutex and the directory posted to the
  /// retention worker. The audit cannot run inside a hold of the retention mutex: the lock order is core mutex,
  /// retention mutex, storage. Precondition: every status change runs on this node's only executor, the
  /// executor that runs this callback, so no linked fault changes status between the decision and the removal.
  /// The retention worker may remove rows meanwhile; delete_recording() removes only the rows still stored.
  void handle_delete_rosbag(const std::shared_ptr<ros2_medkit_msgs::srv::DeleteRosbag::Request> & request,
                            const std::shared_ptr<ros2_medkit_msgs::srv::DeleteRosbag::Response> & response);

  /// Handle ListFaultsForEntity service request
  void
  handle_list_faults_for_entity(const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Request> & request,
                                const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Response> & response);

  /// Declare every startup parameter and read it into a config, unvalidated.
  core::FaultManagerConfig declare_config();

  /// Declare every \`snapshots.rosbag.retention.*\` override as a dynamically typed parameter holding its own value,
  /// and min_free_disk_mb and sweep_interval_sec with their defaults when not given. Returns the given values keyed
  /// relative to that prefix.
  core::FlatParams declare_retention_params();

  /// The on-set callback of every parameter. Names outside the retention prefix pass; a set that mixes them with
  /// retention names is refused. A set of retention names is validated as the whole candidate configuration and
  /// refused when it adds an error; an accepted valid candidate is published at once and a job applies it to the
  /// stored recordings. No storage or file system call.
  rcl_interfaces::msg::SetParametersResult on_retention_params_set(const std::vector<rclcpp::Parameter> & parameters);

  /// The worker job of an accepted change: lowered caps, status actions that became delete and, when a max age, the
  /// floor or the interval changed, the periodic job and one sweep and floor pass. Compares @p next with the state
  /// last applied in full; a failure logs one summary WARN and keeps that state, so the same change set again
  /// retries.
  void apply_retention_change(const std::shared_ptr<const core::RetentionPolicyState> & next);

  /// One sweep pass and one floor pass on the policy snapshot. Returns the names of the passes that failed.
  std::vector<std::string> run_retention_passes();

  /// Validate the retention parameters and keep the policy, or degrade. Throws on a shifted key.
  void configure_retention(const core::FlatParams & params);

  /// Warn once about every parameter override that no declaration consumed.
  void warn_on_unused_overrides();

  /// Stop the process when a parameters file or an override holds a key the rcl loader reads wrongly.
  void reject_moved_keys();

  /// The \`snapshots.rosbag.retention.*\` overrides, keyed relative to that prefix. Declares nothing.
  core::FlatParams read_retention_overrides();

  /// Report an own fault (severity CRITICAL, source this node) through the core. True when the core accepted it.
  bool report_own_fault(const char * fault_code, const std::string & description);

  /// Report the own fault unless it is CONFIRMED. True when nothing is left to do.
  bool ensure_own_fault(const char * fault_code, const std::string & description);

  /// Clear the own fault if it is stored. True when nothing is left to do.
  bool clear_own_fault(const char * fault_code);

  /// Run the pending report or clear of the storage fault. True when nothing is left to do.
  bool storage_fault_step();

  /// One pass of the own-fault work. True while something stays pending.
  bool retention_pass();

  /// Once at startup, also with rosbag capture off: removes the rows of recordings whose directory is gone, or, when
  /// rows exist and no recorded directory does, marks the storage unavailable and reports ROSBAG_STORAGE_UNAVAILABLE.
  void check_rosbag_storage_at_startup();

  /// GetRosbag or ListRosbags found the directory of @p recording_id. A recording the startup check found missing
  /// makes an unavailable storage available again; any other does nothing.
  void recorded_directory_found(const std::string & recording_id);

  /// A fault moved to CONFIRMED: the own fault is reported again. Runs under the core mutex: it only records the
  /// request and arms the timer.
  void on_confirmed(const std::string & fault_code);

  /// The core could not read the result of a report: the timer reads the status of this fault before it reports.
  void on_confirm_candidate(const std::string & fault_code);

  void arm_retention_timer();

  /// One pass of the age sweep, on the retention worker: the rows go under the retention mutex,
  /// the directories after it is released. Logs `retention sweep: now=<ns> removed=<links>`, with
  /// the time the pass decided with. False when the storage failed.
  bool sweep_expired_recordings();

  /// Create snapshot configuration from the validated config
  SnapshotConfig create_snapshot_config();

  /// Load snapshot configuration from YAML file
  /// @param config_file Path to the YAML configuration file
  /// @param config SnapshotConfig to populate with loaded values
  void load_snapshot_config_from_yaml(const std::string & config_file, SnapshotConfig & config);

  /// Publish a fault event to the events topic
  /// @param event_type One of FaultEvent::EVENT_CONFIRMED, EVENT_CLEARED, EVENT_UPDATED
  /// @param fault The fault data associated with this event
  void publish_fault_event(const std::string & event_type, const fd::FaultRecord & fault);

  /// Queue the snapshot and rosbag capture of a confirmed fault on the capture pool. The core calls it
  /// through the capture hooks after its cooldown check.
  core::CaptureResult enqueue_capture(const std::string & fault_code);

  /// Append a fault state-transition to the audit log through the core.
  /// @param transition One of the kTransition* constants.
  /// @param fault The fault state at the time of the transition.
  /// @param source_id The reporting source that drove the transition.
  /// @param occurred_at_ns Wall-clock timestamp of the transition.
  void audit_transition(const char * transition, const fd::FaultRecord & fault, const std::string & source_id,
                        int64_t occurred_at_ns);

  core::FaultManagerConfig config_;  ///< Validated startup configuration

  /// Parsed retention rules. Null when none are configured, when rosbag is off or when degraded. Executor only; the
  /// worker reads the snapshot RosbagRetention publishes.
  std::shared_ptr<const core::RetentionPolicy> retention_policy_;
  bool retention_degraded_{false};  ///< The retention parameters are invalid: the rules are not used.
  std::string retention_fault_description_;
  /// The report (degraded) or clear (valid or no rules) of the own fault is not done yet: set at startup and by a
  /// change that ends degrade.
  bool retention_startup_pending_{true};
  /// Retention keys, relative to the prefix, given at startup or changed since. Only these reach the parser.
  std::set<std::string> retention_given_;
  /// The policy state the worker applied last in full: caps, status actions and passes. Read and written on the
  /// worker.
  std::shared_ptr<const core::RetentionPolicyState> applied_retention_;
  /// The interval of the periodic job set on the worker, unset when it is off. Written before the change callback
  /// is registered, then only on the worker.
  std::optional<int64_t> periodic_interval_sec_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr retention_params_handle_;
  /// Codes recorded under the core mutex by on_confirm_candidate; the timer reads their status and re-reports.
  std::set<std::string> retention_candidates_;
  /// A confirmation happened (or a candidate read as CONFIRMED) and the own fault is not reported yet.
  bool retention_reraise_{false};
  /// Armed while an own-fault action is pending, cancelled otherwise.
  rclcpp::TimerBase::SharedPtr retention_timer_;
  /// The recordings stored when the startup check found no directory. While not empty the storage is unavailable:
  /// GetRosbag and ListRosbags keep the rows of missing directories until they find a directory of one of these.
  std::set<std::string> unavailable_recordings_;
  enum class StorageFaultAction { kNone, kReport, kClear };
  /// The report or clear of ROSBAG_STORAGE_UNAVAILABLE the core has not accepted yet.
  StorageFaultAction storage_fault_action_{StorageFaultAction::kNone};
  std::string storage_fault_description_;
  std::string storage_type_;
  int32_t confirmation_threshold_{-1};
  bool healing_enabled_{false};
  int32_t healing_threshold_{3};
  double auto_confirm_after_sec_{0.0};
  double snapshot_recapture_cooldown_sec_{60.0};
  int capture_pool_size_{2};
  int capture_queue_depth_{16};
  QueueFullPolicy capture_queue_full_policy_{QueueFullPolicy::kRejectNewest};
  ros2::RosLogSink log_sink_;  ///< Outlives the core and the storage it is passed to
  ros2::SystemWallClock wall_clock_;
  FaultStorage * storage_{nullptr};  ///< Owned by core_

  rclcpp::Service<ros2_medkit_msgs::srv::ReportFault>::SharedPtr report_fault_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::ListFaults>::SharedPtr list_faults_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::GetFault>::SharedPtr get_fault_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::ClearFault>::SharedPtr clear_fault_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::GetSnapshots>::SharedPtr get_snapshots_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::GetRosbag>::SharedPtr get_rosbag_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::ListRosbags>::SharedPtr list_rosbags_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::DeleteRosbag>::SharedPtr delete_rosbag_srv_;
  rclcpp::Service<ros2_medkit_msgs::srv::ListFaultsForEntity>::SharedPtr list_faults_for_entity_srv_;
  rclcpp::TimerBase::SharedPtr auto_confirm_timer_;

  /// Timer for periodic cleanup of expired correlation data
  rclcpp::TimerBase::SharedPtr correlation_cleanup_timer_;

  /// Publisher for fault events (SSE streaming via gateway)
  rclcpp::Publisher<ros2_medkit_msgs::msg::FaultEvent>::SharedPtr event_publisher_;

  /// Snapshot capture for capturing topic data on fault confirmation.
  /// shared_ptr to allow safe capture-by-value in the pool's capture jobs.
  std::shared_ptr<SnapshotCapture> snapshot_capture_;

  /// Removes the directories a clear or a stale-row cleanup frees, off the executor. Drained at shutdown
  /// after rosbag_capture_->stop().
  std::shared_ptr<RetentionWorker> retention_worker_;

  /// Rosbag retention decisions. Built also with rosbag capture off: the stale-row cleanup of
  /// GetRosbag and ListRosbags runs then too.
  std::shared_ptr<core::RosbagRetention> rosbag_retention_;

  /// Rosbag capture for time-window recording (nullptr if disabled).
  /// shared_ptr to allow safe capture-by-value in the pool's capture jobs.
  std::shared_ptr<RosbagCapture> rosbag_capture_;

  /// Bounded pool that runs capture jobs off the service thread (issue #441).
  /// Declared after snapshot_capture_/rosbag_capture_ so it is destroyed first.
  std::unique_ptr<CaptureThreadPool> capture_pool_;

  std::unique_ptr<ros2::RosEventSink> event_sink_;
  std::unique_ptr<ros2::RosCaptureHooks> capture_hooks_;

  /// Report, clear and query sequences. Declared after the sink and the hooks it calls.
  std::unique_ptr<core::FaultManagerCore> core_;
};

}  // namespace ros2_medkit_fault_manager
