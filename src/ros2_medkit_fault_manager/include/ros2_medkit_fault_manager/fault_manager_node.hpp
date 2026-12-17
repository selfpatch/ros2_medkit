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
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_manager/capture_thread_pool.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/report_writer.hpp"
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
    audit_transition(transition, fault, FaultId{fault.fault_code, kSharedOwner}, "test", 0);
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
  /// ReportFault: an invalid report answers accepted=false at once, and so does accepted=true a PASSED
  /// that changes nothing. Any other report goes to the writer and answers after its commit. Past
  /// report_fault_queue_depth waiting reports, or during the shutdown, it gets no answer. The client
  /// is the request's writer GUID.
  void on_report_fault(const std::shared_ptr<rmw_request_id_t> & header,
                       const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> & request);

  /// True when the writer has no job of the record @p report goes into, the core queues no write of unknown
  /// commit outcome, and the store holds that record as unknown or CLEARED: a PASSED then writes nothing. False
  /// when the read fails.
  bool passed_changes_nothing(const fd::FaultReport & report);

  /// Start announce_timer_ when writes of unknown commit outcome wait in the core and it is not running.
  void arm_announce_timer();

  /// Handle ListFaults service request
  void handle_list_faults(const std::shared_ptr<ros2_medkit_msgs::srv::ListFaults::Request> & request,
                          const std::shared_ptr<ros2_medkit_msgs::srv::ListFaults::Response> & response);

  /// Handle GetFault service request (single fault with environment_data)
  void handle_get_fault(const std::shared_ptr<ros2_medkit_msgs::srv::GetFault::Request> & request,
                        const std::shared_ptr<ros2_medkit_msgs::srv::GetFault::Response> & response);

  /// ClearFault: runs on the writer behind the reports received before it.
  void on_clear_fault(const std::shared_ptr<rmw_request_id_t> & header,
                      const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & request);

  /// Sends the answers the writer has ready. Executor thread only.
  void send_answers();

  /// Before rcl shuts down: stops the writer and waits until the executor has sent its answers, also
  /// those of the resends that merge meanwhile.
  void on_pre_shutdown();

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
  /// last applied in full. A failure logs one summary WARN; it and a job that ran while recordings were protected
  /// leave no state applied, so the next job applies every cap and status action.
  void apply_retention_change(const std::shared_ptr<const core::RetentionPolicyState> & next);

  /// Post a worker job that applies the configured rules after the protection of the recordings ended, when the
  /// last job did not apply them in full.
  void post_retention_reapply();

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

  /// A call of an own-fault core hook, handed from the writer thread to the executor.
  struct HookEntry {
    enum class Kind { kConfirmed, kConfirmCandidate, kClearCommitted };
    Kind kind;
    /// The record the hook named. A confirmation and a clear are handled by its code only.
    FaultId id;
    /// Commit time of a confirmation or a clear.
    std::chrono::steady_clock::time_point at;
    bool covers_retention_fault{false};
    bool covers_storage_fault{false};
  };

  /// Append @p entry to the inbox and wake the executor. Core hooks only: runs under the core mutex, takes the
  /// inbox mutex after it.
  void post_to_inbox(HookEntry entry);

  /// Run the inbox entries in the order the core posted them, with the handlers of the own faults. Executor only.
  void drain_inbox();

  /// The writes of one own fault code in the writer. Executor only.
  struct OwnFaultWrites {
    /// The writer holds a report or clear of the code. One at a time, so no own report merges into another.
    bool in_flight{false};
  };

  /// Queue a report of an own fault (severity CRITICAL, source this node) in the writer and set
  /// @p writes in flight. @p done runs on the executor with whether the report was accepted. A full
  /// queue or a stopping writer never answers: @p writes is then not in flight and @p done is not called.
  void submit_own_report(const char * fault_code, const std::string & description, OwnFaultWrites & writes,
                         const std::function<void(bool)> & done);

  /// Read the own fault and queue its clear in the writer when it is stored and not CLEARED. @p done
  /// runs on the executor with whether nothing is left to do: at once for a fault not stored or CLEARED,
  /// else with the clear's answer. A failed read calls nothing.
  void submit_own_clear(const char * fault_code, OwnFaultWrites & writes, const std::function<void(bool)> & done);

  /// Queue the startup report (degraded) or clear of ROSBAG_RETENTION_CONFIG_INVALID unless one is in flight.
  void retention_startup_step();

  /// Queue a report of ROSBAG_RETENTION_CONFIG_INVALID unless one is in flight or it is CONFIRMED.
  void retention_reraise_step();

  /// Queue the pending report or clear of the storage fault unless one is in flight. True when nothing is
  /// left to do.
  bool storage_fault_step();

  /// One pass of the own-fault work. True while something stays pending.
  bool retention_pass();

  /// Once at startup, also with rosbag capture off: reads the storage path and runs the storage check. When the
  /// storage cannot be read, every recording is protected and the check stays pending.
  void check_rosbag_storage_at_startup();

  /// The storage check: removes the rows of recordings whose directory is gone, or, when storage_path is set, rows
  /// exist and the store marker does not hold the saved store id (with no id saved: no recorded directory exists),
  /// marks the storage unavailable and reports ROSBAG_STORAGE_UNAVAILABLE. An available storage path without a
  /// matching marker gets one. False when the storage could not be read; @p first logs that at WARN, else at DEBUG.
  bool run_rosbag_storage_check(bool first);

  /// Run a pending storage check. On the executor thread: the own-fault pass, GetRosbag and ListRosbags.
  void retry_rosbag_storage_check();

  /// The storage check ran: the store hook stops recording the recordings it stores.
  void storage_check_finished();

  /// Write a store marker into storage_path and save its id: the saved id, or a new one when none is saved. Runs on
  /// the executor thread, or once on a capture thread for the marker the first stored recording writes. False when
  /// the marker or the id was not written.
  bool write_store_marker(const std::optional<std::string> & store_id);

  /// GetRosbag or ListRosbags runs while the storage is unavailable and an id is saved: a marker holding it makes the
  /// storage available again.
  void recheck_store_marker();

  /// GetRosbag or ListRosbags found the directory of @p recording_id. For a store from before the marker, a recording
  /// the startup check did not find writes the marker of the id that start saved, or of a new one, and then makes an
  /// unavailable storage available again; any other does nothing. A marker not written is retried by the retention
  /// timer.
  void recorded_directory_found(const std::string & recording_id);

  /// End the unavailable state: remove the rows of every missing directory, release the protected recordings and
  /// clear ROSBAG_STORAGE_UNAVAILABLE. A removal or a clear that fails stays pending on the retention timer.
  void storage_found_again(const std::string & reason);

  /// While release_pending_: look up the directory of every stored recording, then remove the rows of the missing
  /// ones and release the protected recordings in one retention call. Returns the number of recordings removed, or
  /// nullopt when the rows could not be read or removed: the protection then stays, and so does release_pending_.
  std::optional<size_t> forget_missing_and_release();

  /// Remove the rows of each of @p recording_ids as stale rows. A removal that fails logs one WARN.
  void forget_recordings(const std::vector<std::string> & recording_ids);

  /// A fault moved to CONFIRMED: the own fault is reported again, unless the confirmation was committed before its
  /// last clear. Runs under the core mutex: it only records the request and arms the timer.
  void on_confirmed(const std::string & fault_code, std::chrono::steady_clock::time_point committed_at);

  /// The core could not read the result of a report: the timer reads the status of this fault before it reports.
  void on_confirm_candidate(const FaultId & id);

  /// Whether a clear of @p code that auto-cleared @p auto_cleared clears the own fault @p own_code.
  static bool clear_covers(const char * own_code, const std::string & code,
                           const std::vector<std::string> & auto_cleared);

  /// The own fault was cleared at @p cleared_at: confirmations committed before it do not raise it again.
  void retention_config_fault_cleared(std::chrono::steady_clock::time_point cleared_at);

  /// ROSBAG_STORAGE_UNAVAILABLE was cleared, directly or announced late: a report of it not yet in the writer is
  /// dropped. One in the writer came after the clear and is written after it.
  void storage_fault_cleared();

  void arm_retention_timer();

  /// The writer answered an own write. A finished write makes send_answers run the pass after its answers while the
  /// timer is armed, so the timer stops when nothing is pending; otherwise the timer is armed while an own-fault
  /// action is pending.
  void own_write_answered(bool finished);

  /// retention_pass() with a storage error logged and counted as pending.
  bool run_retention_pass();

  /// One pass; cancels the retention timer when nothing is pending.
  void retention_tick();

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

  /// Queue the snapshot and rosbag capture of a confirmed record with its severity on the capture pool. The core
  /// calls it through the capture hooks after its cooldown check.
  core::CaptureResult enqueue_capture(const FaultId & id, uint8_t severity);

  /// Append a fault state-transition to the audit log through the core.
  /// @param transition One of the kTransition* constants.
  /// @param fault The fault state at the time of the transition.
  /// @param id The record that moved.
  /// @param source_id The report's source, or the kAuditSource* mechanism for an automatic transition.
  /// @param occurred_at_ns Wall-clock timestamp of the transition.
  void audit_transition(const char * transition, const fd::FaultRecord & fault, const FaultId & id,
                        const std::string & source_id, int64_t occurred_at_ns);

  core::FaultManagerConfig config_;  ///< Validated startup configuration

  /// Parsed retention rules. Null when none are configured, when rosbag is off or when degraded. Executor only; the
  /// worker reads the snapshot RosbagRetention publishes.
  std::shared_ptr<const core::RetentionPolicy> retention_policy_;
  /// The retention parameters are invalid: the rules are not used. This and the own-fault members below are
  /// executor only; the core hooks reach them through the inbox.
  bool retention_degraded_{false};
  std::string retention_fault_description_;
  /// The report (degraded) or clear (valid or no rules) of the own fault is not done yet: set at startup and by a
  /// change that ends degrade.
  bool retention_startup_pending_{true};
  /// Bumped by each request of the startup action: an answer to an older one leaves it pending.
  uint64_t retention_startup_request_{0};
  OwnFaultWrites retention_writes_;
  /// Retention keys, relative to the prefix, given at startup or changed since. Only these reach the parser.
  std::set<std::string> retention_given_;
  /// The policy state the worker applied last in full: caps, status actions and passes. Null after a job that
  /// failed or ran while recordings were protected: the next job applies every cap and status action. Read and
  /// written on the worker.
  std::shared_ptr<const core::RetentionPolicyState> applied_retention_;
  /// The interval of the periodic job set on the worker, unset when it is off. Written before the change callback
  /// is registered, then only on the worker.
  std::optional<int64_t> periodic_interval_sec_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr retention_params_handle_;
  /// Records noted by on_confirm_candidate; the timer reads their status and re-reports.
  std::set<FaultId> retention_candidates_;
  /// A confirmation happened (or a candidate read as CONFIRMED) and the own fault is not reported yet.
  bool retention_reraise_{false};
  /// Bumped by each request of the re-raise: an answer to an older one leaves it pending.
  uint64_t retention_reraise_request_{0};
  /// Steady-clock time of the last successful clear of the own fault, directly or with its root cause, also when
  /// that clear is announced late.
  std::chrono::steady_clock::time_point retention_cleared_at_{};
  /// Armed while an own-fault action is pending, cancelled otherwise.
  rclcpp::TimerBase::SharedPtr retention_timer_;
  /// Leaf lock of inbox_: taken after the core mutex; nothing is called while it is held.
  std::mutex inbox_mutex_;
  /// Own-fault hook calls in commit order, not yet run on the executor.
  std::vector<HookEntry> inbox_;
  /// Set by the startup check. While true, GetRosbag and ListRosbags keep the rows of missing directories.
  bool storage_unavailable_{false};
  /// Guards stored_before_check_ and storage_check_ran_; the store hook takes it on a capture thread.
  std::mutex stored_before_check_mutex_;
  /// The recordings this process stored before the storage check ran: the check leaves their rows out.
  std::set<std::string> stored_before_check_;
  bool storage_check_ran_{false};
  /// The storage check could not read the storage yet. While true, every recording is protected, GetRosbag and
  /// ListRosbags keep the rows of missing directories, and the own-fault pass retries the check.
  bool storage_check_pending_{false};
  /// The saved store id while the storage is unavailable; nullopt for a store from before the marker whose id could
  /// not be saved.
  std::optional<std::string> unavailable_store_id_;
  /// unavailable_store_id_ was saved by this start for a store from before the marker: a recorded directory found
  /// ends the state too.
  bool unavailable_store_id_new_{false};
  /// The recordings the startup check of an unavailable storage did not find; the retention protects them.
  std::set<std::string> unavailable_recordings_;
  /// The storage was found again, and the rows of its missing directories are not removed yet: the protection stays.
  /// Each lookup and each pass of the retention timer try again.
  bool release_pending_{false};
  /// The marker recorded_directory_found() could not write, with its id; the retention timer retries it.
  bool marker_retry_{false};
  std::optional<std::string> marker_retry_id_;
  /// snapshots.rosbag.storage_path, also with rosbag capture off. Empty: the system temp directory.
  std::string rosbag_storage_path_;
  /// The storage check found the storage available, without its marker and without a recorded directory: the first
  /// recording stored writes the marker. pending_store_id_ is set before this flag.
  std::atomic<bool> store_marker_pending_{false};
  /// The id that marker takes; nullopt for a new one. Written once on the executor thread before the flag is set,
  /// read on a capture thread after it.
  std::optional<std::string> pending_store_id_;
  enum class StorageFaultAction { kNone, kReport, kClear };
  /// The report or clear of ROSBAG_STORAGE_UNAVAILABLE not answered as done yet.
  StorageFaultAction storage_fault_action_{StorageFaultAction::kNone};
  /// Bumped by each new storage fault action: an answer to an older one leaves the action pending.
  uint64_t storage_fault_request_{0};
  OwnFaultWrites storage_fault_writes_;
  /// Set by own_write_answered; send_answers runs one pass after its answers. Executor-only.
  bool retention_pass_after_answers_{false};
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

  /// Queues a writer tick once a second while writes of unknown commit outcome wait in the core: the tick
  /// decides them on the writer thread.
  rclcpp::TimerBase::SharedPtr announce_timer_;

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
  /// Queued jobs of records that joined a shared snapshot capture. Such a job only records the bag:
  /// the shared capture writes the record's snapshots, so its job must not sample again.
  struct BagOnlyJobs {
    std::mutex mutex;
    std::multiset<FaultId> ids;
    void add(const FaultId & id) {
      std::lock_guard<std::mutex> lock(mutex);
      ids.insert(id);
    }
    /// Removes one entry of @p id. True when there was one.
    bool take(const FaultId & id) {
      std::lock_guard<std::mutex> lock(mutex);
      const auto it = ids.find(id);
      if (it == ids.end()) {
        return false;
      }
      ids.erase(it);
      return true;
    }
  };
  std::shared_ptr<BagOnlyJobs> bag_only_jobs_ = std::make_shared<BagOnlyJobs>();

  std::unique_ptr<ros2::RosEventSink> event_sink_;
  std::unique_ptr<ros2::RosCaptureHooks> capture_hooks_;

  /// Report, clear and query sequences. Declared after the sink and the hooks it calls.
  std::unique_ptr<core::FaultManagerCore> core_;

  /// Sends the writer's answers on the executor thread; the writer resets it to wake it.
  rclcpp::TimerBase::SharedPtr answer_timer_;

  /// Runs every fault-state write. Declared after the core it calls and the timer that sends its answers.
  std::unique_ptr<core::ReportWriter> writer_;

  rclcpp::PreShutdownCallbackHandle pre_shutdown_;
};

}  // namespace ros2_medkit_fault_manager
