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
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_manager/capture_thread_pool.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/report_writer.hpp"
#include "ros2_medkit_fault_manager/correlation/correlation_engine.hpp"
#include "ros2_medkit_fault_manager/fault_audit_log.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_capture_hooks.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_event_sink.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_log_sink.hpp"
#include "ros2_medkit_fault_manager/ros2/system_wall_clock.hpp"
#include "ros2_medkit_fault_manager/rosbag_capture.hpp"
#include "ros2_medkit_fault_manager/snapshot_capture.hpp"
#include "ros2_medkit_fault_manager/threshold_resolver.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"
#include "ros2_medkit_msgs/srv/clear_fault.hpp"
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
  /// ReportFault: an invalid report answers accepted=false at once, and so does accepted=true a PASSED
  /// that changes nothing. Any other report goes to the writer and answers after its commit. Past
  /// report_fault_queue_depth waiting reports, or during the shutdown, it gets no answer. The client
  /// is the request's writer GUID.
  void on_report_fault(const std::shared_ptr<rmw_request_id_t> & header,
                       const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> & request);

  /// True when the writer has no job of @p code, the core queues no write of unknown commit outcome, and the
  /// store holds @p code as unknown or CLEARED: a PASSED then writes nothing. False when the read fails.
  bool passed_changes_nothing(const std::string & code);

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

  /// Deletes the rows of a recording whose bag file is gone. One write attempt: when the storage
  /// is unavailable the rows stay for a later read. Executor thread.
  void delete_stale_recording(const std::string & recording_id);

  /// Handle GetSnapshots service request
  void handle_get_snapshots(const std::shared_ptr<ros2_medkit_msgs::srv::GetSnapshots::Request> & request,
                            const std::shared_ptr<ros2_medkit_msgs::srv::GetSnapshots::Response> & response);

  /// Handle GetRosbag service request
  void handle_get_rosbag(const std::shared_ptr<ros2_medkit_msgs::srv::GetRosbag::Request> & request,
                         const std::shared_ptr<ros2_medkit_msgs::srv::GetRosbag::Response> & response);

  /// Handle ListRosbags batch service request
  void handle_list_rosbags(const std::shared_ptr<ros2_medkit_msgs::srv::ListRosbags::Request> & request,
                           const std::shared_ptr<ros2_medkit_msgs::srv::ListRosbags::Response> & response);

  /// Handle ListFaultsForEntity service request
  void
  handle_list_faults_for_entity(const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Request> & request,
                                const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Response> & response);

  /// Declare every startup parameter and read it into a config, unvalidated.
  core::FaultManagerConfig declare_config();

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

  /// Sends the writer's answers on the executor thread; the writer resets it to wake it.
  rclcpp::TimerBase::SharedPtr answer_timer_;

  /// Runs every fault-state write. Declared after the core it calls and the timer that sends its answers.
  std::unique_ptr<core::ReportWriter> writer_;

  rclcpp::PreShutdownCallbackHandle pre_shutdown_;
};

}  // namespace ros2_medkit_fault_manager
