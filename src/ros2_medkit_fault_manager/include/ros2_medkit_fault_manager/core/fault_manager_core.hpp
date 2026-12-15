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

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_startup.hpp"
#include "ros2_medkit_fault_manager/core/log_sink.hpp"

namespace ros2_medkit_fault_manager::core {

namespace fd = ros2_medkit::fault_detection;

/// Receives every fault event the core emits. Called with the core mutex held; implementations must not
/// call back into the core (that would deadlock).
class EventSink {
 public:
  EventSink() = default;
  EventSink(const EventSink &) = delete;
  EventSink & operator=(const EventSink &) = delete;
  EventSink(EventSink &&) = delete;
  EventSink & operator=(EventSink &&) = delete;
  virtual ~EventSink() = default;

  virtual void publish(const fd::FaultEventRecord & event) = 0;
};

/// What a capture request came to.
enum class CaptureEnqueue {
  kNone,           ///< No capture is configured; nothing was queued.
  kAccepted,       ///< Queued.
  kDroppedNewest,  ///< Queue full: the request was dropped.
  kEvictedOldest,  ///< Queue full: a pending request (evicted_code) was evicted and this one queued.
  kShuttingDown    ///< The capture pool is stopping; nothing was queued.
};

struct CaptureResult {
  CaptureEnqueue result{CaptureEnqueue::kNone};
  std::string evicted_code;  ///< Set only for kEvictedOldest.
};

/// Snapshot and rosbag capture the core triggers. Called with the core mutex held; must not call back into the core.
class CaptureHooks {
 public:
  CaptureHooks() = default;
  CaptureHooks(const CaptureHooks &) = delete;
  CaptureHooks & operator=(const CaptureHooks &) = delete;
  CaptureHooks(CaptureHooks &&) = delete;
  CaptureHooks & operator=(CaptureHooks &&) = delete;
  virtual ~CaptureHooks() = default;

  /// Queue the snapshot and rosbag capture of @p code, whose fault has @p severity now. The core has already applied
  /// the recapture cooldown.
  virtual CaptureResult capture_now(const std::string & code, uint8_t severity) = 0;
  /// A report changed the stored severity of @p code to @p severity. A queued capture of @p code ranks by it.
  virtual void on_severity_changed(const std::string & code, uint8_t severity) {
    (void)code;
    (void)severity;
  }
  virtual void on_prefailed(const std::string & code) = 0;
  virtual void on_cleared(const std::string & code) = 0;
  /// A fault that just moved to CONFIRMED, muted or not and inside the recapture cooldown or not. Not gated by
  /// either. @p committed_at is the steady-clock time of the commit that confirmed it, also when it is announced
  /// later.
  virtual void on_confirmed(const std::string & code, std::chrono::steady_clock::time_point committed_at) {
    (void)code;
    (void)committed_at;
  }
  /// An existing fault that just moved to HEALED from any other status, PREFAILED included.
  /// @return true when the heal deletes the fault's recordings; the core then lifts its recapture cooldown
  virtual bool on_healed(const std::string & code) {
    (void)code;
    return false;
  }
  /// A FAILED report reached a fault that was not CONFIRMED and the core could not read the result back. The
  /// receiver checks the status itself.
  virtual void on_confirm_candidate(const std::string & code) {
    (void)code;
  }
  /// A clear of unknown commit outcome that the storage later reported committed was announced, with
  /// @p auto_cleared_codes. @p cleared_at is the steady-clock time of the clear. Not called when its symptom
  /// clears failed: the direct clear answers success=false then.
  virtual void on_cleared_late(const std::string & code, const std::vector<std::string> & auto_cleared_codes,
                               std::chrono::steady_clock::time_point cleared_at) {
    (void)code;
    (void)auto_cleared_codes;
    (void)cleared_at;
  }
};

/// Wall-clock source, nanoseconds since the Unix epoch.
class WallClock {
 public:
  WallClock() = default;
  WallClock(const WallClock &) = delete;
  WallClock & operator=(const WallClock &) = delete;
  WallClock(WallClock &&) = delete;
  WallClock & operator=(WallClock &&) = delete;
  virtual ~WallClock() = default;

  virtual int64_t now_ns() const = 0;
};

/// Longest accepted fault code. Equals the bound the gateway enforces on `{fault_code}` routes.
inline constexpr size_t kMaxFaultCodeLength = 256;

/// Empty when @p fault_code is well formed, else the reason it is not.
std::string validate_fault_code(const std::string & fault_code);

/// Why a report would be rejected before it reaches the store.
struct ReportRejection {
  std::string reason;  ///< Returned to the caller.
  std::string detail;  ///< Logged, with the offending value.
};

/// Empty when @p report passes every check the core makes before acting on it
/// (code, event type, severity of a FAILED, source), else the first failing one.
std::optional<ReportRejection> validate_report(const fd::FaultReport & report);

/// Response text for a request the fault storage server could not serve.
/// Response text for a request the fault storage could not serve.
std::string storage_unavailable(const std::exception & e);

/// Thrown by an audit append that fails while audit_log.fail_closed is set. The node's entry points
/// let it through, so it ends the process.
class AuditFailClosedError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

struct ReportOutcome {
  bool accepted{false};
  std::string reject_reason;
};

struct ClearOutcome {
  bool success{false};
  bool not_found{false};  ///< No such fault is stored.
  std::string message;
  std::vector<std::string> auto_cleared_codes;
};

/// ListFaults.srv request.
struct ListQuery {
  bool filter_by_severity{false};
  uint8_t severity{0};
  std::vector<std::string> statuses;
  bool include_muted{false};
  bool include_clusters{false};
};

/// MutedFaultInfo.msg field for field.
struct MutedFault {
  std::string fault_code;
  std::string root_cause_code;
  std::string rule_id;
  uint32_t delay_ms{0};
};

/// ClusterInfo.msg field for field. Times are ns since the epoch.
struct ClusterSummary {
  std::string cluster_id;
  std::string rule_id;
  std::string rule_name;
  std::string label;
  std::string representative_code;
  std::string representative_severity;
  std::vector<std::string> fault_codes;
  uint32_t count{0};
  int64_t first_at_ns{0};
  int64_t last_at_ns{0};
};

/// ListFaults.srv response field for field.
struct ListOutcome {
  std::vector<fd::FaultRecord> faults;
  uint32_t muted_count{0};
  std::vector<MutedFault> muted_faults;
  uint32_t cluster_count{0};
  std::vector<ClusterSummary> clusters;
};

/// Snapshot.msg field for field.
struct SnapshotEntry {
  std::string type;  ///< kSnapshotFreezeFrame or kSnapshotRosbag
  std::string name;
  std::string data;
  std::string topic;
  std::string message_type;
  std::string bulk_data_id;
  uint64_t size_bytes{0};
  double duration_sec{0.0};
  std::string format;
  int64_t captured_at_ns{0};
};

inline constexpr const char * kSnapshotFreezeFrame = "freeze_frame";
inline constexpr const char * kSnapshotRosbag = "rosbag";

/// GetFault.srv response field for field.
struct FaultDetail {
  bool success{false};
  bool not_found{false};  ///< No such fault is stored; set only with success false.
  std::string error_message;
  fd::FaultRecord fault;
  int64_t first_occurrence_ns{0};
  int64_t last_occurrence_ns{0};
  std::vector<SnapshotEntry> snapshots;
};

/// Report, clear and query sequences of the fault manager, without any ROS handle. report, clear,
/// list, get, list_for_entity, record_transition, tick, announce_queued_writes and
/// has_queued_writes run under one internal mutex, so calls are
/// serialised as the node's executor serialises them. The sink and the hooks run inside that
/// critical section. The accessors below return internals without the lock; they are for
/// start-up code and the node's service handlers.
class FaultManagerCore {
 public:
  FaultManagerCore(FaultManagerConfig config, CoreParts parts, EventSink & events, CaptureHooks & hooks,
                   const WallClock & clock, LogSink & log);
  FaultManagerCore(const FaultManagerCore &) = delete;
  FaultManagerCore & operator=(const FaultManagerCore &) = delete;
  FaultManagerCore(FaultManagerCore &&) = delete;
  FaultManagerCore & operator=(FaultManagerCore &&) = delete;
  ~FaultManagerCore() = default;

  ReportOutcome report(const fd::FaultReport & report);
  ClearOutcome clear(const std::string & code, bool skip_correlation_auto_clear);
  ListOutcome list(const ListQuery & query);
  FaultDetail get(const std::string & code);
  /// Throws when the storage fails the read; FaultStorage::IgnorableConnectionException when it is unreachable.
  std::vector<fd::FaultRecord> list_for_entity(const std::string & entity_id);

  /// Appends one audit event. No-op when the log is off, or when only confirmations are logged and
  /// this is not one. Throws AuditFailClosedError when audit_log.fail_closed is set and the append fails.
  void record_transition(const char * transition, const fd::FaultRecord & fault, const std::string & source_id,
                         int64_t occurred_at_ns);

  /// Appends one rosbag_deleted event per code of @p fault_codes, all in one transaction: the fault's
  /// severity and current status, source `delete_rosbag`, description `rosbag <recording_id> deleted`.
  /// Recorded in every audit mode; no-op when the log is off.
  /// @throws a storage failure of a fault read, or a missing fault; nothing is appended then
  /// @throws the append failure when audit_log.fail_closed is set; nothing is appended then
  void record_rosbag_deleted(const std::string & recording_id, const std::vector<std::string> & fault_codes,
                             int64_t occurred_at_ns);

  /// Runs the periodic jobs that are due at @p wall_now_ns (ns since the epoch): time-based
  /// auto-confirmation every kAutoConfirmPeriodSec and correlation cleanup every
  /// correlation_cleanup_interval_sec. A job runs from half a period before its due time, because the
  /// timers of the caller use the steady clock. After a run the next due time is the first one later than
  /// @p wall_now_ns on the job's own grid (the due time plus whole periods), so a late tick does not delay
  /// the run after it. A tick earlier than the previous one runs nothing: it pulls a due time that is
  /// later than @p wall_now_ns plus one period back to that.
  void tick(int64_t wall_now_ns);

  /// Decides the queued writes, oldest first, and runs nothing else.
  /// @return true while writes are left in the queue
  bool announce_queued_writes();

  /// Whether writes wait in the queue for a read that decides them.
  bool has_queued_writes();

  /// Run the status action @p action of @p code under the core mutex, so no report, clear or tick
  /// changes a fault status while it runs. When it returns true it deleted the recordings of @p code:
  /// the recapture cooldown of @p code ends, as after a deleting heal. @p action must not call back
  /// into the core. Lock order: core -> retention -> storage.
  void run_status_action(const std::string & code, const std::function<bool()> & action);

  /// Number of times each tick job has run. For tests and observability.
  uint64_t auto_confirm_runs() const {
    return auto_confirm_runs_.load(std::memory_order_relaxed);
  }
  uint64_t correlation_cleanup_runs() const {
    return cleanup_runs_.load(std::memory_order_relaxed);
  }

  /// True when @p entity_id equals a source or is the last path segment of one.
  static bool matches_entity(const std::vector<std::string> & reporting_sources, const std::string & entity_id);

  FaultStorage & storage() {
    return *storage_;
  }
  FaultAuditLog * audit_log() const {
    return audit_.get();
  }
  correlation::CorrelationEngine * correlation() {
    return correlation_.get();
  }
  const FaultCodeThresholdResolver * fault_code_resolver() const {
    return fault_code_resolver_.get();
  }
  const DebounceConfig & global_debounce() const {
    return global_debounce_;
  }

  uint64_t audit_dropped_writes() const {
    return audit_dropped_writes_.load(std::memory_order_relaxed);
  }
  bool audit_healthy() const {
    return audit_healthy_.load(std::memory_order_relaxed);
  }

 private:
  /// The first debounce policy seen for a fault code, and who reported it.
  struct DebouncePolicyWitness {
    DebounceConfig config;
    std::string source_id;
    bool warned{false};
  };

  /// A report the storage committed, or may have committed: what announcing it needs besides the fault as the
  /// commit left it.
  struct CommittedReport {
    fd::FaultReport report;
    DebounceConfig config;
    std::optional<fd::FaultRecord> before;
    bool is_new{false};
    /// The report's time, stored as last_occurred_ns (FAILED) or last_passed_ns (PASSED).
    int64_t committed_at_ns{0};
    /// Steady-clock time of the commit. The correlation windows are measured from it.
    std::chrono::steady_clock::time_point committed_at_steady;
    /// False when the commit outcome is unknown (FaultStorage::CommitInDoubtException).
    bool known_stored{true};
  };

  /// A clear whose commit outcome is unknown (FaultStorage::CommitInDoubtException): a ClearFault, or the auto-clear
  /// of one of its symptoms.
  struct InDoubtClear {
    std::string code;
    bool skip_correlation_auto_clear{false};
    /// The transaction to ask FaultStorage::commit_status() about. Unset: the outcome stays unknown.
    std::optional<int64_t> transaction_id;
    /// The fault as read before the clear.
    std::optional<fd::FaultRecord> before;
    /// Wall-clock time of the clear, ns since the epoch. Its event and audit record carry it.
    int64_t cleared_at_ns{0};
    /// Steady-clock time of the clear. The correlation cleanup keeps the windows open at it.
    std::chrono::steady_clock::time_point cleared_at_steady;
  };

  /// A write that waits for a read to be announced: a report, or a clear of unknown outcome.
  using QueuedWrite = std::variant<CommittedReport, InDoubtClear>;

  ReportOutcome report_locked(const fd::FaultReport & report);
  /// Publishes the event, audit records, capture and hooks of @p committed. @p fault_after is the fault as the
  /// commit left it; nothing is announced when it is null. The event and the audit records carry the commit time.
  void announce_report(const CommittedReport & committed, const fd::FaultRecord * fault_after);
  /// Decides the queued writes, oldest first: a report from a new read of its fault, a clear from
  /// FaultStorage::commit_status(). Stops at the first read that fails.
  void announce_queued_writes_locked();
  /// Decides one queued report from @p fault, its fault as read now.
  void decide_report(const CommittedReport & committed, const std::optional<fd::FaultRecord> & fault);
  /// Clears the correlated @p symptom_codes of the cleared @p code, then publishes the event and the audit
  /// records. @p fault is the fault as read before the clear; no event without it. A @p late clear's event and
  /// audit record carry @p cleared_at_ns, a direct one's the time now. A storage error stops the symptom loop;
  /// @p outcome then lists the symptoms cleared before it and carries success=false and the error.
  void announce_clear(const std::string & code, const std::optional<fd::FaultRecord> & fault,
                      const std::vector<std::string> & symptom_codes, int64_t cleared_at_ns, bool late,
                      ClearOutcome & outcome);
  /// Whether @p fault is still as the commit of @p committed left it: no later write touched it.
  static bool still_as_committed(const CommittedReport & committed, const fd::FaultRecord & fault);
  /// Whether @p fault holds the time that only the commit of @p committed writes.
  static bool shows_commit(const CommittedReport & committed, const fd::FaultRecord & fault);
  ClearOutcome clear_locked(const std::string & code, bool skip_correlation_auto_clear);
  ListOutcome list_locked(const ListQuery & query);
  /// @p rosbag_paths receives (snapshot index, bag path) for each rosbag entry, for sizing after unlock.
  FaultDetail get_locked(const std::string & code, std::vector<std::pair<size_t, std::string>> & rosbag_paths);
  void run_auto_confirm(int64_t wall_now_ns);
  /// Queues a capture of @p code with @p severity unless @p code is inside its recapture cooldown.
  void capture_on_confirm(const std::string & code, uint8_t severity);

  DebounceConfig resolve_config(const std::string & source_id, const std::string & fault_code) const;
  void warn_on_conflicting_debounce_policy(const std::string & fault_code, const std::string & source_id,
                                           const DebounceConfig & resolved);
  void audit_transition(const char * transition, const fd::FaultRecord & fault, const std::string & source_id,
                        int64_t occurred_at_ns);
  /// Whether the audit mode records @p transition: every kind, or with confirmed_only the confirmations and
  /// the rosbag deletes.
  bool audit_records(const std::string & transition) const;

  /// Publishes one event. @p timestamp_ns is its time, ns since the epoch.
  void publish_event(const char * event_type, const fd::FaultRecord & fault, int64_t timestamp_ns,
                     const std::vector<std::string> & auto_cleared_codes = {});

  FaultManagerConfig config_;
  std::unique_ptr<FaultStorage> storage_;
  std::unique_ptr<FaultAuditLog> audit_;
  std::unique_ptr<correlation::CorrelationEngine> correlation_;
  DebounceConfig global_debounce_;
  std::unique_ptr<EntityThresholdResolver> entity_resolver_;
  std::unique_ptr<FaultCodeThresholdResolver> fault_code_resolver_;
  EventSink & events_;
  CaptureHooks & hooks_;
  const WallClock & clock_;
  LogSink & log_;
  bool audit_confirmed_only_{false};
  bool audit_fail_closed_{false};

  std::mutex mutex_;
  std::unordered_map<std::string, DebouncePolicyWitness> debounce_policy_witness_;
  /// Next due time of each tick job, ns since the epoch.
  int64_t auto_confirm_due_ns_{0};
  int64_t cleanup_due_ns_{0};
  int64_t last_tick_ns_{0};
  std::atomic<uint64_t> auto_confirm_runs_{0};
  std::atomic<uint64_t> cleanup_runs_{0};
  /// Recapture cooldown starts, per fault code. Empty when the cooldown is off.
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> last_capture_times_;
  /// Time-based confirmations the storage committed whose fault could not be read back yet: the code and
  /// the commit time. Each auto-confirm run announces them first, oldest first.
  std::deque<std::pair<std::string, int64_t>> unannounced_confirmations_;
  /// Writes the storage committed, or may have committed, that wait for a read to be announced, oldest
  /// first. Each report, clear, tick and announce_queued_writes() decides them first.
  std::deque<QueuedWrite> queued_writes_;
  /// Set while a failed read keeps writes in the queue. Only its first failure is a warning.
  bool queue_waiting_{false};
  std::atomic<uint64_t> audit_dropped_writes_{0};
  std::atomic<bool> audit_healthy_{true};
};

}  // namespace ros2_medkit_fault_manager::core
