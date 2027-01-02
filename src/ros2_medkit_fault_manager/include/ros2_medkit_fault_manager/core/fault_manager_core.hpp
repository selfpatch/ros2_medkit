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
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_config.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_startup.hpp"
#include "ros2_medkit_fault_manager/core/log_sink.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_retention.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"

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
  FaultId evicted_id;  ///< Set only for kEvictedOldest.
  /// kEvictedOldest only: records that had joined the evicted capture. They lost it as well.
  std::vector<FaultId> evicted_joined;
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

  /// Queue the snapshot and rosbag capture of the record @p id, whose fault has @p severity now. The core has
  /// already applied the recapture cooldown.
  virtual CaptureResult capture_now(const FaultId & id, uint8_t severity) = 0;
  /// A report changed the stored severity of the record @p id to @p severity. A queued capture of it ranks by it.
  virtual void on_severity_changed(const FaultId & id, uint8_t severity) {
    (void)id;
    (void)severity;
  }
  virtual void on_prefailed(const FaultId & id) = 0;
  /// A clear of the record @p id committed. @p severity is the one its own transaction read, 0 when it read no
  /// fault.
  virtual void on_cleared(const FaultId & id, uint8_t severity) = 0;
  /// A record that just moved to CONFIRMED, muted or not and inside the recapture cooldown or not. Not gated by
  /// either. @p committed_at is the steady-clock time of the commit that confirmed it, also when it is announced
  /// later.
  virtual void on_confirmed(const FaultId & id, std::chrono::steady_clock::time_point committed_at) {
    (void)id;
    (void)committed_at;
  }
  /// An existing record that just moved to HEALED from any other status, PREFAILED included. @p severity is the
  /// one the report's own transaction read.
  /// @return true when the heal deletes the record's recordings; the core then lifts its recapture cooldown
  virtual bool on_healed(const FaultId & id, uint8_t severity) {
    (void)id;
    (void)severity;
    return false;
  }
  /// A FAILED report reached a fault that was not CONFIRMED and the core could not read the result back. The
  /// receiver checks the status itself.
  virtual void on_confirm_candidate(const FaultId & id) {
    (void)id;
  }
  /// A clear of the record @p id committed, with the records it auto-cleared, @p auto_cleared: a direct clear, or one
  /// of unknown commit outcome that the storage later reported committed. @p cleared_at is the steady-clock time
  /// right after its commit. Called under the core mutex, in commit order with on_confirmed. Not called when its
  /// symptom clears failed: the clear answers success=false then.
  virtual void on_clear_committed(const FaultId & id, const std::vector<FaultId> & auto_cleared,
                                  std::chrono::steady_clock::time_point cleared_at) {
    (void)id;
    (void)auto_cleared;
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

/// A valid report and the wall-clock time it arrived, ns since the epoch: its event time.
struct ReceivedReport {
  fd::FaultReport report;
  int64_t received_ns{0};
};

/// The answer of FaultManagerCore::delete_rosbag.
struct RosbagDeleteResult {
  enum class Result {
    kDeleted,             ///< The decided rows still stored were removed
    kNotFound,            ///< No row has the id, none of the scope codes is linked, or no decided row is left
    kFaultActive,         ///< A linked fault is neither CLEARED nor HEALED
    kStorageUnavailable,  ///< Not decided, not recorded or not removed; no row changed, or its outcome is unknown
  } result{Result::kNotFound};
  /// With kStorageUnavailable: why.
  std::string message;
  /// With kDeleted and kFaultActive: the linked codes, each once.
  std::vector<std::string> fault_codes;
  /// With kFaultActive: the linked codes neither CLEARED nor HEALED.
  std::vector<std::string> active_fault_codes;
  /// With kDeleted: the directories no row names any more.
  std::vector<FreedRecording> unlink_paths;
};

struct ClearOutcome {
  bool success{false};
  bool not_found{false};  ///< No such fault is stored.
  std::string message;
  std::vector<std::string> auto_cleared_codes;
  /// The storage could not write; nothing was committed and the caller may try again.
  bool storage_unavailable{false};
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
  std::string source_id;  ///< Owner of the muted record.
  std::string root_cause_code;
  std::string root_cause_source_id;  ///< Owner of the root cause record.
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
  std::string representative_owner;
  std::string representative_severity;
  std::vector<std::string> fault_codes;
  std::vector<std::string> fault_owners;  ///< Parallel to fault_codes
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

/// Report, clear and query sequences of the fault manager, without any ROS handle. report, report_batch,
/// clear, list, get, list_for_entity, record_transition and tick run under one internal mutex, so the
/// writer thread's writes and the executor's reads are serialised. The sink and the hooks run inside that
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

  /// Empty when @p report is valid, else the reason, logged at WARN.
  std::string validate(const fd::FaultReport & report) const;

  /// Decides the queued writes, then applies valid @p reports in one storage call, each at its
  /// received_ns. On success, publishes events, writes audit records and starts captures per report, in
  /// order, and returns one accepted outcome per report. Throws FaultStorage::CommitInDoubtException when
  /// the commit outcome is unknown: the batch is queued, and the caller must not apply it again. Throws
  /// another StorageUnavailableError or exception with nothing applied, published or audited.
  /// AuditFailClosedError can also come after the commit: then the batch is stored and not all of it is
  /// announced.
  std::vector<ReportOutcome> report_batch(const std::vector<ReceivedReport> & received);

  /// validate() and report_batch() of one report. A storage server that cannot be reached, or a commit
  /// of unknown outcome, answers not accepted.
  ReportOutcome report(const fd::FaultReport & report);
  /// Clears one record. An empty @p source_id addresses the record resolve_target picks for @p code
  /// and is refused as ambiguous when it picks none. A set one addresses the record owned by that id, and
  /// otherwise the record that source reports into (see resolve_target).
  ClearOutcome clear(const std::string & code, const std::string & source_id, bool skip_correlation_auto_clear);
  ListOutcome list(const ListQuery & query);
  FaultDetail get(const std::string & code, const std::string & source_id);

  /// Resolves the record a single-record request addresses, under the core mutex. Empty @p source_id
  /// picks the one record of @p fault_code that is not CLEARED; with several active records (or none)
  /// a code configured shared means its shared record, and otherwise the call is ambiguous (with none
  /// active, a code with one record means that one). A set one names the
  /// record it owns (`*` names the shared one); when no record has that owner, it names the record
  /// record_id_for gives that source. On failure returns nullopt and sets @p error.
  std::optional<FaultId> resolve_target(const std::string & fault_code, const std::string & source_id,
                                        std::string & error);
  /// The record a report from @p source_id for @p fault_code goes into: one record per source when
  /// the code is configured per_source, else the one record shared by every source. The only place
  /// that builds a record identity from a (code, source) pair.
  FaultId record_id_for(const std::string & fault_code, const std::string & source_id) const;

  /// Throws when the storage fails the read; FaultStorage::IgnorableConnectionException when it is unreachable.
  std::vector<fd::FaultRecord> list_for_entity(const std::string & entity_id);

  /// Appends one audit event. No-op when the log is off, or when only confirmations are logged and
  /// this is not one. Throws AuditFailClosedError when audit_log.fail_closed is set and the append fails.
  /// @param id The record that moved: its owner is written to the row unless the record is shared.
  /// @param source_id The report's source, or the kAuditSource* mechanism for an automatic transition.
  void record_transition(const char * transition, const fd::FaultRecord & fault, const FaultId & id,
                         const std::string & source_id, int64_t occurred_at_ns);

  /// Delete recording @p recording_id for a client, all under the core mutex, so no report, clear or tick
  /// changes the status of a linked fault between the decision, its audit record and the row delete. Refused
  /// with kStorageUnavailable while a linked record has a write of unknown commit outcome in the core or
  /// @p has_job holds for it: a report into it or a clear of its code the writer took and has not answered. The
  /// caller removes the directories. Lock order: core -> retention -> storage, and core -> writer through
  /// @p has_job. With SingleAttemptWrites open, each storage call is one attempt.
  RosbagDeleteResult delete_rosbag(RosbagRetention & retention, const std::string & recording_id,
                                   const std::vector<std::string> & scope_fault_codes, int64_t occurred_at_ns,
                                   const std::function<bool(const FaultId &)> & has_job);

  /// Runs the periodic jobs that are due at @p wall_now_ns (ns since the epoch): time-based
  /// auto-confirmation every kAutoConfirmPeriodSec and correlation cleanup every
  /// correlation_cleanup_interval_sec. A job runs from half a period before its due time, because the
  /// timers of the caller use the steady clock. After a run the next due time is the first one later than
  /// @p wall_now_ns on the job's own grid (the due time plus whole periods), so a late tick does not delay
  /// the run after it. A tick earlier than the previous one runs nothing: it pulls a due time that is
  /// later than @p wall_now_ns plus one period back to that. A job that throws is logged at ERROR and
  /// runs again when it is next due; AuditFailClosedError passes. A job refused because the storage is
  /// unavailable is not logged: the other jobs run, then the first StorageUnavailableError is thrown.
  /// Returns true when the time-based confirmation pass ran and its storage calls succeeded, also when
  /// they only read.
  bool tick(int64_t wall_now_ns);

  /// Whether writes of unknown commit outcome wait in the queue, as the last report_batch, clear or tick
  /// left it. Takes no lock.
  bool has_queued_writes() const;

  /// Run the status action @p action of the record @p id under the core mutex, so no report, clear or tick
  /// changes a fault status while it runs. When it returns true it deleted the recordings of @p id:
  /// the recapture cooldown of @p id ends, as after a deleting heal. @p action must not call back
  /// into the core. Lock order: core -> retention -> storage.
  /// @throws StorageUnavailableError while @p id has a write of unknown commit outcome; @p action does not run
  void run_status_action(const FaultId & id, const std::function<bool()> & action);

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
  ClearOutcome clear_locked(const std::string & code, const std::string & source_id, bool skip_correlation_auto_clear);
  ListOutcome list_locked(const ListQuery & query);
  /// @p rosbag_paths receives (snapshot index, bag path) for each rosbag entry, for sizing after unlock.
  FaultDetail get_locked(const std::string & code, const std::string & source_id,
                         std::vector<std::pair<size_t, std::string>> & rosbag_paths);
  /// @p not_found, when given, is set when the call failed because no such record exists; @p unavailable when it
  /// failed because the storage server could not be reached.
  std::optional<FaultId> resolve_target_locked(const std::string & fault_code, const std::string & source_id,
                                               std::string & error, bool * not_found = nullptr,
                                               bool * unavailable = nullptr);
  /// Throws StorageUnavailableError when the storage refuses the write.
  void run_auto_confirm(int64_t wall_now_ns);
  /// Queues a capture of @p id with @p severity unless @p id is inside its recapture cooldown.
  void capture_on_confirm(const FaultId & id, uint8_t severity);
  /// Warns once per (code, source, severity) when a FAILED report disagrees with the stored severity of a
  /// per-source record.
  void warn_severity_mismatch(const fd::FaultReport & report, uint8_t stored_severity);

  struct DebouncePolicyWitness {
    DebounceConfig config;
    std::string source_id;
    bool warned{false};
  };

  /// A report and what its transaction read: the fault before it, and whether it opens an occurrence. The
  /// commit of a queued one has an unknown outcome.
  struct CommittedReport {
    fd::FaultReport report;
    DebounceConfig config;
    std::optional<fd::FaultRecord> before;
    bool is_new{false};
    /// The report's time, stored as last_occurred_ns (FAILED) or last_passed_ns (PASSED).
    int64_t committed_at_ns{0};
    /// Steady-clock time of the commit. The correlation windows are measured from it.
    std::chrono::steady_clock::time_point committed_at_steady;
    /// The record the report went into.
    FaultId id;
    /// The transaction to ask FaultStorage::commit_status() about. Unset: only a read decides.
    std::optional<int64_t> transaction_id;
  };

  /// A clear whose commit outcome is unknown (FaultStorage::CommitInDoubtException): a ClearFault, or the auto-clear
  /// of one of its symptoms.
  struct InDoubtClear {
    FaultId id;
    bool skip_correlation_auto_clear{false};
    /// The transaction to ask FaultStorage::commit_status() about. Unset: the outcome stays unknown.
    std::optional<int64_t> transaction_id;
    /// The fault as the clear's transaction read it before the change.
    std::optional<fd::FaultRecord> before;
    /// Wall-clock time of the clear, ns since the epoch. Its event and audit record carry it.
    int64_t cleared_at_ns{0};
    /// Steady-clock time of the clear. The correlation cleanup keeps the windows open at it.
    std::chrono::steady_clock::time_point cleared_at_steady;
    /// The record is a symptom cleared with its root cause: its audit row names that mechanism.
    bool symptom{false};
  };

  /// A write whose commit outcome is unknown: a report, or a clear.
  using QueuedWrite = std::variant<CommittedReport, InDoubtClear>;

  /// Publishes the event, audit records, capture and hooks of @p committed. @p fault_after is the fault as the
  /// commit left it; nothing is announced when it is null. The event and the audit records carry the commit time.
  void announce_report(const CommittedReport & committed, const fd::FaultRecord * fault_after);
  /// Decides the queued writes, oldest first: a report from a new read of its fault, else from
  /// FaultStorage::commit_status(); a clear from FaultStorage::commit_status(). A report that was not committed is
  /// written again, once. Stops at the first read or write that fails, and at a transaction that still runs.
  /// Runs only inside report_batch, clear and tick, so on the writer thread of the node.
  void announce_queued_writes_locked();
  /// Announces one queued report that is stored, from @p fault, its record as read now.
  void decide_report(const CommittedReport & committed, const std::optional<fd::FaultRecord> & fault);
  /// Whether the queue holds a write of the record @p id: a later write of the record waits for its decision.
  bool queued_write_of_locked(const FaultId & id) const;
  /// Whether the queue holds a write of any record of @p code: a clear waits for its decision before it picks its
  /// record, because which record it picks depends on the status of every record of the code.
  bool queued_write_of_code_locked(const std::string & code) const;

  /// Appends one rosbag_deleted event per record of @p records, all in one transaction: the record's
  /// severity and current status, source `delete_rosbag`, description `rosbag <recording_id> deleted`.
  /// Recorded in every audit mode; no-op when the log is off. Caller holds the core mutex.
  /// @throws a storage failure of a fault read, or a missing fault; nothing is appended then
  /// @throws the append failure when audit_log.fail_closed is set; nothing is appended then
  void record_rosbag_deleted_locked(const std::string & recording_id, const std::vector<FaultId> & records,
                                    int64_t occurred_at_ns);
  /// Clears the correlated @p symptoms of the record @p root that ended, each read in its own clear's transaction
  /// and audited with @p audit_source. A symptom with an undecided write in the queue stops the loop, as a storage
  /// error does. A storage error stops the loop and is returned; the symptoms cleared before it are in
  /// @p cleared_codes (and @p cleared_ids when set). An empty return means every symptom was cleared.
  std::string clear_symptoms(const FaultId & root, const std::vector<FaultId> & symptoms, const char * audit_source,
                             std::vector<std::string> & cleared_codes, std::vector<FaultId> * cleared_ids);
  /// Clears the correlated @p symptoms of the cleared record @p id, then publishes the event and the audit
  /// records. @p fault is the record as the clear's transaction read it; no event without it. A @p late clear's
  /// event and audit record carry @p cleared_at_ns, a direct one's the time now. A storage error stops the symptom
  /// loop; @p outcome then lists the symptoms cleared before it and carries success=false and the error. When set,
  /// @p auto_cleared receives the symptom records it cleared. @p audit_source is the source of the
  /// record's own audit row: an operator clear, or the auto-clear of a symptom whose clear was in doubt.
  void announce_clear(const FaultId & id, const std::optional<fd::FaultRecord> & fault,
                      const std::vector<FaultId> & symptoms, int64_t cleared_at_ns, bool late, ClearOutcome & outcome,
                      std::vector<FaultId> * auto_cleared, const char * audit_source);
  /// Whether @p fault is still as the commit of @p committed left it: no later write touched it.
  static bool still_as_committed(const CommittedReport & committed, const fd::FaultRecord & fault);
  /// Whether @p fault holds the time that only the commit of @p committed writes.
  static bool shows_commit(const CommittedReport & committed, const fd::FaultRecord & fault);

  DebounceConfig resolve_config(const std::string & source_id, const std::string & fault_code) const;
  /// Warns once per code when two sources feeding the shared record of @p id resolve different debounce
  /// policies. A per-source record has one source and never warns.
  void warn_on_conflicting_debounce_policy(const FaultId & id, const std::string & source_id,
                                           const DebounceConfig & resolved);
  void audit_transition(const char * transition, const fd::FaultRecord & fault, const FaultId & id,
                        const std::string & source_id, int64_t occurred_at_ns);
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
  std::set<std::tuple<std::string, std::string, uint8_t>> severity_mismatch_logged_;
  std::unordered_map<std::string, DebouncePolicyWitness> debounce_policy_witness_;
  /// Next due time of each tick job, ns since the epoch.
  int64_t auto_confirm_due_ns_{0};
  int64_t cleanup_due_ns_{0};
  int64_t last_tick_ns_{0};
  std::atomic<uint64_t> auto_confirm_runs_{0};
  std::atomic<uint64_t> cleanup_runs_{0};
  /// Writes whose commit outcome is unknown, oldest first. Each report_batch, clear and tick decides them first.
  std::deque<QueuedWrite> queued_writes_;
  /// !queued_writes_.empty() as the last report_batch, clear or tick left it.
  std::atomic<bool> writes_queued_{false};
  /// Set while a failed read keeps writes in the queue. Only its first failure is a warning.
  bool queue_waiting_{false};
  /// Recapture cooldown starts, per record. Empty when the cooldown is off.
  std::map<FaultId, std::chrono::steady_clock::time_point> last_capture_times_;
  std::atomic<uint64_t> audit_dropped_writes_{0};
  std::atomic<bool> audit_healthy_{true};
};

}  // namespace ros2_medkit_fault_manager::core
