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

#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"

namespace ros2_medkit_fault_manager {

namespace fd = ros2_medkit::fault_detection;

/// The storage cannot write now: a lock held elsewhere, a full disk, an I/O error or a lost
/// connection. Nothing was written, except for FaultStorage::CommitInDoubtException, whose commit the
/// server may have applied. A later attempt may succeed.
class StorageUnavailableError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// While one lives on a thread, a storage write on that thread does not wait for a lock that
/// another process holds: it throws StorageUnavailableError at once, or after a bounded wait on
/// PostgreSQL. Scopes nest.
class SingleAttemptWrites {
 public:
  SingleAttemptWrites();
  ~SingleAttemptWrites();
  SingleAttemptWrites(const SingleAttemptWrites &) = delete;
  SingleAttemptWrites & operator=(const SingleAttemptWrites &) = delete;
  SingleAttemptWrites(SingleAttemptWrites &&) = delete;
  SingleAttemptWrites & operator=(SingleAttemptWrites &&) = delete;

  /// Whether a scope is open on the calling thread.
  static bool active();

 private:
  bool previous_;
};

/// Records whether a write committed on the calling thread while the scope lives. SQLite marks a
/// transaction that took the write lock; PostgreSQL marks one that ran an INSERT, UPDATE or DELETE,
/// also one that matched no row. A call that only reads marks nothing. Scopes nest.
class CommittedWrites {
 public:
  CommittedWrites();
  ~CommittedWrites();
  CommittedWrites(const CommittedWrites &) = delete;
  CommittedWrites & operator=(const CommittedWrites &) = delete;
  CommittedWrites(CommittedWrites &&) = delete;
  CommittedWrites & operator=(CommittedWrites &&) = delete;

  /// Whether a write committed on this thread since the scope opened.
  bool any() const;

  /// Marks a committed write on the calling thread. A storage calls it after the commit.
  static void mark();

 private:
  bool previous_;
};

/// Debounce configuration for fault filtering.
///
/// Status lifecycle uses a bounded counter (AUTOSAR-DEM-style) plus a hysteresis latch:
/// FAILED events decrement the counter, PASSED events increment it, and the counter is always
/// clamped to [confirmation_threshold, healing_threshold]. CONFIRMED and HEALED latch - they
/// persist until the counter reaches the opposite threshold, so a single opposite-direction report
/// cannot flip them. One consequence is a latch delay: a fault that becomes active again is not
/// immediately back in the default (CONFIRMED-only) list - it can take up to
/// (healing_threshold - confirmation_threshold) reports to re-confirm. During that window
/// last_occurred_ns still reflects the activity; occurrence_count does not (it only counts
/// the edge that started this occurrence, not every report within it).
struct DebounceConfig {
  /// Confirmation threshold (typically negative). Fault is CONFIRMED when counter <= this value,
  /// and the debounce counter is clamped to this lower bound so a long burst of FAILED events
  /// cannot drive it past confirmation.
  /// Default: -1 (immediate confirmation - first FAILED event confirms the fault).
  /// Set to lower values (e.g., -3) for debounce filtering.
  int32_t confirmation_threshold{-1};

  /// Whether healing is enabled. When true, faults can transition to HEALED status.
  bool healing_enabled{false};

  /// Healing threshold (non-negative; 0 means heal on a single PASSED event). When healing is enabled,
  /// the fault is HEALED once the counter reaches this value. The counter is always clamped to this
  /// upper bound, even when healing is
  /// disabled, so a heal heartbeat cannot drive it off to INT32_MAX; healing_enabled only controls
  /// whether reaching the bound produces a HEALED status.
  /// Default: 3 (3 more PASSED than FAILED events to heal).
  int32_t healing_threshold{3};

  /// Whether a CRITICAL record confirms immediately on a FAILED report, bypassing debounce and the
  /// HEALED latch. A shared record (owner kSharedOwner) goes by the report's severity, any other
  /// record by its stored severity.
  bool critical_immediate_confirm{true};

  /// Time-based auto-confirmation. If > 0, PREFAILED faults older than this are auto-confirmed.
  /// 0.0 = disabled.
  double auto_confirm_after_sec{0.0};
};

/// Clamp the debounce counter into [confirmation_threshold, healing_threshold].
int32_t clamp_debounce_counter(int32_t counter, const DebounceConfig & config);

/// Compute the debounce status from the counter and the current status (the current status drives
/// the CONFIRMED/HEALED hysteresis latch). Does NOT apply the CRITICAL immediate-confirm bypass -
/// callers handle that. This is the single source of truth shared by both storage backends.
std::string compute_debounce_status(int32_t counter, const std::string & current_status, const DebounceConfig & config);

/// Whether a just-applied report counts as a near miss: a FAILED report that moved the debounce
/// counter without leaving the fault CONFIRMED - the fault nearly happened. PASSED reports move the
/// counter in the healing direction (the fault receding), so they never qualify. Single source of
/// truth shared by both storage backends.
/// @param is_failed_event Whether the report was FAILED (as opposed to PASSED)
/// @param resulting_status The fault status after the report was applied
bool is_near_miss(bool is_failed_event, const std::string & resulting_status);

/// Validate a (merged) debounce config in place, enforcing confirmation_threshold < 0 <= healing_threshold
/// (healing_threshold == 0 means heal on a single PASSED event). Offending fields are reset to safe
/// defaults (-1 / 3). Returns true if the config was already valid.
bool sanitize_debounce_config(DebounceConfig & config);

/// Owner of a record that every reporting source of its fault code shares.
///
/// Reserved: ReportFault refuses it as a source_id, so a shared record can never be
/// mistaken for the per-source record of a source that happens to be called `*`.
inline constexpr const char * kSharedOwner = "*";

/// Identity of one fault record: a fault code plus the owner of the record.
///
/// FaultManagerCore::record_id_for decides the owner. A code configured `per_source` gives
/// each reporting source its own record (owner = the report's source_id), any other code has
/// one record shared by every source (owner = kSharedOwner). Every piece of per-record state
/// (status, debounce counter, occurrence count, timestamps, severity, freeze frame, snapshots,
/// near misses, rosbag links) belongs to one record. A clear or a heal of one record never
/// touches another record of the same code.
///
/// An aggregate on purpose: FaultId{code, owner} is the only way to build one, so no
/// call site can silently pass a bare code where a record identity is required.
struct FaultId {
  std::string fault_code;
  std::string owner;

  bool operator==(const FaultId & other) const {
    return fault_code == other.fault_code && owner == other.owner;
  }

  bool operator!=(const FaultId & other) const {
    return !(*this == other);
  }

  /// Ordered by code first, so the records of one code are contiguous in a map and
  /// the ids of one code are a range scan rather than a full sweep.
  bool operator<(const FaultId & other) const {
    return std::tie(fault_code, owner) < std::tie(other.fault_code, other.owner);
  }
};

/// A stored record together with the identity it is stored under.
struct FaultEntry {
  FaultId id;
  fd::FaultRecord record;
};

/// Internal fault state of one record, stored in memory. Times are wall-clock ns >= 0; 0 means never.
struct FaultState {
  std::string fault_code;
  /// Owner of this record. Half of the record identity.
  std::string owner;
  /// Every source that reported FAILED for this record. One source for a per-source record.
  std::set<std::string> reporting_sources;
  uint8_t severity{0};
  std::string description;
  int64_t first_occurred_ns{0};
  int64_t last_occurred_ns{0};
  uint32_t occurrence_count{0};  ///< Count of genuine occurrences (new fault + each re-raise after CLEARED)
  std::string status;

  // Debounce state (internal, not exposed in Fault.msg)
  int32_t debounce_counter{0};  ///< FAILED decrements (-1), PASSED increments (+1)
  int64_t last_failed_ns{0};    ///< Wall-clock ns of last FAILED event (0 = never)
  int64_t last_passed_ns{0};    ///< Wall-clock ns of last PASSED event (0 = never)
  int64_t confirmed_at_ns{0};   ///< Wall-clock ns of the last transition into CONFIRMED (0 = never)

  /// Convert to the neutral record.
  fd::FaultRecord to_record() const;
};

/// Snapshot data captured when a fault is confirmed
/// One captured topic value. A confirmation writes one of these PER TOPIC, and
/// all of them share a capture_id: they are one reading of the machine taken at
/// one moment and only mean anything together.
struct SnapshotData {
  std::string fault_code;
  std::string owner{kSharedOwner};  ///< Owner of the record this reading belongs to; the shared record by default
  std::string topic;
  std::string message_type;
  std::string data;  ///< JSON-encoded message data
  int64_t captured_at_ns{0};
  /// Groups the rows of one capture. Monotonic within a fault manager process;
  /// 0 on rows written before the field existed, which read as one legacy set.
  int64_t capture_id{0};
};

/// Compact freeze-frame captured when a fault confirms: a single JSON object mapping
/// each captured topic to its latest value at confirmation time. Unlike per-topic
/// snapshots, a freeze-frame is keyed by the record identity (one row per
/// (fault_code, owner) pair) and is RETAINED across clear_fault, so the confirmed-state
/// record persists after acknowledgement. A row exists only for fault codes with a
/// configured capture set. A fault code with no capture configured gets no row at all
/// (lookup returns nullopt, never an empty {}).
struct FreezeFrameData {
  std::string fault_code;
  std::string owner{kSharedOwner};  ///< Owner of the record this frame belongs to; the shared record by default
  std::string data;                 ///< Compact JSON object: {"<topic>": <value>, ...}
  int64_t captured_at_ns{0};
};

/// Derive a recording's public identity from its bag path: the directory basename,
/// `fault_<CODE>_<millis>`. Faults of one burst share a recording and therefore share
/// this id.
///
/// Safe as a URL path segment because fault codes are validated to
/// `[A-Za-z0-9_.-]` with no `..` before a bag is ever named after one, which makes
/// that validation load-bearing for a second reason. The gateway reads the same value
/// off the wire with its own copy of this rule; keep the two in step.
std::string rosbag_recording_id(const std::string & file_path);

/// One entry of the near-miss series of one fault record.
///
/// A near miss is a FAILED report that moved the debounce counter WITHOUT the fault
/// ending up CONFIRMED - the fault nearly happened. PASSED reports move the counter
/// too, but in the healing direction (the fault receding), so they are not near misses.
/// This is the debounce sense of the term and is unrelated to any scoring sense used
/// elsewhere in the product.
///
/// The series is append-only: one entry per qualifying report, never updated in place,
/// and RETAINED across clear_fault, because acknowledging a fault cycle must not erase
/// the record of how often that record approached confirmation. It is bounded per
/// record (see set_max_near_misses_per_fault) and evicts the OLDEST entries first, so a
/// long-running appliance keeps the recent series rather than freezing it at boot.
struct NearMissRecord {
  std::string fault_code;
  std::string owner{kSharedOwner};  ///< Owner of the record the series belongs to; the shared record by default
  int64_t occurred_at_ns{0};        ///< Timestamp of the report that moved the counter
  int32_t debounce_counter{0};      ///< Counter value AFTER this report

  /// Confirmation threshold the report was evaluated against: the distance to confirmation of
  /// the record's counter at that moment.
  int32_t confirmation_threshold{0};

  uint8_t severity{0};    ///< Severity carried by the report
  std::string source_id;  ///< Source that sent the report; one record can hold reports of several

  /// Fault status after the report was applied. Never CONFIRMED - that is what makes the report a
  /// near miss. It separates a counter climbing from a resting state (PREFAILED) from one walking
  /// back down under the HEALED latch, which is on its way to a fault that does confirm. Without
  /// it the two are indistinguishable and the series cannot answer how often the code approached
  /// confirmation WITHOUT becoming a fault.
  std::string resulting_status;
};

/// One row = one LINK: a fault claiming a recording. Several faults of a burst link to
/// one recording (same file_path, same recording_id), and one fault can link to several
/// recordings over time. Bytes are owned by file_path, not by the row: a bag is unlinked
/// only when its last row goes.
struct RosbagFileInfo {
  std::string fault_code;
  std::string owner{kSharedOwner};  ///< Owner of the record holding this link; the shared record by default
  std::string recording_id;         ///< Basename of file_path; shared by every row of a burst
  std::string file_path;
  std::string format;        ///< "sqlite3" or "mcap"
  double duration_sec{0.0};  ///< Total duration of recorded data
  size_t size_bytes{0};      ///< File size in bytes
  int64_t created_at_ns{0};  ///< Timestamp when bag was created
};

/// One link between a fault record and a recording: the unit a rosbag row stores.
struct RosbagLink {
  std::string fault_code;
  std::string file_path;
  std::string owner{kSharedOwner};  ///< Owner of the record holding the link; the shared record by default
};

/// Rosbag row changes applied together by FaultStorage::apply_rosbag_changes().
struct RosbagChangeSet {
  std::vector<RosbagFileInfo> insert;          ///< Upsert on (fault_code, owner, file_path)
  std::vector<RosbagLink> remove;              ///< Remove these links
  std::vector<std::string> remove_recordings;  ///< Remove every link of these recording ids
};

/// What apply_rosbag_changes() reports back.
struct RosbagApplyResult {
  /// Each path whose last link the call removed, once, in ascending order. A path another link
  /// still references is not listed. The caller decides what to do with the directory.
  std::vector<std::string> orphaned_paths;
};

/// Thrown by FaultStorage::apply_rosbag_changes() when a commit was sent and the storage cannot tell
/// whether it was applied: the rows may or may not have changed.
class RosbagCommitInDoubt : public std::runtime_error {
 public:
  explicit RosbagCommitInDoubt(const std::string & detail)
    : std::runtime_error("the commit outcome is unknown: " + detail) {
  }
};

/// Check the precondition of FaultStorage::apply_rosbag_changes() the same way in every backend.
/// @throws std::invalid_argument when @p changes inserts and removes the same link, directly or
///         through remove_recordings of an inserted row's recording id
void check_rosbag_change_set(const RosbagChangeSet & changes);

/// One report of a batch, with the debounce config resolved for it.
struct BatchReport {
  FaultId id;  ///< The record the report goes into, as FaultManagerCore::record_id_for decided it
  fd::ReportKind kind{fd::ReportKind::kFailed};
  uint8_t severity{0};
  std::string description;
  std::string source_id;
  int64_t timestamp_ns{0};  ///< Wall-clock time of the event, ns (>= 0)
  DebounceConfig config;
};

/// What one report of a batch did. @c before and @c after are read in the batch's transaction, so
/// they include the reports before it in the same batch.
struct BatchReportResult {
  bool is_new{false};  ///< New fault, or a CLEARED fault reactivated
  std::optional<fd::FaultRecord> before;
  std::optional<fd::FaultRecord> after;
};

/// Abstract interface for fault storage backends
///
/// A read that fails throws. An empty result, a nullopt, false or 0 from a read always means the
/// storage holds nothing that matches, never that the read failed.
class FaultStorage {
 public:
  /// Thrown by a backend that cannot reach its database server. The node keeps running and answers with an error.
  class IgnorableConnectionException : public StorageUnavailableError {
   public:
    explicit IgnorableConnectionException(const std::string & msg = "IgnorableConnectionException")
      : StorageUnavailableError(msg) {
    }
  };

  /// Thrown by report_fault_event(), apply_report_batch() and clear_fault() when a commit was sent and the storage
  /// cannot tell whether it was applied. The caller must not send the write again.
  class CommitInDoubtException : public IgnorableConnectionException {
   public:
    explicit CommitInDoubtException(const std::string & msg, std::optional<int64_t> transaction_id = std::nullopt)
      : IgnorableConnectionException(msg), transaction_id_(transaction_id) {
    }

    /// The id of the transaction, for commit_status(). Unset when the storage did not read one.
    const std::optional<int64_t> & transaction_id() const {
      return transaction_id_;
    }

   private:
    std::optional<int64_t> transaction_id_;
  };

  /// CommitInDoubtException of apply_report_batch(), with one result per report of the batch, as the
  /// transaction read them before its commit.
  class ReportBatchInDoubtException : public CommitInDoubtException {
   public:
    ReportBatchInDoubtException(const std::string & msg, std::optional<int64_t> transaction_id,
                                std::vector<BatchReportResult> results)
      : CommitInDoubtException(msg, transaction_id), results_(std::move(results)) {
    }

    const std::vector<BatchReportResult> & results() const {
      return results_;
    }

   private:
    std::vector<BatchReportResult> results_;
  };

  /// Whether a transaction committed, as far as the storage knows.
  enum class CommitStatus {
    kCommitted,     ///< The transaction committed.
    kNotCommitted,  ///< The transaction did not commit, and never will.
    kInProgress,    ///< The transaction still runs. The storage ended its session, so a later call is final.
    kUnknown,       ///< The storage cannot tell.
  };

  virtual ~FaultStorage() = default;

  /// Whether the transaction @p transaction_id committed. The id comes from a CommitInDoubtException; the caller
  /// asks only after one. The default answers kUnknown.
  /// @throws IgnorableConnectionException when the storage cannot be reached; the caller asks again later.
  ///         The caller takes any other exception as kUnknown.
  virtual CommitStatus commit_status(int64_t transaction_id) const {
    (void)transaction_id;
    return CommitStatus::kUnknown;
  }

  /// Set debounce configuration
  virtual void set_debounce_config(const DebounceConfig & config) = 0;

  /// Get current debounce configuration
  virtual DebounceConfig get_debounce_config() const = 0;

  /// Report a fault event (FAILED or PASSED)
  /// @param id The record this event applies to, as FaultManagerCore::record_id_for decided it.
  ///        The event creates that record when none exists and the event is FAILED.
  /// @param kind Whether the report is a FAILED or a PASSED event
  /// @param severity Fault severity level (only used for FAILED events)
  /// @param description Human-readable description (only used for FAILED events)
  /// @param source_id Source that sent the report. A FAILED event adds it to the record's
  ///        reporting sources and the near-miss series keeps it per entry.
  /// @param timestamp_ns Wall-clock time of the event, ns (>= 0)
  /// @param config Debounce configuration to apply for this event (resolved per entity and code by the core)
  /// @return true if this is a new occurrence (new record or reactivated CLEARED record),
  ///         false if an existing active record was updated
  /// @throws CommitInDoubtException when the outcome of the commit is unknown
  virtual bool report_fault_event(const FaultId & id, fd::ReportKind kind, uint8_t severity,
                                  const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                                  const DebounceConfig & config) = 0;

  /// Applies @p batch in order in one transaction, all or nothing. A write attempt does not wait for
  /// a lock that another process holds. Throws StorageUnavailableError, or another exception when a
  /// report is refused for its content; either way nothing was written. Throws
  /// ReportBatchInDoubtException when the outcome of the commit is unknown.
  /// @return one result per report, in the order of @p batch
  virtual std::vector<BatchReportResult> apply_report_batch(const std::vector<BatchReport> & batch) = 0;

  /// Get faults matching filter criteria
  /// @param filter_by_severity Whether to filter by severity
  /// @param severity Severity level to filter (if filter_by_severity is true)
  /// @param statuses List of statuses to include (empty = CONFIRMED only)
  /// @return Vector of matching faults
  std::vector<fd::FaultRecord> list_faults(bool filter_by_severity, uint8_t severity,
                                           const std::vector<std::string> & statuses) const {
    std::vector<fd::FaultRecord> records;
    for (auto & entry : list_fault_entries(filter_by_severity, severity, statuses)) {
      records.push_back(std::move(entry.record));
    }
    return records;
  }

  /// list_faults with the identity each record is stored under.
  virtual std::vector<FaultEntry> list_fault_entries(bool filter_by_severity, uint8_t severity,
                                                     const std::vector<std::string> & statuses) const = 0;

  /// Get a single fault record
  /// @param id The record to look up
  /// @return The record, or nullopt when the storage holds no record with this id
  /// @throws std::exception when the read fails; a failed read never returns nullopt
  virtual std::optional<fd::FaultRecord> get_fault(const FaultId & id) const = 0;

  /// The identity of every record carrying @p fault_code: one shared record, or one per
  /// source for a per-source code, or both after the mode of the code changed.
  ///
  /// The candidates behind an unscoped service call; the core picks among them by status
  /// and the configured mode of the code (FaultManagerCore::resolve_target).
  /// Returns them ordered by owner, so an ambiguity message is stable.
  /// @param fault_code The fault code to look up
  /// @return Every record id carrying the code, empty when none does
  virtual std::vector<FaultId> get_ids_by_code(const std::string & fault_code) const = 0;

  /// Clear one fault record (manual acknowledgment). Drops that record's per-topic snapshots.
  /// The freeze-frame and the near-miss series are RETAINED, because they outlive a single fault
  /// cycle and cannot be reconstructed afterwards. Another record of the same code is
  /// untouched, snapshots included.
  /// @param id The record to clear
  /// @param before When set, receives the record as the clear's transaction read it before the change. Valid when the
  ///        call returns or throws CommitInDoubtException.
  /// @return true if the record was found and cleared, false if not found
  /// @throws CommitInDoubtException when the outcome of the commit is unknown
  virtual bool clear_fault(const FaultId & id, std::optional<fd::FaultRecord> * before = nullptr) = 0;

  /// Get total number of stored fault records
  virtual size_t size() const = 0;

  /// Check if a fault record exists
  virtual bool contains(const FaultId & id) const = 0;

  /// Check and confirm PREFAILED records that have been pending too long (time-based confirmation)
  /// @param now_ns Wall-clock time for age calculation, ns
  /// @param confirmed_faults When set, receives each confirmed record as the confirming transaction left it.
  /// @return The records that were confirmed by this call (so the caller can audit each).
  virtual std::vector<FaultId>
  check_time_based_confirmation(int64_t now_ns, std::vector<fd::FaultRecord> * confirmed_faults = nullptr) = 0;

  /// Set maximum snapshots per fault record (0 = unlimited)
  virtual void set_max_snapshots_per_fault(size_t /*max_count*/) {
  }

  /// Whether acknowledging a fault keeps the value snapshots it captured.
  ///
  /// Off by default, which is the historical behaviour: clear_fault deletes them.
  /// Turn it on together with a rosbag history, or acknowledging leaves the fault
  /// holding recordings whose matching readings are gone - evidence that no longer
  /// lines up. Growth stays bounded by the per-fault cap either way, so clearing
  /// was never the only thing holding the table down.
  virtual void set_retain_snapshots_on_clear(bool /*retain*/) {
  }

  /// What set_retain_snapshots_on_clear was last given. Callers that write evidence
  /// need it to tell "the acknowledgement deleted these on purpose" from "these
  /// were meant to survive it".
  virtual bool retains_snapshots_on_clear() const {
    return false;
  }

  /// Store one capture as a unit.
  ///
  /// The per-fault cap applies to whole capture sets: past it the OLDEST set is
  /// dropped entire, instead of the newest capture being truncated topic by topic
  /// as it is written. Writing row by row is what produced freeze frames with
  /// some topics silently missing and nothing on the wire saying which.
  /// @param snapshots Every row of one capture; they share a capture_id
  virtual void store_snapshots(const std::vector<SnapshotData> & snapshots) {
    for (const auto & snapshot : snapshots) {
      store_snapshot(snapshot);
    }
  }

  /// Store a snapshot captured when a fault was confirmed
  /// @param snapshot The snapshot data to store
  virtual void store_snapshot(const SnapshotData & snapshot) = 0;

  /// Get snapshots of one fault record, NEWEST capture set first.
  ///
  /// Ordered by capture_id descending, then captured_at_ns descending, in every
  /// backend. Readers fold rows into a per-topic map, so insertion order would let
  /// an older capture's values win on one backend and not the other.
  /// @param id The record to get snapshots for
  /// @param topic_filter Optional topic filter (empty = all topics)
  /// @return Vector of snapshots of the record
  virtual std::vector<SnapshotData> get_snapshots(const FaultId & id, const std::string & topic_filter = "") const = 0;

  /// Highest capture_id any stored snapshot holds, across every fault (0 when none).
  ///
  /// Capture ids are minted by a process-local counter, so a restart would otherwise
  /// hand out ids BELOW the ones already on disk: the eviction that protects
  /// MAX(capture_id) would then guard an old set and drop the one just written.
  /// SnapshotCapture seeds its counter from this at construction, or at its first capture when the
  /// storage was unavailable then.
  virtual int64_t get_max_capture_id() const {
    return 0;
  }

  /// Store the compact freeze-frame captured for a fault record (JSON dict of topic values).
  /// Keyed by the record identity carried on @p frame: a later capture for the same record
  /// replaces the frame, and another owner's record of the same code keeps its own. The frame
  /// is retained across clear_fault so the confirmed-state record survives acknowledgement.
  /// Storage is bounded by the number of distinct records (one row per record, replaced in
  /// place), and rows are never evicted. Records themselves are never deleted (clear_fault only
  /// flips status), so there is currently no delete hook to tie eviction to.
  /// @param frame The freeze-frame to store, carrying fault_code and owner
  virtual void store_freeze_frame(const FreezeFrameData & frame) = 0;

  /// Get the freeze-frame captured for a fault record, if any.
  /// @param id The record to look up
  /// @return The freeze-frame if one was captured, nullopt otherwise (including records
  ///         with no capture configured, which never get a row)
  virtual std::optional<FreezeFrameData> get_freeze_frame(const FaultId & id) const = 0;

  /// Set the maximum number of near-miss entries retained per fault record.
  ///
  /// Entries beyond the bound are evicted oldest-first, including entries already stored when the
  /// bound is applied. 0 means unlimited, and so does any bound larger than the storage backend
  /// can express.
  ///
  /// @return How many already-stored entries this call evicted. A bound applied by mistake
  ///         deletes history that cannot be recovered, and the storage layer has no logger, so
  ///         the caller is the one that can report it.
  virtual size_t set_max_near_misses_per_fault(size_t /*max_count*/) {
    return 0;
  }

  /// Get the near-miss series of one fault record, oldest entry first.
  /// The series survives clear_fault. An unknown or never-near-missed record returns empty.
  /// @param id The record to look up
  /// @return The retained near-miss entries in chronological order
  virtual std::vector<NearMissRecord> get_near_misses(const FaultId & id) const = 0;

  /// Apply a set of rosbag row changes in one transaction. The only write of the rosbag rows;
  /// core::RosbagRetention makes every retention decision on top of it.
  ///
  /// - All or nothing: when anything throws, no row has changed. Except RosbagCommitInDoubt: the rows
  ///   may then be either way.
  /// - Applies no per-fault cap.
  /// - Never unlinks a file or a directory. orphaned_paths names the paths the caller may unlink.
  /// - Precondition: the set never inserts and removes the same link, directly or through
  ///   remove_recordings of an inserted row's recording id. A violation throws
  ///   std::invalid_argument before any row changes. With it, applying a set twice leaves the
  ///   same rows and the second call returns no orphaned paths.
  /// An empty recording id in remove_recordings matches nothing.
  virtual RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) = 0;

  /// The MOST RECENT recording of a fault record, or nullopt.
  ///
  /// A record can hold several recordings, so "the" recording is a choice: newest
  /// wins, because a black box is evidence about the machine you are about to
  /// inspect. Implementations must order deterministically - an unordered pick
  /// serves an arbitrary recording, which no test catches reliably.
  /// @param id The record to get rosbag for
  /// @return Rosbag file info if exists, nullopt otherwise
  virtual std::optional<RosbagFileInfo> get_rosbag_file(const FaultId & id) const = 0;

  /// Every recording of a fault record, newest first.
  virtual std::vector<RosbagFileInfo> get_rosbag_files(const FaultId & id) const = 0;

  /// Every row of one recording - one per record the recording covers. Backs the
  /// bulk-data download and the entity authorization scope check, both of which
  /// start from a recording id and need the faults behind it.
  virtual std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const = 0;

  /// Get total size of all stored rosbag files in bytes, counting a shared
  /// recording once regardless of how many faults reference it
  /// @return Total size in bytes
  virtual size_t get_total_rosbag_storage_bytes() const = 0;

  /// Get all rosbag files ordered by creation time (oldest first)
  /// @return Vector of rosbag file info
  virtual std::vector<RosbagFileInfo> get_all_rosbag_files() const = 0;

  /// Get the rosbags of every record with a reporting source equal to @p entity_fqn, newest first.
  /// A node below the entity (`<entity_fqn>/...`) is another entity and does not match. An empty @p entity_fqn matches
  /// nothing; the ListRosbags service refuses one before asking the store.
  virtual std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const = 0;

  /// Get all stored fault records regardless of status (for filtering)
  /// @return Vector of all records in storage
  virtual std::vector<fd::FaultRecord> get_all_faults() const = 0;

  /// The id of the rosbag store: what the store marker in storage_path must hold. nullopt while none is saved.
  /// @throws a storage failure
  virtual std::optional<std::string> get_rosbag_store_id() const = 0;

  /// Save @p store_id as the id of the rosbag store, replacing the one saved before.
  /// @throws a storage failure
  virtual void set_rosbag_store_id(const std::string & store_id) = 0;

  /// Predicate for reclassify_healed_as_cleared: true keeps records of that fault code HEALED.
  using KeepHealedFn = std::function<bool(const std::string & fault_code)>;

  /// One-time startup cleanup: reclassify HEALED records as CLEARED, so a HEALED row left by a
  /// previous (healing-enabled) run does not behave inconsistently under the latch.
  /// Default is a no-op (in-memory storage starts empty).
  /// @param keep_healed Codes for which this returns true stay HEALED (their own healing is still
  ///        enabled). Empty means reclassify every HEALED record.
  /// @param reclassified_faults When set, receives each reclassified record as the transaction read it before the
  ///        change.
  /// @return the reclassified records, so the caller can audit each transition. Identities,
  ///         not codes: one code can hold a HEALED record for one owner and an untouched
  ///         CONFIRMED one for another, and auditing by code would claim both moved.
  virtual std::vector<FaultId>
  reclassify_healed_as_cleared(const KeepHealedFn & keep_healed = {},
                               std::vector<fd::FaultRecord> * reclassified_faults = nullptr) {
    (void)keep_healed;
    (void)reclassified_faults;
    return {};
  }

 protected:
  FaultStorage() = default;
  FaultStorage(const FaultStorage &) = default;
  FaultStorage & operator=(const FaultStorage &) = default;
  FaultStorage(FaultStorage &&) = default;
  FaultStorage & operator=(FaultStorage &&) = default;
};

/// Thread-safe in-memory fault storage implementation
class InMemoryFaultStorage : public FaultStorage {
 public:
  InMemoryFaultStorage() = default;

  void set_debounce_config(const DebounceConfig & config) override;
  DebounceConfig get_debounce_config() const override;

  bool report_fault_event(const FaultId & id, fd::ReportKind kind, uint8_t severity, const std::string & description,
                          const std::string & source_id, int64_t timestamp_ns, const DebounceConfig & config) override;

  /// All-or-nothing: a throw puts the faults and the near-miss series back as they were.
  std::vector<BatchReportResult> apply_report_batch(const std::vector<BatchReport> & batch) override;

  std::vector<FaultEntry> list_fault_entries(bool filter_by_severity, uint8_t severity,
                                             const std::vector<std::string> & statuses) const override;

  std::optional<fd::FaultRecord> get_fault(const FaultId & id) const override;

  std::vector<FaultId> get_ids_by_code(const std::string & fault_code) const override;

  bool clear_fault(const FaultId & id, std::optional<fd::FaultRecord> * before = nullptr) override;

  size_t size() const override;

  bool contains(const FaultId & id) const override;

  std::vector<FaultId>
  check_time_based_confirmation(int64_t now_ns, std::vector<fd::FaultRecord> * confirmed_faults = nullptr) override;

  void set_max_snapshots_per_fault(size_t max_count) override;
  void set_retain_snapshots_on_clear(bool retain) override;
  bool retains_snapshots_on_clear() const override;

  void store_snapshot(const SnapshotData & snapshot) override;
  void store_snapshots(const std::vector<SnapshotData> & snapshots) override;
  std::vector<SnapshotData> get_snapshots(const FaultId & id, const std::string & topic_filter = "") const override;
  int64_t get_max_capture_id() const override;

  void store_freeze_frame(const FreezeFrameData & frame) override;
  std::optional<FreezeFrameData> get_freeze_frame(const FaultId & id) const override;

  size_t set_max_near_misses_per_fault(size_t max_count) override;
  std::vector<NearMissRecord> get_near_misses(const FaultId & id) const override;

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override;
  std::optional<RosbagFileInfo> get_rosbag_file(const FaultId & id) const override;
  std::vector<RosbagFileInfo> get_rosbag_files(const FaultId & id) const override;
  std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const override;
  size_t get_total_rosbag_storage_bytes() const override;
  std::vector<RosbagFileInfo> get_all_rosbag_files() const override;
  std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const override;
  std::vector<fd::FaultRecord> get_all_faults() const override;
  std::optional<std::string> get_rosbag_store_id() const override;
  void set_rosbag_store_id(const std::string & store_id) override;
  std::vector<FaultId>
  reclassify_healed_as_cleared(const KeepHealedFn & keep_healed = {},
                               std::vector<fd::FaultRecord> * reclassified_faults = nullptr) override;

 private:
  /// Update fault status based on debounce counter and given config
  void update_status(FaultState & state, const DebounceConfig & config);

  /// report_fault_event with mutex_ held.
  bool report_fault_event_locked(const FaultId & id, fd::ReportKind kind, uint8_t severity,
                                 const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                                 const DebounceConfig & config);

  /// Apply one report to the stored @p state, whose status was @p status_before. Returns whether
  /// it is a new occurrence. @p shared: a shared record (it confirms a CRITICAL report on the report's own
  /// severity, a per-source record on its stored one). The caller restores @p state when this throws.
  bool update_fault_state(FaultState & state, const std::string & status_before, bool is_failed, uint8_t severity,
                          const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                          const DebounceConfig & config, bool shared);

  /// Append one entry to the near-miss series for @p state and evict the oldest entries beyond
  /// max_near_misses_per_fault_. Caller holds mutex_ and has already applied the report to @p state.
  void record_near_miss(const FaultState & state, const DebounceConfig & config, uint8_t severity,
                        const std::string & source_id, int64_t timestamp_ns);

  mutable std::mutex mutex_;
  std::map<FaultId, FaultState> faults_;
  std::vector<SnapshotData> snapshots_;
  std::map<FaultId, FreezeFrameData> freeze_frames_;  ///< record -> freeze-frame (retained across clear)
  /// One entry per LINK, mirroring the flat SQLite table rather than a map keyed by
  /// the record - a record holds several recordings now, and a recording several
  /// records.
  ///
  /// `seq` is the in-memory twin of SQLite's autoincrement id and is load-bearing,
  /// not decoration: a burst stamps ONE created_at_ns across every row it writes, so
  /// ties are guaranteed. SQLite breaks them by id; without seq the two backends
  /// would order differently and the parity tests would go flaky instead of failing
  /// honestly.
  struct RosbagRow {
    RosbagFileInfo info;
    uint64_t seq{0};
  };
  std::vector<RosbagRow> rosbag_files_;
  uint64_t rosbag_seq_{0};
  std::map<FaultId, std::vector<NearMissRecord>> near_misses_;  ///< record -> series (retained across clear)
  DebounceConfig config_;
  size_t max_snapshots_per_fault_{0};  ///< 0 = unlimited
  bool retain_snapshots_on_clear_{false};
  size_t max_near_misses_per_fault_{0};  ///< 0 = unlimited
  std::optional<std::string> rosbag_store_id_;
};

}  // namespace ros2_medkit_fault_manager
