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

  /// Whether CRITICAL severity bypasses debounce and confirms immediately.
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

/// Internal fault state stored in memory. Times are wall-clock ns >= 0; 0 means never.
struct FaultState {
  std::string fault_code;
  uint8_t severity{0};
  std::string description;
  int64_t first_occurred_ns{0};
  int64_t last_occurred_ns{0};
  uint32_t occurrence_count{0};  ///< Count of genuine occurrences (new fault + each re-raise after CLEARED)
  std::string status;
  std::set<std::string> reporting_sources;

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
/// snapshots, a freeze-frame is keyed by fault_code (one row per code) and is RETAINED
/// across clear_fault, so the confirmed-state record persists after acknowledgement.
/// A row exists only for fault codes with a configured capture set; a fault code with
/// no capture configured gets no row at all (lookup returns nullopt, never an empty {}).
struct FreezeFrameData {
  std::string fault_code;
  std::string data;  ///< Compact JSON object: {"<topic>": <value>, ...}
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

/// One entry of the near-miss series for a fault code.
///
/// A near miss is a FAILED report that moved the debounce counter WITHOUT the fault
/// ending up CONFIRMED - the fault nearly happened. PASSED reports move the counter
/// too, but in the healing direction (the fault receding), so they are not near misses.
/// This is the debounce sense of the term and is unrelated to any scoring sense used
/// elsewhere in the product.
///
/// The series is append-only: one entry per qualifying report, never updated in place,
/// and RETAINED across clear_fault, because acknowledging a fault cycle must not erase
/// the record of how often that code approached confirmation. It is bounded per fault
/// code (see set_max_near_misses_per_fault) and evicts the OLDEST entries first, so a
/// long-running appliance keeps the recent series rather than freezing it at boot.
struct NearMissRecord {
  std::string fault_code;
  int64_t occurred_at_ns{0};    ///< Timestamp of the report that moved the counter
  int32_t debounce_counter{0};  ///< Counter value AFTER this report

  /// Confirmation threshold the report was evaluated against. With per-entity overrides this is
  /// the threshold of the REPORTING SOURCE, while the counter is shared by every source of the
  /// code, so it is not by itself the distance to confirmation for the fault as a whole.
  int32_t confirmation_threshold{0};

  uint8_t severity{0};    ///< Severity carried by the report
  std::string source_id;  ///< Reporting source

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
  std::string recording_id;  ///< Basename of file_path; shared by every row of a burst
  std::string file_path;
  std::string format;        ///< "sqlite3" or "mcap"
  double duration_sec{0.0};  ///< Total duration of recorded data
  size_t size_bytes{0};      ///< File size in bytes
  int64_t created_at_ns{0};  ///< Timestamp when bag was created
};

/// One report of a batch, with the debounce config resolved for it.
struct BatchReport {
  std::string fault_code;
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
  /// @param fault_code Global fault identifier
  /// @param kind Whether the report is a FAILED or a PASSED event
  /// @param severity Fault severity level (only used for FAILED events)
  /// @param description Human-readable description (only used for FAILED events)
  /// @param source_id Reporting source identifier
  /// @param timestamp_ns Wall-clock time of the event, ns (>= 0)
  /// @param config Debounce configuration to apply for this event (resolved per-entity by the node)
  /// @return true if this is a new occurrence (new fault or reactivated CLEARED fault),
  ///         false if existing active fault was updated
  /// @throws CommitInDoubtException when the outcome of the commit is unknown
  virtual bool report_fault_event(const std::string & fault_code, fd::ReportKind kind, uint8_t severity,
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
  virtual std::vector<fd::FaultRecord> list_faults(bool filter_by_severity, uint8_t severity,
                                                   const std::vector<std::string> & statuses) const = 0;

  /// Get a single fault by fault_code
  /// @param fault_code The fault code to look up
  /// @return The fault, or nullopt when the storage holds no fault with this code
  virtual std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const = 0;

  /// Clear a fault by fault_code (manual acknowledgment). Drops the fault's per-topic snapshots;
  /// the freeze-frame and the near-miss series are RETAINED, because they outlive a single fault
  /// cycle and cannot be reconstructed afterwards.
  /// @param fault_code The fault code to clear
  /// @param before When set, receives the fault as the clear's transaction read it before the change. Valid when the
  ///        call returns or throws CommitInDoubtException.
  /// @return true if fault was found and cleared, false if not found
  /// @throws CommitInDoubtException when the outcome of the commit is unknown
  virtual bool clear_fault(const std::string & fault_code, std::optional<fd::FaultRecord> * before = nullptr) = 0;

  /// Get total number of stored faults
  virtual size_t size() const = 0;

  /// Check if a fault exists
  virtual bool contains(const std::string & fault_code) const = 0;

  /// Check and confirm PREFAILED faults that have been pending too long (time-based confirmation)
  /// @param now_ns Wall-clock time for age calculation, ns
  /// @param confirmed_faults When set, receives each confirmed fault as the confirming transaction left it.
  /// @return Fault codes that were confirmed by this call (so the caller can audit each).
  virtual std::vector<std::string>
  check_time_based_confirmation(int64_t now_ns, std::vector<fd::FaultRecord> * confirmed_faults = nullptr) = 0;

  /// Set maximum snapshots per fault code (0 = unlimited)
  virtual void set_max_snapshots_per_fault(size_t /*max_count*/) {
  }

  /// Cap on RECORDINGS retained per fault code (0 = unlimited).
  ///
  /// Enforced inside store_rosbag_file(s), atomically with the insert: past the cap
  /// the fault's OLDEST recordings lose their row, and a bag whose last referencing
  /// row goes is unlinked once the store is durable.
  ///
  /// Keep-newest, the same direction as set_max_snapshots_per_fault. The two caps
  /// differ in unit, not in policy: that one evicts whole capture SETS, this one
  /// evicts RECORDINGS. A bag is evidence about a machine you are about to inspect,
  /// so the recent one wins; and keep-newest at 1 is exactly the pre-#620
  /// behaviour, which is what makes the default a no-op.
  virtual void set_max_rosbags_per_fault(size_t /*max_count*/) {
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

  /// Get snapshots for a fault, NEWEST capture set first.
  ///
  /// Ordered by capture_id descending, then captured_at_ns descending, in every
  /// backend. Readers fold rows into a per-topic map, so insertion order would let
  /// an older capture's values win on one backend and not the other.
  /// @param fault_code The fault code to get snapshots for
  /// @param topic_filter Optional topic filter (empty = all topics)
  /// @return Vector of snapshots for the fault
  virtual std::vector<SnapshotData> get_snapshots(const std::string & fault_code,
                                                  const std::string & topic_filter = "") const = 0;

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

  /// Store the compact freeze-frame captured for a fault (JSON dict of topic values).
  /// Keyed by fault_code: a later capture for the same code replaces the frame. The frame
  /// is retained across clear_fault so the confirmed-state record survives acknowledgement.
  /// Storage is bounded by the number of distinct fault codes (one row per code, replaced
  /// in place); rows are never evicted. Faults themselves are never deleted (clear_fault
  /// only flips status), so there is currently no delete hook to tie eviction to.
  /// @param frame The freeze-frame to store
  virtual void store_freeze_frame(const FreezeFrameData & frame) = 0;

  /// Get the freeze-frame captured for a fault, if any.
  /// @param fault_code The fault code to look up
  /// @return The freeze-frame, or nullopt when none was captured (including fault codes
  ///         with no capture configured, which never get a row)
  virtual std::optional<FreezeFrameData> get_freeze_frame(const std::string & fault_code) const = 0;

  /// Set the maximum number of near-miss entries retained per fault code.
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

  /// Get the near-miss series for a fault code, oldest entry first.
  /// The series survives clear_fault; an unknown or never-near-missed code returns empty.
  /// @param fault_code The fault code to look up
  /// @return The retained near-miss entries in chronological order
  virtual std::vector<NearMissRecord> get_near_misses(const std::string & fault_code) const = 0;

  /// Store rosbag file metadata for a fault
  /// @param info The rosbag file info to store (replaces any existing entry for fault_code)
  virtual void store_rosbag_file(const RosbagFileInfo & info) = 0;

  /// Store one row per fault of a burst that shares a recording.
  ///
  /// Implementations MUST be all-or-nothing. The caller treats a throw as "no row
  /// was written" and discards the recording, so a batch that stored some rows and
  /// then threw would leave those rows naming a bag that has just been removed:
  /// unreadable for good, and still charged against the storage quota, which sums
  /// rows. Both in-tree backends satisfy this - SQLite through a transaction, the
  /// in-memory one by publishing the whole batch at once.
  ///
  /// The default below does NOT satisfy it and exists only so a backend that cannot
  /// fail per row keeps compiling. Override it in anything that can.
  ///
  /// @param infos The rows to store (typically all pointing at one file_path)
  virtual void store_rosbag_files(const std::vector<RosbagFileInfo> & infos) {
    for (const auto & info : infos) {
      store_rosbag_file(info);
    }
  }

  /// The MOST RECENT recording of a fault, or nullopt.
  ///
  /// A fault can hold several recordings, so "the" recording is a choice: newest
  /// wins, because a black box is evidence about the machine you are about to
  /// inspect. Implementations must order deterministically - an unordered pick
  /// serves an arbitrary recording, which no test catches reliably.
  /// @param fault_code The fault code to get rosbag for
  /// @return Rosbag file info, or nullopt when the fault has no recording
  virtual std::optional<RosbagFileInfo> get_rosbag_file(const std::string & fault_code) const = 0;

  /// Every recording of a fault, newest first.
  virtual std::vector<RosbagFileInfo> get_rosbag_files(const std::string & fault_code) const = 0;

  /// Every row of one recording - one per fault the recording covers. Backs the
  /// bulk-data download and the entity authorization scope check, both of which
  /// start from a recording id and need the faults behind it.
  virtual std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const = 0;

  /// Delete one whole recording: every fault's link to it, and the bag. This is the
  /// right unit for quota eviction and for a bag that has vanished from disk - both
  /// are facts about the recording, not about one fault that happens to reference it.
  /// @return number of rows removed
  virtual size_t delete_rosbag_recording(const std::string & recording_id) = 0;

  /// Delete rosbag file record and the actual file for a fault. Faults from one
  /// burst can share a recording; the file is unlinked only with the last record
  /// that references it.
  /// @param fault_code The fault code to delete rosbag for
  /// @return true if record was deleted, false if not found
  virtual bool delete_rosbag_file(const std::string & fault_code) = 0;

  /// Delete the records of several faults (typically the whole burst behind one
  /// recording). Backends with real transactions (SQLite) remove the rows
  /// atomically and unlink the file only after the commit, so a crash mid-delete
  /// never leaves a row pointing at a removed bag. Default: plain loop.
  /// @param fault_codes The fault codes to delete rosbag records for
  /// @return Number of records actually deleted
  virtual size_t delete_rosbag_files(const std::vector<std::string> & fault_codes) {
    size_t deleted = 0;
    for (const auto & code : fault_codes) {
      if (delete_rosbag_file(code)) {
        ++deleted;
      }
    }
    return deleted;
  }

  /// Get total size of all stored rosbag files in bytes, counting a shared
  /// recording once regardless of how many faults reference it
  /// @return Total size in bytes
  virtual size_t get_total_rosbag_storage_bytes() const = 0;

  /// Get all rosbag files ordered by creation time (oldest first)
  /// @return Vector of rosbag file info
  virtual std::vector<RosbagFileInfo> get_all_rosbag_files() const = 0;

  /// Get rosbags for all faults associated with an entity
  /// @param entity_fqn The entity's fully qualified name to filter by
  /// @return Vector of rosbag file info for faults reported by this entity
  virtual std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const = 0;

  /// Get all stored faults regardless of status (for filtering)
  /// @return Vector of all faults in storage
  virtual std::vector<fd::FaultRecord> get_all_faults() const = 0;

  /// Predicate for reclassify_healed_as_cleared: true keeps that fault code HEALED.
  using KeepHealedFn = std::function<bool(const std::string & fault_code)>;

  /// One-time startup cleanup: reclassify HEALED faults as CLEARED, so a HEALED row left by a
  /// previous (healing-enabled) run does not behave inconsistently under the latch.
  /// Default is a no-op (in-memory storage starts empty).
  /// @param keep_healed Codes for which this returns true stay HEALED (their own healing is still
  ///        enabled). Empty means reclassify every HEALED fault.
  /// @param reclassified_faults When set, receives each reclassified fault as the transaction read it before the
  ///        change.
  /// @return fault codes of the reclassified faults, so the caller can audit each transition
  virtual std::vector<std::string>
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

  bool report_fault_event(const std::string & fault_code, fd::ReportKind kind, uint8_t severity,
                          const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                          const DebounceConfig & config) override;

  /// All-or-nothing: a throw puts the faults and the near-miss series back as they were.
  std::vector<BatchReportResult> apply_report_batch(const std::vector<BatchReport> & batch) override;

  std::vector<fd::FaultRecord> list_faults(bool filter_by_severity, uint8_t severity,
                                           const std::vector<std::string> & statuses) const override;

  std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const override;

  bool clear_fault(const std::string & fault_code, std::optional<fd::FaultRecord> * before = nullptr) override;

  size_t size() const override;

  bool contains(const std::string & fault_code) const override;

  std::vector<std::string>
  check_time_based_confirmation(int64_t now_ns, std::vector<fd::FaultRecord> * confirmed_faults = nullptr) override;

  void set_max_snapshots_per_fault(size_t max_count) override;
  void set_retain_snapshots_on_clear(bool retain) override;
  bool retains_snapshots_on_clear() const override;

  void store_snapshot(const SnapshotData & snapshot) override;
  void store_snapshots(const std::vector<SnapshotData> & snapshots) override;
  std::vector<SnapshotData> get_snapshots(const std::string & fault_code,
                                          const std::string & topic_filter = "") const override;
  int64_t get_max_capture_id() const override;

  void store_freeze_frame(const FreezeFrameData & frame) override;
  std::optional<FreezeFrameData> get_freeze_frame(const std::string & fault_code) const override;

  void set_max_rosbags_per_fault(size_t max_count) override;

  size_t set_max_near_misses_per_fault(size_t max_count) override;
  std::vector<NearMissRecord> get_near_misses(const std::string & fault_code) const override;

  void store_rosbag_file(const RosbagFileInfo & info) override;
  /// All-or-nothing, as the base class requires: the batch is built beside the live
  /// map and swapped in, so a throw leaves the store exactly as it was.
  void store_rosbag_files(const std::vector<RosbagFileInfo> & infos) override;
  std::optional<RosbagFileInfo> get_rosbag_file(const std::string & fault_code) const override;
  std::vector<RosbagFileInfo> get_rosbag_files(const std::string & fault_code) const override;
  std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const override;
  bool delete_rosbag_file(const std::string & fault_code) override;
  size_t delete_rosbag_recording(const std::string & recording_id) override;
  size_t get_total_rosbag_storage_bytes() const override;
  std::vector<RosbagFileInfo> get_all_rosbag_files() const override;
  std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const override;
  std::vector<fd::FaultRecord> get_all_faults() const override;
  std::vector<std::string>
  reclassify_healed_as_cleared(const KeepHealedFn & keep_healed = {},
                               std::vector<fd::FaultRecord> * reclassified_faults = nullptr) override;

 private:
  /// Update fault status based on debounce counter and given config
  void update_status(FaultState & state, const DebounceConfig & config);

  /// report_fault_event with mutex_ held.
  bool report_fault_event_locked(const std::string & fault_code, fd::ReportKind kind, uint8_t severity,
                                 const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                                 const DebounceConfig & config);

  /// Apply one report to the stored @p state, whose status was @p status_before. Returns whether
  /// it is a new occurrence. The caller restores @p state when this throws.
  bool update_fault_state(FaultState & state, const std::string & status_before, bool is_failed, uint8_t severity,
                          const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                          const DebounceConfig & config);

  /// Append one entry to the near-miss series for @p state and evict the oldest entries beyond
  /// max_near_misses_per_fault_. Caller holds mutex_ and has already applied the report to @p state.
  void record_near_miss(const FaultState & state, const DebounceConfig & config, uint8_t severity,
                        const std::string & source_id, int64_t timestamp_ns);

  /// Whether a fault other than @p fault_code still references @p file_path.
  /// One recording can back several faults of the same burst, so the bag must
  /// only be unlinked once the last of them is gone. Caller holds mutex_.

  /// Whether any row at all still references @p file_path. Caller holds mutex_.
  bool path_referenced(const std::string & file_path) const;

  mutable std::mutex mutex_;
  std::map<std::string, FaultState> faults_;
  std::vector<SnapshotData> snapshots_;
  std::map<std::string, FreezeFrameData> freeze_frames_;  ///< fault_code -> freeze-frame (retained across clear)
  /// One entry per LINK, mirroring the flat SQLite table rather than a map keyed by
  /// fault code - a fault holds several recordings now, and a recording several
  /// faults.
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
  /// Defaults to 1, the pre-#620 behaviour: a new recording replaces the old one.
  /// A backend constructed directly (tests, embedders) therefore behaves exactly as
  /// it always did until someone opts into a history. 0 = unlimited.
  size_t max_rosbags_per_fault_{1};
  std::map<std::string, std::vector<NearMissRecord>> near_misses_;  ///< fault_code -> series (retained across clear)
  DebounceConfig config_;
  size_t max_snapshots_per_fault_{0};  ///< 0 = unlimited
  bool retain_snapshots_on_clear_{false};
  size_t max_near_misses_per_fault_{0};  ///< 0 = unlimited
};

}  // namespace ros2_medkit_fault_manager
