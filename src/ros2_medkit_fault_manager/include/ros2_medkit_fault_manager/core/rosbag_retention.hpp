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
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_manager/core/log_sink.hpp"
#include "ros2_medkit_fault_manager/core/retention_policy.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"

namespace ros2_medkit_fault_manager::core {

/// Retention settings of the rosbag recordings (`snapshots.rosbag.*`).
struct RosbagRetentionLimits {
  size_t max_bags_per_fault{1};                  ///< Cap of a fault code no max_bags rule sets, 0 = no cap
  size_t max_total_bytes{500ULL * 1024 * 1024};  ///< Quota over every recording
  bool auto_cleanup{true};                       ///< Clear default: a clear deletes when max_bags is 1
};

/// How the quota treats a new recording.
enum class RetentionMode {
  kUnconfigured,  ///< No rules: the oldest recordings go first
  kConfigured,    ///< The rules rank the recordings
  kDegraded,      ///< The rules are invalid: the quota is a hard stop for new recordings, nothing is evicted for it
};

/// One immutable snapshot of the rules. Every decision loads it once.
struct RetentionPolicyState {
  RetentionMode mode{RetentionMode::kUnconfigured};
  std::shared_ptr<const RetentionPolicy> policy;  ///< Null unless kConfigured
};

/// Why a recording's directory is no longer named by any row.
enum class RemovalReason {
  kCap,           ///< The per-fault cap (max_bags)
  kQuota,         ///< The quota (max_total_storage_mb)
  kCleared,       ///< The fault was cleared: its on_cleared, else auto_cleanup with a max_bags of 1
  kHealed,        ///< The fault healed and its on_healed is delete
  kStale,         ///< The directory was already missing
  kAgeActive,     ///< max_age_sec.active: the fault is active and its last FAILED is too old
  kAgeHealed,     ///< max_age_sec.healed
  kAgeCleared,    ///< max_age_sec.cleared
  kFreeSpace,     ///< min_free_disk_mb: the free space under the storage path is below the floor
  kRetry,         ///< Resuming an unfinished removal after restart
  kClientDelete,  ///< A client deleted the recording (DeleteRosbag)
};

/// Whether the age at @p now_ns of a fault whose last FAILED report was at @p last_failed_ns is
/// over @p limit_sec whole seconds. The age saturates at the int64 bounds. A negative age and a
/// limit of 0 or less are never over.
bool age_exceeds(int64_t now_ns, int64_t last_failed_ns, int64_t limit_sec);

/// Per fault code, the delete generation the code read at its latest confirmation into a recording.
using DeleteGenerations = std::unordered_map<std::string, uint64_t>;

/// A directory no live link names any more. Its pending links count until removal succeeds.
struct FreedRecording {
  std::string path;
  std::string recording_id;
  RemovalReason reason{RemovalReason::kCap};
  std::string removal_progress{};  ///< Resumes at the saved directory and phase after a failure.
  bool fresh_pending{false};       ///< This process staged the row but has not traversed its directory.
};

enum class StoreResult {
  kStored,  ///< The rows were applied. Also when the cap removed every new row.
  /// Every fault of the recording was cleared or healed with delete, or released by a delete action after it was
  /// recorded. Nothing was stored.
  kAllFaultsCleared,
  kStoreFailed,       ///< The cap read or the insert failed. Nothing was stored.
  kDroppedOverQuota,  ///< The recording does not fit. The caller discards it unless retention already did.
  kInDoubt,           ///< The rows may or may not be stored (RosbagCommitInDoubt); the caller keeps the bag.
};

struct StoreOutcome {
  enum class DropReason {
    kNone,
    kOverQuotaDrop,   ///< over_quota: drop of the recording's rule
    kEvictionFailed,  ///< Retention already scheduled this bag for removal after earlier evictions fell short.
    kDegradedQuota,   ///< Invalid configuration: the quota is a hard stop
  };

  StoreResult result{StoreResult::kStored};
  DropReason drop_reason{DropReason::kNone};
  /// kStored and at least one row of the new recording was inserted: the store kept it.
  bool new_rows_stored{false};
  size_t recording_bytes{0};  ///< Set with kDroppedOverQuota: size of the dropped recording
  size_t limit_bytes{0};      ///< Set with kDroppedOverQuota: the quota
  /// The quota read or an eviction threw. The rows stay stored, and so do the evictions before it.
  bool quota_failed{false};
  std::string error;  ///< Exception text of the store failure or of the quota failure
  /// Directories no row names any more, each path once. Never the path of a recording that
  /// kAllFaultsCleared or kStoreFailed left without rows: the caller discards that one. Empty with
  /// kInDoubt.
  std::vector<FreedRecording> unlink_paths;
};

struct RemovalOutcome {
  size_t removed_rows{0};
  std::vector<FreedRecording> unlink_paths;  ///< Directories no row names any more, each path once
  bool deletes{false};                       ///< A status change decided to delete the fault's recordings
};

/// The recordings one removal step of the free-space floor may delete.
struct SpaceScope {
  /// The recording the pass runs for: deleted only when no other candidate is left. Empty: none.
  std::string own_recording_id;
  /// Exact directory of the recording. IDs are basenames and can collide across storage roots.
  std::string own_path;
  /// created_at_ns of own_recording_id. A recording created at or after it, at the priority of
  /// own_recording_id, is left to its own pass.
  int64_t own_created_at_ns{0};
  /// Directories on another file system than the measured one: deleting them frees nothing measured.
  std::set<std::string> other_device_paths;
  /// Directories this process cannot remove: no write and search permission on them or their parent.
  std::set<std::string> unremovable_paths;
  /// Directories that do not exist (lstat: ENOENT, ENOTDIR): dropping their rows frees nothing.
  std::set<std::string> missing_paths;
};

/// What a delete of one recording does, decided before anything is removed (RosbagRetention::decide_delete).
struct DeleteDecision {
  enum class Result {
    kDelete,              ///< Every linked fault is CLEARED or HEALED
    kNotFound,            ///< No row has the id, or none of the scope codes is linked to it
    kFaultActive,         ///< A linked fault is stored with a status other than CLEARED or HEALED
    kStorageUnavailable,  ///< A read failed, a linked fault is not stored, or the recording is protected
  } result{Result::kNotFound};
  std::vector<RosbagFileInfo> rows;             ///< With kDelete: every row of the recording
  std::vector<std::string> fault_codes;         ///< With kDelete and kFaultActive: the linked codes, each once
  std::vector<std::string> active_fault_codes;  ///< With kFaultActive: the linked codes neither CLEARED nor HEALED
  std::string directory_identity;               ///< The selected directory, bound before the audit and row removal.
};

/// The removal of a decided delete (RosbagRetention::delete_recording).
struct DeleteOutcome {
  enum class Result {
    kDeleted,             ///< The rows still stored were removed
    kNotFound,            ///< No row of the decision is stored any more
    kStorageUnavailable,  ///< The read or the removal failed: no row changed
    kInDoubt,             ///< RosbagCommitInDoubt: the rows may be gone, the directory stays
  } result{Result::kNotFound};
  /// With kDeleted: the directory when no row names it any more, with RemovalReason::kClientDelete.
  std::vector<FreedRecording> unlink_paths;
};

/// Retention priority and delete eligibility of a listed recording.
struct RecordingListFacts {
  int64_t priority{0};    ///< As RosbagRetention::recording_priority()
  bool deletable{false};  ///< Every linked fault is stored and CLEARED or HEALED
};

/// One removal step of the free-space floor.
struct SpaceStep {
  enum class Result {
    kRemoved,      ///< The rows of one recording were removed
    kNoCandidate,  ///< No recording the step may delete is left
    kOwnGone,      ///< No row names the scope's own recording any more: its pass has nothing to make room for
    kFailed,       ///< A storage failure or RosbagCommitInDoubt: one WARN, no directory freed
  };

  Result result{Result::kNoCandidate};
  /// With kRemoved: the directory no row names any more, with RemovalReason::kFreeSpace.
  std::optional<FreedRecording> recording;
};

struct SweepOutcome {
  size_t removed_links{0};                   ///< Rows the pass removed
  std::vector<FreedRecording> unlink_paths;  ///< Directories no row names any more, each path once
  bool failed{false};                        ///< A storage failure or RosbagCommitInDoubt: nothing returned
};

/// Every rosbag retention decision of the fault manager, on FaultStorage::apply_rosbag_changes().
///
/// Each public method holds one mutex for its whole decision, except these. The quota sweep holds it only to copy
/// the protection, and each eviction is one atomic apply. set_policy() publishes the policy snapshot with
/// std::atomic_store, capture_priorities() and policy_state() read it, and cap_under() and deletes_under() read a state
/// the caller passes: none of them takes the mutex. Lock order: the caller's outer locks -> this mutex -> the
/// storage's own lock. Under it only storage calls and logging run: no other lock but the leaf lock of the delete
/// generations, and no file system call. Nothing here unlinks a file or logs a removal. Each method returns the
/// directories the caller removes, with the reason it logs after each removal.
class RosbagRetention {
 public:
  RosbagRetention(FaultStorage & storage, RosbagRetentionLimits limits, LogSink & log_sink, std::string logger_name);

  RosbagRetention(const RosbagRetention &) = delete;
  RosbagRetention & operator=(const RosbagRetention &) = delete;
  RosbagRetention(RosbagRetention &&) = delete;
  RosbagRetention & operator=(RosbagRetention &&) = delete;
  ~RosbagRetention() = default;

  /// A status change that may delete a fault's recordings.
  enum class StatusChange { kCleared, kHealed, kReclassified };

  /// Take before a client lookup. Revalidate links after filesystem work only if a
  /// retention change could have made the result stale during the lookup.
  uint64_t removal_revision() const {
    return removal_revision_.load();
  }
  void discard_released(uint64_t revision, std::vector<RosbagFileInfo> & rows) const;

  /// Publish the rules. @p policy is null unless @p mode is kConfigured. Safe to call while
  /// decisions run: each decision uses the snapshot it loaded.
  void set_policy(RetentionMode mode, std::shared_ptr<const RetentionPolicy> policy);

  /// The snapshot set_policy() published last. Takes no mutex.
  std::shared_ptr<const RetentionPolicyState> policy_state() const;

  /// The cap of @p fault_code with @p severity under @p state: its rule's max_bags in kConfigured,
  /// 0 in kDegraded, else max_bags_per_fault. 0 = no cap. No storage call.
  size_t cap_under(const RetentionPolicyState & state, const std::string & fault_code, uint8_t severity) const;

  /// Whether @p change of @p fault_code with @p severity deletes its recordings under @p state, as
  /// on_fault_cleared(), on_fault_healed() and on_startup_reclassified() decide it. No storage call.
  bool deletes_under(const RetentionPolicyState & state, StatusChange change, const std::string & fault_code,
                     uint8_t severity) const;

  /// Keep every row of @p paths: each removal decision below skips them, and every quota decision leaves
  /// their sizes out, as they are not on the filesystem new recordings are written to. Replaces the set, or the
  /// protection of every recording, held before. While a set is held, each decision logs the rows it skipped at DEBUG.
  void protect_paths(std::unordered_set<std::string> paths, std::unordered_set<std::string> outside_quota);

  /// These pending paths still belong to the directory under a remounted disk.
  /// Keep them for retry but do not charge them to the visible volume.
  void set_hidden_removals(std::unordered_set<std::string> paths);

  /// Keep every row from each removal decision until protect_paths() or release_recordings(). The quota still
  /// counts their sizes.
  void protect_all_recordings();

  /// Drop the set of protect_paths() and the protection of protect_all_recordings().
  void release_recordings();

  /// Remove every row of @p recording_ids, protected or not, then release_recordings(), in one hold of the mutex. No
  /// store sees the protection gone while those rows still count.
  /// @throws the storage failure; the protection then stays, and no row changed, except with RosbagCommitInDoubt: the
  ///         rows may be gone
  RemovalOutcome forget_and_release(const std::vector<std::string> & recording_ids);

  /// Remove only the live links at @p paths, then release protection in the same hold.
  /// A basename may name a different recording under a moved storage path.
  RemovalOutcome forget_paths_and_release(const std::vector<std::string> & paths,
                                          const std::unordered_set<std::string> & keep_protected = {});

  /// Whether protect_paths() holds a path or protect_all_recordings() holds every one.
  bool holds_protection();

  /// Called before a newly captured recording is stored or staged for removal, outside the retention mutex.
  /// The startup storage check uses its path and creation time to distinguish new recordings from old rows.
  /// Set before capture starts and do not change it later; it must not throw.
  using StoreHook = std::function<void(const std::vector<RosbagFileInfo> & rows)>;
  void set_store_hook(StoreHook hook);
  void track_new_recording(const RosbagFileInfo & row);

  /// Like the store hook, installed before capture starts. Called outside the retention mutex
  /// after each store-time cap or quota decision so the next step sees the actual freed bytes.
  /// Without a consumer, store returns the plan in unlink_paths for the caller to execute.
  /// The consumer returns true only for a storage failure; a filesystem error
  /// still lets quota consider another eligible recording.
  using StoreRemover = std::function<bool(const FreedRecording &)>;
  void set_store_remover(StoreRemover remover);

  /// Install before any removal decision. Returns an identity remembered when
  /// the recording was opened or found on the verified storage volume. The
  /// callback only reads memory and may run under the retention mutex.
  using RemovalBinding = std::function<std::optional<std::string>(const std::string & path)>;
  void set_removal_binding(RemovalBinding binding);
  using UncertainRemovalHook = std::function<void(std::vector<FreedRecording>)>;
  void set_uncertain_removal_hook(UncertainRemovalHook hook);

  /// Priority of a stored recording: the highest priority of the faults it is linked to, 0
  /// unless kConfigured.
  /// @throws a storage failure
  int64_t recording_priority(const std::string & recording_id);

  /// recording_priority() of each of @p recording_ids, keyed by id. One read of the rosbag rows and
  /// one read per distinct fault code, however many recordings.
  /// @throws a storage failure
  std::unordered_map<std::string, int64_t> recording_priorities(const std::vector<std::string> & recording_ids);

  /// The priority and delete eligibility of each exact directory in @p paths, keyed by path: the status rule
  /// of decide_delete(), without its scope and protection checks. One read of the rosbag rows and one read per
  /// distinct fault code, however many recordings. A path with no row is not deletable.
  /// If supplied, remove released links from @p revalidate using the same read as the facts.
  /// @throws a storage failure
  std::unordered_map<std::string, RecordingListFacts>
  recording_list_facts(const std::vector<std::string> & paths, std::vector<RosbagFileInfo> * revalidate = nullptr,
                       std::set<std::string> * ambiguous_ids = nullptr);

  /// The first step of a delete of @p recording_id: in one hold of the mutex, read its rows and each linked
  /// fault. kNotFound when no row has the id or none of @p scope_fault_codes is linked to it; kStorageUnavailable
  /// when a read fails, scope matches multiple directories, a linked fault is not stored, or the recording is
  /// protected (protect_paths()); then
  /// kFaultActive when a linked fault is neither CLEARED nor HEALED. Logs a WARN for each kStorageUnavailable.
  /// Removes nothing. Never throws.
  DeleteDecision decide_delete(const std::string & recording_id, const std::vector<std::string> & scope_fault_codes);

  /// The last step of a delete: in one hold of the mutex, remove the rows of @p rows (a kDelete decision) that
  /// are still stored, in one change set. Logs a WARN for kStorageUnavailable and kInDoubt. Never throws.
  DeleteOutcome delete_recording(const DeleteDecision & decision);

  /// Whether a new recording for @p fault_code may start. Checked only in kDegraded and for a
  /// fault whose rule says over_quota: drop. Refused when the storage, less what the cap and the
  /// eviction would free, plus @p reserve_bytes is over the quota. A failed read admits it.
  /// @p pending lists recordings closed but not stored yet (path, estimated bytes). Each counts only
  /// while no stored row names its path, which is known only under the mutex.
  bool admits_new_recording(const std::string & fault_code, size_t reserve_bytes,
                            const std::vector<std::pair<std::string, size_t>> & pending = {});

  /// Store the rows of one recording. In one hold of the mutex: drop the rows of faults whose
  /// delete generation moved since @p joined and of faults the storage holds as cleared with a
  /// deleting clear or as healed with a deleting heal, apply the per-fault cap together with the
  /// insert. Then the quota, outside the hold, so a clear never waits for a sweep. With rules the
  /// cap of each fault code is its rule's max_bags and keep_first, and the hold also decides the
  /// quota: it may drop the new recording, and the evictions it picks by priority run after it. A
  /// code @p joined does not list is not checked for its delete generation. Each eviction first
  /// reads the total again and stops at the quota.
  /// Precondition: no stored row names the recording's path, except links that @p rows upsert.
  /// Precondition: every row carries `recording_id == rosbag_recording_id(file_path)`, not empty.
  /// `already_tracked` is true only when the caller notified the startup hook
  /// before an earlier recovery or discard decision for this same capture.
  /// Never throws.
  StoreOutcome store(std::vector<RosbagFileInfo> rows, const DeleteGenerations & joined = {},
                     bool already_tracked = false);

  /// The delete generation of @p fault_code: how many deleting clears, heals and startup
  /// reclassifications it had in this process. A code reads it when it joins a recording.
  /// Takes only the generation lock, so it never waits for a store in progress.
  uint64_t delete_generation(const std::string & fault_code);

  /// Evict whole recordings, oldest first, until the total is at or under @p max_bytes. Never
  /// evicts @p keep_recording_id or a protected recording. Holds the mutex only to copy the protection: each
  /// eviction is one atomic apply, and the total is read again before each one, so a removal by another thread
  /// lowers the evictions.
  /// @throws the first storage failure; the evictions before it stay applied
  /// @return The paths to unlink, in eviction order
  std::vector<std::string> evict_over_quota(size_t max_bytes, const std::string & keep_recording_id = {});

  /// The clear of @p fault_code, the only decision of it. It deletes on the on_cleared of the
  /// fault's rule in kConfigured, else on auto_cleanup and a max_bags of 1 (the fault's own rule in
  /// kConfigured, else max_bags_per_fault). Then it sets `deletes`, advances the code's delete
  /// generation and removes every row of the code (RemovalReason::kCleared). Only with valid rules
  /// (kConfigured) the decision reads the fault; a fault that cannot be read then: nothing is
  /// removed, one WARN, the outcome is empty. Without valid rules the clear default is decided
  /// without a read.
  /// @throws the storage failure of the removal, with the generation already advanced; no row
  ///         changed then, except with RosbagCommitInDoubt: the rows may be gone
  RemovalOutcome on_fault_cleared(const std::string & fault_code);

  /// The heal of @p fault_code: as on_fault_cleared(), deciding on the on_healed of the fault's rule
  /// in kConfigured, with RemovalReason::kHealed. Without valid rules it keeps, without a read.
  /// @throws as on_fault_cleared()
  RemovalOutcome on_fault_healed(const std::string & fault_code);

  /// A fault the startup turned from HEALED into CLEARED: as on_fault_cleared(), but only an
  /// on_cleared: delete its rule sets in kConfigured deletes. The clear default does not apply;
  /// without valid rules it keeps, without a read.
  /// @throws as on_fault_cleared()
  RemovalOutcome on_startup_reclassified(const std::string & fault_code);

  /// The status action of @p change on @p fault_code, only while the storage holds the fault in the
  /// status of @p change (CLEARED, or HEALED for kHealed). Re-reads the fault, then decides and
  /// removes as on_fault_cleared() or on_fault_healed(), the delete generation advanced. Any other
  /// status, or no such fault: nothing removed, the generation unchanged. The caller holds the core
  /// mutex, so no status change runs between the read and the removal.
  /// @throws a storage failure; no row changed then, except with RosbagCommitInDoubt
  RemovalOutcome apply_status_action_if_current(StatusChange change, const std::string & fault_code);

  /// Apply each code's current cap (max_bags, keep_first) to its stored recordings, as a store
  /// applies it, in one change set: a protected recording is neither counted nor removed. The freed
  /// directories carry RemovalReason::kCap.
  /// @throws a storage failure, a fault read included; no row changed then, except with
  ///         RosbagCommitInDoubt
  RemovalOutcome trim_to_caps(const std::vector<std::string> & fault_codes);

  /// Remove every row of a recording whose directory is gone.
  /// @throws the storage failure; no row changed then, except with RosbagCommitInDoubt: the rows
  ///         may be gone
  RemovalOutcome forget_recording(const std::string & recording_id);

  /// Remove only live links at @p path when its directory is gone.
  RemovalOutcome forget_path(const std::string & path);

  /// Atomically hide a just-published recording whose writer-bound directory
  /// was displaced while storage was applying its metadata.
  RemovalOutcome quarantine_displaced(const std::string & path);

  /// The age sweep at @p now_ns. Removes, in one change set, every link whose fault's age from its
  /// last FAILED report (last_occurred_ns) is over the max_age_sec of the fault's rule for its
  /// status. Only that fault's link goes: a shared recording keeps its other links. A link whose
  /// fault the storage does not hold is not aged. Returns at once with nothing unless kConfigured
  /// and a level sets a max age above 0. Two reads per pass: the rosbag rows and the faults.
  /// A storage failure: one WARN, nothing returned, `failed` set. RosbagCommitInDoubt: the same.
  /// Never throws.
  SweepOutcome sweep_expired(int64_t now_ns);

  /// One removal step of the free-space floor. Picks the first recording in the quota's eviction
  /// order (lowest priority, then cleared, healed, active, then unprotected before keep_first, then
  /// oldest) that @p scope allows, and removes every row of it in one change set. The priority limit
  /// is the priority of its own recording, or none when that is empty (the periodic pass). It leaves
  /// out other_device_paths, unremovable_paths and every recording other than its own created at or
  /// after own_created_at_ns at the limit, and takes its own recording only when no other candidate
  /// is left. One policy snapshot gives the limit and the order. An own recording no row names any
  /// more leaves no candidate.
  /// @return kRemoved with its directory, kNoCandidate when no candidate is left, or kFailed after
  ///         a storage failure or RosbagCommitInDoubt, logged with one WARN, no directory freed.
  /// Never throws.
  SpaceStep evict_one_for_space(const SpaceScope & scope);

  /// Whether a floor step for a new recording of @p fault_code would have a candidate, without removing
  /// it: a recording at most at the priority of the fault's rule, not in @p other_device_paths,
  /// @p unremovable_paths or @p missing_paths. One policy snapshot gives the priority and the order. A
  /// failed read answers true with one WARN. Never throws.
  bool has_space_candidate_for_fault(const std::string & fault_code, const std::set<std::string> & other_device_paths,
                                     const std::set<std::string> & unremovable_paths,
                                     const std::set<std::string> & missing_paths);

  /// Priorities of captures of @p fault_codes with @p severities in the capture queue, in order: the
  /// priority of each one's rule, all from one policy snapshot. 0 unless kConfigured. No storage
  /// call, no mutex, no log. Empty only when the result cannot be allocated.
  std::vector<int64_t> capture_priorities(const std::vector<std::string> & fault_codes,
                                          const std::vector<uint8_t> & severities) noexcept;

 private:
  struct Eviction {
    std::vector<FreedRecording> unlink_paths;
    size_t protected_bytes{0};  ///< Bytes of the skipped protected recordings the quota counts
  };

  struct FaultFacts;
  struct RecordingRank;
  struct QuotaDecision;
  struct SpaceCandidate;
  using FactsCache = std::unordered_map<std::string, FaultFacts>;

  /// The store without rules: quota eviction oldest first. Releases @p lock, held on entry, before the quota.
  StoreOutcome store_oldest_first(const std::vector<RosbagFileInfo> & rows, const RetentionPolicyState & state,
                                  FactsCache & cache, std::unique_lock<std::mutex> & lock);

  /// The store with rules (kConfigured) or in degrade (kDegraded). Releases @p lock, held on entry, before the
  /// evictions it decided.
  StoreOutcome store_ranked(const std::vector<RosbagFileInfo> & rows, const RetentionPolicyState & state,
                            FactsCache & cache, std::unique_lock<std::mutex> & lock);

  /// What the quota does with a new recording, decided before anything is applied.
  /// @throws a failure of a read the decision needs
  QuotaDecision decide_quota(const std::vector<RosbagFileInfo> & rows, const RosbagChangeSet & changes,
                             const RetentionPolicyState & state, FactsCache & cache);

  /// Apply @p changes of a store. Lists the directories with no live links in @p outcome.
  /// False when the apply throws: kInDoubt in @p outcome for RosbagCommitInDoubt, else kStoreFailed.
  bool apply_store(const RosbagChangeSet & changes, const std::unordered_map<std::string, std::string> & recording_ids,
                   StoreOutcome & outcome);

  /// Rule and status of a fault as the storage holds it now, read once per @p cache. A fault the
  /// storage does not hold counts as cleared with severity INFO. Without a policy the rule is the
  /// built-in one.
  /// @throws a storage failure, also for a read that failed earlier with the same @p cache
  FaultFacts fault_facts(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// The rank of a recording from the faults its rows link.
  RecordingRank rank_of(const RetentionPolicyState & state, const std::vector<std::string> & fault_codes,
                        FactsCache & cache);

  /// Whether @p path is the first recording of one of @p fault_codes whose rule keeps the first.
  /// @p first_path_by_code holds the first path of each code, from the rows before the decision.
  /// @throws a failure of a fault read
  bool kept_first(const RetentionPolicyState & state, const std::string & path,
                  const std::vector<std::string> & fault_codes,
                  const std::map<std::string, std::string> & first_path_by_code, FactsCache & cache);

  /// The priority of a stored recording under @p state: the highest priority of the faults it is linked to.
  /// Unset when no row names it. Expects mutex_ held.
  /// @throws a failure of a read
  std::optional<int64_t> stored_recording_priority(const RetentionPolicyState & state, const std::string & recording_id,
                                                   const std::string & path = "");

  /// The recordings the floor may delete at @p priority_limit within @p scope, in eviction order. Counts the
  /// protected rows left out in @p skipped. Expects mutex_ held.
  /// @throws a failure of a read
  std::vector<SpaceCandidate> space_candidates(const RetentionPolicyState & state, int64_t priority_limit,
                                               const SpaceScope & scope, size_t & skipped);

  /// The first recording of each fault code among @p rows (read oldest first) that are not protected: what
  /// keep_first keeps in the eviction order. Expects mutex_ held.
  std::map<std::string, std::string> first_paths(const std::vector<RosbagFileInfo> & rows) const;

  /// Whether protect_paths() or protect_all_recordings() holds @p path. Expects mutex_ held.
  bool is_protected(const std::string & path) const;

  /// The bytes of live @p rows the quota counts: the largest row per path, without protected recordings.
  /// Expects mutex_ held.
  size_t quota_bytes(const std::vector<RosbagFileInfo> & rows) const;

  /// The bytes of @p rows the quota counts, excluding recording IDs and, for pending rows only, exact hidden paths.
  size_t quota_bytes(const std::vector<RosbagFileInfo> & rows, const std::unordered_set<std::string> & outside,
                     const std::unordered_set<std::string> & hidden_paths = {}) const;

  /// The protection held when it was read, for a decision that runs after the hold.
  struct Protection {
    bool all{false};                                ///< protect_all_recordings()
    std::unordered_set<std::string> paths;          ///< protected against removal
    std::unordered_set<std::string> outside_quota;  ///< protected paths on a different volume
    std::unordered_set<std::string> hidden_paths;   ///< pending paths hidden under a returned disk
  };

  /// The stored bytes the quota counts using a stable protection snapshot.
  /// @throws a storage failure
  size_t quota_total(const Protection & protection) const;

  /// A copy of the protection. Expects mutex_ held. Protection only shrinks after startup, so the copy holds every
  /// recording protected while it is used.
  Protection protection() const;

  /// Returns true if any committed removal could not read or write storage.
  bool dispatch_removals(std::vector<FreedRecording> & paths, Protection & protection) const;

  /// One DEBUG line with the protected rows @p decision skipped, only while a set is held. Expects mutex_ held.
  void log_protected(const char * decision, size_t skipped) const;

  /// Whether a clear of @p fault_code deletes its recordings (on_fault_cleared). Expects mutex_ held.
  /// @throws a failure of the fault read
  bool clear_deletes(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// Whether a heal of @p fault_code deletes its recordings (on_fault_healed). Expects mutex_ held.
  /// @throws a failure of the fault read
  bool heal_deletes(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// Whether @p change of @p fault_code deletes its recordings. Expects mutex_ held.
  /// @throws a failure of the fault read
  bool change_deletes(const RetentionPolicyState & state, StatusChange change, const std::string & fault_code,
                      FactsCache & cache);

  /// on_fault_cleared(), on_fault_healed() and on_startup_reclassified().
  RemovalOutcome on_status_change(StatusChange change, const std::string & fault_code);

  /// Advance the delete generation of @p fault_code and remove every row of it. Expects mutex_ held.
  /// @throws the storage failure of the removal, with the generation already advanced
  RemovalOutcome delete_recordings_of(StatusChange change, const std::string & fault_code);

  /// Whether a clear deletes: @p on_cleared when set, else auto_cleanup with a cap of exactly 1.
  bool clear_decision(const std::optional<StatusAction> & on_cleared, size_t cap) const;

  /// Takes generations_mutex_.
  uint64_t generation_of(const std::string & fault_code) const;

  /// Log a failed read of @p fault_code once per @p cache: the row check and the cap of one store
  /// share the line.
  void warn_unreadable(const RetentionPolicyState & state, const std::string & fault_code, const std::string & error,
                       FactsCache & cache);

  /// Whether a fault keeps its row: false only when the storage holds it as cleared and its clear
  /// deletes its recordings, or as healed and its heal deletes them. A fault that cannot be read
  /// keeps its row.
  bool row_still_wanted(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// The insert and the per-fault cap removals of @p rows, as one change set. The codes of @p rows
  /// and then @p trim_codes are capped, each once. In kConfigured each fault code takes the cap of
  /// its rule, a code whose fault cannot be read is not capped, and with @p store_logs the store's
  /// warnings are logged. A protected row is neither counted nor removed; a store or a trim logs the
  /// skipped count at DEBUG. Fills @p recording_ids with the recording id of every path it read or
  /// was given.
  /// @throws a failure of the cap read
  RosbagChangeSet cap_changes(const std::vector<RosbagFileInfo> & rows, const RetentionPolicyState & state,
                              FactsCache & cache, bool store_logs,
                              std::unordered_map<std::string, std::string> & recording_ids,
                              const std::vector<std::string> & trim_codes = {});

  /// Quota eviction, without the mutex: @p protection is the copy read under it. @p out holds what was applied, also
  /// when this throws.
  void evict(size_t max_bytes, const std::string & keep_recording_id, const std::string & keep_path,
             Protection & protection, Eviction & out);

  /// Apply @p changes and count @p rows as removed. Each freed path takes its recording id from
  /// @p rows and the reason @p reason.
  RemovalOutcome remove(const std::vector<RosbagFileInfo> & rows, const RosbagChangeSet & changes,
                        RemovalReason reason);

  RosbagApplyResult apply(const RosbagChangeSet & changes,
                          const std::unordered_set<std::string> * known_unbound = nullptr);
  std::atomic<uint64_t> removal_revision_{0};
  FaultStorage & storage_;
  const RosbagRetentionLimits limits_;
  LogSink & log_sink_;
  const std::string logger_name_;
  std::shared_ptr<const RetentionPolicyState> state_;  ///< Only through std::atomic_load / std::atomic_store
  std::mutex mutex_;
  /// Leaf lock of delete_generations_, taken alone or under mutex_.
  mutable std::mutex generations_mutex_;
  /// One entry per fault code that had a delete action. Guarded by generations_mutex_; only looked up by code.
  std::unordered_map<std::string, uint64_t> delete_generations_;
  /// Recordings no removal decision removes. Guarded by mutex_.
  std::unordered_set<std::string> protected_;
  std::unordered_set<std::string> outside_quota_;
  std::unordered_set<std::string> hidden_removals_;  ///< Exact pending paths, never recording IDs
  /// Set by protect_all_recordings(). Guarded by mutex_.
  bool protect_all_{false};
  StoreHook store_hook_;
  StoreRemover store_remover_;
  RemovalBinding removal_binding_;
  UncertainRemovalHook uncertain_removal_hook_;
};

}  // namespace ros2_medkit_fault_manager::core
