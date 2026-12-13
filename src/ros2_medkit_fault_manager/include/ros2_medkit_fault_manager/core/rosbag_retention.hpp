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

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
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
  bool auto_cleanup{true};                       ///< A cleared fault loses its recordings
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
  kCap,      ///< The per-fault cap (max_bags)
  kQuota,    ///< The quota (max_total_storage_mb)
  kCleared,  ///< The fault was cleared (auto_cleanup with a max_bags of 1)
  kStale,    ///< The directory was already missing
};

/// A directory no row names any more: the caller removes it and logs the removal.
struct FreedRecording {
  std::string path;
  std::string recording_id;
  RemovalReason reason{RemovalReason::kCap};
};

enum class StoreResult {
  kStored,            ///< The rows were applied. Also when the cap removed every new row.
  kAllFaultsCleared,  ///< Every fault of the recording is cleared. Nothing was stored.
  kStoreFailed,       ///< The cap read or the insert failed. Nothing was stored.
  kDroppedOverQuota,  ///< The recording does not fit the quota. Nothing was stored; the caller removes the bag.
  kInDoubt,           ///< The rows may or may not be stored (RosbagCommitInDoubt); the caller keeps the bag.
};

struct StoreOutcome {
  enum class DropReason {
    kNone,
    kOverQuotaDrop,  ///< over_quota: drop of the recording's rule
    kDegradedQuota,  ///< Invalid configuration: the quota is a hard stop
  };

  StoreResult result{StoreResult::kStored};
  DropReason drop_reason{DropReason::kNone};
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
};

/// Every rosbag retention decision of the fault manager, on FaultStorage::apply_rosbag_changes().
///
/// Each public method holds one mutex for its whole decision, except the quota sweep: it holds
/// none, and each eviction is one atomic apply. Lock order: the caller's outer locks -> this
/// mutex -> the storage's own lock. Under it only storage calls and logging run: no other lock and
/// no file system call. Nothing here unlinks a file or logs a removal. Each method returns the
/// directories the caller removes, with the reason it logs after each removal.
class RosbagRetention {
 public:
  RosbagRetention(FaultStorage & storage, RosbagRetentionLimits limits, LogSink & log_sink, std::string logger_name);

  RosbagRetention(const RosbagRetention &) = delete;
  RosbagRetention & operator=(const RosbagRetention &) = delete;
  RosbagRetention(RosbagRetention &&) = delete;
  RosbagRetention & operator=(RosbagRetention &&) = delete;
  ~RosbagRetention() = default;

  /// Publish the rules. @p policy is null unless @p mode is kConfigured. Safe to call while
  /// decisions run: each decision uses the snapshot it loaded.
  void set_policy(RetentionMode mode, std::shared_ptr<const RetentionPolicy> policy);

  /// Priority of a stored recording: the highest priority of the faults it is linked to, 0
  /// unless kConfigured.
  /// @throws a storage failure
  int64_t recording_priority(const std::string & recording_id);

  /// recording_priority() of each of @p recording_ids, keyed by id. One read of the rosbag rows and
  /// one read per distinct fault code, however many recordings.
  /// @throws a storage failure
  std::unordered_map<std::string, int64_t> recording_priorities(const std::vector<std::string> & recording_ids);

  /// Whether a new recording for @p fault_code may start. Checked only in kDegraded and for a
  /// fault whose rule says over_quota: drop. Refused when the storage, less what the cap and the
  /// eviction would free, plus @p reserve_bytes is over the quota. A failed read admits it.
  /// @p pending lists recordings closed but not stored yet (path, estimated bytes). Each counts only
  /// while no stored row names its path, which is known only under the mutex.
  bool admits_new_recording(const std::string & fault_code, size_t reserve_bytes,
                            const std::vector<std::pair<std::string, size_t>> & pending = {});

  /// Store the rows of one recording. In one hold of the mutex: drop the rows of faults the
  /// storage holds as cleared, apply the per-fault cap together with the insert. Then the quota,
  /// outside the hold, so a clear never waits for a sweep. With rules the cap of each fault code is
  /// its rule's max_bags and keep_first, and the hold also decides the quota: it may drop the new
  /// recording, and the evictions it picks by priority run after it.
  /// Each eviction first reads the total again and stops at the quota.
  /// Precondition: no stored row names the recording's path, except links that @p rows upsert.
  /// Precondition: every row carries `recording_id == rosbag_recording_id(file_path)`, not empty.
  /// Never throws.
  StoreOutcome store(std::vector<RosbagFileInfo> rows);

  /// Evict whole recordings, oldest first, until the total is at or under @p max_bytes. Never
  /// evicts @p keep_recording_id. Holds no mutex: each eviction is one atomic apply, and the total
  /// is read again before each one, so a removal by another thread lowers the evictions.
  /// @throws the first storage failure; the evictions before it stay applied
  /// @return The paths to unlink, in eviction order
  std::vector<std::string> evict_over_quota(size_t max_bytes, const std::string & keep_recording_id = {});

  /// Whether a clear of @p fault_code deletes its recordings: auto_cleanup and a max_bags of 1. The
  /// max_bags is the fault's own rule in kConfigured, else max_bags_per_fault. False when the fault
  /// cannot be read. Never throws.
  bool deletes_recordings_on_clear(const std::string & fault_code);

  /// Remove every row of @p fault_code. The caller decides whether a clear removes recordings.
  /// @throws the storage failure; no row changed then, except with RosbagCommitInDoubt: the rows
  ///         may be gone
  RemovalOutcome on_fault_cleared(const std::string & fault_code);

  /// Remove every row of a recording whose directory is gone.
  /// @throws the storage failure; no row changed then, except with RosbagCommitInDoubt: the rows
  ///         may be gone
  RemovalOutcome forget_recording(const std::string & recording_id);

 private:
  struct Eviction {
    std::vector<FreedRecording> unlink_paths;
  };

  struct FaultFacts;
  struct RecordingRank;
  struct QuotaDecision;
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

  /// Apply @p changes of a store. Lists the directories no row names any more in @p outcome.
  /// False when the apply throws: kInDoubt in @p outcome for RosbagCommitInDoubt, else kStoreFailed.
  bool apply_store(const std::vector<RosbagFileInfo> & rows, const RosbagChangeSet & changes,
                   const std::unordered_map<std::string, std::string> & recording_ids, StoreOutcome & outcome);

  /// Rule and status of a fault as the storage holds it now, read once per @p cache. A fault the
  /// storage does not hold counts as cleared with severity INFO. Without a policy the rule is the
  /// built-in one.
  /// @throws a storage failure, also for a read that failed earlier with the same @p cache
  FaultFacts fault_facts(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// The rank of a recording from the faults its rows link.
  RecordingRank rank_of(const RetentionPolicyState & state, const std::vector<std::string> & fault_codes,
                        FactsCache & cache);

  /// Whether a clear of @p fault_code deletes its recordings (deletes_recordings_on_clear).
  /// Expects mutex_ held.
  /// @throws a failure of the fault read
  bool clear_deletes(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// Log a failed read of @p fault_code once per @p cache: the row check and the cap of one store
  /// share the line.
  void warn_unreadable(const RetentionPolicyState & state, const std::string & fault_code, const std::string & error,
                       FactsCache & cache);

  /// Whether a fault keeps its row: false only when its clear deletes its recordings and the
  /// storage holds it as cleared. A fault that cannot be read keeps its row.
  bool row_still_wanted(const RetentionPolicyState & state, const std::string & fault_code, FactsCache & cache);

  /// The insert and the per-fault cap removals of @p rows, as one change set. In kConfigured each
  /// fault code takes the cap of its rule, a code whose fault cannot be read is not capped, and
  /// with @p store_logs the store's warnings are logged. Fills @p recording_ids with the recording
  /// id of every path it read or was given.
  /// @throws a failure of the cap read
  RosbagChangeSet cap_changes(const std::vector<RosbagFileInfo> & rows, const RetentionPolicyState & state,
                              FactsCache & cache, bool store_logs,
                              std::unordered_map<std::string, std::string> & recording_ids);

  /// Quota eviction, as evict_over_quota(). @p out holds what was applied, also when this throws.
  void evict(size_t max_bytes, const std::string & keep_recording_id, Eviction & out);

  /// Apply @p changes and count @p rows as removed. Each freed path takes its recording id from
  /// @p rows and the reason @p reason.
  RemovalOutcome remove(const std::vector<RosbagFileInfo> & rows, const RosbagChangeSet & changes,
                        RemovalReason reason);

  FaultStorage & storage_;
  const RosbagRetentionLimits limits_;
  LogSink & log_sink_;
  const std::string logger_name_;
  std::shared_ptr<const RetentionPolicyState> state_;  ///< Only through std::atomic_load / std::atomic_store
  std::mutex mutex_;
};

}  // namespace ros2_medkit_fault_manager::core
