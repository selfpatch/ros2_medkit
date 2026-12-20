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

#include "ros2_medkit_fault_manager/core/rosbag_retention.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace ros2_medkit_fault_manager::core {

namespace {

/// Append @p freed to @p out, skipping a path already listed.
void append_unique(std::vector<FreedRecording> & out, const std::vector<FreedRecording> & freed) {
  for (const auto & entry : freed) {
    const bool listed = std::any_of(out.begin(), out.end(), [&entry](const FreedRecording & known) {
      return known.path == entry.path;
    });
    if (!listed) {
      out.push_back(entry);
    }
  }
}

void keep_live_links(std::vector<RosbagFileInfo> & rows, const std::vector<RosbagFileInfo> & current) {
  std::set<std::tuple<std::string, std::string, std::string>> live;
  for (const auto & row : current) {
    live.emplace(row.fault_code, row.file_path, row.directory_identity);
  }
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [&](const auto & row) {
                              return live.count({row.fault_code, row.file_path, row.directory_identity}) == 0;
                            }),
             rows.end());
}

/// The freed recordings of @p paths, each with its recording id from @p recording_ids.
std::vector<FreedRecording> freed(const RosbagApplyResult & applied,
                                  const std::unordered_map<std::string, std::string> & recording_ids,
                                  RemovalReason reason) {
  std::vector<FreedRecording> out;
  out.reserve(applied.orphaned_paths.size());
  for (const auto & path : applied.orphaned_paths) {
    const auto known = recording_ids.find(path);
    const std::string id =
        known != recording_ids.end() && !known->second.empty() ? known->second : rosbag_recording_id(path);
    const auto binding = applied.bound_removals.find(path);
    out.push_back({path, id, reason, binding == applied.bound_removals.end() ? "" : binding->second});
  }
  return out;
}

bool is_empty(const RosbagChangeSet & changes) {
  return changes.insert.empty() && changes.pending_insert.empty() && changes.remove.empty() &&
         changes.remove_recordings.empty();
}

/// Remove only links belonging to this directory. Recording ids are basenames and
/// may name another directory on a different storage path.
RosbagChangeSet removal_for_path(FaultStorage & storage, const std::string & path) {
  RosbagChangeSet changes;
  changes.defer_removal = true;
  for (const auto & row : storage.get_rosbag_files_by_recording(rosbag_recording_id(path))) {
    if (row.file_path == path) {
      changes.remove.push_back({row.fault_code, row.file_path});
    }
  }
  return changes;
}

constexpr int kStatusCleared = 0;
constexpr int kStatusHealed = 1;
constexpr int kStatusActive = 2;

int status_rank(const std::string & status) {
  if (status == fd::fault_status::kPrefailed || status == fd::fault_status::kPrepassed ||
      status == fd::fault_status::kConfirmed) {
    return kStatusActive;
  }
  return status == fd::fault_status::kHealed ? kStatusHealed : kStatusCleared;
}

int status_rank(const std::optional<fd::FaultRecord> & fault) {
  return fault.has_value() ? status_rank(fault->status) : kStatusCleared;
}

constexpr int64_t kNsPerSec = 1'000'000'000;

int64_t sub_saturating(int64_t a, int64_t b) {
  if (b > 0 && a < std::numeric_limits<int64_t>::min() + b) {
    return std::numeric_limits<int64_t>::min();
  }
  if (b < 0 && a > std::numeric_limits<int64_t>::max() + b) {
    return std::numeric_limits<int64_t>::max();
  }
  return a - b;
}

/// The stored rows as they are after @p changes, ordered as the backends order them.
std::vector<RosbagFileInfo> rows_after(std::vector<RosbagFileInfo> rows, const RosbagChangeSet & changes) {
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [&changes](const RosbagFileInfo & row) {
                              const bool by_link = std::any_of(
                                  changes.remove.begin(), changes.remove.end(), [&row](const RosbagLink & link) {
                                    return link.fault_code == row.fault_code && link.file_path == row.file_path;
                                  });
                              const bool by_recording =
                                  std::find(changes.remove_recordings.begin(), changes.remove_recordings.end(),
                                            row.recording_id) != changes.remove_recordings.end();
                              return by_link || by_recording;
                            }),
             rows.end());
  for (const auto & in : changes.insert) {
    auto same_link = std::find_if(rows.begin(), rows.end(), [&in](const RosbagFileInfo & row) {
      return row.fault_code == in.fault_code && row.file_path == in.file_path;
    });
    if (same_link != rows.end()) {
      *same_link = in;
    } else {
      rows.push_back(in);
    }
  }
  std::stable_sort(rows.begin(), rows.end(), [](const RosbagFileInfo & a, const RosbagFileInfo & b) {
    return a.created_at_ns < b.created_at_ns;
  });
  return rows;
}

/// The storage's own rule: the largest row of a path counts, once.
std::map<std::string, size_t> bytes_by_path(const std::vector<RosbagFileInfo> & rows) {
  std::map<std::string, size_t> bytes;
  for (const auto & row : rows) {
    auto & largest = bytes[row.file_path];
    largest = std::max(largest, row.size_bytes);
  }
  return bytes;
}

/// A fault read that failed earlier in the same decision.
class CachedReadFailure : public std::runtime_error {
 public:
  CachedReadFailure(const std::string & error, bool reported) : std::runtime_error(error), reported_(reported) {
  }

  /// The store has logged the failure (warn_unreadable).
  bool reported() const {
    return reported_;
  }

 private:
  bool reported_;
};

}  // namespace

bool age_exceeds(int64_t now_ns, int64_t last_failed_ns, int64_t limit_sec) {
  if (limit_sec <= 0) {
    return false;
  }
  const int64_t age_ns = sub_saturating(now_ns, last_failed_ns);
  // In whole seconds, so no limit is converted to ns and none can overflow.
  return age_ns >= 0 && age_ns / kNsPerSec > limit_sec;
}

struct RosbagRetention::FaultFacts {
  int64_t priority{0};
  OverQuota over_quota{OverQuota::kKeep};
  size_t cap{0};  ///< The rule's max_bags, else max_bags_per_fault. 0 = no cap
  bool keep_first{false};
  StatusAction on_healed{StatusAction::kKeep};
  std::optional<StatusAction> on_cleared;  ///< Unset: the clear default applies
  int status{kStatusCleared};
  bool stored{false};      ///< The storage holds the fault
  bool cleared{false};     ///< The storage holds the fault as CLEARED
  bool closed{false};      ///< The storage holds the fault as CLEARED or HEALED, the states a delete accepts
  std::string read_error;  ///< Set when the read failed: the facts are not known
  bool warned{false};      ///< The store has logged the failed read
};

struct RosbagRetention::RecordingRank {
  int64_t priority{0};
  OverQuota over_quota{OverQuota::kKeep};
  int status{kStatusCleared};
};

struct RosbagRetention::SpaceCandidate {
  std::string path;
  std::string recording_id;
  int64_t created_at_ns{0};       ///< Of the recording's first row
  std::vector<RosbagLink> links;  ///< Every row of the recording
};

struct RosbagRetention::QuotaDecision {
  bool drop{false};
  StoreOutcome::DropReason reason{StoreOutcome::DropReason::kNone};
  size_t recording_bytes{0};
  bool check_remaining{false};
  bool drop_if_over{false};
  int64_t priority{0};
  struct Victim {
    std::string recording_id;
    std::string path;
  };
  std::vector<Victim> evict;  ///< In eviction order
};

RosbagRetention::RosbagRetention(FaultStorage & storage, RosbagRetentionLimits limits, LogSink & log_sink,
                                 std::string logger_name)
  : storage_(storage)
  , limits_(limits)
  , log_sink_(log_sink)
  , logger_name_(std::move(logger_name))
  , state_(std::make_shared<const RetentionPolicyState>()) {
}

RosbagApplyResult RosbagRetention::apply(const RosbagChangeSet & changes,
                                         const std::unordered_set<std::string> * known_unbound) {
  if (changes.remove.empty() && changes.remove_recordings.empty() && changes.pending_insert.empty()) {
    return storage_.apply_rosbag_changes(changes);
  }
  RosbagChangeSet bound = changes;
  if (changes.defer_removal && removal_binding_) {
    const auto bind = [&](const std::string & path) {
      if (bound.bound_removals.count(path) == 0) {
        if (known_unbound && known_unbound->count(path) != 0) {
          return;
        }
        // A remount may make the worker rediscover a different directory at
        // this name. The identity saved by the writer owns the live row.
        std::optional<std::string> persisted;
        for (const auto & row : storage_.get_rosbag_files_by_recording(rosbag_recording_id(path))) {
          if (row.file_path != path || row.directory_identity.empty()) {
            continue;
          }
          if (persisted && *persisted != row.directory_identity) {
            throw std::runtime_error("recording links have conflicting directory identities");
          }
          persisted = row.directory_identity;
        }
        if (persisted) {
          bound.bound_removals.emplace(path, *persisted);
          return;
        }
        const auto identity = removal_binding_(path);
        if (identity && !identity->empty()) {
          bound.bound_removals.emplace(path, *identity);
        }
      }
    };
    for (const auto & link : changes.remove) {
      bind(link.file_path);
    }
    for (const auto & row : changes.pending_insert) {
      bind(row.file_path);
    }
  }
  // Every committed link removal invalidates listing facts, including metadata-only
  // stale cleanup. Publish before the worker can touch a directory; include an uncertain commit.
  try {
    auto result = storage_.apply_rosbag_changes(bound);
    result.bound_removals = std::move(bound.bound_removals);
    ++removal_revision_;
    return result;
  } catch (const RosbagCommitInDoubt &) {
    ++removal_revision_;
    if (uncertain_removal_hook_) {
      std::vector<FreedRecording> retries;
      for (const auto & [path, identity] : bound.bound_removals) {
        if (!identity.empty()) {
          retries.push_back({path, rosbag_recording_id(path), RemovalReason::kRetry, identity, true});
        }
      }
      uncertain_removal_hook_(std::move(retries));
    }
    throw;
  }
}

void RosbagRetention::discard_released(uint64_t revision, std::vector<RosbagFileInfo> & rows) const {
  if (rows.empty() || revision == removal_revision()) {
    return;
  }
  keep_live_links(rows, storage_.get_all_rosbag_files());
}

void RosbagRetention::set_policy(RetentionMode mode, std::shared_ptr<const RetentionPolicy> policy) {
  auto state = std::make_shared<RetentionPolicyState>();
  state->mode = mode;
  state->policy = mode == RetentionMode::kConfigured ? std::move(policy) : nullptr;
  std::shared_ptr<const RetentionPolicyState> published = std::move(state);
  std::atomic_store(&state_, std::move(published));
}

std::shared_ptr<const RetentionPolicyState> RosbagRetention::policy_state() const {
  return std::atomic_load(&state_);
}

size_t RosbagRetention::cap_under(const RetentionPolicyState & state, const std::string & fault_code,
                                  uint8_t severity) const {
  if (state.mode == RetentionMode::kDegraded) {
    return 0;  // As cap_changes: degrade applies no cap.
  }
  if (state.mode != RetentionMode::kConfigured || !state.policy) {
    return limits_.max_bags_per_fault;
  }
  return state.policy->resolve(fault_code, severity).max_bags.value_or(limits_.max_bags_per_fault);
}

bool RosbagRetention::deletes_under(const RetentionPolicyState & state, StatusChange change,
                                    const std::string & fault_code, uint8_t severity) const {
  if (state.mode == RetentionMode::kDegraded) {
    return false;  // As clear_deletes: degrade deletes on no status change.
  }
  if (state.mode != RetentionMode::kConfigured || !state.policy) {
    return change == StatusChange::kCleared && clear_decision(std::nullopt, limits_.max_bags_per_fault);
  }
  const ResolvedRule rule = state.policy->resolve(fault_code, severity);
  switch (change) {
    case StatusChange::kCleared:
      return clear_decision(rule.on_cleared, rule.max_bags.value_or(limits_.max_bags_per_fault));
    case StatusChange::kHealed:
      return rule.on_healed == StatusAction::kDelete;
    case StatusChange::kReclassified:
      return rule.on_cleared == StatusAction::kDelete;
  }
  return false;
}

bool RosbagRetention::clear_decision(const std::optional<StatusAction> & on_cleared, size_t cap) const {
  if (on_cleared) {
    return *on_cleared == StatusAction::kDelete;
  }
  // The default: only a cap of exactly 1 loses its recording on a clear, a longer history is kept.
  return limits_.auto_cleanup && cap == 1;
}

void RosbagRetention::protect_paths(std::unordered_set<std::string> paths,
                                    std::unordered_set<std::string> outside_quota) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & path : outside_quota) {
    if (paths.count(path) == 0) {
      throw std::invalid_argument("outside-quota path must be protected");
    }
  }
  protected_ = std::move(paths);
  outside_quota_ = std::move(outside_quota);
  protect_all_ = false;
}

void RosbagRetention::set_hidden_removals(std::unordered_set<std::string> paths) {
  std::lock_guard<std::mutex> lock(mutex_);
  hidden_removals_ = std::move(paths);
}

void RosbagRetention::protect_all_recordings() {
  std::lock_guard<std::mutex> lock(mutex_);
  protect_all_ = true;
}

void RosbagRetention::release_recordings() {
  std::lock_guard<std::mutex> lock(mutex_);
  protected_.clear();
  outside_quota_.clear();
  protect_all_ = false;
}

bool RosbagRetention::holds_protection() {
  std::lock_guard<std::mutex> lock(mutex_);
  return protect_all_ || !protected_.empty();
}

void RosbagRetention::set_store_hook(StoreHook hook) {
  store_hook_ = std::move(hook);
}

void RosbagRetention::track_new_recording(const RosbagFileInfo & row) {
  if (store_hook_) {
    store_hook_(std::vector<RosbagFileInfo>{row});
  }
}

void RosbagRetention::set_store_remover(StoreRemover remover) {
  store_remover_ = std::move(remover);
}

void RosbagRetention::set_removal_binding(RemovalBinding binding) {
  removal_binding_ = std::move(binding);
}

void RosbagRetention::set_uncertain_removal_hook(UncertainRemovalHook hook) {
  uncertain_removal_hook_ = std::move(hook);
}

bool RosbagRetention::dispatch_removals(std::vector<FreedRecording> & paths, Protection & protection) const {
  if (store_remover_) {
    bool storage_failed = false;
    for (const auto & recording : paths) {
      const bool failed = store_remover_(recording);
      storage_failed = storage_failed || failed;
    }
    paths.clear();
    return storage_failed;
  } else {
    // When returning a plan, project only this plan's savings. Previously failed unlinks still count.
    for (const auto & recording : paths) {
      protection.hidden_paths.insert(recording.path);
    }
  }
  return false;
}

std::map<std::string, std::string> RosbagRetention::first_paths(const std::vector<RosbagFileInfo> & rows) const {
  std::map<std::string, std::string> first_path_by_code;
  for (const auto & row : rows) {
    // A protected recording is kept anyway; keep_first ranks the first of the others.
    if (!is_protected(row.file_path)) {
      first_path_by_code.emplace(row.fault_code, row.file_path);
    }
  }
  return first_path_by_code;
}

bool RosbagRetention::is_protected(const std::string & path) const {
  return protect_all_ || protected_.count(path) != 0;
}

size_t RosbagRetention::quota_bytes(const std::vector<RosbagFileInfo> & rows) const {
  return quota_bytes(rows, outside_quota_);
}

size_t RosbagRetention::quota_bytes(const std::vector<RosbagFileInfo> & rows,
                                    const std::unordered_set<std::string> & outside,
                                    const std::unordered_set<std::string> & hidden_paths) const {
  std::map<std::string, size_t> bytes;
  for (const auto & row : rows) {
    if (outside.count(row.file_path) == 0 && hidden_paths.count(row.file_path) == 0) {
      auto & largest = bytes[row.file_path];
      largest = std::max(largest, row.size_bytes);
    }
  }
  size_t total = 0;
  for (const auto & entry : bytes) {
    total += entry.second;
  }
  return total;
}

size_t RosbagRetention::quota_total(const Protection & protection) const {
  if (protection.outside_quota.empty() && protection.hidden_paths.empty()) {
    return storage_.get_total_rosbag_storage_bytes();
  }
  const auto inventory = storage_.rosbag_inventory();
  return quota_bytes(inventory.live, protection.outside_quota) +
         quota_bytes(inventory.pending, {}, protection.hidden_paths);
}

RosbagRetention::Protection RosbagRetention::protection() const {
  return {protect_all_, protected_, outside_quota_, hidden_removals_};
}

void RosbagRetention::log_protected(const char * decision, size_t skipped) const {
  if (protect_all_ || !protected_.empty()) {
    logf(log_sink_, LogLevel::kDebug, logger_name_, "%s: skipped %zu protected rosbag row(s)", decision, skipped);
  }
}

StoreOutcome RosbagRetention::store(std::vector<RosbagFileInfo> rows, const DeleteGenerations & joined,
                                    bool already_tracked) {
  for ([[maybe_unused]] const auto & row : rows) {
    assert(!row.recording_id.empty() && row.recording_id == rosbag_recording_id(row.file_path));
  }
  if (store_hook_ && !already_tracked) {
    store_hook_(rows);
  }
  StoreOutcome outcome;
  std::unique_lock<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  // Each fault is read once for the whole decision: its clear default, its cap and its rank.
  FactsCache cache;

  // A delete action after the code joined the recording releases its row, also when the fault
  // failed again since. A clear or a heal with delete either shows here as the fault's status, or
  // its removal waits for this mutex and takes the rows.
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [this, &state, &cache, &joined](const RosbagFileInfo & row) {
                              const auto read = joined.find(row.fault_code);
                              if (read != joined.end() && read->second != generation_of(row.fault_code)) {
                                logf(log_sink_, LogLevel::kDebug, logger_name_,
                                     "Not storing the row of fault '%s' for '%s': a delete action ran after it "
                                     "joined the recording",
                                     row.fault_code.c_str(), row.recording_id.c_str());
                                return true;
                              }
                              return !row_still_wanted(*state, row.fault_code, cache);
                            }),
             rows.end());
  if (rows.empty()) {
    outcome.result = StoreResult::kAllFaultsCleared;
    return outcome;
  }

  if (state->mode == RetentionMode::kUnconfigured) {
    return store_oldest_first(rows, *state, cache, lock);
  }
  return store_ranked(rows, *state, cache, lock);
}

StoreOutcome RosbagRetention::store_oldest_first(const std::vector<RosbagFileInfo> & rows,
                                                 const RetentionPolicyState & state, FactsCache & cache,
                                                 std::unique_lock<std::mutex> & lock) {
  StoreOutcome outcome;
  RosbagChangeSet changes;
  std::unordered_map<std::string, std::string> recording_ids;
  try {
    changes = cap_changes(rows, state, cache, true, recording_ids);
  } catch (const std::exception & e) {
    outcome.result = StoreResult::kStoreFailed;
    outcome.error = e.what();
    return outcome;
  } catch (...) {
    outcome.result = StoreResult::kStoreFailed;
    outcome.error = "unknown exception";
    return outcome;
  }
  if (!apply_store(changes, recording_ids, outcome)) {
    return outcome;
  }

  // The quota runs after the hold. Each eviction is one atomic apply, so a clear may land between two:
  // a clear waits for the check, the cap and the insert, never for a sweep.
  Protection protection = this->protection();
  lock.unlock();
  if (dispatch_removals(outcome.unlink_paths, protection)) {
    outcome.quota_failed = true;
    outcome.error = "a cap removal could not update storage";
    return outcome;
  }
  if (!outcome.new_rows_stored) {
    // The incoming path lost every cap link. Its pending bytes still count,
    // but no live recording should be evicted to make room for it.
    return outcome;
  }
  const std::string & bag_path = rows.front().file_path;
  const std::string & keep_recording_id = rows.front().recording_id;
  Eviction eviction;
  try {
    try {
      evict(limits_.max_total_bytes, {}, bag_path, protection, eviction);
    } catch (...) {
      append_unique(outcome.unlink_paths, eviction.unlink_paths);
      throw;
    }
    append_unique(outcome.unlink_paths, eviction.unlink_paths);
    // Everything older is gone by now, except protected recordings: they and the kept one are what is over.
    if (!keep_recording_id.empty() && quota_total(protection) > limits_.max_total_bytes) {
      if (!storage_.get_pending_rosbag_removals().empty()) {
        logf(log_sink_, LogLevel::kWarn, logger_name_,
             "Recording '%s' kept over snapshots.rosbag.max_total_storage_mb (%zu MB) with removals pending",
             keep_recording_id.c_str(), limits_.max_total_bytes / (1024 * 1024));
      } else if (eviction.protected_bytes == 0) {
        logf(log_sink_, LogLevel::kWarn, logger_name_,
             "Recording '%s' alone exceeds snapshots.rosbag.max_total_storage_mb (%zu MB); it is kept, and the "
             "storage stays over the limit until a newer recording replaces it",
             keep_recording_id.c_str(), limits_.max_total_bytes / (1024 * 1024));
      } else {
        logf(log_sink_, LogLevel::kWarn, logger_name_,
             "Recording '%s' is kept over snapshots.rosbag.max_total_storage_mb (%zu MB): %zu bytes of the total are "
             "recordings the rosbag storage check keeps until it runs",
             keep_recording_id.c_str(), limits_.max_total_bytes / (1024 * 1024), eviction.protected_bytes);
      }
    }
  } catch (const std::exception & e) {
    outcome.quota_failed = true;
    outcome.error = e.what();
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Failed to enforce the rosbag storage limit after storing '%s': %s",
         bag_path.c_str(), e.what());
  } catch (...) {
    outcome.quota_failed = true;
    outcome.error = "unknown exception";
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Failed to enforce the rosbag storage limit after storing '%s': unknown exception", bag_path.c_str());
  }
  return outcome;
}

bool RosbagRetention::apply_store(const RosbagChangeSet & changes,
                                  const std::unordered_map<std::string, std::string> & recording_ids,
                                  StoreOutcome & outcome) {
  try {
    if (!is_empty(changes)) {
      outcome.unlink_paths = freed(apply(changes), recording_ids, RemovalReason::kCap);
    }
  } catch (const RosbagCommitInDoubt & e) {
    // The caller logs it: the bag stays, and no eviction runs on rows that may not exist.
    outcome.result = StoreResult::kInDoubt;
    outcome.error = e.what();
    return false;
  } catch (const std::exception & e) {
    outcome.result = StoreResult::kStoreFailed;
    outcome.error = e.what();
    return false;
  } catch (...) {
    outcome.result = StoreResult::kStoreFailed;
    outcome.error = "unknown exception";
    return false;
  }

  outcome.new_rows_stored = !changes.insert.empty();
  return true;
}

StoreOutcome RosbagRetention::store_ranked(const std::vector<RosbagFileInfo> & rows, const RetentionPolicyState & state,
                                           FactsCache & cache, std::unique_lock<std::mutex> & lock) {
  StoreOutcome outcome;
  RosbagChangeSet changes;
  std::unordered_map<std::string, std::string> recording_ids;
  try {
    changes = cap_changes(rows, state, cache, true, recording_ids);
  } catch (const std::exception & e) {
    outcome.result = StoreResult::kStoreFailed;
    outcome.error = e.what();
    return outcome;
  } catch (...) {
    outcome.result = StoreResult::kStoreFailed;
    outcome.error = "unknown exception";
    return outcome;
  }

  const std::string & bag_path = rows.front().file_path;
  // Decided before anything is applied. A failed read falls back to the insert and the cap alone,
  // and is reported once those are applied.
  QuotaDecision decision;
  std::string read_error;
  bool read_error_reported = false;
  try {
    decision = decide_quota(rows, changes, state, cache);
  } catch (const CachedReadFailure & e) {
    decision = QuotaDecision{};
    read_error = e.what();
    read_error_reported = e.reported();
  } catch (const std::exception & e) {
    decision = QuotaDecision{};
    read_error = e.what();
  } catch (...) {
    decision = QuotaDecision{};
    read_error = "unknown exception";
  }

  if (decision.drop) {
    outcome.result = StoreResult::kDroppedOverQuota;
    outcome.drop_reason = decision.reason;
    outcome.recording_bytes = decision.recording_bytes;
    outcome.limit_bytes = limits_.max_total_bytes;
    return outcome;
  }

  if (!apply_store(changes, recording_ids, outcome)) {
    return outcome;
  }
  if (!read_error.empty()) {
    outcome.quota_failed = true;
    outcome.error = read_error;
    // An unreadable fault of this recording is named once, by warn_unreadable.
    if (!read_error_reported) {
      logf(log_sink_, LogLevel::kWarn, logger_name_,
           "Failed to enforce the rosbag storage limit after storing '%s': %s", bag_path.c_str(), read_error.c_str());
    }
  }

  // The evictions run after the hold, as in the oldest-first quota.
  Protection protection = this->protection();
  lock.unlock();
  if (dispatch_removals(outcome.unlink_paths, protection)) {
    outcome.quota_failed = true;
    outcome.error = "a cap removal could not update storage";
    return outcome;
  }
  bool fits = !decision.check_remaining;
  try {
    for (const auto & victim : decision.evict) {
      // Read before each eviction: a clear may have removed rows since the decision.
      if (quota_total(protection) <= limits_.max_total_bytes) {
        fits = true;
        break;
      }
      RosbagChangeSet eviction = removal_for_path(storage_, victim.path);
      if (eviction.remove.empty()) {
        continue;
      }
      const std::unordered_map<std::string, std::string> ids{{victim.path, victim.recording_id}};
      append_unique(outcome.unlink_paths, freed(apply(eviction), ids, RemovalReason::kQuota));
      if (dispatch_removals(outcome.unlink_paths, protection)) {
        outcome.quota_failed = true;
        outcome.error = "a quota removal could not update storage";
        return outcome;
      }
    }
    // A cap or quota victim may still be charged. Apply the rule to the actual total,
    // without asking the caller to unlink a second time if the new bag itself fails.
    if (!fits) {
      fits = quota_total(protection) <= limits_.max_total_bytes;
    }
    if (!fits && decision.drop_if_over) {
      RosbagChangeSet discard = removal_for_path(storage_, rows.front().file_path);
      append_unique(outcome.unlink_paths, freed(apply(discard), recording_ids, RemovalReason::kQuota));
      outcome.new_rows_stored = false;
      outcome.result = StoreResult::kDroppedOverQuota;
      outcome.drop_reason = StoreOutcome::DropReason::kEvictionFailed;
      outcome.recording_bytes = decision.recording_bytes;
      outcome.limit_bytes = limits_.max_total_bytes;
      if (dispatch_removals(outcome.unlink_paths, protection)) {
        outcome.quota_failed = true;
        outcome.error = "a quota removal could not update storage";
      }
      return outcome;
    }
  } catch (const std::exception & e) {
    outcome.quota_failed = true;
    outcome.error = e.what();
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Failed to enforce the rosbag storage limit after storing '%s': %s",
         bag_path.c_str(), e.what());
    return outcome;
  } catch (...) {
    outcome.quota_failed = true;
    outcome.error = "unknown exception";
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Failed to enforce the rosbag storage limit after storing '%s': unknown exception", bag_path.c_str());
    return outcome;
  }
  if (!fits) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Recording '%s' (priority %lld) still exceeds snapshots.rosbag.max_total_storage_mb (%zu MB) after all "
         "eligible evictions were attempted; it is kept (over_quota: keep), and the storage stays over the limit",
         rows.front().recording_id.c_str(), static_cast<long long>(decision.priority),
         limits_.max_total_bytes / (1024 * 1024));
  }
  return outcome;
}

RosbagRetention::QuotaDecision RosbagRetention::decide_quota(const std::vector<RosbagFileInfo> & rows,
                                                             const RosbagChangeSet & changes,
                                                             const RetentionPolicyState & state, FactsCache & cache) {
  QuotaDecision decision;
  const size_t limit = limits_.max_total_bytes;
  const std::string & bag_path = rows.front().file_path;

  // The total after the store never exceeds the total now plus the new recording.
  size_t new_bytes = 0;
  for (const auto & row : rows) {
    new_bytes = std::max(new_bytes, row.size_bytes);
  }
  if (storage_.get_total_rosbag_storage_bytes() + new_bytes <= limit) {
    return decision;
  }

  const auto inventory = storage_.rosbag_inventory();
  const auto & stored = inventory.live;
  const auto after = rows_after(stored, changes);
  const auto sizes = bytes_by_path(after);
  const size_t predicted = quota_bytes(after) + quota_bytes(inventory.pending, {}, hidden_removals_);
  if (predicted <= limit && changes.remove.empty()) {
    return decision;
  }
  const bool kept_by_cap = sizes.count(bag_path) != 0;
  if (!kept_by_cap) {
    return decision;  // the cap removed every new row: nothing is stored to make room for
  }
  // A path the storage already holds is an upserted link: dropping it would orphan a stored row.
  const bool upserted = std::any_of(stored.begin(), stored.end(), [&bag_path](const RosbagFileInfo & row) {
    return row.file_path == bag_path;
  });
  decision.recording_bytes = sizes.at(bag_path);

  if (state.mode == RetentionMode::kDegraded) {
    if (!upserted) {
      decision.drop = true;
      decision.reason = StoreOutcome::DropReason::kDegradedQuota;
    }
    return decision;
  }

  struct Candidate {
    std::string path;
    std::string recording_id;
    size_t bytes{0};
    size_t age{0};
    RecordingRank rank;
    bool kept_first{false};  ///< First stored recording of a fault code whose rule keeps the first
  };
  std::vector<Candidate> candidates;
  std::map<std::string, size_t> index_by_path;
  std::map<std::string, std::vector<std::string>> codes_by_path;
  for (const auto & row : after) {
    if (index_by_path.emplace(row.file_path, candidates.size()).second) {
      candidates.push_back({row.file_path, row.recording_id, sizes.at(row.file_path), candidates.size(), {}, false});
    }
    codes_by_path[row.file_path].push_back(row.fault_code);
  }
  // The first recording of each fault code, from the rows before this store.
  const auto first_path_by_code = first_paths(stored);

  const RecordingRank fresh = rank_of(state, codes_by_path.at(bag_path), cache);
  decision.priority = fresh.priority;
  std::vector<Candidate> allowed;
  size_t skipped = 0;
  for (auto & candidate : candidates) {
    if (candidate.path == bag_path) {
      continue;
    }
    if (is_protected(candidate.path)) {
      skipped += codes_by_path.at(candidate.path).size();
      continue;
    }
    const auto & codes = codes_by_path.at(candidate.path);
    candidate.rank = rank_of(state, codes, cache);
    if (candidate.rank.priority > fresh.priority) {
      continue;
    }
    candidate.kept_first = kept_first(state, candidate.path, codes, first_path_by_code, cache);
    allowed.push_back(candidate);
  }
  log_protected("quota eviction", skipped);
  // Within one priority and one status, a recording keep_first protects goes after the others.
  std::sort(allowed.begin(), allowed.end(), [](const Candidate & a, const Candidate & b) {
    return std::tie(a.rank.priority, a.rank.status, a.kept_first, a.age) <
           std::tie(b.rank.priority, b.rank.status, b.kept_first, b.age);
  });

  size_t remaining = predicted;
  for (const auto & candidate : allowed) {
    remaining -= std::min(remaining, candidate.bytes);
    if (remaining <= limit) {
      break;
    }
  }
  if (remaining > limit) {
    if (!upserted && fresh.over_quota == OverQuota::kDrop) {
      decision.drop = true;
      decision.reason = StoreOutcome::DropReason::kOverQuotaDrop;
      return decision;
    }
  }
  decision.check_remaining = true;
  decision.drop_if_over = !upserted && fresh.over_quota == OverQuota::kDrop;
  // An unlink can fail after the decision. Keep the remaining eligible candidates in order,
  // and stop at the live quota check before each eviction.
  for (const auto & candidate : allowed) {
    decision.evict.push_back({candidate.recording_id, candidate.path});
  }
  return decision;
}

RosbagRetention::FaultFacts RosbagRetention::fault_facts(const RetentionPolicyState & state,
                                                         const std::string & fault_code, FactsCache & cache) {
  const auto known = cache.find(fault_code);
  if (known != cache.end()) {
    if (!known->second.read_error.empty()) {
      throw CachedReadFailure(known->second.read_error, known->second.warned);
    }
    return known->second;
  }
  std::optional<fd::FaultRecord> fault;
  try {
    fault = storage_.get_fault(fault_code);
  } catch (const std::exception & e) {
    FaultFacts failed;
    failed.read_error = e.what();
    cache.emplace(fault_code, failed);
    throw;
  } catch (...) {
    FaultFacts failed;
    failed.read_error = "unknown exception";
    cache.emplace(fault_code, failed);
    throw;
  }
  FaultFacts facts;
  const ResolvedRule rule = state.policy
                                ? state.policy->resolve(fault_code, fault.has_value() ? fault->severity : uint8_t{0})
                                : ResolvedRule{};
  facts.priority = rule.priority;
  facts.over_quota = rule.over_quota;
  facts.cap = rule.max_bags.value_or(limits_.max_bags_per_fault);
  facts.keep_first = rule.keep_first;
  facts.on_healed = rule.on_healed;
  facts.on_cleared = rule.on_cleared;
  facts.status = status_rank(fault);
  facts.stored = fault.has_value();
  facts.cleared = fault.has_value() && fault->status == fd::fault_status::kCleared;
  facts.closed = facts.cleared || (fault.has_value() && fault->status == fd::fault_status::kHealed);
  cache.emplace(fault_code, facts);
  return facts;
}

RosbagRetention::RecordingRank RosbagRetention::rank_of(const RetentionPolicyState & state,
                                                        const std::vector<std::string> & fault_codes,
                                                        FactsCache & cache) {
  RecordingRank rank;
  bool first = true;
  for (const auto & code : fault_codes) {
    const FaultFacts facts = fault_facts(state, code, cache);
    rank.status = std::max(rank.status, facts.status);
    if (first || facts.priority > rank.priority) {
      rank.priority = facts.priority;
      rank.over_quota = facts.over_quota;
      first = false;
    } else if (facts.priority == rank.priority && facts.over_quota == OverQuota::kKeep) {
      rank.over_quota = OverQuota::kKeep;  // on a tie keeping data is the safer side
    }
  }
  return rank;
}

bool RosbagRetention::kept_first(const RetentionPolicyState & state, const std::string & path,
                                 const std::vector<std::string> & fault_codes,
                                 const std::map<std::string, std::string> & first_path_by_code, FactsCache & cache) {
  bool kept = false;
  for (const auto & code : fault_codes) {
    const auto first = first_path_by_code.find(code);
    if (first != first_path_by_code.end() && first->second == path) {
      const FaultFacts facts = fault_facts(state, code, cache);
      kept = kept || (facts.keep_first && facts.cap >= 2);
    }
  }
  return kept;
}

int64_t RosbagRetention::recording_priority(const std::string & recording_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  if (state->mode != RetentionMode::kConfigured) {
    return 0;
  }
  return stored_recording_priority(*state, recording_id).value_or(0);
}

std::optional<int64_t> RosbagRetention::stored_recording_priority(const RetentionPolicyState & state,
                                                                  const std::string & recording_id,
                                                                  const std::string & path) {
  std::vector<std::string> codes;
  for (const auto & row : storage_.get_rosbag_files_by_recording(recording_id)) {
    if (path.empty() || row.file_path == path) {
      codes.push_back(row.fault_code);
    }
  }
  if (codes.empty()) {
    return std::nullopt;
  }
  FactsCache cache;
  return rank_of(state, codes, cache).priority;
}

std::unordered_map<std::string, int64_t>
RosbagRetention::recording_priorities(const std::vector<std::string> & recording_ids) {
  std::unordered_map<std::string, int64_t> priorities;
  for (const auto & id : recording_ids) {
    priorities.emplace(id, 0);
  }
  if (priorities.empty()) {
    return priorities;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  if (state->mode != RetentionMode::kConfigured) {
    return priorities;
  }
  std::unordered_map<std::string, std::vector<std::string>> codes_by_recording;
  for (const auto & row : storage_.get_all_rosbag_files()) {
    if (priorities.count(row.recording_id) != 0) {
      codes_by_recording[row.recording_id].push_back(row.fault_code);
    }
  }
  FactsCache cache;
  for (auto & entry : priorities) {
    const auto codes = codes_by_recording.find(entry.first);
    if (codes != codes_by_recording.end()) {
      entry.second = rank_of(*state, codes->second, cache).priority;
    }
  }
  return priorities;
}

std::unordered_map<std::string, RecordingListFacts>
RosbagRetention::recording_list_facts(const std::vector<std::string> & paths, std::vector<RosbagFileInfo> * revalidate,
                                      std::set<std::string> * ambiguous_ids) {
  std::unordered_map<std::string, RecordingListFacts> facts;
  for (const auto & path : paths) {
    facts.emplace(path, RecordingListFacts{});
  }
  if (facts.empty()) {
    if (ambiguous_ids) {
      ambiguous_ids->clear();
    }
    return facts;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  std::unordered_map<std::string, std::vector<std::string>> codes_by_path;
  const auto current = storage_.get_all_rosbag_files();
  std::set<std::string> refreshed_ambiguous;
  if (ambiguous_ids) {
    std::unordered_map<std::string, std::string> first_path;
    for (const auto & row : current) {
      if (row.recording_id.empty()) {
        continue;
      }
      const auto [it, inserted] = first_path.emplace(row.recording_id, row.file_path);
      if (!inserted && it->second != row.file_path) {
        refreshed_ambiguous.insert(row.recording_id);
      }
    }
  }
  if (revalidate) {
    keep_live_links(*revalidate, current);
  }
  for (const auto & row : current) {
    if (facts.count(row.file_path) != 0) {
      codes_by_path[row.file_path].push_back(row.fault_code);
    }
  }
  FactsCache cache;
  for (auto & entry : facts) {
    const auto codes = codes_by_path.find(entry.first);
    if (codes == codes_by_path.end()) {
      continue;
    }
    if (state->mode == RetentionMode::kConfigured) {
      entry.second.priority = rank_of(*state, codes->second, cache).priority;
    }
    entry.second.deletable =
        std::all_of(codes->second.begin(), codes->second.end(), [this, &state, &cache](const std::string & code) {
          return fault_facts(*state, code, cache).closed;
        });
  }
  if (ambiguous_ids) {
    *ambiguous_ids = std::move(refreshed_ambiguous);
  }
  return facts;
}

DeleteDecision RosbagRetention::decide_delete(const std::string & recording_id,
                                              const std::vector<std::string> & scope_fault_codes) {
  DeleteDecision decision;
  // An empty id names rows whose backfill did not finish, not one recording.
  if (recording_id.empty()) {
    return decision;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  const auto refuse = [&decision]() {
    decision = DeleteDecision{};
    decision.result = DeleteDecision::Result::kStorageUnavailable;
  };
  try {
    auto all_rows = storage_.get_rosbag_files_by_recording(recording_id);
    std::map<std::string, std::vector<RosbagFileInfo>> by_path;
    for (auto & row : all_rows) {
      by_path[row.file_path].push_back(std::move(row));
    }
    std::vector<RosbagFileInfo> rows;
    size_t matched_paths = 0;
    for (auto & [path, candidates] : by_path) {
      const bool scoped = std::any_of(candidates.begin(), candidates.end(), [&](const RosbagFileInfo & row) {
        return std::find(scope_fault_codes.begin(), scope_fault_codes.end(), row.fault_code) != scope_fault_codes.end();
      });
      if (scoped) {
        ++matched_paths;
        rows = std::move(candidates);
      }
    }
    if (matched_paths == 0) {
      return decision;
    }
    if (matched_paths != 1) {
      logf(log_sink_, LogLevel::kWarn, logger_name_, "Not deleting recording '%s': scope matches multiple directories",
           recording_id.c_str());
      refuse();
      return decision;
    }
    std::vector<std::string> codes;
    for (const auto & row : rows) {
      if (std::find(codes.begin(), codes.end(), row.fault_code) == codes.end()) {
        codes.push_back(row.fault_code);
      }
    }
    // Its directory is on a disk that is not mounted and would stay with no row.
    if (std::any_of(rows.begin(), rows.end(), [this](const RosbagFileInfo & row) {
          return is_protected(row.file_path);
        })) {
      logf(log_sink_, LogLevel::kWarn, logger_name_,
           "Not deleting recording '%s': it is a recording of the unavailable storage path", recording_id.c_str());
      refuse();
      return decision;
    }
    FactsCache cache;
    for (const auto & code : codes) {
      const FaultFacts fault = fault_facts(*state, code, cache);
      if (!fault.stored) {
        logf(log_sink_, LogLevel::kWarn, logger_name_,
             "Not deleting recording '%s': its linked fault '%s' is not stored", recording_id.c_str(), code.c_str());
        refuse();
        return decision;
      }
      if (!fault.closed) {
        decision.active_fault_codes.push_back(code);
      }
    }
    decision.fault_codes = std::move(codes);
    if (!decision.active_fault_codes.empty()) {
      decision.result = DeleteDecision::Result::kFaultActive;
      return decision;
    }
    std::string identity;
    for (const auto & row : rows) {
      if (row.directory_identity.empty()) {
        continue;
      }
      if (!identity.empty() && identity != row.directory_identity) {
        refuse();
        return decision;
      }
      identity = row.directory_identity;
    }
    if (identity.empty() && removal_binding_) {
      identity = removal_binding_(rows.front().file_path).value_or("");
    }
    decision.directory_identity = std::move(identity);
    decision.rows = std::move(rows);
    decision.result = DeleteDecision::Result::kDelete;
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Could not read recording '%s' for its delete: %s",
         recording_id.c_str(), e.what());
    refuse();
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Could not read recording '%s' for its delete: unknown exception",
         recording_id.c_str());
    refuse();
  }
  return decision;
}

DeleteOutcome RosbagRetention::delete_recording(const DeleteDecision & decision) {
  DeleteOutcome outcome;
  const auto & rows = decision.rows;
  if (rows.empty()) {
    return outcome;
  }
  const std::string & recording_id = rows.front().recording_id;
  std::lock_guard<std::mutex> lock(mutex_);
  // The decided rows that are still stored: a sweep or a status change may have removed some since.
  std::vector<RosbagFileInfo> stored;
  RosbagChangeSet changes;
  try {
    for (const auto & row : storage_.get_rosbag_files_by_recording(recording_id)) {
      const bool same_link = std::any_of(rows.begin(), rows.end(), [&row](const RosbagFileInfo & known) {
        return known.fault_code == row.fault_code && known.file_path == row.file_path;
      });
      const bool decided = std::any_of(rows.begin(), rows.end(), [&row](const RosbagFileInfo & known) {
        return known.fault_code == row.fault_code && known.file_path == row.file_path &&
               known.directory_identity == row.directory_identity && known.created_at_ns == row.created_at_ns;
      });
      if (same_link && !decided) {
        return outcome;  // A later row at the selected link replaced the decision.
      }
      if (decided) {
        changes.remove.push_back({row.fault_code, row.file_path});
        stored.push_back(row);
      }
    }
    if (stored.empty()) {
      return outcome;
    }
    // Hide the deleted links immediately, but retain a charged pending row
    // until the identity-bound filesystem removal has completed. In particular,
    // a crash after early isolation must still have a durable recovery owner.
    const auto & path = stored.front().file_path;
    const auto & identity = decision.directory_identity;
    if (identity.empty() || std::any_of(stored.begin(), stored.end(), [&](const RosbagFileInfo & row) {
          return row.file_path != path || (!row.directory_identity.empty() && row.directory_identity != identity);
        })) {
      outcome.result = DeleteOutcome::Result::kStorageUnavailable;
      return outcome;
    }
    changes.bound_removals.emplace(path, identity);
    changes.defer_removal = true;
    outcome.unlink_paths = remove(stored, changes, RemovalReason::kClientDelete).unlink_paths;
  } catch (const RosbagCommitInDoubt & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Delete of recording '%s': the outcome of removing its rows is unknown; its directory stays: %s",
         recording_id.c_str(), e.what());
    outcome.result = DeleteOutcome::Result::kInDoubt;
    return outcome;
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Delete of recording '%s' failed; its rows stay: %s",
         recording_id.c_str(), e.what());
    outcome.result = DeleteOutcome::Result::kStorageUnavailable;
    return outcome;
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Delete of recording '%s' failed; its rows stay: unknown exception",
         recording_id.c_str());
    outcome.result = DeleteOutcome::Result::kStorageUnavailable;
    return outcome;
  }
  outcome.result = DeleteOutcome::Result::kDeleted;
  return outcome;
}

bool RosbagRetention::admits_new_recording(const std::string & fault_code, size_t reserve_bytes,
                                           const std::vector<std::pair<std::string, size_t>> & pending) {
  const auto state = std::atomic_load(&state_);
  if (state->mode == RetentionMode::kUnconfigured) {
    return true;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  try {
    FactsCache cache;
    int64_t priority = 0;
    if (state->mode == RetentionMode::kConfigured) {
      const FaultFacts own = fault_facts(*state, fault_code, cache);
      if (own.over_quota == OverQuota::kKeep) {
        return true;
      }
      priority = own.priority;
    }

    // One more recording of this fault: the cap removes the same links as for a real store.
    RosbagFileInfo probe;
    probe.fault_code = fault_code;
    probe.file_path = "<new recording>";
    probe.recording_id = probe.file_path;
    probe.created_at_ns = std::numeric_limits<int64_t>::max();
    std::unordered_map<std::string, std::string> recording_ids;
    RosbagChangeSet cap = cap_changes({probe}, *state, cache, false, recording_ids);
    cap.insert.clear();
    const auto inventory = storage_.rosbag_inventory();
    const auto & stored = inventory.live;
    const auto after = rows_after(stored, cap);
    const auto & removing = inventory.pending;
    const size_t removing_bytes = quota_bytes(removing, {}, hidden_removals_);
    const size_t stored_bytes = quota_bytes(stored) + removing_bytes;
    const size_t after_cap = quota_bytes(after) + removing_bytes;

    size_t evictable = 0;
    if (state->mode == RetentionMode::kConfigured) {
      const auto sizes = bytes_by_path(after);
      std::map<std::string, std::vector<std::string>> codes_by_path;
      for (const auto & row : after) {
        // The quota eviction skips a protected recording.
        if (!is_protected(row.file_path)) {
          codes_by_path[row.file_path].push_back(row.fault_code);
        }
      }
      for (const auto & entry : codes_by_path) {
        if (rank_of(*state, entry.second, cache).priority <= priority) {
          evictable += sizes.at(entry.first);
        }
      }
    }

    const size_t limit = limits_.max_total_bytes;
    const size_t kept = after_cap - evictable;
    std::set<std::string> stored_paths;
    for (const auto & row : stored) {
      stored_paths.insert(row.file_path);
    }
    for (const auto & row : removing) {
      stored_paths.insert(row.file_path);
    }
    size_t needed = reserve_bytes;
    for (const auto & entry : pending) {
      if (stored_paths.count(entry.first) == 0) {
        needed += entry.second;
      }
    }
    if (kept + needed <= limit) {
      return true;
    }
    logf(log_sink_, LogLevel::kInfo, logger_name_,
         "Not recording fault '%s': it needs up to %zu bytes (buffered history and post-fault window) and "
         "only %zu of snapshots.rosbag.max_total_storage_mb (%zu MB) can be had (stored %zu bytes, freed by the cap "
         "%zu, evictable %zu); the buffered history stays for the next fault",
         fault_code.c_str(), needed, limit > kept ? limit - kept : size_t{0}, limit / (1024 * 1024), stored_bytes,
         stored_bytes - after_cap, evictable);
    return false;
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Could not check the rosbag quota before recording '%s': %s",
         fault_code.c_str(), e.what());
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Could not check the rosbag quota before recording '%s': unknown exception", fault_code.c_str());
  }
  return true;
}

std::vector<std::string> RosbagRetention::evict_over_quota(size_t max_bytes, const std::string & keep_recording_id) {
  Protection protection;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    protection = this->protection();
  }
  Eviction eviction;
  evict(max_bytes, keep_recording_id, {}, protection, eviction);
  std::vector<std::string> paths;
  paths.reserve(eviction.unlink_paths.size());
  for (const auto & entry : eviction.unlink_paths) {
    paths.push_back(entry.path);
  }
  return paths;
}

uint64_t RosbagRetention::delete_generation(const std::string & fault_code) {
  return generation_of(fault_code);
}

uint64_t RosbagRetention::generation_of(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(generations_mutex_);
  const auto known = delete_generations_.find(fault_code);
  return known != delete_generations_.end() ? known->second : 0;
}

RemovalOutcome RosbagRetention::on_fault_cleared(const std::string & fault_code) {
  return on_status_change(StatusChange::kCleared, fault_code);
}

RemovalOutcome RosbagRetention::on_fault_healed(const std::string & fault_code) {
  return on_status_change(StatusChange::kHealed, fault_code);
}

RemovalOutcome RosbagRetention::on_startup_reclassified(const std::string & fault_code) {
  return on_status_change(StatusChange::kReclassified, fault_code);
}

RemovalOutcome RosbagRetention::on_status_change(StatusChange change, const std::string & fault_code) {
  const char * what = change == StatusChange::kHealed ? "heal" : "clear";
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  FactsCache cache;
  bool deletes = false;
  try {
    deletes = change_deletes(*state, change, fault_code, cache);
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_, "Could not read fault '%s' for its %s, keeping its recordings: %s",
         fault_code.c_str(), what, e.what());
    return {};
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Could not read fault '%s' for its %s, keeping its recordings: unknown exception", fault_code.c_str(), what);
    return {};
  }
  if (!deletes) {
    return {};
  }
  return delete_recordings_of(change, fault_code);
}

RemovalOutcome RosbagRetention::apply_status_action_if_current(StatusChange change, const std::string & fault_code) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  FactsCache cache;
  const FaultFacts facts = fault_facts(*state, fault_code, cache);
  const bool current = change == StatusChange::kHealed ? facts.status == kStatusHealed : facts.cleared;
  if (!current || !change_deletes(*state, change, fault_code, cache)) {
    return {};
  }
  return delete_recordings_of(change, fault_code);
}

RemovalOutcome RosbagRetention::delete_recordings_of(StatusChange change, const std::string & fault_code) {
  // Advanced before the removal: a recording the code joined earlier loses its row at its store,
  // also when this removal throws.
  {
    std::lock_guard<std::mutex> generations_lock(generations_mutex_);
    ++delete_generations_[fault_code];
  }
  auto rows = storage_.get_rosbag_files(fault_code);
  const auto skipped = std::remove_if(rows.begin(), rows.end(), [this](const RosbagFileInfo & row) {
    return is_protected(row.file_path);
  });
  log_protected(change == StatusChange::kHealed ? "heal" : "clear", static_cast<size_t>(rows.end() - skipped));
  rows.erase(skipped, rows.end());
  RosbagChangeSet changes;
  changes.defer_removal = true;
  for (const auto & row : rows) {
    changes.remove.push_back({row.fault_code, row.file_path});
  }
  RemovalOutcome outcome =
      remove(rows, changes, change == StatusChange::kHealed ? RemovalReason::kHealed : RemovalReason::kCleared);
  outcome.deletes = true;
  return outcome;
}

RemovalOutcome RosbagRetention::trim_to_caps(const std::vector<std::string> & fault_codes) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  FactsCache cache;
  // Read first, so a failed read throws here: cap_changes leaves a code it cannot read uncapped.
  if (state->mode == RetentionMode::kConfigured) {
    for (const auto & code : fault_codes) {
      fault_facts(*state, code, cache);
    }
  }
  std::unordered_map<std::string, std::string> recording_ids;
  const RosbagChangeSet changes = cap_changes({}, *state, cache, false, recording_ids, fault_codes);
  RemovalOutcome outcome;
  if (changes.remove.empty()) {
    return outcome;
  }
  outcome.unlink_paths = freed(apply(changes), recording_ids, RemovalReason::kCap);
  outcome.removed_rows = changes.remove.size();
  return outcome;
}

RemovalOutcome RosbagRetention::forget_recording(const std::string & recording_id) {
  // An empty id names rows whose backfill did not finish, not one recording.
  if (recording_id.empty()) {
    return {};
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto rows = storage_.get_rosbag_files_by_recording(recording_id);
  if (std::any_of(rows.begin(), rows.end(), [this](const RosbagFileInfo & row) {
        return is_protected(row.file_path);
      })) {
    log_protected("stale-row removal", rows.size());
    return {};
  }
  RosbagChangeSet changes;
  changes.remove_recordings.push_back(recording_id);
  return remove(rows, changes, RemovalReason::kStale);
}

RemovalOutcome RosbagRetention::forget_path(const std::string & path) {
  if (path.empty()) {
    return {};
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto rows = storage_.get_rosbag_files_by_recording(rosbag_recording_id(path));
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [&path](const RosbagFileInfo & row) {
                              return row.file_path != path;
                            }),
             rows.end());
  if (rows.empty()) {
    return {};
  }
  if (is_protected(rows.front().file_path)) {
    log_protected("stale-row removal", rows.size());
    return {};
  }
  RosbagChangeSet changes;
  for (const auto & row : rows) {
    changes.remove.push_back({row.fault_code, row.file_path});
  }
  return remove(rows, changes, RemovalReason::kStale);
}

RemovalOutcome RosbagRetention::quarantine_displaced(const std::string & path) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto rows = storage_.get_rosbag_files_by_recording(rosbag_recording_id(path));
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [&](const RosbagFileInfo & row) {
                              return row.file_path != path;
                            }),
             rows.end());
  if (rows.empty()) {
    return {};
  }
  // A restart has no remembered worker descriptor. Bind the pending removal to
  // the identity committed with the unverified live row, never to the
  // replacement currently visible at the public name.
  if (rows.front().directory_identity.empty() || std::any_of(rows.begin(), rows.end(), [&](const RosbagFileInfo & row) {
        return row.directory_identity != rows.front().directory_identity;
      })) {
    throw std::runtime_error("displaced recording has no consistent saved directory identity");
  }
  RosbagChangeSet changes;
  changes.defer_removal = true;
  for (const auto & row : rows) {
    changes.remove.push_back({row.fault_code, row.file_path});
  }
  changes.bound_removals.emplace(path, rows.front().directory_identity);
  return remove(rows, changes, RemovalReason::kRetry);
}

RemovalOutcome RosbagRetention::forget_and_release(const std::vector<std::string> & recording_ids) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<RosbagFileInfo> rows;
  RosbagChangeSet changes;
  for (const auto & recording_id : recording_ids) {
    // An empty id names rows whose backfill did not finish, not one recording.
    if (recording_id.empty()) {
      continue;
    }
    const auto recording_rows = storage_.get_rosbag_files_by_recording(recording_id);
    rows.insert(rows.end(), recording_rows.begin(), recording_rows.end());
    changes.remove_recordings.push_back(recording_id);
  }
  auto outcome = remove(rows, changes, RemovalReason::kStale);
  protected_.clear();
  outside_quota_.clear();
  protect_all_ = false;
  return outcome;
}

RemovalOutcome RosbagRetention::forget_paths_and_release(const std::vector<std::string> & paths,
                                                         const std::unordered_set<std::string> & keep_protected) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::unordered_set<std::string> selected(paths.begin(), paths.end());
  auto rows = storage_.get_all_rosbag_files();
  std::unordered_set<std::string> protected_paths = keep_protected;
  for (const auto & row : rows) {
    if (!row.publication_verified) {
      protected_paths.insert(row.file_path);
    }
  }
  rows.erase(std::remove_if(rows.begin(), rows.end(),
                            [&selected](const RosbagFileInfo & row) {
                              return selected.count(row.file_path) == 0 || !row.publication_verified;
                            }),
             rows.end());
  RosbagChangeSet changes;
  for (const auto & row : rows) {
    changes.remove.push_back({row.fault_code, row.file_path});
  }
  auto outcome = remove(rows, changes, RemovalReason::kStale);
  // An unverified row is still a charged, hidden recovery record even when
  // the public directory is missing on the returned volume.
  protected_ = std::move(protected_paths);
  outside_quota_.clear();
  protect_all_ = false;
  return outcome;
}

SweepOutcome RosbagRetention::sweep_expired(int64_t now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto state = std::atomic_load(&state_);
  if (state->mode != RetentionMode::kConfigured || !state->policy || !state->policy->sweeps()) {
    return {};
  }
  SweepOutcome failure;
  failure.failed = true;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  // The first removed link of each path names the recording and the reason.
  std::unordered_map<std::string, FreedRecording> freed_by_path;
  std::unordered_set<std::string> known_unbound;
  try {
    const auto rows = storage_.get_all_rosbag_files();
    if (rows.empty()) {
      return {};
    }
    std::unordered_map<std::string, fd::FaultRecord> faults;
    for (auto & fault : storage_.get_all_faults()) {
      std::string code = fault.fault_code;
      faults.emplace(std::move(code), std::move(fault));
    }
    size_t skipped = 0;
    for (const auto & row : rows) {
      const std::string id = row.recording_id.empty() ? rosbag_recording_id(row.file_path) : row.recording_id;
      if (is_protected(row.file_path)) {
        ++skipped;
        continue;
      }
      const auto fault = faults.find(row.fault_code);
      if (fault == faults.end()) {
        continue;
      }
      const ResolvedRule rule = state->policy->resolve(row.fault_code, fault->second.severity);
      int64_t limit = rule.max_age_cleared;
      RemovalReason reason = RemovalReason::kAgeCleared;
      const int status = status_rank(fault->second.status);
      if (status == kStatusActive) {
        limit = rule.max_age_active;
        reason = RemovalReason::kAgeActive;
      } else if (status == kStatusHealed) {
        limit = rule.max_age_healed;
        reason = RemovalReason::kAgeHealed;
      }
      if (!age_exceeds(now_ns, fault->second.last_occurred_ns, limit)) {
        continue;
      }
      changes.remove.push_back({row.fault_code, row.file_path});
      freed_by_path.emplace(row.file_path, FreedRecording{row.file_path, id, reason});
    }
    if (removal_binding_) {
      // The sweep already has the complete row snapshot. Bind each selected
      // path from that snapshot instead of reading its recording once more.
      for (const auto & row : rows) {
        if (freed_by_path.count(row.file_path) == 0 || row.directory_identity.empty()) {
          continue;
        }
        auto [known, inserted] = changes.bound_removals.emplace(row.file_path, row.directory_identity);
        if (!inserted && known->second != row.directory_identity) {
          throw std::runtime_error("recording links have conflicting directory identities");
        }
      }
      for (const auto & entry : freed_by_path) {
        const auto & path = entry.first;
        if (changes.bound_removals.count(path) == 0) {
          const auto identity = removal_binding_(path);
          if (identity && !identity->empty()) {
            changes.bound_removals.emplace(path, *identity);
          } else {
            known_unbound.insert(path);
          }
        }
      }
    }
    log_protected("age sweep", skipped);
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag age sweep could not read the storage; nothing is removed until the next pass: %s", e.what());
    return failure;
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag age sweep could not read the storage; nothing is removed until the next pass: unknown exception");
    return failure;
  }
  if (changes.remove.empty()) {
    return {};
  }

  RosbagApplyResult applied;
  try {
    applied = apply(changes, &known_unbound);
  } catch (const RosbagCommitInDoubt & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag age sweep: the outcome of removing %zu link(s) is unknown; their directories stay: %s",
         changes.remove.size(), e.what());
    return failure;
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag age sweep failed to remove %zu link(s); the next pass tries again: %s", changes.remove.size(),
         e.what());
    return failure;
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag age sweep failed to remove %zu link(s); the next pass tries again: unknown exception",
         changes.remove.size());
    return failure;
  }
  SweepOutcome outcome;
  outcome.removed_links = changes.remove.size();
  // An orphaned path is the path of a link this pass removed.
  for (const auto & path : applied.orphaned_paths) {
    const auto freed_path = freed_by_path.find(path);
    if (freed_path != freed_by_path.end()) {
      auto job = freed_path->second;
      const auto binding = applied.bound_removals.find(path);
      if (binding != applied.bound_removals.end()) {
        job.removal_progress = binding->second;
      }
      outcome.unlink_paths.push_back(std::move(job));
    }
  }
  return outcome;
}

std::vector<RosbagRetention::SpaceCandidate> RosbagRetention::space_candidates(const RetentionPolicyState & state,
                                                                               int64_t priority_limit,
                                                                               const SpaceScope & scope,
                                                                               size_t & skipped) {
  struct Ranked {
    SpaceCandidate candidate;
    std::vector<std::string> codes;
    size_t age{0};
    RecordingRank rank;
    bool kept_first{false};
  };
  std::vector<Ranked> ranked;
  std::map<std::string, size_t> index_by_path;
  const auto rows = storage_.get_all_rosbag_files();
  const auto first_path_by_code = first_paths(rows);
  for (const auto & row : rows) {
    const auto known = index_by_path.emplace(row.file_path, ranked.size());
    if (known.second) {
      Ranked entry;
      entry.candidate.path = row.file_path;
      entry.candidate.recording_id = row.recording_id.empty() ? rosbag_recording_id(row.file_path) : row.recording_id;
      entry.candidate.created_at_ns = row.created_at_ns;
      entry.age = ranked.size();
      ranked.push_back(std::move(entry));
    }
    auto & entry = ranked[known.first->second];
    entry.candidate.links.push_back({row.fault_code, row.file_path});
    entry.codes.push_back(row.fault_code);
  }

  FactsCache cache;
  std::vector<Ranked> allowed;
  for (auto & entry : ranked) {
    if (is_protected(entry.candidate.path)) {
      skipped += entry.codes.size();
      continue;
    }
    if (scope.other_device_paths.count(entry.candidate.path) != 0 ||
        scope.unremovable_paths.count(entry.candidate.path) != 0) {
      continue;
    }
    entry.rank = rank_of(state, entry.codes, cache);
    if (entry.rank.priority > priority_limit) {
      continue;
    }
    // A recording created at or after the pass's own one, at the pass's priority, is left to its own
    // pass. One of a lower priority stays a candidate, so the own recording never goes before it.
    const bool own = scope.own_path.empty() ? entry.candidate.recording_id == scope.own_recording_id
                                            : entry.candidate.path == scope.own_path;
    const bool later =
        !scope.own_recording_id.empty() && !own && entry.candidate.created_at_ns >= scope.own_created_at_ns;
    if (later && entry.rank.priority >= priority_limit) {
      continue;
    }
    entry.kept_first = kept_first(state, entry.candidate.path, entry.codes, first_path_by_code, cache);
    allowed.push_back(std::move(entry));
  }
  // The quota's order: within one priority and one status, a recording keep_first protects goes after the others.
  std::sort(allowed.begin(), allowed.end(), [](const Ranked & a, const Ranked & b) {
    return std::tie(a.rank.priority, a.rank.status, a.kept_first, a.age) <
           std::tie(b.rank.priority, b.rank.status, b.kept_first, b.age);
  });
  std::vector<SpaceCandidate> candidates;
  candidates.reserve(allowed.size());
  for (auto & entry : allowed) {
    candidates.push_back(std::move(entry.candidate));
  }
  return candidates;
}

SpaceStep RosbagRetention::evict_one_for_space(const SpaceScope & scope) {
  std::lock_guard<std::mutex> lock(mutex_);
  // One snapshot: the limit and the order come from the same rules.
  const auto state = std::atomic_load(&state_);
  SpaceStep step;
  std::vector<SpaceCandidate> candidates;
  size_t skipped = 0;
  try {
    std::optional<int64_t> limit = std::numeric_limits<int64_t>::max();
    if (!scope.own_recording_id.empty()) {
      limit = stored_recording_priority(*state, scope.own_recording_id, scope.own_path);
    }
    if (!limit) {
      step.result = SpaceStep::Result::kOwnGone;
      return step;
    }
    candidates = space_candidates(*state, *limit, scope, skipped);
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag free-space pass could not read the storage; nothing is removed until the next pass: %s", e.what());
    step.result = SpaceStep::Result::kFailed;
    return step;
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag free-space pass could not read the storage; nothing is removed until the next pass: unknown "
         "exception");
    step.result = SpaceStep::Result::kFailed;
    return step;
  }
  log_protected("free-space step", skipped);
  if (candidates.empty()) {
    return step;
  }
  auto chosen = std::find_if(candidates.begin(), candidates.end(), [&scope](const auto & c) {
    return scope.own_path.empty() ? c.recording_id != scope.own_recording_id : c.path != scope.own_path;
  });
  if (chosen == candidates.end()) {
    chosen = candidates.begin();  // the pass's own recording is the only candidate left
  }

  RosbagChangeSet changes;
  // The floor already proved these directories missing. Forget their rows without
  // touching a path that may since have been reused, even if its parent is gone.
  changes.defer_removal = scope.missing_paths.count(chosen->path) == 0;
  changes.remove = chosen->links;
  RosbagApplyResult applied;
  try {
    applied = apply(changes);
  } catch (const RosbagCommitInDoubt & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag free-space pass: the outcome of removing recording '%s' is unknown; its directory stays: %s",
         chosen->recording_id.c_str(), e.what());
    step.result = SpaceStep::Result::kFailed;
    return step;
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag free-space pass failed to remove recording '%s'; the next pass tries again: %s",
         chosen->recording_id.c_str(), e.what());
    step.result = SpaceStep::Result::kFailed;
    return step;
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Rosbag free-space pass failed to remove recording '%s'; the next pass tries again: unknown exception",
         chosen->recording_id.c_str());
    step.result = SpaceStep::Result::kFailed;
    return step;
  }
  step.result = SpaceStep::Result::kRemoved;
  // Every row of the path went in this change set, so no row names the directory any more.
  if (std::find(applied.orphaned_paths.begin(), applied.orphaned_paths.end(), chosen->path) !=
      applied.orphaned_paths.end()) {
    const auto binding = applied.bound_removals.find(chosen->path);
    step.recording = FreedRecording{chosen->path, chosen->recording_id, RemovalReason::kFreeSpace,
                                    binding == applied.bound_removals.end() ? "" : binding->second};
  }
  return step;
}

bool RosbagRetention::has_space_candidate_for_fault(const std::string & fault_code,
                                                    const std::set<std::string> & other_device_paths,
                                                    const std::set<std::string> & unremovable_paths,
                                                    const std::set<std::string> & missing_paths) {
  std::lock_guard<std::mutex> lock(mutex_);
  // One snapshot: the fault's priority and the order come from the same rules.
  const auto state = std::atomic_load(&state_);
  size_t skipped = 0;
  try {
    int64_t limit = 0;
    if (state->mode == RetentionMode::kConfigured) {
      FactsCache cache;
      limit = fault_facts(*state, fault_code, cache).priority;
    }
    SpaceScope scope;
    scope.other_device_paths = other_device_paths;
    scope.unremovable_paths = unremovable_paths;
    const auto candidates = space_candidates(*state, limit, scope, skipped);
    return std::any_of(candidates.begin(), candidates.end(), [&missing_paths](const SpaceCandidate & candidate) {
      return missing_paths.count(candidate.path) == 0;
    });
  } catch (const std::exception & e) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Could not read the storage for the min_free_disk_mb check of fault '%s'; recording it: %s",
         fault_code.c_str(), e.what());
  } catch (...) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Could not read the storage for the min_free_disk_mb check of fault '%s'; recording it: unknown exception",
         fault_code.c_str());
  }
  return true;
}

std::vector<int64_t> RosbagRetention::capture_priorities(const std::vector<std::string> & fault_codes,
                                                         const std::vector<uint8_t> & severities) noexcept {
  try {
    std::vector<int64_t> priorities(fault_codes.size(), 0);
    const auto state = std::atomic_load(&state_);
    if (state->mode != RetentionMode::kConfigured || !state->policy || severities.size() != fault_codes.size()) {
      return priorities;
    }
    for (std::size_t i = 0; i < fault_codes.size(); ++i) {
      priorities[i] = state->policy->resolve(fault_codes[i], severities[i]).priority;
    }
    return priorities;
  } catch (...) {
    return {};
  }
}

bool RosbagRetention::clear_deletes(const RetentionPolicyState & state, const std::string & fault_code,
                                    FactsCache & cache) {
  if (state.mode == RetentionMode::kDegraded) {
    return false;  // The rules are invalid: a delete taken from the defaults could remove kept history.
  }
  if (state.mode != RetentionMode::kConfigured) {
    return clear_decision(std::nullopt, limits_.max_bags_per_fault);
  }
  const FaultFacts facts = fault_facts(state, fault_code, cache);
  return clear_decision(facts.on_cleared, facts.cap);
}

bool RosbagRetention::heal_deletes(const RetentionPolicyState & state, const std::string & fault_code,
                                   FactsCache & cache) {
  return state.mode == RetentionMode::kConfigured &&
         fault_facts(state, fault_code, cache).on_healed == StatusAction::kDelete;
}

bool RosbagRetention::change_deletes(const RetentionPolicyState & state, StatusChange change,
                                     const std::string & fault_code, FactsCache & cache) {
  switch (change) {
    case StatusChange::kCleared:
      return clear_deletes(state, fault_code, cache);
    case StatusChange::kHealed:
      return heal_deletes(state, fault_code, cache);
    case StatusChange::kReclassified:
      return state.mode == RetentionMode::kConfigured &&
             fault_facts(state, fault_code, cache).on_cleared == StatusAction::kDelete;
  }
  return false;
}

bool RosbagRetention::row_still_wanted(const RetentionPolicyState & state, const std::string & fault_code,
                                       FactsCache & cache) {
  try {
    // Absent is not cleared: only a fault the storage holds AND reports as cleared loses its row.
    if (clear_deletes(state, fault_code, cache) && fault_facts(state, fault_code, cache).cleared) {
      return false;
    }
    // A capture that runs after a heal with delete joined after it: its generation cannot tell.
    const bool healed_away =
        heal_deletes(state, fault_code, cache) && fault_facts(state, fault_code, cache).status == kStatusHealed;
    return !healed_away;
  } catch (const std::exception & e) {
    warn_unreadable(state, fault_code, e.what(), cache);
  } catch (...) {
    warn_unreadable(state, fault_code, "unknown exception", cache);
  }
  return true;
}

void RosbagRetention::warn_unreadable(const RetentionPolicyState & state, const std::string & fault_code,
                                      const std::string & error, FactsCache & cache) {
  auto & facts = cache[fault_code];
  if (facts.warned) {
    return;
  }
  facts.warned = true;
  if (facts.read_error.empty()) {
    facts.read_error = error;
  }
  // With rules the cap reads the fault too: one line names both consequences.
  if (state.mode == RetentionMode::kConfigured) {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Could not read fault '%s' before storing its bag; this store keeps its row, removes none of its "
         "recordings and, over the quota, evicts nothing: %s",
         fault_code.c_str(), error.c_str());
  } else {
    logf(log_sink_, LogLevel::kWarn, logger_name_,
         "Could not read fault '%s' before storing its bag, keeping its row: %s", fault_code.c_str(), error.c_str());
  }
}

RosbagChangeSet RosbagRetention::cap_changes(const std::vector<RosbagFileInfo> & rows,
                                             const RetentionPolicyState & state, FactsCache & cache, bool store_logs,
                                             std::unordered_map<std::string, std::string> & recording_ids,
                                             const std::vector<std::string> & trim_codes) {
  for (const auto & row : rows) {
    recording_ids.emplace(row.file_path, row.recording_id);
  }
  RosbagChangeSet changes;
  changes.defer_removal = true;
  const bool configured = state.mode == RetentionMode::kConfigured;
  if (state.mode == RetentionMode::kDegraded || (!configured && limits_.max_bags_per_fault == 0)) {
    changes.insert = rows;  // Invalid rules apply no cap: a wrong cap deletes history.
    return changes;
  }

  // One candidate per link, ordered as the backends order rows: created_at_ns, then insertion.
  // A stored row ranks by its place in the read; a new row ranks after every stored one; a row
  // that upserts a stored link keeps the stored rank.
  struct Candidate {
    int64_t created_at_ns;
    size_t rank;
    std::string file_path;
    bool stored;
    bool incoming;
  };
  std::vector<std::string> codes;
  codes.reserve(rows.size() + trim_codes.size());
  for (const auto & row : rows) {
    codes.push_back(row.fault_code);
  }
  codes.insert(codes.end(), trim_codes.begin(), trim_codes.end());
  std::set<std::pair<std::string, std::string>> dropped;
  std::set<std::string> done;
  size_t skipped = 0;
  for (const auto & code : codes) {
    if (!done.insert(code).second) {
      continue;
    }
    size_t cap = limits_.max_bags_per_fault;
    bool keep_first = false;
    if (configured) {
      FaultFacts facts;
      try {
        facts = fault_facts(state, code, cache);
      } catch (const std::exception & e) {
        // A wrong cap deletes history; the next store decides again.
        if (store_logs) {
          warn_unreadable(state, code, e.what(), cache);
        }
        continue;
      } catch (...) {
        if (store_logs) {
          warn_unreadable(state, code, "unknown exception", cache);
        }
        continue;
      }
      cap = facts.cap;
      keep_first = facts.keep_first && cap >= 2;
      if (facts.keep_first && !keep_first && store_logs) {
        logf(log_sink_, LogLevel::kWarn, logger_name_,
             "keep_first of fault '%s' is ignored: its max_bags is %zu, and keep_first needs 2 or more", code.c_str(),
             cap);
      }
    }
    if (cap == 0) {
      continue;
    }
    const auto stored = storage_.get_rosbag_files(code);  // newest first
    std::vector<Candidate> candidates;
    size_t rank = 0;
    for (auto it = stored.rbegin(); it != stored.rend(); ++it) {
      recording_ids.emplace(it->file_path, it->recording_id);
      // Neither counted nor removed: the cap applies to the other recordings.
      if (is_protected(it->file_path)) {
        ++skipped;
        continue;
      }
      candidates.push_back({it->created_at_ns, rank++, it->file_path, true, false});
    }
    // The first link the cap counts, read before the change: an upsert of it does not make another one first.
    const std::string first_path = keep_first && !candidates.empty() ? candidates.front().file_path : std::string();
    for (const auto & row : rows) {
      if (row.fault_code != code) {
        continue;
      }
      auto same_link = std::find_if(candidates.begin(), candidates.end(), [&row](const Candidate & c) {
        return c.file_path == row.file_path;
      });
      if (same_link != candidates.end()) {
        same_link->created_at_ns = row.created_at_ns;
        same_link->incoming = true;
      } else {
        candidates.push_back({row.created_at_ns, rank++, row.file_path, false, true});
      }
    }
    if (candidates.size() <= cap) {
      continue;
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate & a, const Candidate & b) {
      return std::tie(a.created_at_ns, a.rank) > std::tie(b.created_at_ns, b.rank);  // newest first
    });
    // keep_first: the first link holds one slot and is never a loser; the others keep the newest.
    const size_t slots = first_path.empty() ? cap : cap - 1;
    size_t kept = 0;
    for (const auto & candidate : candidates) {
      if (!first_path.empty() && candidate.file_path == first_path) {
        continue;
      }
      if (kept < slots) {
        ++kept;
        continue;
      }
      if (candidate.stored) {
        changes.remove.push_back({code, candidate.file_path});
      }
      if (candidate.incoming) {
        dropped.emplace(code, candidate.file_path);
      }
    }
  }

  // A probe (admits_new_recording) removes nothing and logs nothing.
  if (store_logs || !trim_codes.empty()) {
    log_protected("cap", skipped);
  }
  for (const auto & row : rows) {
    if (dropped.count({row.fault_code, row.file_path}) == 0) {
      changes.insert.push_back(row);
    }
  }
  // Persist cap losers in the same transaction that chooses paths for the removal worker.
  // A shared path with a surviving incoming link stays live; the backend also checks stored links.
  std::set<std::string> live_incoming_paths;
  std::map<std::string, size_t> pending_index;
  for (const auto & row : changes.insert) {
    live_incoming_paths.insert(row.file_path);
  }
  for (const auto & row : rows) {
    if (dropped.count({row.fault_code, row.file_path}) != 0 && live_incoming_paths.count(row.file_path) == 0) {
      const auto [it, added] = pending_index.emplace(row.file_path, changes.pending_insert.size());
      if (added) {
        changes.pending_insert.push_back(row);
      } else {
        auto & pending = changes.pending_insert[it->second];
        pending.size_bytes = std::max(pending.size_bytes, row.size_bytes);
      }
    }
  }
  return changes;
}

void RosbagRetention::evict(size_t max_bytes, const std::string & keep_recording_id, const std::string & keep_path,
                            Protection & protection, Eviction & out) {
  if (quota_total(protection) <= max_bytes) {
    return;
  }

  // Rows are links: a burst shares one recording and one fault holds several. Group them back
  // into bags, so a shared bag is evicted whole.
  std::vector<std::string> paths_oldest_first;
  std::unordered_map<std::string, std::string> recording_by_path;
  std::unordered_map<std::string, size_t> bytes_by_path;
  std::unordered_map<std::string, size_t> rows_by_path;
  for (const auto & row : storage_.get_all_rosbag_files()) {
    // The rows arrive oldest first, so a path's first row gives the recording's age.
    if (recording_by_path.emplace(row.file_path, row.recording_id).second) {
      paths_oldest_first.push_back(row.file_path);
    }
    ++rows_by_path[row.file_path];
    // The storage counts the largest row per path.
    auto & bytes = bytes_by_path[row.file_path];
    bytes = std::max(bytes, row.size_bytes);
  }

  size_t skipped = 0;
  for (const auto & path : paths_oldest_first) {
    if ((!keep_path.empty() && path == keep_path) ||
        (keep_path.empty() && !keep_recording_id.empty() && recording_by_path[path] == keep_recording_id)) {
      continue;
    }
    if (protection.all || protection.paths.count(path) != 0) {
      skipped += rows_by_path[path];
      if (protection.outside_quota.count(path) == 0) {
        out.protected_bytes += bytes_by_path[path];
      }
      continue;
    }
    // Read before each eviction: a clear may have removed rows since the last one.
    if (quota_total(protection) <= max_bytes) {
      break;
    }
    // Remove every link of this directory, preserving same-named bags elsewhere.
    RosbagChangeSet changes = removal_for_path(storage_, path);
    if (changes.remove.empty()) {
      continue;
    }
    append_unique(out.unlink_paths, freed(apply(changes), recording_by_path, RemovalReason::kQuota));
    if (dispatch_removals(out.unlink_paths, protection)) {
      throw std::runtime_error("a quota removal could not update storage");
    }
  }
  if (protection.all || !protection.paths.empty()) {
    logf(log_sink_, LogLevel::kDebug, logger_name_, "quota eviction: skipped %zu protected rosbag row(s)", skipped);
  }
}

RemovalOutcome RosbagRetention::remove(const std::vector<RosbagFileInfo> & rows, const RosbagChangeSet & changes,
                                       RemovalReason reason) {
  RemovalOutcome outcome;
  if (rows.empty()) {
    return outcome;
  }
  std::unordered_map<std::string, std::string> recording_ids;
  for (const auto & row : rows) {
    recording_ids.emplace(row.file_path, row.recording_id);
  }
  outcome.unlink_paths = freed(apply(changes), recording_ids, reason);
  outcome.removed_rows = rows.size();
  return outcome;
}

}  // namespace ros2_medkit_fault_manager::core
