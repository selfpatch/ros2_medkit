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

#include "ros2_medkit_fault_manager/fault_storage.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iterator>
#include <set>
#include <stdexcept>
#include <tuple>

namespace ros2_medkit_fault_manager {

std::string rosbag_recording_id(const std::string & file_path) {
  std::filesystem::path p(file_path);
  if (!p.has_filename()) {
    p = p.parent_path();  // tolerate a trailing slash
  }
  return p.filename().string();
}

int32_t clamp_debounce_counter(int32_t counter, const DebounceConfig & config) {
  // Manual min/max rather than std::clamp: well-defined even if a bad config has lo > hi
  // (sanitize_debounce_config normally prevents that, but the storage layer must never UB).
  if (counter < config.confirmation_threshold) {
    return config.confirmation_threshold;
  }
  if (counter > config.healing_threshold) {
    return config.healing_threshold;
  }
  return counter;
}

std::string compute_debounce_status(int32_t counter, const std::string & current_status,
                                    const DebounceConfig & config) {
  if (counter <= config.confirmation_threshold) {
    return fd::fault_status::kConfirmed;
  }
  if (config.healing_enabled && counter >= config.healing_threshold) {
    return fd::fault_status::kHealed;
  }
  // Hysteresis latch: a confirmed or healed fault stays put until the counter reaches the opposite
  // threshold (handled above). A single opposite-direction report must not flip it to a pending state.
  if (current_status == fd::fault_status::kConfirmed || current_status == fd::fault_status::kHealed) {
    return current_status;
  }
  if (counter < 0) {
    return fd::fault_status::kPrefailed;
  }
  if (counter > 0) {
    return fd::fault_status::kPrepassed;
  }
  return current_status;  // counter == 0 keeps the current status (avoids flapping at the boundary)
}

bool is_near_miss(bool is_failed_event, const std::string & resulting_status) {
  return is_failed_event && resulting_status != fd::fault_status::kConfirmed;
}

bool sanitize_debounce_config(DebounceConfig & config) {
  bool valid = true;
  if (config.confirmation_threshold >= 0) {
    config.confirmation_threshold = -1;
    valid = false;
  }
  // healing_threshold == 0 is valid: it means "heal on a single PASSED event" (the counter reaches
  // the threshold at 0). Only a negative threshold is rejected.
  if (config.healing_threshold < 0) {
    config.healing_threshold = 3;
    valid = false;
  }
  return valid;
}

namespace {

/// Records the time of a transition into CONFIRMED. A fault that was CONFIRMED already keeps its time.
void note_confirmation(FaultState & state, const std::string & status_before, int64_t timestamp_ns) {
  if (state.status == fd::fault_status::kConfirmed && status_before != fd::fault_status::kConfirmed) {
    state.confirmed_at_ns = timestamp_ns;
  }
}

}  // namespace

fd::FaultRecord FaultState::to_record() const {
  fd::FaultRecord record;
  record.fault_code = fault_code;
  record.severity = severity;
  record.description = description;
  record.first_occurred_ns = first_occurred_ns;
  record.last_occurred_ns = last_occurred_ns;
  record.last_passed_ns = last_passed_ns;
  record.occurrence_count = occurrence_count;
  record.status = status;
  record.reporting_sources.assign(reporting_sources.begin(), reporting_sources.end());
  record.confirmed_at_ns = confirmed_at_ns;
  return record;
}

void InMemoryFaultStorage::set_debounce_config(const DebounceConfig & config) {
  std::lock_guard<std::mutex> lock(mutex_);
  config_ = config;
}

DebounceConfig InMemoryFaultStorage::get_debounce_config() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return config_;
}

void InMemoryFaultStorage::update_status(FaultState & state, const DebounceConfig & config) {
  // CLEARED faults are handled in report_fault_event() before this is called.
  // Delegate to the shared state machine so both backends behave identically.
  state.status = compute_debounce_status(state.debounce_counter, state.status, config);
}

bool InMemoryFaultStorage::report_fault_event(const std::string & fault_code, fd::ReportKind kind, uint8_t severity,
                                              const std::string & description, const std::string & source_id,
                                              int64_t timestamp_ns, const DebounceConfig & config) {
  std::lock_guard<std::mutex> lock(mutex_);

  const bool is_failed = (kind == fd::ReportKind::kFailed);

  auto it = faults_.find(fault_code);
  if (it == faults_.end()) {
    // New fault - only create entry for FAILED events
    if (!is_failed) {
      return false;  // PASSED event for non-existent fault is ignored
    }

    FaultState state;
    state.fault_code = fault_code;
    state.severity = severity;
    state.description = description;
    state.first_occurred_ns = timestamp_ns;
    state.last_occurred_ns = timestamp_ns;
    state.last_failed_ns = timestamp_ns;
    state.occurrence_count = 1;
    state.debounce_counter = -1;  // First FAILED event
    state.reporting_sources.insert(source_id);

    // CRITICAL severity bypasses debounce and confirms immediately
    if (config.critical_immediate_confirm && severity == fd::severity::kCritical) {
      state.status = fd::fault_status::kConfirmed;
    } else {
      // Set status based on debounce counter vs threshold
      update_status(state, config);
    }

    note_confirmation(state, "", timestamp_ns);
    const bool near_miss = is_near_miss(true, state.status);
    const auto stored = faults_.emplace(fault_code, std::move(state)).first;
    if (near_miss) {
      try {
        record_near_miss(stored->second, config, severity, source_id, timestamp_ns);
      } catch (...) {
        faults_.erase(stored);
        throw;
      }
    }
    return true;
  }

  // Existing fault: a throw puts the state back, so the report changes all or nothing.
  auto & state = it->second;
  FaultState before = state;
  try {
    return update_fault_state(state, before.status, is_failed, severity, description, source_id, timestamp_ns, config);
  } catch (...) {
    state = std::move(before);
    throw;
  }
}

bool InMemoryFaultStorage::update_fault_state(FaultState & state, const std::string & status_before, bool is_failed,
                                              uint8_t severity, const std::string & description,
                                              const std::string & source_id, int64_t timestamp_ns,
                                              const DebounceConfig & config) {
  // CLEARED faults can be reactivated by FAILED events
  if (state.status == fd::fault_status::kCleared) {
    if (!is_failed) {
      // PASSED events for CLEARED faults are ignored
      return false;
    }
    // FAILED event reactivates the fault - reset debounce counter and first-seen:
    // this is a new outage cycle, not a continuation of the one that just cleared.
    state.debounce_counter = -1;
    state.first_occurred_ns = timestamp_ns;
    state.last_failed_ns = timestamp_ns;
    state.last_occurred_ns = timestamp_ns;
    state.reporting_sources.insert(source_id);
    if (state.occurrence_count < std::numeric_limits<uint32_t>::max()) {
      ++state.occurrence_count;
    }
    if (severity > state.severity) {
      state.severity = severity;
    }
    if (!description.empty()) {
      state.description = description;
    }
    // Check for immediate CRITICAL confirmation
    if (config.critical_immediate_confirm && severity == fd::severity::kCritical) {
      state.status = fd::fault_status::kConfirmed;
    } else {
      update_status(state, config);
    }
    note_confirmation(state, status_before, timestamp_ns);
    if (is_near_miss(true, state.status)) {
      record_near_miss(state, config, severity, source_id, timestamp_ns);
    }
    return true;  // Reactivation treated as new occurrence for event publishing
  }

  // Bring a counter left outside this config's band back into range before applying the report.
  // Per-entity threshold overrides mean two sources of the same fault code can be evaluated
  // against different bands, so a stored value clamped to one source's ceiling can sit above
  // another's. The SQLite backend clamps on read for the same reason, and the two backends have to
  // agree on the counter they record and on the status it produces.
  state.debounce_counter = clamp_debounce_counter(state.debounce_counter, config);

  if (is_failed) {
    // last_occurred_ns tracks occurrences only. A PASSED event is the fault ENDING, not
    // occurring; bumping it there makes a long-stale CONFIRMED fault look freshly
    // active to operators. The PASSED instant is kept in last_passed_ns.
    state.last_occurred_ns = timestamp_ns;
    state.last_failed_ns = timestamp_ns;

    // occurrence_count is NOT bumped here: this is a still-active fault being
    // re-reported (level-triggered poller, or debounce building toward
    // confirmation), the same continuous occurrence. It only increments on a
    // genuine edge - new fault (above) or reactivation after CLEARED (above).

    // Decrement towards confirmation, clamped to the thresholds (a long FAILED burst can't
    // run the counter off to INT32_MIN and delay later healing).
    state.debounce_counter = clamp_debounce_counter(state.debounce_counter - 1, config);

    // Add source if not already present
    state.reporting_sources.insert(source_id);

    // Update severity if higher
    if (severity > state.severity) {
      state.severity = severity;
    }

    // Update description if provided
    if (!description.empty()) {
      state.description = description;
    }

    // Check for immediate confirmation of CRITICAL
    if (config.critical_immediate_confirm && severity == fd::severity::kCritical) {
      state.debounce_counter = std::min(state.debounce_counter, -1);
      state.status = fd::fault_status::kConfirmed;
      note_confirmation(state, status_before, timestamp_ns);
      return false;
    }
  } else {
    // PASSED event
    state.last_passed_ns = timestamp_ns;

    // Increment towards healing, clamped to the thresholds (a heal heartbeat can't run the
    // counter off to INT32_MAX and then delay a real fault from confirming).
    state.debounce_counter = clamp_debounce_counter(state.debounce_counter + 1, config);
  }

  // Update status based on debounce counter
  update_status(state, config);
  note_confirmation(state, status_before, timestamp_ns);

  if (is_near_miss(is_failed, state.status)) {
    record_near_miss(state, config, severity, source_id, timestamp_ns);
  }

  return false;
}

std::vector<fd::FaultRecord> InMemoryFaultStorage::list_faults(bool filter_by_severity, uint8_t severity,
                                                               const std::vector<std::string> & statuses) const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Determine which statuses to include
  std::set<std::string> status_filter;
  if (statuses.empty()) {
    // Default: only CONFIRMED faults (excludes PREFAILED, CLEARED, HEALED)
    status_filter.insert(fd::fault_status::kConfirmed);
  } else {
    for (const auto & s : statuses) {
      // Only add valid statuses (invalid ones are silently ignored)
      if (s == fd::fault_status::kPrefailed || s == fd::fault_status::kPrepassed || s == fd::fault_status::kConfirmed ||
          s == fd::fault_status::kHealed || s == fd::fault_status::kCleared) {
        status_filter.insert(s);
      }
    }
    // If all provided statuses were invalid, default to CONFIRMED for consistency
    if (status_filter.empty()) {
      status_filter.insert(fd::fault_status::kConfirmed);
    }
  }

  std::vector<fd::FaultRecord> result;
  result.reserve(faults_.size());

  for (const auto & [code, state] : faults_) {
    // Filter by status
    if (status_filter.find(state.status) == status_filter.end()) {
      continue;
    }

    // Filter by severity if requested
    if (filter_by_severity && state.severity != severity) {
      continue;
    }

    result.push_back(state.to_record());
  }

  return result;
}

std::optional<fd::FaultRecord> InMemoryFaultStorage::get_fault(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);

  auto it = faults_.find(fault_code);
  if (it == faults_.end()) {
    return std::nullopt;
  }

  return it->second.to_record();
}

bool InMemoryFaultStorage::clear_fault(const std::string & fault_code) {
  std::lock_guard<std::mutex> lock(mutex_);

  auto it = faults_.find(fault_code);
  if (it == faults_.end()) {
    return false;
  }

  // The status first: erasing the snapshots after it cannot throw, so the clear is all or nothing.
  it->second.status = fd::fault_status::kCleared;

  // Acknowledging a fault drops its value snapshots, unless a history was asked
  // for: with recordings retained past a clear, deleting the readings that go with
  // them leaves a fault holding bags whose matching values are gone.
  if (!retain_snapshots_on_clear_) {
    snapshots_.erase(std::remove_if(snapshots_.begin(), snapshots_.end(),
                                    [&fault_code](const SnapshotData & s) {
                                      return s.fault_code == fault_code;
                                    }),
                     snapshots_.end());
  }
  return true;
}

size_t InMemoryFaultStorage::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return faults_.size();
}

bool InMemoryFaultStorage::contains(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return faults_.find(fault_code) != faults_.end();
}

std::vector<std::string> InMemoryFaultStorage::check_time_based_confirmation(int64_t now_ns) {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<std::string> confirmed;
  if (config_.auto_confirm_after_sec <= 0.0) {
    return confirmed;  // Time-based confirmation disabled
  }

  const int64_t threshold_ns = std::llround(config_.auto_confirm_after_sec * 1e9);

  // The codes are picked before anything changes, so the list returned is every fault confirmed.
  for (const auto & [code, state] : faults_) {
    if (state.status == fd::fault_status::kPrefailed && now_ns - state.last_failed_ns >= threshold_ns) {
      confirmed.push_back(code);
    }
  }
  for (const auto & code : confirmed) {
    auto & state = faults_.at(code);
    state.status = fd::fault_status::kConfirmed;
    state.confirmed_at_ns = now_ns;
  }

  return confirmed;
}

void InMemoryFaultStorage::set_max_snapshots_per_fault(size_t max_count) {
  std::lock_guard<std::mutex> lock(mutex_);
  max_snapshots_per_fault_ = max_count;
}

void InMemoryFaultStorage::set_retain_snapshots_on_clear(bool retain) {
  std::lock_guard<std::mutex> lock(mutex_);
  retain_snapshots_on_clear_ = retain;
}

bool InMemoryFaultStorage::retains_snapshots_on_clear() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return retain_snapshots_on_clear_;
}

void InMemoryFaultStorage::store_snapshot(const SnapshotData & snapshot) {
  store_snapshots({snapshot});
}

void InMemoryFaultStorage::store_snapshots(const std::vector<SnapshotData> & snapshots) {
  if (snapshots.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);

  const std::string fault_code = snapshots.front().fault_code;

  // Built beside the live vector and swapped in, the shape apply_rosbag_changes
  // uses: a capture is all-or-nothing, so a throw partway must not leave half of
  // it stored.
  auto updated = snapshots_;
  updated.insert(updated.end(), snapshots.begin(), snapshots.end());

  if (max_snapshots_per_fault_ > 0) {
    // Evict whole capture sets, oldest first, until this fault fits.
    //
    // The old rule counted rows and rejected the NEW row once full, so a capture
    // that straddled the cap was stored in part: some topics present, the rest
    // silently absent, indistinguishable from "that topic was not publishing".
    // Keep-newest also stops this cap from opposing the rosbag one.
    const auto rows_for_fault = [&updated, &fault_code]() {
      return static_cast<size_t>(std::count_if(updated.begin(), updated.end(), [&fault_code](const SnapshotData & s) {
        return s.fault_code == fault_code;
      }));
    };

    // One capture can exceed the cap on its own, so the newest set is exempt from
    // eviction: half a freeze frame reads exactly like "those topics were silent".
    // SqliteFaultStorage carries the same exemption as `AND capture_id <> ?2`, and
    // the two backends have to agree or the evidence depends on storage_type.
    int64_t newest = 0;
    bool have_newest = false;
    for (const auto & s : updated) {
      if (s.fault_code == fault_code && (!have_newest || s.capture_id > newest)) {
        newest = s.capture_id;
        have_newest = true;
      }
    }

    while (have_newest && rows_for_fault() > max_snapshots_per_fault_) {
      bool found = false;
      int64_t oldest = 0;
      for (const auto & s : updated) {
        if (s.fault_code == fault_code && s.capture_id != newest && (!found || s.capture_id < oldest)) {
          oldest = s.capture_id;
          found = true;
        }
      }
      if (!found) {
        break;  // only the newest capture is left and it is over the cap on its own
      }
      updated.erase(std::remove_if(updated.begin(), updated.end(),
                                   [&fault_code, oldest](const SnapshotData & s) {
                                     return s.fault_code == fault_code && s.capture_id == oldest;
                                   }),
                    updated.end());
    }
  }

  snapshots_.swap(updated);
}

std::vector<SnapshotData> InMemoryFaultStorage::get_snapshots(const std::string & fault_code,
                                                              const std::string & topic_filter) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<SnapshotData> result;
  for (const auto & snapshot : snapshots_) {
    if (snapshot.fault_code == fault_code) {
      if (topic_filter.empty() || snapshot.topic == topic_filter) {
        result.push_back(snapshot);
      }
    }
  }
  // Newest capture first, matching SqliteFaultStorage's ORDER BY. Insertion order
  // would put the OLDEST set first here, and the reader folds rows into a per-topic
  // map, so the values a client sees would depend on storage_type.
  std::stable_sort(result.begin(), result.end(), [](const SnapshotData & a, const SnapshotData & b) {
    return std::tie(b.capture_id, b.captured_at_ns) < std::tie(a.capture_id, a.captured_at_ns);
  });
  return result;
}

int64_t InMemoryFaultStorage::get_max_capture_id() const {
  std::lock_guard<std::mutex> lock(mutex_);

  int64_t max_id = 0;
  for (const auto & snapshot : snapshots_) {
    max_id = std::max(max_id, snapshot.capture_id);
  }
  return max_id;
}

void InMemoryFaultStorage::store_freeze_frame(const FreezeFrameData & frame) {
  std::lock_guard<std::mutex> lock(mutex_);
  // Copied first: moving the copy in cannot throw, so a stored frame is never half replaced.
  FreezeFrameData copy = frame;
  freeze_frames_[copy.fault_code] = std::move(copy);
}

std::optional<FreezeFrameData> InMemoryFaultStorage::get_freeze_frame(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = freeze_frames_.find(fault_code);
  if (it == freeze_frames_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void InMemoryFaultStorage::record_near_miss(const FaultState & state, const DebounceConfig & config, uint8_t severity,
                                            const std::string & source_id, int64_t timestamp_ns) {
  auto & series = near_misses_[state.fault_code];

  NearMissRecord record;
  record.fault_code = state.fault_code;
  record.occurred_at_ns = timestamp_ns;
  record.debounce_counter = state.debounce_counter;
  record.confirmation_threshold = config.confirmation_threshold;
  record.severity = severity;
  record.source_id = source_id;
  record.resulting_status = state.status;
  series.push_back(std::move(record));

  // Evict oldest-first: a series frozen at boot says nothing about a trend.
  if (max_near_misses_per_fault_ > 0 && series.size() > max_near_misses_per_fault_) {
    using DiffType = std::vector<NearMissRecord>::difference_type;
    const auto excess = static_cast<DiffType>(series.size() - max_near_misses_per_fault_);
    series.erase(series.begin(), series.begin() + excess);
  }
}

size_t InMemoryFaultStorage::set_max_near_misses_per_fault(size_t max_count) {
  std::lock_guard<std::mutex> lock(mutex_);
  max_near_misses_per_fault_ = max_count;

  if (max_count == 0) {
    return 0;  // Unlimited
  }

  // Apply the bound to what is already stored, so a series built under a larger bound does not
  // stay over the new one until the next near miss for that code happens to arrive.
  using DiffType = std::vector<NearMissRecord>::difference_type;
  size_t evicted = 0;
  for (auto & [code, series] : near_misses_) {
    (void)code;
    if (series.size() > max_count) {
      const size_t excess = series.size() - max_count;
      series.erase(series.begin(), series.begin() + static_cast<DiffType>(excess));
      evicted += excess;
    }
  }
  return evicted;
}

std::vector<NearMissRecord> InMemoryFaultStorage::get_near_misses(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = near_misses_.find(fault_code);
  if (it == near_misses_.end()) {
    return {};
  }
  return it->second;
}

void check_rosbag_change_set(const RosbagChangeSet & changes) {
  if (!changes.pending_insert.empty() && !changes.defer_removal) {
    throw std::invalid_argument("pending rosbag insert requires deferred removal");
  }
  std::set<std::pair<std::string, std::string>> inserted_links;
  std::set<std::string> inserted_recordings;
  for (const auto & in : changes.insert) {
    inserted_links.emplace(in.fault_code, in.file_path);
    inserted_recordings.insert(in.recording_id.empty() ? rosbag_recording_id(in.file_path) : in.recording_id);
  }
  for (const auto & link : changes.remove) {
    if (inserted_links.count({link.fault_code, link.file_path}) != 0) {
      throw std::invalid_argument("rosbag change set inserts and removes the link (" + link.fault_code + ", " +
                                  link.file_path + ")");
    }
  }
  for (const auto & recording_id : changes.remove_recordings) {
    if (inserted_recordings.count(recording_id) != 0) {
      throw std::invalid_argument("rosbag change set inserts into and removes the recording " + recording_id);
    }
  }
}

RosbagApplyResult InMemoryFaultStorage::apply_rosbag_changes(const RosbagChangeSet & changes) {
  check_rosbag_change_set(changes);
  std::lock_guard<std::mutex> lock(mutex_);

  for (const auto & in : changes.pending_insert) {
    if (std::any_of(pending_removals_.begin(), pending_removals_.end(), [&in](const auto & row) {
          return row.file_path == in.file_path;
        })) {
      throw std::runtime_error("Rosbag removal already pending for " + in.file_path);
    }
  }

  // Built beside the live vector and swapped in, so a throw leaves the rows as they were.
  auto updated = rosbag_files_;
  auto pending = pending_removals_;
  uint64_t next_seq = rosbag_seq_;
  std::set<std::string> candidates;

  std::set<std::pair<std::string, std::string>> doomed_links;
  for (const auto & link : changes.remove) {
    doomed_links.emplace(link.fault_code, link.file_path);
  }
  std::set<std::string> doomed_recordings;
  for (const auto & id : changes.remove_recordings) {
    if (!id.empty()) {
      doomed_recordings.insert(id);
    }
  }
  const auto is_doomed = [&](const RosbagRow & r) {
    const bool by_link = doomed_links.count({r.info.fault_code, r.info.file_path}) != 0;
    const bool by_recording = doomed_recordings.count(r.info.recording_id) != 0;
    if (by_link || by_recording) {
      candidates.insert(r.info.file_path);
      return true;
    }
    return false;
  };
  updated.erase(std::remove_if(updated.begin(), updated.end(), is_doomed), updated.end());

  for (const auto & in : changes.insert) {
    if (std::any_of(pending.begin(), pending.end(), [&in](const auto & row) {
          return row.file_path == in.file_path;
        })) {
      throw std::runtime_error("Rosbag removal pending for " + in.file_path);
    }
    RosbagFileInfo row = in;
    if (row.recording_id.empty()) {
      row.recording_id = rosbag_recording_id(row.file_path);
    }
    auto it = std::find_if(updated.begin(), updated.end(), [&row](const RosbagRow & r) {
      return r.info.fault_code == row.fault_code && r.info.file_path == row.file_path;
    });
    if (it != updated.end()) {
      it->info = row;
    } else {
      updated.push_back(RosbagRow{row, ++next_seq});
    }
  }

  for (const auto & in : changes.pending_insert) {
    candidates.insert(in.file_path);
  }

  RosbagApplyResult result;
  for (const auto & path : candidates) {
    const bool referenced = std::any_of(updated.begin(), updated.end(), [&path](const RosbagRow & r) {
      return r.info.file_path == path;
    });
    if (!referenced) {
      result.orphaned_paths.push_back(path);
    }
  }

  if (changes.defer_removal) {
    for (const auto & row : rosbag_files_) {
      if (std::binary_search(result.orphaned_paths.begin(), result.orphaned_paths.end(), row.info.file_path)) {
        auto bound = row.info;
        const auto identity = changes.bound_removals.find(bound.file_path);
        if (identity != changes.bound_removals.end()) {
          bound.removal_progress = identity->second;
        }
        pending.push_back(std::move(bound));
      }
    }
    for (const auto & in : changes.pending_insert) {
      if (!std::binary_search(result.orphaned_paths.begin(), result.orphaned_paths.end(), in.file_path)) {
        continue;
      }
      bool already_pending = false;
      for (auto & row : pending) {
        if (row.file_path == in.file_path) {
          row.size_bytes = std::max(row.size_bytes, in.size_bytes);
          already_pending = true;
        }
      }
      if (already_pending) {
        continue;
      }
      RosbagFileInfo row = in;
      if (row.recording_id.empty()) {
        row.recording_id = rosbag_recording_id(row.file_path);
      }
      const auto identity = changes.bound_removals.find(row.file_path);
      if (row.removal_progress.empty() && identity != changes.bound_removals.end()) {
        row.removal_progress = identity->second;
      }
      pending.push_back(std::move(row));
    }
  }
  pending_removals_.swap(pending);
  rosbag_files_.swap(updated);
  rosbag_seq_ = next_seq;
  return result;
}

bool InMemoryFaultStorage::verify_rosbag_publication(const std::string & path, const std::string & directory_identity) {
  std::lock_guard<std::mutex> lock(mutex_);
  bool found = false;
  for (const auto & row : rosbag_files_) {
    if (row.info.file_path == path) {
      found = true;
      if (row.info.directory_identity != directory_identity) {
        return false;
      }
    }
  }
  for (auto & row : rosbag_files_) {
    if (row.info.file_path == path) {
      row.info.publication_verified = true;
    }
  }
  return found;
}

std::optional<RosbagFileInfo> InMemoryFaultStorage::get_rosbag_file(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Newest, matching the SQLite backend's ORDER BY created_at_ns DESC, id DESC.
  const RosbagRow * best = nullptr;
  for (const auto & row : rosbag_files_) {
    if (row.info.fault_code != fault_code) {
      continue;
    }
    if (best == nullptr || std::tie(best->info.created_at_ns, best->seq) < std::tie(row.info.created_at_ns, row.seq)) {
      best = &row;
    }
  }
  if (best == nullptr) {
    return std::nullopt;
  }
  return best->info;
}

std::vector<RosbagFileInfo> InMemoryFaultStorage::get_rosbag_files(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<const RosbagRow *> mine;
  for (const auto & row : rosbag_files_) {
    if (row.info.fault_code == fault_code) {
      mine.push_back(&row);
    }
  }
  std::sort(mine.begin(), mine.end(), [](const RosbagRow * a, const RosbagRow * b) {
    return std::tie(b->info.created_at_ns, b->seq) < std::tie(a->info.created_at_ns, a->seq);  // newest first
  });

  std::vector<RosbagFileInfo> result;
  result.reserve(mine.size());
  for (const auto * row : mine) {
    result.push_back(row->info);
  }
  return result;
}

std::vector<RosbagFileInfo>
InMemoryFaultStorage::get_rosbag_files_by_recording(const std::string & recording_id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<RosbagFileInfo> result;
  for (const auto & row : rosbag_files_) {
    if (row.info.recording_id == recording_id) {
      result.push_back(row.info);
    }
  }
  std::sort(result.begin(), result.end(), [](const RosbagFileInfo & a, const RosbagFileInfo & b) {
    return a.fault_code < b.fault_code;
  });
  return result;
}

std::set<std::string> InMemoryFaultStorage::ambiguous_rosbag_recording_ids() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string, std::string> first_path;
  std::set<std::string> ambiguous;
  for (const auto & row : rosbag_files_) {
    const auto & id = row.info.recording_id;
    if (id.empty()) {
      continue;
    }
    const auto [it, inserted] = first_path.emplace(id, row.info.file_path);
    if (!inserted && it->second != row.info.file_path) {
      ambiguous.insert(id);
    }
  }
  return ambiguous;
}

void InMemoryFaultStorage::set_rosbag_removal_progress(const std::string & path, const std::string & id) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & row : pending_removals_) {
    if (row.file_path == path) {
      row.removal_progress = id;
    }
  }
}

void InMemoryFaultStorage::finish_rosbag_removal(const std::string & path, const std::string & expected_progress) {
  std::lock_guard<std::mutex> lock(mutex_);
  pending_removals_.erase(std::remove_if(pending_removals_.begin(), pending_removals_.end(),
                                         [&path, &expected_progress](const auto & row) {
                                           return row.file_path == path && row.removal_progress == expected_progress;
                                         }),
                          pending_removals_.end());
}

size_t InMemoryFaultStorage::get_total_rosbag_storage_bytes() const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Sum per bag, not per fault: one recording can back a burst of correlated
  // faults, and double-counting it would evict bags that still fit the quota.
  // Rows sharing a path can disagree on size while a recording is being
  // finalised, so take the largest - matching the SQLite backend's MAX() and
  // never under-reporting what is on disk.
  std::map<std::string, size_t> bytes_per_path;
  for (const auto & row : rosbag_files_) {
    auto & bytes = bytes_per_path[row.info.file_path];
    bytes = std::max(bytes, row.info.size_bytes);
  }

  for (const auto & row : pending_removals_) {
    auto & bytes = bytes_per_path[row.file_path];
    bytes = std::max(bytes, row.size_bytes);
  }

  size_t total = 0;
  for (const auto & [path, bytes] : bytes_per_path) {
    total += bytes;
  }
  return total;
}

RosbagInventory InMemoryFaultStorage::rosbag_inventory() const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<const RosbagRow *> rows;
  rows.reserve(rosbag_files_.size());
  for (const auto & row : rosbag_files_) {
    rows.push_back(&row);
  }

  // Oldest first, seq breaking the created_at_ns ties a burst guarantees - the
  // SQLite side orders by created_at_ns ASC, id ASC for the same reason.
  std::sort(rows.begin(), rows.end(), [](const RosbagRow * a, const RosbagRow * b) {
    return std::tie(a->info.created_at_ns, a->seq) < std::tie(b->info.created_at_ns, b->seq);
  });

  RosbagInventory inventory;
  inventory.pending = pending_removals_;
  auto & result = inventory.live;
  result.reserve(rows.size());
  for (const auto * row : rows) {
    result.push_back(row->info);
  }
  return inventory;
}

std::vector<RosbagFileInfo> InMemoryFaultStorage::get_pending_rosbag_removals() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_removals_;
}

std::optional<RosbagFileInfo> InMemoryFaultStorage::get_pending_rosbag_removal(const std::string & path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & row : pending_removals_) {
    if (row.file_path == path) {
      return row;
    }
  }
  return std::nullopt;
}

std::vector<RosbagFileInfo> InMemoryFaultStorage::list_rosbags_for_entity(const std::string & entity_fqn) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<const RosbagRow *> rows;
  for (const auto & row : rosbag_files_) {
    // Check if any of the fault's reporting sources contain this entity
    auto fault_it = faults_.find(row.info.fault_code);
    if (fault_it == faults_.end()) {
      continue;
    }
    const auto & fault_state = fault_it->second;
    if (fault_state.reporting_sources.find(entity_fqn) != fault_state.reporting_sources.end()) {
      rows.push_back(&row);
    }
  }

  std::sort(rows.begin(), rows.end(), [](const RosbagRow * a, const RosbagRow * b) {
    return std::tie(b->info.created_at_ns, b->seq) < std::tie(a->info.created_at_ns, a->seq);  // newest first
  });

  std::vector<RosbagFileInfo> result;
  result.reserve(rows.size());
  for (const auto * row : rows) {
    result.push_back(row->info);
  }
  return result;
}

std::vector<fd::FaultRecord> InMemoryFaultStorage::get_all_faults() const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<fd::FaultRecord> result;
  result.reserve(faults_.size());

  for (const auto & [code, state] : faults_) {
    result.push_back(state.to_record());
  }

  return result;
}

std::optional<std::string> InMemoryFaultStorage::get_rosbag_store_id() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return rosbag_store_id_;
}

void InMemoryFaultStorage::set_rosbag_store_id(const std::string & store_id) {
  std::lock_guard<std::mutex> lock(mutex_);
  rosbag_store_id_ = store_id;
}

std::string InMemoryFaultStorage::get_or_create_rosbag_journal_owner_id(const std::string & proposed) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!rosbag_journal_owner_id_) {
    rosbag_journal_owner_id_ = proposed;
  }
  return *rosbag_journal_owner_id_;
}

std::vector<std::string> InMemoryFaultStorage::reclassify_healed_as_cleared(const KeepHealedFn & keep_healed) {
  std::lock_guard<std::mutex> lock(mutex_);
  // The codes are picked before anything changes, so a throwing keep_healed flips nothing.
  std::vector<std::string> reclassified;
  for (const auto & [code, state] : faults_) {
    if (state.status == fd::fault_status::kHealed && !(keep_healed && keep_healed(code))) {
      reclassified.push_back(code);
    }
  }
  const std::set<std::string> affected(reclassified.begin(), reclassified.end());
  for (const auto & code : reclassified) {
    faults_.at(code).status = fd::fault_status::kCleared;
  }

  // Reclassified rows must match CLEARED semantics, snapshots included - the SQLite backend drops
  // them here, and a backend that kept them would answer a snapshot query differently for the
  // same sequence of calls. The near-miss series is retained, as it is on clear_fault.
  if (!retain_snapshots_on_clear_ && !reclassified.empty()) {
    snapshots_.erase(std::remove_if(snapshots_.begin(), snapshots_.end(),
                                    [&affected](const SnapshotData & s) {
                                      return affected.count(s.fault_code) > 0;
                                    }),
                     snapshots_.end());
  }

  return reclassified;
}

}  // namespace ros2_medkit_fault_manager
