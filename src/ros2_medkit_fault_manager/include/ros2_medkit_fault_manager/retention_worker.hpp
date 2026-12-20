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

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_manager/core/log_sink.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_retention.hpp"

namespace ros2_medkit_fault_manager {

/// Runs the file system work that follows a rosbag row change, such as removing a directory
/// no row names any more.
///
/// kThread: one thread runs the posted jobs in FIFO order, and a periodic job when one is set.
/// kInline: post() runs the job at once on the calling thread; there is no periodic job. In both
/// modes a job that throws is logged as an ERROR, and every job ends with the DEBUG line
/// `retention job done: <kind>` (`periodic` for the periodic job). post() after drain_and_stop()
/// logs a WARN and drops the job.
class RetentionWorker {
 public:
  static constexpr const char * kUnstoredJournalSuffix = ".ros2_medkit_unstored";
  enum class Mode { kThread, kInline };

  RetentionWorker(core::LogSink & log_sink, std::string logger_name, Mode mode, FaultStorage * storage);
  /// Runs drain_and_stop().
  ~RetentionWorker();

  RetentionWorker(const RetentionWorker &) = delete;
  RetentionWorker & operator=(const RetentionWorker &) = delete;
  RetentionWorker(RetentionWorker &&) = delete;
  RetentionWorker & operator=(RetentionWorker &&) = delete;

  void post(std::string kind, std::function<void()> job);

  /// Run @p job every @p interval on the worker thread, the first time one interval from now. It
  /// runs only while no posted job waits, and the next interval starts when it ends, so periods
  /// missed behind a long job give one run. Replaces an earlier periodic job. kInline stores
  /// nothing: it has no thread that could wait for the deadline.
  void set_periodic(std::chrono::seconds interval, std::function<void()> job);

  /// Remove the periodic job. Failed removals still have their own retry deadline.
  void clear_periodic();

  /// How often the thread came out of its wait: for a job, a stop, a periodic deadline or a change
  /// of the periodic job. For tests: a wake is not observable from outside the process.
  uint64_t wakes() const;

  /// Remove the directory of @p recording on the calling thread, then log the removal with its
  /// reason: `Recording removed: <id> (its max_bags)`, `(fault cleared)`, `(fault healed)`,
  /// `(max_age_sec.active)`, `.healed`, `.cleared`, `(min_free_disk_mb)` or `(DELETE)`, or main's
  /// `Deleted old bag '<path>' to enforce storage limit` for the quota. No line when nothing was
  /// removed, and none for a stale row. A failure logs a WARN with the path, the reason and the
  /// error.
  /// @return true when the directory is gone
  bool remove_recording(const core::FreedRecording & recording, bool log_success = true,
                        bool * storage_failure = nullptr);

  /// Remember a live recording before a later loss of parent search permission.
  /// A newly opened capture replaces a stale cached identity only after its
  /// parent descriptor is retained; discovery preserves the existing binding.
  /// False when the writer's directory could not be fully registered.
  /// On failure, @p newly_bound reports whether this call retained its first
  /// observed identity so the caller can still stage the partial recording.
  bool remember_directory(const std::string & path, bool opened_for_capture = false, bool * newly_bound = nullptr);
  /// Whether this worker has observed and bound the directory at this path.
  bool has_remembered_directory(const std::string & path) const;
  /// The identity captured before a removal decision. No file-system lookup:
  /// the public path may already name a replacement volume or directory.
  std::optional<std::string> remembered_directory_id(const std::string & path) const;
  /// True only when the public name still resolves to the directory bound when the writer opened it.
  bool matches_remembered_directory(const std::string & path) const;
  /// Open the exact directory the writer registered. Caller closes the fd.
  /// Returns -1 if the public name no longer owns that directory.
  int open_remembered_directory(const std::string & path) const;
  /// Whether a remembered recording still has the parent directory where it was first observed.
  /// An unknown path has no saved identity and returns nullopt.
  std::optional<bool> remembered_parent_matches(const std::string & path) const;
  /// A capture on a root already known unavailable at startup cannot claim it as the original volume.
  void set_capture_root_authoritative(bool authoritative);
  /// A captured directory under this root is currently hidden by a different parent directory.
  bool has_displaced_capture(const std::string & storage_root, bool for_store_marker = false);
  /// Retire a cached identity only when the path no longer resolves to that directory.
  /// A newer registration at the same path survives a delayed stale cleanup.
  void forget_directory(const std::string & path);

  enum class UnstoredRemoval { kRemoved, kPending, kInDoubt };
  /// Stage an unserved bag as charged pending before removing it. If storage
  /// definitely rejects the stage, publish a restart journal before deletion.
  UnstoredRemoval discard_unstored_recording(const RosbagFileInfo & row);
  /// Resolve the durable journal owner while storage is healthy, before a
  /// writer opens. A later metadata failure can then publish its journal offline.
  bool prepare_journal_owner();
  /// Stage journaled bags as pending when storage recovers, then retry removal.
  /// False means at least one bag is still uncharged and new captures must wait.
  bool recover_unstored(const std::string & storage_root);

  /// After a verified remount, identify exact pending paths on the hidden backing directory.
  static std::unordered_set<std::string> hidden_removals(const std::vector<RosbagFileInfo> & pending);

  /// A pending path proves a legacy disk returned only when its saved directory
  /// identity matches the directory now at that path. An unbound pending row
  /// or a replacement directory is not evidence of recovery.
  static bool pending_directory_found(const std::string & path, const std::string & progress);

  /// Match a live public directory without consulting a removal quarantine.
  /// nullopt means an I/O or permission failure, so no publication decision is safe.
  static std::optional<bool> live_directory_matches(const std::string & path, const std::string & identity);

  /// Retry each failed unlink or finalization once, without holding the queue mutex during I/O.
  void retry_removals();

  /// True while a failed removal is queued or being retried by this worker.
  bool has_removal_retry(const std::string & path, const std::string & progress) const;

  /// Post one job that runs remove_recording() for each of @p recordings. Posts nothing when
  /// @p recordings is empty.
  void post_removals(std::string kind, std::vector<core::FreedRecording> recordings);

  /// Run every job posted so far, then stop the thread. Does not wait for the periodic job's
  /// deadline and does not run the periodic job again. Idempotent.
  void drain_and_stop();

 private:
  friend class RetentionWorkerTestAccess;

  struct Job {
    std::string kind;
    std::function<void()> run;
  };

  struct Retry {
    core::FreedRecording recording;
    bool directory_gone;
  };

  void schedule_retry(const core::FreedRecording & recording, bool directory_gone);
  bool discard_recording_locked(const std::string & path);
  bool journal_unstored_locked(const RosbagFileInfo & row, int & held_fd, const std::string & bound_identity = {});
  void schedule_journal_retry(const std::string & root);
  const std::string & journal_owner_id();
  void finish_removal(const core::FreedRecording & recording, bool * storage_failure = nullptr);
  bool remove_recording_locked(const core::FreedRecording & recording, bool log_success, bool * storage_failure,
                               bool journal_owned);
  void thread_loop();
  void run_job(const Job & job);

  core::LogSink & log_sink_;
  const std::string logger_name_;
  using Clock = std::chrono::steady_clock;

  const Mode mode_;
  FaultStorage * const storage_;  ///< Required and outlives the worker.
  std::vector<Retry> retries_;
  std::set<std::pair<std::string, std::string>> active_retries_;
  std::unordered_set<std::string> journal_roots_;
  std::function<void(const std::string &)> journal_cleanup_before_isolation_for_test_;
  std::function<void()> capture_parent_dup_for_test_;
  std::unordered_map<std::string, std::string> live_directories_;
  struct CaptureRoot {
    std::string identity;
    int fd;
    bool authoritative;
  };
  std::unordered_map<std::string, std::vector<CaptureRoot>> capture_roots_;
  bool capture_root_authoritative_{true};
  std::mutex journal_mutex_;
  std::mutex isolation_mutex_;
  std::mutex journal_owner_mutex_;
  std::condition_variable journal_owner_cv_;
  bool journal_owner_loading_{false};
  bool journal_owner_initialized_{false};
  std::string journal_owner_id_;
  std::unordered_map<std::string, RosbagFileInfo> unconfirmed_unstored_;  ///< Under journal_mutex_
  std::mutex retry_batch_mutex_;
  Clock::time_point retry_due_{Clock::time_point::max()};
  Clock::time_point journal_due_{Clock::time_point::max()};
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Job> queue_;
  bool stopping_{false};
  std::function<void()> periodic_;  ///< Empty: no periodic job and no deadline
  std::chrono::seconds periodic_interval_{0};
  Clock::time_point periodic_due_;
  uint64_t periodic_version_{0};  ///< Advanced by each set_periodic() and clear_periodic()
  bool periodic_changed_{false};  ///< Wakes the thread to take the new deadline
  uint64_t wakes_{0};
  std::thread thread_;
};

}  // namespace ros2_medkit_fault_manager
