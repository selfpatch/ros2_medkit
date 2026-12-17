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
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "ros2_medkit_fault_manager/core/log_sink.hpp"

namespace ros2_medkit_fault_manager {

/// Victim of a full queue among the jobs that tie for the lowest priority.
enum class QueueFullPolicy {
  kRejectNewest,  ///< The newest: the incoming job when it ties.
  kDropOldest     ///< The oldest.
};

/// Result of an enqueue attempt.
enum class EnqueueResult {
  kAccepted,             ///< Queued; will run.
  kDroppedNewest,        ///< Queue full: the incoming job was the one to drop.
  kEvictedOldest,        ///< Queue full: a pending job was dropped (evicted_code), the incoming one queued.
  kRejectedShuttingDown  ///< Pool is shutting down: not queued, will not run.
};

struct EnqueueOutcome {
  EnqueueResult result;
  std::optional<std::string> evicted_code;  ///< Set only for kEvictedOldest.
  int64_t dropped_priority{0};              ///< kDroppedNewest, kEvictedOldest: priority the drop decided with.
};

/// Bounded worker pool that runs fault-capture jobs off the service thread.
///
/// Caps concurrent in-flight captures at pool_size and bounds pending work at
/// queue_depth, giving peak memory and thread count a hard upper bound under a
/// fault storm. See issue #441.
///
/// A worker runs the pending job with the highest priority, FIFO among equals. A full queue drops
/// the job with the lowest priority, the incoming one included; full_policy breaks a tie.
/// Each job keeps the severity it was queued with, changed by update_severity(). Priorities are
/// read from the codes and severities when a job is picked and when a victim is chosen, outside the
/// queue mutex. A decision applies only if the pending jobs did not change during the read, else it
/// reads again. After kMaxPriorityReads a pick takes the highest job of the last read that is still
/// pending, the oldest job when none is, and a drop is FIFO; both log at DEBUG.
///
/// enqueue() and update_severity() run in the core's capture hooks, under the core mutex. A
/// worker's reads run with no core lock. priority_of must never acquire the core mutex.
class CaptureThreadPool {
 public:
  /// Priorities of the captures of @p fault_codes with @p severities, in order. Higher runs first and
  /// is dropped last. One call per decision, with every job it compares: one policy generation per
  /// decision.
  using PriorityFn = std::function<std::vector<int64_t>(const std::vector<std::string> & fault_codes,
                                                        const std::vector<uint8_t> & severities)>;

  /// Reads of one decision before it falls back to FIFO.
  static constexpr int kMaxPriorityReads = 3;

  /// @param pool_size  Number of worker threads (clamped to >= 1).
  /// @param queue_depth  Max pending jobs (clamped to >= 1).
  /// @param full_policy  Victim among equal lowest priorities when the pending queue is full.
  /// @param log  Sink for worker-side capture failures. Must outlive the pool.
  /// @param capture_fn  Invoked per job on a worker thread. Must be thread-safe
  ///        for pool_size concurrent calls. Exceptions are caught and logged.
  /// @param logger_name  Logger name of the lines written to @p log.
  /// @param priority_of  Thread-safe. A throw or a result of another size counts as every priority 0.
  ///        Empty: every priority is 0 (FIFO).
  CaptureThreadPool(std::size_t pool_size, std::size_t queue_depth, QueueFullPolicy full_policy, core::LogSink & log,
                    std::function<void(const std::string &)> capture_fn, std::string logger_name = "fault_manager",
                    PriorityFn priority_of = {});
  ~CaptureThreadPool();

  CaptureThreadPool(const CaptureThreadPool &) = delete;
  CaptureThreadPool & operator=(const CaptureThreadPool &) = delete;
  CaptureThreadPool(CaptureThreadPool &&) = delete;
  CaptureThreadPool & operator=(CaptureThreadPool &&) = delete;

  /// Enqueue a capture job of @p fault_code, whose fault has @p severity now. Thread-safe. On a full
  /// queue it calls priority_of and waits for it.
  EnqueueOutcome enqueue(const std::string & fault_code, uint8_t severity = 0);

  /// Set the severity of every pending job of @p fault_code. Thread-safe.
  void update_severity(const std::string & fault_code, uint8_t severity);

  /// Stop accepting work, let in-flight jobs finish, discard pending, join all
  /// workers. Idempotent and noexcept. Called by the destructor.
  void shutdown() noexcept;

  /// Lifetime total of full-queue drops (kDroppedNewest + kEvictedOldest).
  uint64_t dropped_captures() const {
    return dropped_captures_.load();
  }

  /// Current number of pending (not yet started) jobs. For tests/observability.
  std::size_t pending_size() const;

 private:
  struct Job {
    uint64_t seq;  ///< Unique per enqueue, rising: queue_ is in seq order
    std::string code;
    uint8_t severity;
  };

  void worker_loop();

  /// Wait for a pending job and move the code of the one with the highest priority into @p code.
  /// Expects @p lock held; holds it again on return. False once the pool stops.
  bool take_next(std::unique_lock<std::mutex> & lock, std::string & code);

  /// Drop the lowest of the full queue and @p incoming. @p priorities are those of queue_, in
  /// order. Expects queue_mutex_ held.
  EnqueueOutcome drop_lowest(const Job & incoming, const std::vector<int64_t> & priorities, int64_t incoming_priority);

  /// Whether queue_ still holds exactly @p seen, with the same severities. Expects queue_mutex_ held.
  bool unchanged(const std::vector<Job> & seen) const;

  /// The pending job with the highest of @p priorities among the jobs of @p seen still pending, the
  /// oldest among equals; queue_.end() when none is. Expects queue_mutex_ held.
  std::deque<Job>::iterator highest_still_pending(const std::vector<Job> & seen,
                                                  const std::vector<int64_t> & priorities);

  /// priority_of_ of @p jobs, then of @p incoming when given, in one call. Every priority is 0
  /// without a function, after a throw or for a result of another size. Called without queue_mutex_.
  std::vector<int64_t> priorities_of(const std::vector<Job> & jobs, const Job * incoming) const;

  const std::size_t queue_depth_;
  const QueueFullPolicy full_policy_;
  core::LogSink & log_;
  std::string logger_name_;
  std::function<void(const std::string &)> capture_fn_;
  /// Never reset: an enqueue() can be reading priorities while shutdown() runs.
  const PriorityFn priority_of_;

  mutable std::mutex queue_mutex_;
  std::condition_variable cv_;
  std::deque<Job> queue_;
  uint64_t next_seq_{0};
  bool stop_{false};

  std::atomic<uint64_t> dropped_captures_{0};
  std::vector<std::thread> workers_;
};

}  // namespace ros2_medkit_fault_manager
