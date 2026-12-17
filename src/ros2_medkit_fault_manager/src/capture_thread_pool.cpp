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

#include "ros2_medkit_fault_manager/capture_thread_pool.hpp"

#include <algorithm>
#include <cstddef>
#include <system_error>
#include <utility>

namespace ros2_medkit_fault_manager {

CaptureThreadPool::CaptureThreadPool(std::size_t pool_size, std::size_t queue_depth, QueueFullPolicy full_policy,
                                     core::LogSink & log, std::function<void(const std::string &)> capture_fn,
                                     std::string logger_name, PriorityFn priority_of)
  : queue_depth_(queue_depth == 0 ? 1 : queue_depth)
  , full_policy_(full_policy)
  , log_(log)
  , logger_name_(std::move(logger_name))
  , capture_fn_(std::move(capture_fn))
  , priority_of_(std::move(priority_of)) {
  // Defensive clamp: this is a public class. Callers (the node) validate to >= 1.
  // With 0 workers nothing drains the queue; with queue_depth 0 nothing is queued.
  // queue_depth_ is clamped in the initializer above.
  const std::size_t worker_count = pool_size == 0 ? 1 : pool_size;
  workers_.reserve(worker_count);
  for (std::size_t i = 0; i < worker_count; ++i) {
    workers_.emplace_back([this] {
      worker_loop();
    });
  }
}

CaptureThreadPool::~CaptureThreadPool() {
  shutdown();
}

EnqueueOutcome CaptureThreadPool::enqueue(const std::string & fault_code, uint8_t severity) {
  const Job incoming{0, fault_code, severity};
  std::unique_lock<std::mutex> lock(queue_mutex_);
  for (int read = 0;; ++read) {
    if (stop_) {
      return {EnqueueResult::kRejectedShuttingDown, std::nullopt};
    }
    if (queue_.size() < queue_depth_) {
      queue_.push_back({next_seq_++, fault_code, severity});
      cv_.notify_one();
      return {EnqueueResult::kAccepted, std::nullopt};
    }
    if (!priority_of_) {
      return drop_lowest(incoming, std::vector<int64_t>(queue_.size(), 0), 0);
    }
    if (read == kMaxPriorityReads) {
      break;
    }
    const std::vector<Job> seen(queue_.begin(), queue_.end());
    lock.unlock();
    std::vector<int64_t> priorities = priorities_of(seen, &incoming);
    lock.lock();
    if (unchanged(seen)) {
      const int64_t incoming_priority = priorities.back();
      priorities.pop_back();
      return drop_lowest(incoming, priorities, incoming_priority);
    }
  }
  EnqueueOutcome outcome = drop_lowest(incoming, std::vector<int64_t>(queue_.size(), 0), 0);
  lock.unlock();
  core::logf(log_, core::LogLevel::kDebug, logger_name_,
             "Capture queue changed during %d priority reads; full-queue drop for '%s' decided FIFO", kMaxPriorityReads,
             fault_code.c_str());
  return outcome;
}

EnqueueOutcome CaptureThreadPool::drop_lowest(const Job & incoming, const std::vector<int64_t> & priorities,
                                              int64_t incoming_priority) {
  int64_t lowest = incoming_priority;
  for (const int64_t p : priorities) {
    lowest = std::min(lowest, p);
  }
  // The candidates in age order are the pending jobs, then the incoming one.
  std::optional<std::size_t> victim;
  if (full_policy_ == QueueFullPolicy::kDropOldest) {
    const auto first = std::find(priorities.begin(), priorities.end(), lowest);
    if (first != priorities.end()) {
      victim = static_cast<std::size_t>(first - priorities.begin());
    }
  } else if (incoming_priority != lowest) {
    const auto last = std::find(priorities.rbegin(), priorities.rend(), lowest);
    victim = static_cast<std::size_t>(priorities.rend() - last) - 1;
  }
  dropped_captures_.fetch_add(1, std::memory_order_relaxed);
  if (!victim) {
    return {EnqueueResult::kDroppedNewest, std::nullopt, incoming_priority};
  }
  const auto evicted_job = queue_.begin() + static_cast<std::ptrdiff_t>(*victim);
  std::string evicted = std::move(evicted_job->code);
  queue_.erase(evicted_job);
  queue_.push_back({next_seq_++, incoming.code, incoming.severity});
  cv_.notify_one();
  return {EnqueueResult::kEvictedOldest, std::move(evicted), lowest};
}

void CaptureThreadPool::update_severity(const std::string & fault_code, uint8_t severity) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  for (auto & job : queue_) {
    if (job.code == fault_code) {
      job.severity = severity;
    }
  }
}

bool CaptureThreadPool::unchanged(const std::vector<Job> & seen) const {
  return std::equal(queue_.begin(), queue_.end(), seen.begin(), seen.end(), [](const Job & now, const Job & then) {
    return now.seq == then.seq && now.severity == then.severity;
  });
}

std::deque<CaptureThreadPool::Job>::iterator
CaptureThreadPool::highest_still_pending(const std::vector<Job> & seen, const std::vector<int64_t> & priorities) {
  auto picked = queue_.end();
  int64_t highest = 0;
  // queue_ and seen are both in seq order: one walk matches them.
  std::size_t read = 0;
  for (auto job = queue_.begin(); job != queue_.end() && read < seen.size(); ++job) {
    while (read < seen.size() && seen[read].seq < job->seq) {
      ++read;
    }
    if (read < seen.size() && seen[read].seq == job->seq && (picked == queue_.end() || priorities[read] > highest)) {
      picked = job;
      highest = priorities[read];
    }
  }
  return picked;
}

std::vector<int64_t> CaptureThreadPool::priorities_of(const std::vector<Job> & jobs, const Job * incoming) const {
  std::vector<std::string> codes;
  std::vector<uint8_t> severities;
  codes.reserve(jobs.size() + 1);
  severities.reserve(jobs.size() + 1);
  for (const auto & job : jobs) {
    codes.push_back(job.code);
    severities.push_back(job.severity);
  }
  if (incoming != nullptr) {
    codes.push_back(incoming->code);
    severities.push_back(incoming->severity);
  }
  if (priority_of_) {
    try {
      std::vector<int64_t> read = priority_of_(codes, severities);
      if (read.size() == codes.size()) {
        return read;
      }
    } catch (...) {
      // A failed read counts as every priority 0.
    }
  }
  return std::vector<int64_t>(codes.size(), 0);
}

void CaptureThreadPool::shutdown() noexcept {
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (stop_) {
      return;
    }
    stop_ = true;
    queue_.clear();  // discard pending jobs atomically with setting stop_
  }
  cv_.notify_all();
  for (auto & worker : workers_) {
    if (worker.joinable()) {
      // join() only throws std::system_error, and only for a self-join
      // (resource_deadlock_would_occur). shutdown() runs on the owner/destructor
      // thread, never on a worker, so that cannot happen here. The catch keeps
      // shutdown() noexcept and, in the impossible-in-practice case that one join
      // fails, still lets us join the remaining workers instead of terminating.
      try {
        worker.join();
      } catch (const std::system_error & e) {
        core::logf(log_, core::LogLevel::kError, logger_name_, "CaptureThreadPool worker join failed: %s", e.what());
      }
    }
  }
  // Release captured shared_ptrs deterministically, before owning objects vanish.
  capture_fn_ = nullptr;
}

std::size_t CaptureThreadPool::pending_size() const {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  return queue_.size();
}

bool CaptureThreadPool::take_next(std::unique_lock<std::mutex> & lock, std::string & code) {
  std::vector<Job> seen;
  std::vector<int64_t> priorities;
  for (int read = 0;; ++read) {
    cv_.wait(lock, [this] {
      return stop_ || !queue_.empty();
    });
    if (stop_) {
      return false;  // check stop BEFORE dispatch -> pending discarded, not drained
    }
    const bool choice = queue_.size() > 1 && static_cast<bool>(priority_of_);
    if (choice && read < kMaxPriorityReads) {
      seen.assign(queue_.begin(), queue_.end());
      lock.unlock();
      priorities = priorities_of(seen, nullptr);
      lock.lock();
      if (!unchanged(seen)) {
        continue;
      }
      // max_element returns the first of equal maxima: FIFO among equal priorities.
      const auto highest = std::max_element(priorities.begin(), priorities.end());
      const auto picked = queue_.begin() + (highest - priorities.begin());
      code = std::move(picked->code);
      queue_.erase(picked);
      return true;
    }
    // Out of reads: the priorities of the last read decide among the jobs it saw, arrival order among the others.
    auto picked = queue_.begin();
    const char * rule = "as the oldest";
    if (choice) {
      const auto highest = highest_still_pending(seen, priorities);
      if (highest != queue_.end()) {
        picked = highest;
        rule = "by the last read";
      }
    }
    code = std::move(picked->code);
    queue_.erase(picked);
    if (choice) {
      lock.unlock();
      core::logf(log_, core::LogLevel::kDebug, logger_name_,
                 "Capture queue changed during %d priority reads; picked '%s' %s", kMaxPriorityReads, code.c_str(),
                 rule);
      lock.lock();
    }
    return true;
  }
}

void CaptureThreadPool::worker_loop() {
  for (;;) {
    std::string job;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      if (!take_next(lock, job)) {
        return;
      }
    }  // release lock BEFORE running the (multi-second) job
    try {
      if (capture_fn_) {
        capture_fn_(job);
      }
    } catch (const std::exception & e) {
      core::logf(log_, core::LogLevel::kError, logger_name_, "Capture job for '%s' threw: %s", job.c_str(), e.what());
    } catch (...) {
      core::logf(log_, core::LogLevel::kError, logger_name_, "Capture job for '%s' threw unknown exception",
                 job.c_str());
    }
  }
}

}  // namespace ros2_medkit_fault_manager
