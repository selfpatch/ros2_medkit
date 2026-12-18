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

#include <unistd.h>

#include <functional>
#include <mutex>
#include <utility>

#include "ros2_medkit_fault_manager/retention_worker.hpp"

namespace ros2_medkit_fault_manager {

// Only the recovery tests need to stop after durable journal publication,
// modelling a crash before the production publish/discard handoff finishes.
class RetentionWorkerTestAccess {
 public:
  static void before_journal_cleanup_isolation(RetentionWorker & worker,
                                               std::function<void(const std::string &)> hook) {
    worker.journal_cleanup_before_isolation_for_test_ = std::move(hook);
  }
  static void before_capture_parent_dup(RetentionWorker & worker, std::function<void()> hook) {
    worker.capture_parent_dup_for_test_ = std::move(hook);
  }
  static void finish_removal(RetentionWorker & worker, const core::FreedRecording & recording) {
    worker.finish_removal(recording);
  }
  static void schedule_retry(RetentionWorker & worker, const core::FreedRecording & recording) {
    worker.schedule_retry(recording, false);
  }
  static bool discard_bound_directory(RetentionWorker & worker, const std::string & path) {
    return worker.discard_recording_locked(path);
  }
  static bool journal_root_scheduled(RetentionWorker & worker, const std::string & root) {
    std::lock_guard<std::mutex> lock(worker.mutex_);
    return worker.journal_roots_.count(root) != 0;
  }
  static bool publish_journal(RetentionWorker & worker, const RosbagFileInfo & row) {
    std::lock_guard<std::mutex> lock(worker.journal_mutex_);
    int held_fd = -1;
    const bool published = worker.journal_unstored_locked(row, held_fd);
    if (held_fd >= 0) {
      ::close(held_fd);
    }
    return published;
  }
};

}  // namespace ros2_medkit_fault_manager
