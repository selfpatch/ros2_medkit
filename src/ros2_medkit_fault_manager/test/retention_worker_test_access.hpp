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

#include <mutex>

#include "ros2_medkit_fault_manager/retention_worker.hpp"

namespace ros2_medkit_fault_manager {

// Only the recovery tests need to stop after durable journal publication,
// modelling a crash before the production publish/discard handoff finishes.
class RetentionWorkerTestAccess {
 public:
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
