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
#include <cstdint>
#include <map>
#include <mutex>
#include <vector>

#ifdef __linux__
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace ros2_medkit_gateway {

/// The gateway's own executor callbacks that are running now. A shutdown that waits for one of
/// them to return can then name it (main.cpp prints them when executor.spin() does not return).
class CallbackActivity {
 public:
  struct Entry {
    const char * name;  // a string literal: marking a scope allocates nothing
    long tid;           // kernel thread id on Linux, 0 elsewhere
    std::chrono::steady_clock::time_point since;
  };

  /// Marks one callback as running for as long as it lives.
  class Scope {
   public:
    Scope(CallbackActivity & activity, const char * name) : activity_(activity), id_(activity.enter(name)) {
    }
    ~Scope() {
      activity_.leave(id_);
    }
    Scope(const Scope &) = delete;
    Scope & operator=(const Scope &) = delete;
    Scope(Scope &&) = delete;
    Scope & operator=(Scope &&) = delete;

   private:
    CallbackActivity & activity_;
    uint64_t id_;
  };

  /// Callbacks running now, the oldest first.
  std::vector<Entry> running() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<Entry> out;
    out.reserve(running_.size());
    for (const auto & [_, entry] : running_) {
      out.push_back(entry);
    }
    return out;
  }

 private:
  uint64_t enter(const char * name) {
#ifdef __linux__
    const long tid = syscall(SYS_gettid);
#else
    const long tid = 0;
#endif
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t id = next_id_++;
    running_.emplace(id, Entry{name, tid, std::chrono::steady_clock::now()});
    return id;
  }

  void leave(uint64_t id) {
    std::lock_guard<std::mutex> lock(mutex_);
    running_.erase(id);
  }

  mutable std::mutex mutex_;
  uint64_t next_id_{0};
  std::map<uint64_t, Entry> running_;
};

}  // namespace ros2_medkit_gateway
