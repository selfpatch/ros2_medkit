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

#include <condition_variable>
#include <cstdint>
#include <mutex>

namespace ros2_medkit_fault_manager {

/// A mutex that grants the lock in the order it was asked for. A thread that releases it and asks
/// again waits behind the threads already waiting, so a loop of short holds cannot starve them.
class FifoMutex {
 public:
  FifoMutex() = default;
  FifoMutex(const FifoMutex &) = delete;
  FifoMutex & operator=(const FifoMutex &) = delete;
  FifoMutex(FifoMutex &&) = delete;
  FifoMutex & operator=(FifoMutex &&) = delete;
  ~FifoMutex() = default;

  void lock() {
    std::unique_lock<std::mutex> guard(mutex_);
    const uint64_t ticket = next_ticket_++;
    turn_.wait(guard, [this, ticket]() {
      return serving_ == ticket;
    });
  }

  void unlock() {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      ++serving_;
    }
    turn_.notify_all();
  }

 private:
  std::mutex mutex_;
  std::condition_variable turn_;
  uint64_t next_ticket_{0};  ///< Guarded by mutex_.
  uint64_t serving_{0};      ///< Guarded by mutex_.
};

}  // namespace ros2_medkit_fault_manager
