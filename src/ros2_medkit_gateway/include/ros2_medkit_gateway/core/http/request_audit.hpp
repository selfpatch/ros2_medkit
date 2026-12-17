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
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "ros2_medkit_gateway/core/auth/auth_requirement_policy.hpp"
#include "ros2_medkit_gateway/core/auth/caller_identity.hpp"
#include "ros2_medkit_gateway/core/config.hpp"

namespace ros2_medkit_gateway {

class RequestAuditFilter {
 public:
  explicit RequestAuditFilter(const AuditConfig & config);
  bool records(const std::string & method, const std::string & path) const;

 private:
  AuthRequirement record_for_;
  std::vector<AuthPathPattern> exclude_paths_;
};

struct RequestAuditEntry {
  std::string method;
  std::string path;
  int status;
  std::int64_t response_time_unix_ms;
  std::optional<CallerIdentity> caller;
  std::vector<std::string> cleared_fault_codes;
  std::vector<std::string> auto_cleared_codes;
};

class RequestAuditSink {
 public:
  virtual ~RequestAuditSink() = default;

  /// Runs on the audit worker. Return true when the destination accepts the entry.
  /// A false return or exception increments dropped and latches healthy false until restart.
  /// The default sink rejects filtered INFO entries. After handoff to ROS it cannot detect output failures.
  virtual bool write(const RequestAuditEntry & entry) = 0;
};

class AsyncRequestAudit {
 public:
  static constexpr std::size_t kDefaultCapacity = 1024;

  struct Stats {
    std::size_t dropped{0};
    bool healthy{true};
  };

  explicit AsyncRequestAudit(std::unique_ptr<RequestAuditSink> sink, std::size_t capacity = kDefaultCapacity,
                             std::size_t byte_budget = kDefaultAuditByteBudget);
  ~AsyncRequestAudit();

  /// Drop the incoming entry on overflow. Never wait for the sink.
  void enqueue(RequestAuditEntry entry);

  void record_drop();

  std::size_t byte_budget() const {
    return byte_budget_;
  }

  /// Stop accepting entries and drain the queue, after HTTP workers have exited.
  void drain();

  /// Destination health is sticky. Queue and size limits increment only the drop count.
  Stats stats() const;

  std::size_t audit_dropped_writes() const {
    return stats().dropped;
  }

  bool audit_healthy() const {
    return stats().healthy;
  }

 private:
  struct QueuedEntry {
    RequestAuditEntry entry;
    std::size_t bytes;
  };

  void run();

  std::unique_ptr<RequestAuditSink> sink_;
  const std::size_t capacity_;
  const std::size_t byte_budget_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<QueuedEntry> queue_;
  std::size_t retained_bytes_{0};  ///< Includes the entry currently being written.
  bool closing_{false};
  Stats stats_;
  std::thread worker_;
};

}  // namespace ros2_medkit_gateway
