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

#include "ros2_medkit_gateway/core/http/request_audit.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace ros2_medkit_gateway {
namespace {

bool charge(std::size_t & remaining, std::size_t count, std::size_t unit = 1) {
  if (count > remaining / unit) {
    return false;
  }
  remaining -= count * unit;
  return true;
}

bool charge_string(std::size_t & remaining, const std::string & value) {
  // Charge capacity and the terminator even for strings stored inline.
  return charge(remaining, value.capacity()) && charge(remaining, 1);
}

bool charge_codes(std::size_t & remaining, const std::vector<std::string> & codes) {
  return charge(remaining, codes.capacity(), sizeof(std::string)) &&
         std::all_of(codes.begin(), codes.end(), [&](const std::string & code) {
           return charge_string(remaining, code);
         });
}

}  // namespace

RequestAuditFilter::RequestAuditFilter(const AuditConfig & config)
  : record_for_(config.enabled ? config.record_for : AuthRequirement::NONE) {
  if (record_for_ != AuthRequirement::NONE) {
    exclude_paths_.reserve(config.exclude_paths.size());
    for (const auto & pattern : config.exclude_paths) {
      exclude_paths_.emplace_back(pattern);
    }
  }
}

bool RequestAuditFilter::records(const std::string & method, const std::string & path) const {
  if (record_for_ == AuthRequirement::NONE || method.empty() || path.empty()) {
    return false;
  }
  if (record_for_ == AuthRequirement::WRITE && !WriteOnlyAuthRequirementPolicy::is_write_method(method)) {
    return false;
  }
  return std::none_of(exclude_paths_.begin(), exclude_paths_.end(), [&](const AuthPathPattern & pattern) {
    return pattern.matches(path);
  });
}

AsyncRequestAudit::AsyncRequestAudit(std::unique_ptr<RequestAuditSink> sink, std::size_t capacity,
                                     std::size_t byte_budget)
  : sink_(std::move(sink)), capacity_(capacity), byte_budget_(byte_budget) {
  if (!sink_ || capacity_ == 0 || byte_budget_ == 0) {
    throw std::invalid_argument("Request auditing requires a sink and positive queue and byte capacities");
  }
  worker_ = std::thread(&AsyncRequestAudit::run, this);
}

AsyncRequestAudit::~AsyncRequestAudit() {
  drain();
}

void AsyncRequestAudit::enqueue(RequestAuditEntry entry) {
  // Compute the charge outside the queue lock. The entry and its owned capacities
  // are bounded separately from deque and allocator bookkeeping.
  auto remaining = byte_budget_;
  if (!charge(remaining, sizeof(QueuedEntry)) || !charge_string(remaining, entry.method) ||
      !charge_string(remaining, entry.path) || (entry.caller && !charge_string(remaining, entry.caller->sub)) ||
      !charge_codes(remaining, entry.cleared_fault_codes) || !charge_codes(remaining, entry.auto_cleared_codes)) {
    record_drop();
    return;
  }
  const auto bytes = byte_budget_ - remaining;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closing_ || queue_.size() == capacity_ || bytes > byte_budget_ - retained_bytes_) {
      ++stats_.dropped;
      return;
    }
    queue_.push_back({std::move(entry), bytes});
    retained_bytes_ += bytes;
  }
  ready_.notify_one();
}

void AsyncRequestAudit::record_drop() {
  std::lock_guard<std::mutex> lock(mutex_);
  ++stats_.dropped;
}

AsyncRequestAudit::Stats AsyncRequestAudit::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void AsyncRequestAudit::drain() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
  }
  ready_.notify_one();
  if (worker_.joinable()) {
    worker_.join();
  }
}

void AsyncRequestAudit::run() {
  for (;;) {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this] {
      return closing_ || !queue_.empty();
    });
    if (queue_.empty()) {
      return;
    }
    const auto bytes = queue_.front().bytes;
    bool written = false;
    {
      auto entry = std::move(queue_.front().entry);
      queue_.pop_front();
      lock.unlock();
      try {
        written = sink_->write(entry);
      } catch (...) {
        // A broken sink cannot stop this worker from draining remaining entries.
      }
    }
    lock.lock();
    retained_bytes_ -= bytes;
    if (!written) {
      stats_.healthy = false;
      ++stats_.dropped;
    }
  }
}

}  // namespace ros2_medkit_gateway
