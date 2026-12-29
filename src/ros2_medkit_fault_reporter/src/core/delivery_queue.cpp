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

#include "ros2_medkit_fault_reporter/core/delivery_queue.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

namespace ros2_medkit_fault_reporter::core {

namespace fd = ros2_medkit::fault_detection;

namespace {

std::chrono::steady_clock::duration to_ticks(double seconds) {
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds));
}

}  // namespace

double resend_wait_sec(int n, const DeliveryConfig & config, double unit) {
  const double shortest = config.ack_timeout_sec;
  // ldexp returns infinity for a large n, and min() takes max_backoff_sec then.
  const double longest = std::max(shortest, std::min(config.max_backoff_sec, std::ldexp(shortest, n - 1)));
  return shortest + unit * (longest - shortest);
}

DeliveryQueue::DeliveryQueue(const DeliveryConfig & config, Random random)
  : config_(config), random_(std::move(random)) {
}

DeliveryQueue::Pushed DeliveryQueue::push(fd::FaultReport report) {
  const auto incoming = queues_.try_emplace(report.fault_code).first;
  incoming->second.entries.push_back({next_id_++, std::move(report)});
  if (pending_ < static_cast<size_t>(config_.max_pending)) {
    ++pending_;
    return {true, {}};
  }

  auto longest = queues_.end();
  size_t repeat = 0;
  for (auto it = queues_.begin(); it != queues_.end(); ++it) {
    if (longest != queues_.end() && it->second.entries.size() <= longest->second.entries.size()) {
      continue;
    }
    if (const size_t found = oldest_repeat(it->second)) {
      longest = it;
      repeat = found;
    }
  }
  if (longest == queues_.end()) {
    incoming->second.entries.pop_back();
    if (incoming->second.entries.empty()) {
      queues_.erase(incoming);
    }
    return {false, {}};
  }
  auto & entries = longest->second.entries;
  entries.erase(std::next(entries.begin(), static_cast<std::ptrdiff_t>(repeat)));
  const bool named = std::exchange(longest->second.trimmed, true);
  return {true, named ? std::string{} : longest->first};
}

std::vector<std::string> DeliveryQueue::set_visible(bool visible, TimePoint now) {
  std::vector<std::string> lost;
  if (visible == visible_) {
    return lost;
  }
  visible_ = visible;
  for (auto & [code, queue] : queues_) {
    if (visible) {
      // At least ack_timeout_sec: a manager that just started loses its answer to a client it has not
      // discovered yet, and counts the report again when it is resent.
      queue.due = now + to_ticks((1.0 + random_()) * config_.ack_timeout_sec);
    } else if (queue.in_flight) {
      queue.in_flight = false;
      --queue.attempts;
      lost.push_back(code);
    }
  }
  return lost;
}

DeliveryQueue::Due DeliveryQueue::take_due(TimePoint now) {
  Due due;
  for (auto it = queues_.begin(); it != queues_.end();) {
    collect_due(it->first, it->second, now, due);
    it = it->second.entries.empty() ? queues_.erase(it) : std::next(it);
  }
  return due;
}

DeliveryQueue::Due DeliveryQueue::take_due(const std::string & code, TimePoint now) {
  Due due;
  const auto it = queues_.find(code);
  if (it != queues_.end()) {
    collect_due(it->first, it->second, now, due);
    if (it->second.entries.empty()) {
      queues_.erase(it);
    }
  }
  return due;
}

void DeliveryQueue::collect_due(const std::string & code, CodeQueue & queue, TimePoint now, Due & due) {
  if (!visible_ || now < queue.due) {
    return;
  }
  std::optional<std::chrono::duration<double>> unanswered_for;
  if (queue.in_flight) {
    if (config_.max_attempts > 0 && queue.attempts >= config_.max_attempts) {
      due.gave_up.push_back(code);
      pop_front(queue);
      if (queue.entries.empty()) {
        return;
      }
    } else {
      unanswered_for = now - queue.sent_at;
    }
  }
  if (queue.attempts < std::numeric_limits<int>::max()) {
    ++queue.attempts;
  }
  queue.in_flight = true;
  queue.sent_at = now;
  queue.due = now + to_ticks(resend_wait_sec(queue.attempts, config_, random_()));
  const Entry & front = queue.entries.front();
  due.send.push_back({front.id, front.report, queue.attempts, unanswered_for});
}

bool DeliveryQueue::answered(const std::string & code, uint64_t id) {
  const auto it = queues_.find(code);
  if (it == queues_.end() || it->second.entries.front().id != id) {
    return false;
  }
  pop_front(it->second);
  if (it->second.entries.empty()) {
    queues_.erase(it);
  }
  return true;
}

DeliveryQueue::Notice DeliveryQueue::take_notice() {
  if (!visible_ && pending_ > 0 && !told_waiting_) {
    told_waiting_ = true;
    return Notice::kWaiting;
  }
  if (visible_ && told_waiting_) {
    told_waiting_ = false;
    return Notice::kBack;
  }
  return Notice::kNone;
}

DeliveryQueue::Dropped DeliveryQueue::shrink(size_t max) {
  Dropped dropped;
  for (auto & [code, queue] : queues_) {
    while (pending_ > max) {
      const size_t repeat = oldest_repeat(queue);
      if (repeat == 0) {
        break;
      }
      queue.entries.erase(std::next(queue.entries.begin(), static_cast<std::ptrdiff_t>(repeat)));
      --pending_;
      ++dropped[code];
    }
  }
  while (pending_ > max) {
    const auto last = std::prev(queues_.end());
    pending_ -= last->second.entries.size();
    dropped[last->first] += last->second.entries.size();
    queues_.erase(last);
  }
  return dropped;
}

size_t DeliveryQueue::oldest_repeat(const CodeQueue & queue) {
  const auto & entries = queue.entries;
  for (size_t i = 1; i + 1 < entries.size(); ++i) {
    if (entries[i].report.kind == entries[i + 1].report.kind &&
        entries[i].report.severity == entries[i + 1].report.severity) {
      return i;
    }
  }
  return 0;
}

void DeliveryQueue::pop_front(CodeQueue & queue) {
  queue.entries.pop_front();
  --pending_;
  queue.attempts = 0;
  queue.in_flight = false;
  queue.due = TimePoint{};
}

}  // namespace ros2_medkit_fault_reporter::core
