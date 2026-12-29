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
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_reporter/core/reporter_core.hpp"

namespace ros2_medkit_fault_reporter::core {

/// Seconds to wait for the answer to attempt n (from 1) before the next attempt. unit in [0, 1) picks the
/// wait from [ack_timeout_sec, max(ack_timeout_sec, min(max_backoff_sec, ack_timeout_sec * 2^(n-1)))].
double resend_wait_sec(int n, const DeliveryConfig & config, double unit);

/// The reports of one reporter that the fault manager has not answered, and when to send each. Per fault
/// code they form a queue and only the front is sent, so the manager gets the events of a code in order.
///
/// It has no clock, no lock and no transport. The caller passes the time and whether it sees the manager,
/// sends what take_due() returns, and serialises the calls.
class DeliveryQueue {
 public:
  using TimePoint = std::chrono::steady_clock::time_point;
  /// Returns a number in [0, 1).
  using Random = std::function<double()>;

  struct Send {
    uint64_t id;  ///< Names the report in answered().
    ros2_medkit::fault_detection::FaultReport report;
    int attempt;
    /// Time since the attempt before it, when that one got no answer.
    std::optional<std::chrono::duration<double>> unanswered_for;
  };

  struct Due {
    std::vector<Send> send;
    std::vector<std::string> gave_up;  ///< Codes whose front report was dropped after max_attempts.
  };

  struct Pushed {
    bool queued;
    /// The code whose repeats make room from now on; empty when none does or it was named before.
    std::string trimmed;
  };

  /// Number of reports dropped per fault code.
  using Dropped = std::map<std::string, size_t>;

  enum class Notice { kNone, kWaiting, kBack };

  DeliveryQueue(const DeliveryConfig & config, Random random);

  /// Adds a report. When max_pending reports wait, the code with the most of them gives up its oldest
  /// repeat. The report is refused when no code has a repeat.
  Pushed push(ros2_medkit::fault_detection::FaultReport report);

  /// Takes whether the caller sees the manager. Returns the codes whose request in flight is lost because
  /// the manager is gone. A manager that comes back gets the front of each code after a random time in
  /// [ack_timeout_sec, 2 * ack_timeout_sec].
  std::vector<std::string> set_visible(bool visible, TimePoint now);

  /// The fronts to send now. Nothing is due while the manager is not visible.
  Due take_due(TimePoint now);
  Due take_due(const std::string & code, TimePoint now);

  /// The manager answered report id of code: drops it from the queue. False when it is not the front.
  bool answered(const std::string & code, uint64_t id);

  /// kWaiting once when reports start to wait for a manager that is not visible, then kBack once when it is.
  Notice take_notice();

  /// Drops reports until at most max wait: repeats first, then whole codes.
  Dropped shrink(size_t max);

  size_t size() const {
    return pending_;
  }

  /// Whether a report of code waits.
  bool holds(const std::string & code) const {
    return queues_.count(code) > 0;
  }

 private:
  struct Entry {
    uint64_t id;
    ros2_medkit::fault_detection::FaultReport report;
  };

  struct CodeQueue {
    std::deque<Entry> entries;
    // The state of the front.
    int attempts{0};  ///< Made while the manager was visible, without the one cut off when it vanished.
    bool in_flight{false};
    TimePoint sent_at;
    TimePoint due;  ///< When to send the front, or to send it again.
    bool trimmed{false};
  };

  using Queues = std::map<std::string, CodeQueue>;

  /// Index of the oldest entry behind the front whose successor has the same event and severity, 0 for none.
  static size_t oldest_repeat(const CodeQueue & queue);
  void collect_due(const std::string & code, CodeQueue & queue, TimePoint now, Due & due);
  void pop_front(CodeQueue & queue);

  DeliveryConfig config_;
  Random random_;
  Queues queues_;
  size_t pending_{0};
  uint64_t next_id_{0};
  bool visible_{false};
  bool told_waiting_{false};
};

}  // namespace ros2_medkit_fault_reporter::core
