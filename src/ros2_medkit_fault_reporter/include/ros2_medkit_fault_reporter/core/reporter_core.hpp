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

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_reporter/local_filter.hpp"

namespace ros2_medkit_fault_reporter::core {

/// How the reporter confirms delivery of each report.
struct DeliveryConfig {
  /// The first wait for a response before a request is sent again, and the shortest one.
  double ack_timeout_sec{0.5};
  /// The longest wait before a request is sent again. No effect below ack_timeout_sec.
  double max_backoff_sec{5.0};
  /// Requests sent per report to a visible FaultManager before the report is dropped; 0 for no limit.
  int max_attempts{0};
  /// Reports waiting for a response, all fault codes together. Past this a repeat of a waiting report is
  /// dropped, or the newer report when there is no repeat.
  int max_pending{1024};
  /// Requests and responses the client holds. The responses include answers to the other clients of
  /// the service, dropped when read. Past the depth the oldest is dropped, and its report waits for a
  /// resend. Same as the FaultManager's default report_fault_queue_depth.
  int reply_queue_depth{100};
};

inline constexpr double kMinAckTimeoutSec = 0.05;
inline constexpr double kMaxAckTimeoutSec = 60.0;
inline constexpr double kMinMaxBackoffSec = 0.05;
inline constexpr double kMaxMaxBackoffSec = 300.0;
inline constexpr int kMinMaxAttempts = 0;
inline constexpr int kMaxMaxAttempts = 100;
inline constexpr int kMinMaxPending = 1;
inline constexpr int kMaxMaxPending = 100000;
inline constexpr int kMinReplyQueueDepth = 1;
inline constexpr int kMaxReplyQueueDepth = 65536;

/// Receives each report that passed the filter. Returns true when the report was queued for
/// delivery, false when it was dropped (max_pending reports wait and none of them is a repeat).
using ReportSink = std::function<bool(const ros2_medkit::fault_detection::FaultReport &)>;

/// Filtering and reporting logic of the fault reporter, without ROS.
class ReporterCore {
 public:
  /// Throws std::invalid_argument when sink is empty.
  ReporterCore(std::string source_id, FilterConfig filter, ReportSink sink);

  /// FAILED report. Returns true when it reached the sink. An empty code is not forwarded.
  bool report(const std::string & fault_code, uint8_t severity, const std::string & description);

  /// PASSED report, filtered by the threshold. Returns true when it reached the sink.
  bool report_passed(const std::string & fault_code);

  /// One PASSED report past the filter, and the filter's FAILED and PASSED counts for the code
  /// cleared, so the next occurrence is counted from zero. For a caller that decides itself when
  /// a condition is gone and sends one PASSED for it. Returns the sink's answer: true when the
  /// PASSED was queued for delivery, false when the sink dropped it or the code is empty.
  bool report_passed_unfiltered(const std::string & fault_code);

  const LocalFilter & filter() const {
    return filter_;
  }

 private:
  std::string source_id_;
  LocalFilter filter_;
  ReportSink sink_;
};

/// Builds a valid filter config from raw parameter values. A threshold above INT_MAX and a bypass
/// severity outside [0, 255] fall back to their defaults and append a message to warnings (when not
/// null). A threshold below 1 becomes 1. A window that is not finite and positive becomes 1.0.
FilterConfig validate_filter_params(bool enabled, int64_t threshold, double window_sec, int64_t bypass_severity,
                                    std::vector<std::string> * warnings);

/// Builds a valid delivery config from raw parameter values. A value outside its range (a NaN
/// timeout, an int64 beyond the range) is replaced by its default and a message is appended to warnings
/// (when not null).
DeliveryConfig validate_delivery_params(double ack_timeout_sec, double max_backoff_sec, int64_t max_attempts,
                                        int64_t max_pending, int64_t reply_queue_depth,
                                        std::vector<std::string> * warnings);

}  // namespace ros2_medkit_fault_reporter::core
