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

#include <rclcpp/message_info.hpp>

#include "ros2_medkit_msgs/msg/fault_event.hpp"

namespace ros2_medkit_gateway::ros2 {

/// Current system wall-clock time in nanoseconds since the Unix epoch.
inline int64_t system_wall_clock_now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
      .count();
}

/// Publish time of a FaultEvent in nanoseconds since the Unix epoch, or 0 if unavailable.
/// Prefers the middleware source_timestamp (strictly > 0, excluding 0 and FastDDS
/// -1 infinite / -2 invalid sentinels), falling back to msg.timestamp when > 0.
inline int64_t event_publish_time_ns(const ros2_medkit_msgs::msg::FaultEvent & msg, const rclcpp::MessageInfo & info) {
  const int64_t source_ts = info.get_rmw_message_info().source_timestamp;
  if (source_ts > 0) {
    return source_ts;
  }
  const int64_t msg_ts =
      static_cast<int64_t>(msg.timestamp.sec) * 1'000'000'000LL + static_cast<int64_t>(msg.timestamp.nanosec);
  return msg_ts > 0 ? msg_ts : 0;
}

/// Returns true when a volatile subscription received a sample published before
/// it subscribed (e.g., CycloneDDS 0.10.x replaying transient_local history to a
/// volatile reader sharing a process with a transient_local reader).
/// Fails open when subscribed_at_ns <= 0 or no valid publish timestamp exists.
inline bool is_pre_subscription_event(int64_t subscribed_at_ns, const ros2_medkit_msgs::msg::FaultEvent & msg,
                                      const rclcpp::MessageInfo & info) {
  if (subscribed_at_ns <= 0) {
    return false;
  }
  const int64_t publish_ts = event_publish_time_ns(msg, info);
  return publish_ts > 0 && publish_ts < subscribed_at_ns;
}

}  // namespace ros2_medkit_gateway::ros2
