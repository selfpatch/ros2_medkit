// Copyright 2026 ahmedsleem109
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

#include <sys/random.h>

#include <chrono>
#include <cstdint>
#include <random>
#include <string>
#include <string_view>

namespace ros2_medkit_gateway {

/// Upper bound of a stream's random first id: 2^52, so ids stay below 2^53
/// for 2^52 events and a JavaScript client reads every id exactly.
inline constexpr uint64_t kMaxFirstStreamId = uint64_t{1} << 52;

/// A first SSE event id, drawn uniformly in [1, kMaxFirstStreamId].
///
/// Random rather than the wall clock: a robot with no RTC boots to the same
/// time every run, and a clock stepped back by less than the new run's event
/// count puts an old cursor inside the new run's ids, where it would resume
/// silently. A random start leaves an earlier run's cursor unknown to this
/// one, except with odds of about events / 2^52. GRND_NONBLOCK: never block
/// the gateway's start on the entropy pool; std::random_device covers a
/// failure.
inline uint64_t draw_first_stream_id() {
  uint64_t raw = 0;
  if (getrandom(&raw, sizeof(raw), GRND_NONBLOCK) != static_cast<ssize_t>(sizeof(raw))) {
    try {
      std::random_device rd;
      raw = (static_cast<uint64_t>(rd()) << 32) ^ static_cast<uint64_t>(rd());
    } catch (...) {
      // No entropy source at all: the monotonic clock and a stack address
      // still differ from run to run, which is all a first id needs.
      const auto ticks = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
      raw = ticks ^ (uint64_t{reinterpret_cast<uintptr_t>(&raw)} << 13);
    }
  }
  // kMaxFirstStreamId is a power of two, so the mask keeps the draw uniform.
  return (raw & (kMaxFirstStreamId - 1)) + 1;
}

/// Parse a Last-Event-ID value; absent or malformed values map to 0. Digits
/// only: std::stoull alone would accept "-1" and wrap it to UINT64_MAX.
inline uint64_t parse_last_event_id(std::string_view value) {
  if (value.empty() || value.find_first_not_of("0123456789") != std::string_view::npos) {
    return 0;
  }
  try {
    return std::stoull(std::string(value));
  } catch (...) {
    return 0;  // out of range
  }
}

}  // namespace ros2_medkit_gateway
