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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <string>
#include <thread>

/// The one poll for C++ tests; Python tests use
/// ros2_medkit_test_utils.ros_graph.wait_until or medkit_test_harness.wait_until. The test-wait gate
/// (.semgrep/test-waits.yml) fails any other sleep in test code, so a test that
/// waits for a state calls this and asserts on the result. It scales the
/// timeout itself: pass the unscaled budget. medkit_add_gtest and
/// medkit_add_gmock put this directory on the include path, and
/// medkit_test_use_helpers(<target>) does it for any other target.
namespace medkit_test {

/// The factor the sanitizer jobs set in MEDKIT_TEST_TIME_SCALE, the same one
/// they apply to every ctest TIMEOUT. Unset, unparseable or below 1 means 1.
inline double time_scale() {
  const char * raw = std::getenv("MEDKIT_TEST_TIME_SCALE");
  if (raw == nullptr) {
    return 1.0;
  }
  try {
    std::size_t used = 0;
    const std::string text{raw};
    const double scale = std::stod(text, &used);
    // The whole string, as Python's float() wants it, and a finite factor.
    if (used != text.size() || !std::isfinite(scale)) {
      return 1.0;
    }
    return scale >= 1.0 ? scale : 1.0;
  } catch (const std::exception &) {
    return 1.0;
  }
}

/// The longest budget a test may ask for. Larger ones are cut to it, so the
/// deadline arithmetic cannot overflow.
inline constexpr std::chrono::milliseconds kMaxBudget{std::chrono::hours{24}};

/// A wall-clock budget multiplied by time_scale(), at most kMaxBudget.
inline std::chrono::milliseconds scaled(std::chrono::milliseconds base) {
  const double ms = static_cast<double>(base.count()) * time_scale();
  if (ms >= static_cast<double>(kMaxBudget.count())) {
    return kMaxBudget;
  }
  return std::chrono::milliseconds{static_cast<std::int64_t>(ms)};
}

/// Call `condition` until it returns true or `timeout`, scaled by time_scale(),
/// has passed. Returns true as soon as the condition holds, false if it never
/// did. The condition is checked once more at the deadline, so a state reached
/// during the last interval still counts. An interval below 1 ms is taken as
/// 1 ms, so the poll never spins.
template <typename Condition>
bool wait_until(Condition && condition, std::chrono::milliseconds timeout,
                std::chrono::milliseconds interval = std::chrono::milliseconds{10}) {
  const auto deadline = std::chrono::steady_clock::now() + scaled(timeout);
  const auto step = std::max(interval, std::chrono::milliseconds{1});
  while (true) {
    if (condition()) {
      return true;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(step, deadline - now));
  }
}

}  // namespace medkit_test
