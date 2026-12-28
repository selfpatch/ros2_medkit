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

#include <gtest/gtest.h>

#include <climits>
#include <cmath>

#include "ros2_medkit_fault_reporter/core/delivery_queue.hpp"

namespace core = ros2_medkit_fault_reporter::core;

TEST(ResendWait, StaysInItsRangeForEveryAttempt) {
  const double last = std::nextafter(1.0, 0.0);  // the largest value below 1
  struct Case {
    double ack;
    double max_backoff;
    int n;
    double longest;
  };
  const Case cases[] = {
      {0.5, 5.0, 1, 0.5},
      {0.5, 5.0, 2, 1.0},
      {0.5, 5.0, 4, 4.0},
      {0.5, 5.0, 5, 5.0},
      {0.5, 5.0, 63, 5.0},
      {0.5, 5.0, 64, 5.0},
      {0.5, 5.0, INT_MAX, 5.0},
      // The limit below the first wait has no effect.
      {60.0, 0.05, 1, 60.0},
      {60.0, 0.05, 64, 60.0},
      {60.0, 0.05, INT_MAX, 60.0},
      {0.05, 300.0, 1, 0.05},
      {0.05, 300.0, 63, 300.0},
      {0.05, 300.0, INT_MAX, 300.0},
  };
  for (const auto & c : cases) {
    SCOPED_TRACE(testing::Message() << "ack " << c.ack << " max_backoff " << c.max_backoff << " n " << c.n);
    core::DeliveryConfig config;
    config.ack_timeout_sec = c.ack;
    config.max_backoff_sec = c.max_backoff;
    EXPECT_DOUBLE_EQ(core::resend_wait_sec(c.n, config, 0.0), c.ack);
    EXPECT_DOUBLE_EQ(core::resend_wait_sec(c.n, config, 0.5), (c.ack + c.longest) / 2.0);
    EXPECT_LE(core::resend_wait_sec(c.n, config, last), c.longest);
    EXPECT_NEAR(core::resend_wait_sec(c.n, config, last), c.longest, 1e-9);
  }
}
