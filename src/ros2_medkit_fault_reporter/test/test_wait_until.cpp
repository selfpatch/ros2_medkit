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

// Tests of medkit_test/wait_until.hpp from ros2_medkit_cmake. They live here
// because ros2_medkit_cmake is declared NONE and compiles nothing; this
// package also hosts its launch test for the same reason.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <string>
#include <vector>

#include <medkit_test/wait_until.hpp>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class WaitUntilTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const char * raw = std::getenv("MEDKIT_TEST_TIME_SCALE");
    had_scale_ = raw != nullptr;
    if (had_scale_) {
      saved_scale_ = raw;
    }
    unsetenv("MEDKIT_TEST_TIME_SCALE");
  }

  void TearDown() override {
    if (had_scale_) {
      setenv("MEDKIT_TEST_TIME_SCALE", saved_scale_.c_str(), 1);
    } else {
      unsetenv("MEDKIT_TEST_TIME_SCALE");
    }
  }

 private:
  bool had_scale_{false};
  std::string saved_scale_;
};

TEST_F(WaitUntilTest, ReturnsAtOnceWhenTheConditionHolds) {
  int calls = 0;
  const auto start = Clock::now();
  EXPECT_TRUE(medkit_test::wait_until(
      [&] {
        ++calls;
        return true;
      },
      10s));
  EXPECT_EQ(calls, 1);
  EXPECT_LT(Clock::now() - start, 5s);
}

TEST_F(WaitUntilTest, PollsUntilTheConditionHolds) {
  int calls = 0;
  EXPECT_TRUE(medkit_test::wait_until(
      [&] {
        return ++calls == 3;
      },
      10s, 1ms));
  EXPECT_EQ(calls, 3);
}

TEST_F(WaitUntilTest, ReturnsFalseOnlyAfterTheTimeoutAndChecksAtTheDeadline) {
  std::vector<Clock::time_point> calls;
  const auto start = Clock::now();
  EXPECT_FALSE(medkit_test::wait_until(
      [&] {
        calls.push_back(Clock::now());
        return false;
      },
      50ms, 40ms));
  EXPECT_GE(Clock::now() - start, 50ms);
  // The last check is at or after the deadline, however late the 40 ms
  // interval wakes up: when it wakes after 50 ms, that check is the deadline
  // check and there are only 2 calls. Without the deadline check the last
  // call is the one at about 40 ms.
  ASSERT_FALSE(calls.empty());
  EXPECT_GE(calls.back() - start, 50ms);
}

TEST_F(WaitUntilTest, ScalesTheTimeoutByMedkitTestTimeScale) {
  setenv("MEDKIT_TEST_TIME_SCALE", "4", 1);
  const auto start = Clock::now();
  EXPECT_FALSE(medkit_test::wait_until(
      [] {
        return false;
      },
      25ms));
  EXPECT_GE(Clock::now() - start, 100ms);
}

TEST_F(WaitUntilTest, TimeScaleIsOneWhenUnsetUnparseableOrBelowOne) {
  EXPECT_DOUBLE_EQ(medkit_test::time_scale(), 1.0);
  setenv("MEDKIT_TEST_TIME_SCALE", "fast", 1);
  EXPECT_DOUBLE_EQ(medkit_test::time_scale(), 1.0);
  setenv("MEDKIT_TEST_TIME_SCALE", "0.5", 1);
  EXPECT_DOUBLE_EQ(medkit_test::time_scale(), 1.0);
  setenv("MEDKIT_TEST_TIME_SCALE", "3x", 1);
  EXPECT_DOUBLE_EQ(medkit_test::time_scale(), 1.0);
  setenv("MEDKIT_TEST_TIME_SCALE", "inf", 1);
  EXPECT_DOUBLE_EQ(medkit_test::time_scale(), 1.0);
  setenv("MEDKIT_TEST_TIME_SCALE", "2.5", 1);
  EXPECT_DOUBLE_EQ(medkit_test::time_scale(), 2.5);
  EXPECT_EQ(medkit_test::scaled(100ms), 250ms);
}

TEST_F(WaitUntilTest, AHugeTimeoutIsCutToTheMaximumBudgetAndStillPolls) {
  EXPECT_EQ(medkit_test::scaled(std::chrono::milliseconds::max()), medkit_test::kMaxBudget);
  int calls = 0;
  EXPECT_TRUE(medkit_test::wait_until(
      [&] {
        return ++calls == 3;
      },
      std::chrono::milliseconds::max(), 1ms));
  EXPECT_EQ(calls, 3);
}

TEST_F(WaitUntilTest, AnIntervalBelowOneMillisecondDoesNotSpin) {
  int calls = 0;
  EXPECT_FALSE(medkit_test::wait_until(
      [&] {
        ++calls;
        return false;
      },
      50ms, 0ms));
  // At 1 ms steps, about 51 calls; a spinning poll makes tens of thousands.
  EXPECT_LE(calls, 60);
}
