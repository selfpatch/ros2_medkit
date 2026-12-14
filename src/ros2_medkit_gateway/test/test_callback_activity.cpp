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

#include <cstring>
#include <optional>

#include "ros2_medkit_gateway/core/callback_activity.hpp"

using ros2_medkit_gateway::CallbackActivity;

TEST(CallbackActivity, ListsRunningScopesOldestFirstAndDropsThemOnExit) {
  CallbackActivity activity;
  EXPECT_TRUE(activity.running().empty());
  {
    const CallbackActivity::Scope outer(activity, "outer");
    std::optional<CallbackActivity::Scope> inner;
    inner.emplace(activity, "inner");
    auto running = activity.running();
    ASSERT_EQ(running.size(), 2u);
    EXPECT_STREQ(running[0].name, "outer");
    EXPECT_STREQ(running[1].name, "inner");
    EXPECT_LE(running[0].since, running[1].since);
    inner.reset();
    running = activity.running();
    ASSERT_EQ(running.size(), 1u);
    EXPECT_STREQ(running[0].name, "outer");
  }
  EXPECT_TRUE(activity.running().empty());
}
