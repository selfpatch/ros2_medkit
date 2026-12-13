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

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_manager/core/retention_policy.hpp"

namespace {

using ros2_medkit_fault_manager::core::FlatParams;
using ros2_medkit_fault_manager::core::OverQuota;
using ros2_medkit_fault_manager::core::ResolvedRule;
using ros2_medkit_fault_manager::core::RetentionParse;
using ros2_medkit_fault_manager::core::RetentionPolicy;
namespace severity = ros2_medkit::fault_detection::severity;

void expect_rule(const RetentionPolicy & policy, const std::string & code, uint8_t sev, int64_t priority,
                 OverQuota over_quota) {
  const ResolvedRule rule = policy.resolve(code, sev);
  EXPECT_EQ(rule.priority, priority) << code << " severity " << static_cast<int>(sev);
  EXPECT_EQ(rule.over_quota == OverQuota::kDrop, over_quota == OverQuota::kDrop)
      << code << " severity " << static_cast<int>(sev);
}

}  // namespace

TEST(RetentionRuleResolution, EachFieldFromFirstLevelThatSetsIt) {
  const FlatParams params{
      {"defaults.priority", int64_t{1}},
      {"defaults.over_quota", std::string("drop")},
      {"severity.ERROR.priority", int64_t{10}},
      {"severity.CRITICAL.over_quota", std::string("keep")},
      {"fault_codes.MOTOR-STALL.priority", int64_t{0}},
      {"fault_codes.LIDAR_LOST.over_quota", std::string("keep")},
      {"patterns.gnss.match", std::string("GNSS\\.FIX_LOST")},
      {"patterns.gnss.priority", int64_t{20}},
      {"patterns.any_gnss.match", std::string("GNSS.*")},
      {"patterns.any_gnss.priority", int64_t{30}},
      {"patterns.any_gnss.over_quota", std::string("keep")},
      {"patterns.calm.match", std::string("CALM_.*")},
      {"patterns.calm.priority", int64_t{0}},
      {"patterns.shared.match", std::string("SHARED_.*")},
      {"patterns.shared.priority", int64_t{40}},
      {"patterns.shared.over_quota", std::string("keep")},
      {"fault_codes.SHARED_ONE.priority", int64_t{7}},
      {"pattern_order", std::vector<std::string>{"gnss", "any_gnss", "calm", "shared"}},
  };
  const RetentionParse parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty()) << parsed.errors.front();
  ASSERT_TRUE(parsed.shifted_keys.empty());
  ASSERT_TRUE(parsed.policy.has_value());
  const RetentionPolicy & policy = *parsed.policy;
  EXPECT_TRUE(policy.configured());

  // Code level: a hyphenated code, an explicit 0 over severity ERROR (10) and defaults (1).
  expect_rule(policy, "MOTOR-STALL", severity::kError, 0, OverQuota::kDrop);
  // Code level for one field, the other falls through to severity then defaults.
  expect_rule(policy, "LIDAR_LOST", severity::kError, 10, OverQuota::kKeep);
  // A dotted code through a pattern; the second matching pattern (any_gnss, keep) is not used.
  expect_rule(policy, "GNSS.FIX_LOST", severity::kError, 20, OverQuota::kDrop);
  // The first matching pattern is the second one in the order.
  expect_rule(policy, "GNSS.OTHER", severity::kError, 30, OverQuota::kKeep);
  // The match covers the whole code.
  expect_rule(policy, "XGNSS.FIX_LOSTY", severity::kWarn, 1, OverQuota::kDrop);
  // An explicit 0 in a pattern beats severity ERROR.
  expect_rule(policy, "CALM_DOWN", severity::kError, 0, OverQuota::kDrop);
  // A pattern that matches a configured code: the code's fields win, its unset fields come from the pattern.
  expect_rule(policy, "SHARED_ONE", severity::kError, 7, OverQuota::kKeep);
  expect_rule(policy, "SHARED_TWO", severity::kError, 40, OverQuota::kKeep);
  // Severity, then defaults.
  expect_rule(policy, "OTHER", severity::kError, 10, OverQuota::kDrop);
  expect_rule(policy, "OTHER", severity::kCritical, 1, OverQuota::kKeep);
  expect_rule(policy, "OTHER", severity::kInfo, 1, OverQuota::kDrop);

  // Built-in defaults.
  const RetentionParse empty = RetentionPolicy::parse({});
  ASSERT_TRUE(empty.policy.has_value());
  EXPECT_FALSE(empty.policy->configured());
  expect_rule(*empty.policy, "ANY", severity::kError, 0, OverQuota::kKeep);

  // Each severity name has its own rule.
  const RetentionParse severities = RetentionPolicy::parse({
      {"severity.INFO.priority", int64_t{11}},
      {"severity.WARN.priority", int64_t{22}},
      {"severity.ERROR.priority", int64_t{33}},
      {"severity.CRITICAL.priority", int64_t{44}},
  });
  ASSERT_TRUE(severities.policy.has_value());
  expect_rule(*severities.policy, "ANY", severity::kInfo, 11, OverQuota::kKeep);
  expect_rule(*severities.policy, "ANY", severity::kWarn, 22, OverQuota::kKeep);
  expect_rule(*severities.policy, "ANY", severity::kError, 33, OverQuota::kKeep);
  expect_rule(*severities.policy, "ANY", severity::kCritical, 44, OverQuota::kKeep);

  // A key one segment past the grammar is shifted, whichever root it is under.
  for (const char * key :
       {"defaults.priority.x", "severity.ERROR.priority.x", "fault_codes.A.priority.x", "patterns.p.match.x"}) {
    const RetentionParse shifted = RetentionPolicy::parse({{key, int64_t{1}}});
    EXPECT_EQ(shifted.shifted_keys, std::vector<std::string>{key});
    EXPECT_FALSE(shifted.policy.has_value()) << key;
  }

  // Every error is reported, not the first.
  const RetentionParse bad = RetentionPolicy::parse({
      {"defaults.priority", int64_t{-1}},
      {"severity.FATAL.priority", int64_t{1}},
      {"fault_codes.A.over_quota", std::string("maybe")},
  });
  EXPECT_FALSE(bad.policy.has_value());
  ASSERT_EQ(bad.errors.size(), 3u);
  EXPECT_TRUE(bad.shifted_keys.empty());
  for (const char * key : {"defaults.priority", "severity.FATAL.priority", "fault_codes.A.over_quota"}) {
    const auto named = std::count_if(bad.errors.begin(), bad.errors.end(), [&](const std::string & error) {
      return error.rfind(std::string(key) + ":", 0) == 0;
    });
    EXPECT_EQ(named, 1) << key;
  }

  // describe() shows each level's fields next to its own name, and the order.
  const std::string text = policy.describe();
  for (const char * expected :
       {"defaults{priority=1, over_quota=drop}", "severity.ERROR{priority=10}", "severity.CRITICAL{over_quota=keep}",
        "fault_codes.MOTOR-STALL{priority=0}", "fault_codes.LIDAR_LOST{over_quota=keep}",
        "patterns.gnss{match=GNSS\\.FIX_LOST, priority=20}",
        "patterns.any_gnss{match=GNSS.*, priority=30, over_quota=keep}", "patterns.calm{match=CALM_.*, priority=0}",
        "pattern_order=[gnss, any_gnss, calm, shared]"}) {
    EXPECT_NE(text.find(expected), std::string::npos) << expected << " missing from: " << text;
  }
}
