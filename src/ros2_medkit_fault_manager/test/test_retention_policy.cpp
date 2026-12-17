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
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_detection/fault_types.hpp"
#include "ros2_medkit_fault_manager/core/retention_policy.hpp"

namespace {

using ros2_medkit_fault_manager::core::FlatParams;
using ros2_medkit_fault_manager::core::OverQuota;
using ros2_medkit_fault_manager::core::ResolvedRule;
using ros2_medkit_fault_manager::core::RetentionParse;
using ros2_medkit_fault_manager::core::RetentionPolicy;
using ros2_medkit_fault_manager::core::StatusAction;
namespace severity = ros2_medkit::fault_detection::severity;

void expect_rule(const RetentionPolicy & policy, const std::string & code, uint8_t sev, int64_t priority,
                 OverQuota over_quota) {
  const ResolvedRule rule = policy.resolve(code, sev);
  EXPECT_EQ(rule.priority, priority) << code << " severity " << static_cast<int>(sev);
  EXPECT_EQ(rule.over_quota == OverQuota::kDrop, over_quota == OverQuota::kDrop)
      << code << " severity " << static_cast<int>(sev);
}

void expect_history(const RetentionPolicy & policy, const std::string & code, uint8_t sev,
                    std::optional<size_t> max_bags, bool keep_first) {
  const ResolvedRule rule = policy.resolve(code, sev);
  EXPECT_EQ(rule.max_bags, max_bags) << code << " severity " << static_cast<int>(sev);
  EXPECT_EQ(rule.keep_first, keep_first) << code << " severity " << static_cast<int>(sev);
}

void expect_status_actions(const RetentionPolicy & policy, const std::string & code, uint8_t sev,
                           StatusAction on_healed, std::optional<StatusAction> on_cleared) {
  const ResolvedRule rule = policy.resolve(code, sev);
  EXPECT_EQ(rule.on_healed, on_healed) << code << " severity " << static_cast<int>(sev);
  EXPECT_EQ(rule.on_cleared, on_cleared) << code << " severity " << static_cast<int>(sev);
}

void expect_max_age(const RetentionPolicy & policy, const std::string & code, uint8_t sev, int64_t active,
                    int64_t healed, int64_t cleared) {
  const ResolvedRule rule = policy.resolve(code, sev);
  EXPECT_EQ(rule.max_age_active, active) << code << " severity " << static_cast<int>(sev);
  EXPECT_EQ(rule.max_age_healed, healed) << code << " severity " << static_cast<int>(sev);
  EXPECT_EQ(rule.max_age_cleared, cleared) << code << " severity " << static_cast<int>(sev);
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
      {"defaults.max_bags", int64_t{5}},
      {"severity.ERROR.keep_first", true},
      {"severity.WARN.max_bags", int64_t{2}},
      {"fault_codes.MOTOR-STALL.max_bags", int64_t{0}},
      {"fault_codes.LIDAR_LOST.keep_first", false},
      {"patterns.gnss.max_bags", int64_t{7}},
      {"patterns.any_gnss.keep_first", true},
      {"defaults.on_cleared", std::string("keep")},
      {"severity.WARN.on_healed", std::string("delete")},
      {"fault_codes.LIDAR_LOST.on_healed", std::string("keep")},
      {"patterns.gnss.on_cleared", std::string("delete")},
      {"defaults.max_age_sec.active", int64_t{5}},
      {"defaults.max_age_sec.healed", int64_t{600}},
      {"severity.WARN.max_age_sec.healed", int64_t{0}},
      {"fault_codes.LIDAR_LOST.max_age_sec.cleared", int64_t{7}},
      {"patterns.gnss.max_age_sec.active", int64_t{0}},
      {"sweep_interval_sec", int64_t{30}},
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

  // max_bags and keep_first resolve each on its own: an explicit 0 or false beats a lower level.
  expect_history(policy, "MOTOR-STALL", severity::kError, 0, true);
  expect_history(policy, "LIDAR_LOST", severity::kError, 5, false);
  expect_history(policy, "GNSS.FIX_LOST", severity::kError, 7, true);
  expect_history(policy, "GNSS.FIX_LOST", severity::kWarn, 7, false);
  expect_history(policy, "GNSS.OTHER", severity::kWarn, 2, true);
  expect_history(policy, "OTHER", severity::kWarn, 2, false);
  expect_history(policy, "OTHER", severity::kInfo, 5, false);

  // on_healed and on_cleared resolve each on its own: an explicit keep beats a lower level's delete.
  expect_status_actions(policy, "OTHER", severity::kWarn, StatusAction::kDelete, StatusAction::kKeep);
  expect_status_actions(policy, "OTHER", severity::kError, StatusAction::kKeep, StatusAction::kKeep);
  expect_status_actions(policy, "LIDAR_LOST", severity::kWarn, StatusAction::kKeep, StatusAction::kKeep);
  expect_status_actions(policy, "GNSS.FIX_LOST", severity::kWarn, StatusAction::kDelete, StatusAction::kDelete);

  // Each max_age_sec key resolves on its own: an explicit 0 beats a lower level's limit.
  expect_max_age(policy, "OTHER", severity::kError, 5, 600, 0);
  expect_max_age(policy, "OTHER", severity::kWarn, 5, 0, 0);
  expect_max_age(policy, "LIDAR_LOST", severity::kError, 5, 600, 7);
  expect_max_age(policy, "GNSS.FIX_LOST", severity::kWarn, 0, 0, 0);
  expect_max_age(policy, "GNSS.FIX_LOST", severity::kError, 0, 600, 0);
  EXPECT_TRUE(policy.sweeps());
  EXPECT_EQ(policy.sweep_interval_sec(), 30);

  // Built-in defaults. No level sets max_bags: the caller uses max_bags_per_fault.
  const RetentionParse empty = RetentionPolicy::parse({});
  ASSERT_TRUE(empty.policy.has_value());
  EXPECT_FALSE(empty.policy->configured());
  expect_rule(*empty.policy, "ANY", severity::kError, 0, OverQuota::kKeep);
  expect_history(*empty.policy, "ANY", severity::kError, std::nullopt, false);
  // No level sets on_cleared: the caller applies the clear default.
  expect_status_actions(*empty.policy, "ANY", severity::kError, StatusAction::kKeep, std::nullopt);
  // No max age, no sweep, the default interval.
  expect_max_age(*empty.policy, "ANY", severity::kError, 0, 0, 0);
  EXPECT_FALSE(empty.policy->sweeps());
  EXPECT_EQ(empty.policy->sweep_interval_sec(), 60);
  EXPECT_NE(empty.policy->describe().find("sweep: off"), std::string::npos) << empty.policy->describe();

  // max_age_sec.<status> is accepted at every level; explicit zeros alone start no sweep.
  const RetentionParse zeros = RetentionPolicy::parse({
      {"defaults.max_age_sec.active", int64_t{0}},
      {"severity.CRITICAL.max_age_sec.healed", int64_t{0}},
      {"fault_codes.Z.max_age_sec.cleared", int64_t{0}},
      {"patterns.z.match", std::string("Z_.*")},
      {"patterns.z.max_age_sec.active", int64_t{0}},
      {"pattern_order", std::vector<std::string>{"z"}},
      {"sweep_interval_sec", int64_t{1}},
  });
  ASSERT_TRUE(zeros.errors.empty()) << zeros.errors.front();
  ASSERT_TRUE(zeros.shifted_keys.empty()) << zeros.shifted_keys.front();
  ASSERT_TRUE(zeros.policy.has_value());
  EXPECT_FALSE(zeros.policy->sweeps());
  EXPECT_NE(zeros.policy->describe().find("sweep: off"), std::string::npos) << zeros.policy->describe();

  // sweep_interval_sec: an integer from 1 to 86400.
  for (const int64_t interval : {int64_t{1}, int64_t{86400}}) {
    const RetentionParse valid = RetentionPolicy::parse({{"sweep_interval_sec", interval},
                                                         {"patterns.p.match", std::string("P")},
                                                         {"patterns.p.max_age_sec.healed", int64_t{1}},
                                                         {"pattern_order", std::vector<std::string>{"p"}}});
    ASSERT_TRUE(valid.policy.has_value()) << interval;
    EXPECT_EQ(valid.policy->sweep_interval_sec(), interval);
    EXPECT_NE(valid.policy->describe().find("sweep: every " + std::to_string(interval) + " s"), std::string::npos)
        << valid.policy->describe();
  }
  const std::vector<std::pair<ros2_medkit_fault_manager::core::ParamValue, const char *>> bad_intervals{
      {int64_t{0}, "got 0"},
      {int64_t{86401}, "got 86401"},
      {int64_t{-1}, "got -1"},
      {60.0, "double"},
      {std::string("60"), "string"}};
  for (const auto & [value, reason] : bad_intervals) {
    const RetentionParse invalid = RetentionPolicy::parse({{"sweep_interval_sec", value}});
    EXPECT_FALSE(invalid.policy.has_value()) << reason;
    ASSERT_EQ(invalid.errors.size(), 1u) << reason;
    EXPECT_EQ(invalid.errors.front().rfind("sweep_interval_sec:", 0), 0u) << invalid.errors.front();
    EXPECT_NE(invalid.errors.front().find(reason), std::string::npos) << invalid.errors.front();
  }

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
  expect_status_actions(*severities.policy, "ANY", severity::kWarn, StatusAction::kKeep, std::nullopt);

  // A key one segment past the grammar is shifted, whichever root it is under.
  // A max_age_sec key takes one more segment, and only that key.
  for (const char * key :
       {"defaults.priority.x", "severity.ERROR.priority.x", "fault_codes.A.priority.x", "patterns.p.match.x",
        "fault_codes.A.B.max_age_sec", "fault_codes.A.B.max_age_sec.active", "defaults.max_age_sec.active.x",
        "severity.ERROR.max_age_sec.healed.x", "patterns.p.max_age_sec.cleared.x", "sweep_interval_sec.x"}) {
    const RetentionParse shifted = RetentionPolicy::parse({{key, int64_t{1}}});
    EXPECT_EQ(shifted.shifted_keys, std::vector<std::string>{key});
    EXPECT_FALSE(shifted.policy.has_value()) << key;
  }

  // Every error is reported, not the first.
  const RetentionParse bad = RetentionPolicy::parse({
      {"defaults.priority", int64_t{-1}},
      {"severity.FATAL.priority", int64_t{1}},
      {"fault_codes.A.over_quota", std::string("maybe")},
      {"defaults.max_bags", int64_t{-1}},
      {"severity.ERROR.max_bags", std::string("3")},
      {"fault_codes.B.max_bags", 2.5},
      {"fault_codes.C.keep_first", std::string("yes")},
      {"fault_codes.D.max_count", int64_t{1}},
      {"defaults.on_healed", std::string("remove")},
      {"fault_codes.E.on_cleared", int64_t{1}},
      {"defaults.max_age_sec", int64_t{5}},
      {"severity.ERROR.max_age_sec.paused", int64_t{5}},
      {"fault_codes.F.max_age_sec.active", int64_t{-1}},
      {"fault_codes.G.max_age_sec.cleared", 5.0},
  });
  EXPECT_FALSE(bad.policy.has_value());
  ASSERT_EQ(bad.errors.size(), 14u);
  EXPECT_TRUE(bad.shifted_keys.empty());
  const std::vector<std::pair<const char *, const char *>> named_errors{
      {"defaults.priority", "-1"},
      {"severity.FATAL.priority", "FATAL"},
      {"fault_codes.A.over_quota", "maybe"},
      {"defaults.max_bags", "-1"},
      {"severity.ERROR.max_bags", "string"},
      {"fault_codes.B.max_bags", "double"},
      {"fault_codes.C.keep_first", "string"},
      {"fault_codes.D.max_count",
       "known: priority, over_quota, max_bags, keep_first, on_healed, on_cleared, max_age_sec"},
      {"defaults.on_healed", "remove"},
      {"fault_codes.E.on_cleared", "integer"},
      {"defaults.max_age_sec", "active, healed and cleared"},
      {"severity.ERROR.max_age_sec.paused", "'paused'"},
      {"fault_codes.F.max_age_sec.active", "got -1"},
      {"fault_codes.G.max_age_sec.cleared", "double"},
  };
  for (const auto & [key, reason] : named_errors) {
    const auto named = std::count_if(bad.errors.begin(), bad.errors.end(), [&](const std::string & error) {
      return error.rfind(std::string(key) + ":", 0) == 0 && error.find(reason) != std::string::npos;
    });
    EXPECT_EQ(named, 1) << key << " with " << reason;
  }

  // describe() shows each level's fields next to its own name, and the order.
  const std::string text = policy.describe();
  for (const char * expected :
       {"defaults{priority=1, over_quota=drop, max_bags=5, on_cleared=keep, max_age_sec.active=5, "
        "max_age_sec.healed=600}",
        "severity.WARN{max_bags=2, on_healed=delete, max_age_sec.healed=0}",
        "severity.ERROR{priority=10, keep_first=true}", "severity.CRITICAL{over_quota=keep}",
        "fault_codes.MOTOR-STALL{priority=0, max_bags=0}",
        "fault_codes.LIDAR_LOST{over_quota=keep, keep_first=false, on_healed=keep, max_age_sec.cleared=7}",
        "patterns.gnss{match=GNSS\\.FIX_LOST, priority=20, max_bags=7, on_cleared=delete, max_age_sec.active=0}",
        "patterns.any_gnss{match=GNSS.*, priority=30, over_quota=keep, keep_first=true}",
        "patterns.calm{match=CALM_.*, priority=0}", "pattern_order=[gnss, any_gnss, calm, shared]",
        "sweep: every 30 s"}) {
    EXPECT_NE(text.find(expected), std::string::npos) << expected << " missing from: " << text;
  }
}
