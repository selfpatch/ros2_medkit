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

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <regex>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace ros2_medkit_fault_manager::core {

/// Every ROS parameter type, so a value of the wrong type reaches parse() and becomes an error.
using ParamValue = std::variant<bool, int64_t, double, std::string, std::vector<uint8_t>, std::vector<bool>,
                                std::vector<int64_t>, std::vector<double>, std::vector<std::string>>;

/// Parameters under `snapshots.rosbag.retention.`, keyed relative to that prefix.
using FlatParams = std::map<std::string, ParamValue>;

/// What happens to a new recording that cannot fit the quota.
enum class OverQuota { kKeep, kDrop };

/// What happens to a fault's recordings when it heals or is cleared.
enum class StatusAction { kKeep, kDelete };

/// The fields one level of the configuration sets. An unset field falls through to the next level.
struct RetentionRule {
  std::optional<int64_t> priority;
  std::optional<OverQuota> over_quota;
  std::optional<int64_t> max_bags;
  std::optional<bool> keep_first;
  std::optional<StatusAction> on_healed;
  std::optional<StatusAction> on_cleared;
  /// max_age_sec.<status> in seconds, 0 = no limit. Each key falls through on its own.
  std::optional<int64_t> max_age_active;
  std::optional<int64_t> max_age_healed;
  std::optional<int64_t> max_age_cleared;
};

/// The rule of one fault.
struct ResolvedRule {
  int64_t priority{0};
  OverQuota over_quota{OverQuota::kKeep};
  std::optional<size_t> max_bags;  ///< Unset when no level sets it: the caller uses max_bags_per_fault
  bool keep_first{false};
  StatusAction on_healed{StatusAction::kKeep};
  std::optional<StatusAction> on_cleared;  ///< Unset when no level sets it: the caller applies the clear default
  /// Age limits in seconds from the fault's last FAILED report, per status. 0 = no limit.
  int64_t max_age_active{0};  ///< PREFAILED, PREPASSED or CONFIRMED
  int64_t max_age_healed{0};
  int64_t max_age_cleared{0};
};

struct RetentionParse;

/// The retention rules of the rosbag store. Ros-neutral: built from parameters flattened by the caller.
///
/// A field of a fault's rule comes from the first level that sets it: its fault code, the first pattern
/// of `pattern_order` whose `match` covers the whole code, its severity, the defaults, then the
/// built-in value.
class RetentionPolicy {
 public:
  /// Parse and validate. Reports every error found, not the first.
  static RetentionParse parse(const FlatParams & params);

  /// @p severity is a fault_detection severity value.
  ResolvedRule resolve(const std::string & fault_code, uint8_t severity) const;

  /// False when no parameter was given: every fault gets the built-in rule.
  bool configured() const {
    return configured_;
  }

  /// One line naming each level, its fields, the pattern order, the periodic job (`sweep: off` or
  /// `sweep: every <n> s`) and the floor (`floor: off` or `floor: <n> MB`).
  std::string describe() const;

  /// True when a level sets a max_age_sec key above 0: only then can the age sweep remove anything.
  bool sweeps() const;

  /// True when the periodic job runs: sweeps(), or min_free_disk_mb above 0.
  bool runs_periodic() const;

  /// True when the age sweep and the floor pass decide the same under @p other: the same max_age_sec keys at each
  /// level that sets one, the same patterns and pattern_order when a pattern sets one, the same interval and floor.
  bool same_passes(const RetentionPolicy & other) const;

  /// `sweep_interval_sec`, 1 to 86400, default 60.
  int64_t sweep_interval_sec() const {
    return sweep_interval_sec_;
  }

  /// `min_free_disk_mb`: free space in MiB kept on the filesystem of the storage path. 0 = off.
  int64_t min_free_disk_mb() const {
    return min_free_disk_mb_;
  }

  /// The first level that sets max_bags to a value other than @p value: its key relative to the
  /// retention prefix and the value. Levels in the order defaults, severity, fault_codes, patterns.
  std::optional<std::pair<std::string, int64_t>> max_bags_other_than(int64_t value) const;

 private:
  struct Pattern {
    std::string match;
    std::regex regex;
    RetentionRule rule;
  };

  bool configured_{false};
  RetentionRule defaults_;
  std::map<uint8_t, RetentionRule> severities_;
  std::map<std::string, RetentionRule> codes_;
  std::map<std::string, Pattern> patterns_;
  std::vector<std::string> pattern_order_;
  int64_t sweep_interval_sec_{60};
  int64_t min_free_disk_mb_{0};
};

/// Outcome of RetentionPolicy::parse. `policy` is set only when there is no error and no shifted key.
struct RetentionParse {
  std::optional<RetentionPolicy> policy;
  std::vector<std::string> errors;
  /// Keys with more segments than the grammar allows. Only `max_age_sec` takes one more.
  std::vector<std::string> shifted_keys;
};

}  // namespace ros2_medkit_fault_manager::core
