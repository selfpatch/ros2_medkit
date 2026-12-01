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

#include "ros2_medkit_fault_manager/core/retention_policy.hpp"

#include <algorithm>
#include <set>
#include <sstream>
#include <type_traits>
#include <utility>

#include "ros2_medkit_fault_detection/fault_types.hpp"

namespace ros2_medkit_fault_manager::core {

namespace {

namespace fd_severity = ros2_medkit::fault_detection::severity;

constexpr int64_t kMaxPriority = 1000;
constexpr int64_t kMinSweepIntervalSec = 1;
constexpr int64_t kMaxSweepIntervalSec = 86400;

const std::pair<const char *, uint8_t> kSeverityNames[] = {
    {"INFO", fd_severity::kInfo},
    {"WARN", fd_severity::kWarn},
    {"ERROR", fd_severity::kError},
    {"CRITICAL", fd_severity::kCritical},
};

std::vector<std::string> split(const std::string & key) {
  std::vector<std::string> parts;
  size_t start = 0;
  while (true) {
    const size_t dot = key.find('.', start);
    if (dot == std::string::npos) {
      parts.push_back(key.substr(start));
      return parts;
    }
    parts.push_back(key.substr(start, dot - start));
    start = dot + 1;
  }
}

const char * type_name(const ParamValue & value) {
  return std::visit(
      [](const auto & v) -> const char * {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, bool>) {
          return "bool";
        } else if constexpr (std::is_same_v<T, int64_t>) {
          return "integer";
        } else if constexpr (std::is_same_v<T, double>) {
          return "double";
        } else if constexpr (std::is_same_v<T, std::string>) {
          return "string";
        } else if constexpr (std::is_same_v<T, std::vector<uint8_t>>) {
          return "byte array";
        } else if constexpr (std::is_same_v<T, std::vector<bool>>) {
          return "bool array";
        } else if constexpr (std::is_same_v<T, std::vector<int64_t>>) {
          return "integer array";
        } else if constexpr (std::is_same_v<T, std::vector<double>>) {
          return "double array";
        } else {
          return "string array";
        }
      },
      value);
}

const char * over_quota_name(OverQuota value) {
  return value == OverQuota::kDrop ? "drop" : "keep";
}

const char * status_action_name(StatusAction value) {
  return value == StatusAction::kDelete ? "delete" : "keep";
}

/// Applies a keep or delete value to @p slot, or adds the reason it is invalid to @p errors.
void set_status_action(const std::string & key, const std::string & field, const ParamValue & value,
                       std::optional<StatusAction> & slot, std::vector<std::string> & errors) {
  const auto * text = std::get_if<std::string>(&value);
  if (text == nullptr) {
    errors.push_back(key + ": " + field + " must be a string (keep or delete), got " + type_name(value));
  } else if (*text == "keep") {
    slot = StatusAction::kKeep;
  } else if (*text == "delete") {
    slot = StatusAction::kDelete;
  } else {
    errors.push_back(key + ": " + field + " must be keep or delete, got '" + *text + "'");
  }
}

/// Applies a max_age_sec.<status> value to @p rule, or adds the reason it is invalid to @p errors.
/// @p status is null for a max_age_sec key without a status.
void set_max_age(const std::string & key, const std::string * status, const ParamValue & value, RetentionRule & rule,
                 std::vector<std::string> & errors) {
  if (status == nullptr) {
    errors.push_back(key + ": max_age_sec takes the keys active, healed and cleared, got " + type_name(value));
    return;
  }
  std::optional<int64_t> * slot = nullptr;
  if (*status == "active") {
    slot = &rule.max_age_active;
  } else if (*status == "healed") {
    slot = &rule.max_age_healed;
  } else if (*status == "cleared") {
    slot = &rule.max_age_cleared;
  } else {
    errors.push_back(key + ": unknown max_age_sec key '" + *status + "' (known: active, healed, cleared)");
    return;
  }
  const auto * seconds = std::get_if<int64_t>(&value);
  if (seconds == nullptr) {
    errors.push_back(key + ": max_age_sec." + *status + " must be an integer, got " + type_name(value));
  } else if (*seconds < 0) {
    errors.push_back(key + ": max_age_sec." + *status + " must be 0 or more, got " + std::to_string(*seconds));
  } else {
    *slot = *seconds;
  }
}

/// Applies a field value to @p rule, or adds the reason it is invalid to @p errors. @p sub is the
/// segment after the field, null when there is none; only max_age_sec has one.
void set_field(const std::string & key, const std::string & field, const std::string * sub, const ParamValue & value,
               RetentionRule & rule, std::vector<std::string> & errors) {
  if (field == "priority") {
    const auto * number = std::get_if<int64_t>(&value);
    if (number == nullptr) {
      errors.push_back(key + ": priority must be an integer, got " + type_name(value));
    } else if (*number < 0 || *number > kMaxPriority) {
      errors.push_back(key + ": priority must be between 0 and " + std::to_string(kMaxPriority) + ", got " +
                       std::to_string(*number));
    } else {
      rule.priority = *number;
    }
  } else if (field == "over_quota") {
    const auto * text = std::get_if<std::string>(&value);
    if (text == nullptr) {
      errors.push_back(key + ": over_quota must be a string (keep or drop), got " + type_name(value));
    } else if (*text == "keep") {
      rule.over_quota = OverQuota::kKeep;
    } else if (*text == "drop") {
      rule.over_quota = OverQuota::kDrop;
    } else {
      errors.push_back(key + ": over_quota must be keep or drop, got '" + *text + "'");
    }
  } else if (field == "max_bags") {
    const auto * number = std::get_if<int64_t>(&value);
    if (number == nullptr) {
      errors.push_back(key + ": max_bags must be an integer, got " + type_name(value));
    } else if (*number < 0) {
      errors.push_back(key + ": max_bags must be 0 or more, got " + std::to_string(*number));
    } else {
      rule.max_bags = *number;
    }
  } else if (field == "keep_first") {
    const auto * flag = std::get_if<bool>(&value);
    if (flag == nullptr) {
      errors.push_back(key + ": keep_first must be true or false, got " + type_name(value));
    } else {
      rule.keep_first = *flag;
    }
  } else if (field == "on_healed") {
    set_status_action(key, field, value, rule.on_healed, errors);
  } else if (field == "on_cleared") {
    set_status_action(key, field, value, rule.on_cleared, errors);
  } else if (field == "max_age_sec") {
    set_max_age(key, sub, value, rule, errors);
  } else if (field == "match") {
    errors.push_back(key + ": match is only valid under patterns.<label>");
  } else {
    errors.push_back(key + ": unknown field '" + field +
                     "' (known: priority, over_quota, max_bags, keep_first, on_healed, on_cleared, max_age_sec)");
  }
}

bool sets_any(const RetentionRule & rule) {
  return rule.priority || rule.over_quota || rule.max_bags || rule.keep_first || rule.on_healed || rule.on_cleared ||
         rule.max_age_active || rule.max_age_healed || rule.max_age_cleared;
}

bool sets_max_age(const RetentionRule & rule) {
  return rule.max_age_active.value_or(0) > 0 || rule.max_age_healed.value_or(0) > 0 ||
         rule.max_age_cleared.value_or(0) > 0;
}

bool sets_age_key(const RetentionRule & rule) {
  return rule.max_age_active || rule.max_age_healed || rule.max_age_cleared;
}

bool same_age_keys(const RetentionRule & a, const RetentionRule & b) {
  return a.max_age_active == b.max_age_active && a.max_age_healed == b.max_age_healed &&
         a.max_age_cleared == b.max_age_cleared;
}

/// The same keys with the same age keys, over the levels that set one: a level without one adds no age.
template <typename Key>
bool same_age_levels(const std::map<Key, RetentionRule> & mine, const std::map<Key, RetentionRule> & theirs) {
  const auto aged = [](const std::map<Key, RetentionRule> & levels) {
    std::vector<std::pair<Key, const RetentionRule *>> out;
    for (const auto & [key, rule] : levels) {
      if (sets_age_key(rule)) {
        out.emplace_back(key, &rule);
      }
    }
    return out;
  };
  const auto a = aged(mine);
  const auto b = aged(theirs);
  return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const auto & x, const auto & y) {
    return x.first == y.first && same_age_keys(*x.second, *y.second);
  });
}

/// The segment at @p index, null past the end.
const std::string * segment(const std::vector<std::string> & parts, size_t index) {
  return index < parts.size() ? &parts[index] : nullptr;
}

void describe_rule(std::ostringstream & out, const RetentionRule & rule) {
  bool first = true;
  const auto sep = [&]() {
    if (!first) {
      out << ", ";
    }
    first = false;
  };
  if (rule.priority) {
    sep();
    out << "priority=" << *rule.priority;
  }
  if (rule.over_quota) {
    sep();
    out << "over_quota=" << over_quota_name(*rule.over_quota);
  }
  if (rule.max_bags) {
    sep();
    out << "max_bags=" << *rule.max_bags;
  }
  if (rule.keep_first) {
    sep();
    out << "keep_first=" << (*rule.keep_first ? "true" : "false");
  }
  if (rule.on_healed) {
    sep();
    out << "on_healed=" << status_action_name(*rule.on_healed);
  }
  if (rule.on_cleared) {
    sep();
    out << "on_cleared=" << status_action_name(*rule.on_cleared);
  }
  if (rule.max_age_active) {
    sep();
    out << "max_age_sec.active=" << *rule.max_age_active;
  }
  if (rule.max_age_healed) {
    sep();
    out << "max_age_sec.healed=" << *rule.max_age_healed;
  }
  if (rule.max_age_cleared) {
    sep();
    out << "max_age_sec.cleared=" << *rule.max_age_cleared;
  }
}

}  // namespace

RetentionParse RetentionPolicy::parse(const FlatParams & params) {
  RetentionParse result;
  RetentionPolicy policy;
  policy.configured_ = !params.empty();
  std::vector<std::string> & errors = result.errors;
  std::set<std::string> pattern_labels;
  std::set<std::string> matched_labels;
  std::vector<std::string> order;

  for (const auto & [key, value] : params) {
    const std::vector<std::string> parts = split(key);
    const std::string & root = parts[0];
    size_t max_segments = 0;
    if (root == "defaults") {
      max_segments = 2;
    } else if (root == "severity" || root == "fault_codes" || root == "patterns") {
      max_segments = 3;
    } else if (root == "pattern_order" || root == "sweep_interval_sec" || root == "min_free_disk_mb") {
      max_segments = 1;
    } else {
      errors.push_back(key + ": unknown key");
      continue;
    }
    // max_age_sec takes one more segment for its status; every other deeper key is shifted.
    if (max_segments > 1 && parts.size() == max_segments + 1 && parts[max_segments - 1] == "max_age_sec") {
      ++max_segments;
    }
    if (parts.size() > max_segments) {
      result.shifted_keys.push_back(key);
      continue;
    }
    if (std::any_of(parts.begin(), parts.end(), [](const std::string & part) {
          return part.empty();
        })) {
      errors.push_back(key + ": empty key segment");
      continue;
    }

    if (root == "pattern_order") {
      const auto * labels = std::get_if<std::vector<std::string>>(&value);
      if (labels == nullptr) {
        errors.push_back(key + ": must be a list of strings, got " + type_name(value));
      } else {
        order = *labels;
      }
    } else if (root == "sweep_interval_sec") {
      const auto * seconds = std::get_if<int64_t>(&value);
      if (seconds == nullptr) {
        errors.push_back(key + ": must be an integer, got " + type_name(value));
      } else if (*seconds < kMinSweepIntervalSec || *seconds > kMaxSweepIntervalSec) {
        errors.push_back(key + ": must be between " + std::to_string(kMinSweepIntervalSec) + " and " +
                         std::to_string(kMaxSweepIntervalSec) + ", got " + std::to_string(*seconds));
      } else {
        policy.sweep_interval_sec_ = *seconds;
      }
    } else if (root == "min_free_disk_mb") {
      const auto * mib = std::get_if<int64_t>(&value);
      if (mib == nullptr) {
        errors.push_back(key + ": must be an integer, got " + type_name(value));
      } else if (*mib < 0) {
        errors.push_back(key + ": must be 0 or more, got " + std::to_string(*mib));
      } else {
        policy.min_free_disk_mb_ = *mib;
      }
    } else if (root == "defaults") {
      if (parts.size() < 2) {
        errors.push_back(key + ": expected defaults.<field>");
      } else {
        set_field(key, parts[1], segment(parts, 2), value, policy.defaults_, errors);
      }
    } else if (parts.size() < 3) {
      std::string message = key;
      message += ": expected ";
      message += root;
      message += root == "severity" ? ".<SEVERITY>.<field>" : ".<NAME>.<field>";
      errors.push_back(std::move(message));
    } else if (root == "severity") {
      const auto named = std::find_if(std::begin(kSeverityNames), std::end(kSeverityNames), [&](const auto & entry) {
        return parts[1] == entry.first;
      });
      if (named == std::end(kSeverityNames)) {
        errors.push_back(key + ": unknown severity '" + parts[1] + "' (known: INFO, WARN, ERROR, CRITICAL)");
      } else {
        set_field(key, parts[2], segment(parts, 3), value, policy.severities_[named->second], errors);
      }
    } else if (root == "fault_codes") {
      set_field(key, parts[2], segment(parts, 3), value, policy.codes_[parts[1]], errors);
    } else {
      pattern_labels.insert(parts[1]);
      Pattern & pattern = policy.patterns_[parts[1]];
      if (parts[2] != "match") {
        set_field(key, parts[2], segment(parts, 3), value, pattern.rule, errors);
        continue;
      }
      const auto * text = std::get_if<std::string>(&value);
      if (text == nullptr) {
        errors.push_back(key + ": match must be a string, got " + type_name(value));
        matched_labels.insert(parts[1]);
        continue;
      }
      try {
        pattern.regex = std::regex(*text);
        pattern.match = *text;
      } catch (const std::regex_error & e) {
        errors.push_back(key + ": match is not a valid regular expression: " + e.what());
      }
      matched_labels.insert(parts[1]);
    }
  }

  for (const auto & label : pattern_labels) {
    if (matched_labels.count(label) == 0) {
      errors.push_back("patterns." + label + ": has no match");
    }
    if (std::find(order.begin(), order.end(), label) == order.end()) {
      errors.push_back("patterns." + label + ": missing from pattern_order");
    }
  }
  std::set<std::string> seen;
  for (const auto & label : order) {
    if (!seen.insert(label).second) {
      errors.push_back("pattern_order: '" + label + "' appears twice");
    } else if (pattern_labels.count(label) == 0) {
      errors.push_back("pattern_order: '" + label + "' names no pattern");
    }
  }

  policy.pattern_order_ = order;
  if (errors.empty() && result.shifted_keys.empty()) {
    result.policy = std::move(policy);
  }
  return result;
}

ResolvedRule RetentionPolicy::resolve(const std::string & fault_code, uint8_t severity) const {
  std::vector<const RetentionRule *> levels;
  const auto code = codes_.find(fault_code);
  if (code != codes_.end()) {
    levels.push_back(&code->second);
  }
  for (const auto & label : pattern_order_) {
    const auto pattern = patterns_.find(label);
    if (pattern != patterns_.end() && std::regex_match(fault_code, pattern->second.regex)) {
      levels.push_back(&pattern->second.rule);
      break;
    }
  }
  const auto sev = severities_.find(severity);
  if (sev != severities_.end()) {
    levels.push_back(&sev->second);
  }
  levels.push_back(&defaults_);

  ResolvedRule rule;
  for (const RetentionRule * level : levels) {
    if (level->priority) {
      rule.priority = *level->priority;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->over_quota) {
      rule.over_quota = *level->over_quota;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->max_bags) {
      rule.max_bags = static_cast<size_t>(*level->max_bags);
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->keep_first) {
      rule.keep_first = *level->keep_first;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->on_healed) {
      rule.on_healed = *level->on_healed;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->on_cleared) {
      rule.on_cleared = level->on_cleared;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->max_age_active) {
      rule.max_age_active = *level->max_age_active;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->max_age_healed) {
      rule.max_age_healed = *level->max_age_healed;
      break;
    }
  }
  for (const RetentionRule * level : levels) {
    if (level->max_age_cleared) {
      rule.max_age_cleared = *level->max_age_cleared;
      break;
    }
  }
  return rule;
}

bool RetentionPolicy::sweeps() const {
  return sets_max_age(defaults_) ||
         std::any_of(severities_.begin(), severities_.end(),
                     [](const auto & entry) {
                       return sets_max_age(entry.second);
                     }) ||
         std::any_of(codes_.begin(), codes_.end(),
                     [](const auto & entry) {
                       return sets_max_age(entry.second);
                     }) ||
         std::any_of(patterns_.begin(), patterns_.end(), [](const auto & entry) {
           return sets_max_age(entry.second.rule);
         });
}

bool RetentionPolicy::runs_periodic() const {
  return sweeps() || min_free_disk_mb_ > 0;
}

bool RetentionPolicy::same_passes(const RetentionPolicy & other) const {
  if (sweep_interval_sec_ != other.sweep_interval_sec_ || min_free_disk_mb_ != other.min_free_disk_mb_ ||
      !same_age_keys(defaults_, other.defaults_) || !same_age_levels(severities_, other.severities_) ||
      !same_age_levels(codes_, other.codes_)) {
    return false;
  }
  // The first matching pattern hides the later ones, also when it sets no age key.
  const auto pattern_ages = [](const std::map<std::string, Pattern> & patterns) {
    return std::any_of(patterns.begin(), patterns.end(), [](const auto & entry) {
      return sets_age_key(entry.second.rule);
    });
  };
  if (!pattern_ages(patterns_) && !pattern_ages(other.patterns_)) {
    return true;
  }
  return pattern_order_ == other.pattern_order_ &&
         std::equal(patterns_.begin(), patterns_.end(), other.patterns_.begin(), other.patterns_.end(),
                    [](const auto & a, const auto & b) {
                      return a.first == b.first && a.second.match == b.second.match &&
                             same_age_keys(a.second.rule, b.second.rule);
                    });
}

std::optional<std::pair<std::string, int64_t>> RetentionPolicy::max_bags_other_than(int64_t value) const {
  const auto differs = [value](const RetentionRule & rule) {
    return rule.max_bags && *rule.max_bags != value;
  };
  if (differs(defaults_)) {
    return std::make_pair(std::string("defaults.max_bags"), *defaults_.max_bags);
  }
  for (const auto & [level_severity, rule] : severities_) {
    if (differs(rule)) {
      const auto named = std::find_if(std::begin(kSeverityNames), std::end(kSeverityNames), [&](const auto & entry) {
        return entry.second == level_severity;
      });
      return std::make_pair("severity." + std::string(named->first) + ".max_bags", *rule.max_bags);
    }
  }
  for (const auto & [code, rule] : codes_) {
    if (differs(rule)) {
      return std::make_pair("fault_codes." + code + ".max_bags", *rule.max_bags);
    }
  }
  for (const auto & [label, pattern] : patterns_) {
    if (differs(pattern.rule)) {
      return std::make_pair("patterns." + label + ".max_bags", *pattern.rule.max_bags);
    }
  }
  return std::nullopt;
}

std::string RetentionPolicy::describe() const {
  std::ostringstream out;
  out << "defaults{";
  describe_rule(out, defaults_);
  out << "}";
  for (const auto & [name_severity, rule] : severities_) {
    const auto named = std::find_if(std::begin(kSeverityNames), std::end(kSeverityNames), [&](const auto & entry) {
      return entry.second == name_severity;
    });
    out << "; severity." << named->first << "{";
    describe_rule(out, rule);
    out << "}";
  }
  for (const auto & [code, rule] : codes_) {
    out << "; fault_codes." << code << "{";
    describe_rule(out, rule);
    out << "}";
  }
  for (const auto & [label, pattern] : patterns_) {
    out << "; patterns." << label << "{match=" << pattern.match;
    if (sets_any(pattern.rule)) {
      out << ", ";
      describe_rule(out, pattern.rule);
    }
    out << "}";
  }
  out << "; pattern_order=[";
  for (size_t i = 0; i < pattern_order_.size(); ++i) {
    out << (i == 0 ? "" : ", ") << pattern_order_[i];
  }
  out << "]";
  if (runs_periodic()) {
    out << "; sweep: every " << sweep_interval_sec_ << " s";
  } else {
    out << "; sweep: off";
  }
  if (min_free_disk_mb_ > 0) {
    out << "; floor: " << min_free_disk_mb_ << " MB";
  } else {
    out << "; floor: off";
  }
  return out.str();
}

}  // namespace ros2_medkit_fault_manager::core
