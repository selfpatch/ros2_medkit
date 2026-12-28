// Copyright 2026 mfaferek93, bburda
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

#include "ros2_medkit_log_bridge/log_bridge_node.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <limits>
#include <memory>
#include <utility>

#include "ros2_medkit_msgs/msg/fault.hpp"

namespace ros2_medkit_log_bridge {

namespace {

// rcl_interfaces/msg/Log severity levels.
constexpr uint8_t kLevelDebug = 10;
constexpr uint8_t kLevelInfo = 20;
constexpr uint8_t kLevelWarn = 30;
constexpr uint8_t kLevelError = 40;
constexpr uint8_t kLevelFatal = 50;

// Largest report_cooldown_sec / heal_after_sec accepted: about 31 years, well
// inside rclcpp::Duration's int64 nanoseconds (about 9.2e9 s).
constexpr double kMaxWindowSec = 1.0e9;

// isfinite plus a range test, so NaN (every comparison false) never passes.
bool window_sec_is_valid(double sec) {
  return std::isfinite(sec) && sec >= 0.0 && sec <= kMaxWindowSec;
}

bool contains_substr(const std::vector<std::string> & list, const std::string & value) {
  for (const auto & item : list) {
    if (!item.empty() && value.find(item) != std::string::npos) {
      return true;
    }
  }
  return false;
}

}  // namespace

LogBridgeNode::LogBridgeNode(const rclcpp::NodeOptions & options) : Node("log_bridge", options) {
  load_parameters();
  own_node_name_ = get_fully_qualified_name();

  // /rosout is published reliable+volatile; keep a deep queue so log bursts at
  // fault time are not dropped before the bridge processes them.
  log_sub_ = create_subscription<rcl_interfaces::msg::Log>(
      rosout_topic_, rclcpp::QoS(rclcpp::KeepLast(1000)), [this](const rcl_interfaces::msg::Log::ConstSharedPtr & msg) {
        log_callback(msg);
      });

  if (heal_after_sec_ > 0.0 && !heal_codes_.empty()) {
    // Check a few times per heal window so a quiet code heals at most this late,
    // but at least once a second and no faster than ten times a second.
    const double period = std::clamp(heal_after_sec_ / 2.0, 0.1, 1.0);
    // A wall timer, like the other medkit timers; the quiet time itself is
    // measured on the node clock in heal_quiet_codes, as the cooldown is.
    heal_timer_ = create_wall_timer(std::chrono::duration<double>(period), [this]() {
      heal_quiet_codes(now());
    });
  }

  RCLCPP_INFO(get_logger(), "LogBridge started (topic=%s, severity_floor=%u, prefix=%s)", rosout_topic_.c_str(),
              static_cast<unsigned>(severity_floor_), code_prefix_.c_str());
}

void LogBridgeNode::load_parameters() {
  rosout_topic_ = declare_parameter<std::string>("rosout_topic", "/rosout");
  // Default floor is WARN. WARN passes through each node's FaultReporter
  // LocalFilter (threshold/window debounce); ERROR/FATAL bypass it. Raise to 40
  // (ERROR) on chatty / constrained targets to cut volume.
  // ROS parameters are int64; read them as such and narrow only after the
  // clamp, so an out-of-range value cannot wrap on the way in.
  const int64_t floor = declare_parameter<int64_t>("severity_floor", static_cast<int64_t>(kLevelWarn));
  // int -> uint8_t silently wraps; clamp so a bad value cannot pass everything.
  if (floor < 0 || floor > kLevelFatal) {
    RCLCPP_WARN(get_logger(), "severity_floor=%" PRId64 " out of range [0,%u], clamping", floor,
                static_cast<unsigned>(kLevelFatal));
  }
  severity_floor_ = static_cast<uint8_t>(std::clamp(floor, INT64_C(0), static_cast<int64_t>(kLevelFatal)));
  // Normalize the prefix so a non-conforming value cannot yield a fault_code
  // violating medkit's [A-Z0-9_] charset.
  code_prefix_ = to_upper_snake(declare_parameter<std::string>("code_prefix", "LOG"), 32);
  if (code_prefix_.empty()) {
    code_prefix_ = "LOG";
  }
  exclude_nodes_ = declare_parameter<std::vector<std::string>>("exclude_nodes", std::vector<std::string>{});
  include_only_nodes_ = declare_parameter<std::vector<std::string>>("include_only_nodes", std::vector<std::string>{});
  const int64_t max_tracked_nodes = declare_parameter<int64_t>("max_tracked_nodes", INT64_C(512));
  const int64_t max_tracked_nodes_used =
      std::clamp(max_tracked_nodes, INT64_C(1), static_cast<int64_t>(std::numeric_limits<int>::max()));
  if (max_tracked_nodes_used != max_tracked_nodes) {
    RCLCPP_WARN(get_logger(), "max_tracked_nodes %" PRId64 " clamped to %" PRId64, max_tracked_nodes,
                max_tracked_nodes_used);
  }
  max_tracked_nodes_ = static_cast<int>(max_tracked_nodes_used);

  // isfinite plus a positive range test. Do NOT rewrite this as "negative ->
  // 0.0": every comparison against NaN is false, so that form lets NaN past
  // here AND past the "<= 0.0 disables the cooldown" check below it, into
  // Duration::from_seconds, where converting NaN to nanoseconds is undefined
  // and the resulting window silences either everything or nothing.
  // The upper bound keeps the value inside what rclcpp::Duration holds (int64
  // nanoseconds, about 9.2e9 s): from_seconds(1.0e10) overflows to a negative
  // window, which silences nothing (cooldown) or makes every code quiet (heal).
  const double report_cooldown_raw = declare_parameter<double>("report_cooldown_sec", 5.0);
  if (window_sec_is_valid(report_cooldown_raw)) {
    report_cooldown_sec_ = report_cooldown_raw;
  } else {
    RCLCPP_WARN(get_logger(), "report_cooldown_sec %.2f must be finite, >= 0 and <= %.0f. Using default 5.0.",
                report_cooldown_raw, kMaxWindowSec);
    report_cooldown_sec_ = 5.0;
  }
  exclude_medkit_stack_ = declare_parameter<bool>("exclude_medkit_stack", true);
  readable_codes_ = declare_parameter<bool>("readable_codes", true);

  // Same validation as report_cooldown_sec, for the same NaN reason. 0 is off.
  const double heal_after_raw = declare_parameter<double>("heal_after_sec", 0.0);
  if (window_sec_is_valid(heal_after_raw)) {
    heal_after_sec_ = heal_after_raw;
  } else {
    RCLCPP_WARN(get_logger(), "heal_after_sec %.2f must be finite, >= 0 and <= %.0f. Healing stays off.",
                heal_after_raw, kMaxWindowSec);
    heal_after_sec_ = 0.0;
  }
  // Only listed codes heal: a line that goes quiet is not always a problem that
  // is gone (an ERROR logged once, a node that crashed and stopped logging).
  heal_codes_ = declare_parameter<std::vector<std::string>>("heal_codes", std::vector<std::string>{});
  heal_codes_.erase(std::remove(heal_codes_.begin(), heal_codes_.end(), std::string{}), heal_codes_.end());
  if (heal_after_sec_ > 0.0 && heal_codes_.empty()) {
    RCLCPP_WARN(get_logger(), "heal_after_sec is %.2f but heal_codes is empty: no fault code heals.", heal_after_sec_);
  } else if (heal_after_sec_ <= 0.0 && !heal_codes_.empty()) {
    RCLCPP_WARN(get_logger(), "heal_codes is set but heal_after_sec is 0: no fault code heals.");
  }

  if (declare_parameter<bool>("resolve_namespaced_nodes", true)) {
    // A graph change, or a miss, reloads the node list at most once a second, so
    // a logger that never matches (its node already left the graph) cannot turn
    // every log line into a graph query.
    auto graph_event = get_graph_event();
    resolver_ = std::make_unique<NodeNameResolver>(
        [this]() {
          try {
            return get_node_names();
          } catch (const std::exception & e) {
            RCLCPP_WARN(get_logger(), "Could not read the node list to resolve namespaced nodes: %s", e.what());
            throw;
          }
        },
        std::chrono::seconds(1),
        [graph_event]() {
          return graph_event->check_and_clear();
        });
  }
}

void LogBridgeNode::log_callback(const rcl_interfaces::msg::Log::ConstSharedPtr & msg) {
  // Resolve the FQN once and use it for code-gen, eligibility, self-exclusion,
  // and reporter source_id so they cannot disagree.
  const std::string source_id = source_id_for(msg->name);

  // Never promote our own logs (avoids any self-referential loop).
  if (source_id == own_node_name_ || source_id == "/log_bridge") {
    return;
  }
  // Skip the medkit stack's own infrastructure nodes (else fault_manager's own
  // /rosout lines feed back as faults about medkit). Matched on the raw logger
  // name, which keeps the namespace (node_source_id collapses it to the ns).
  if (skips_medkit_stack(msg->name)) {
    return;
  }
  if (!node_is_eligible(source_id)) {
    return;
  }

  uint8_t severity = 0;
  if (!map_level_to_severity(msg->level, severity_floor_, &severity)) {
    return;  // below floor / INFO / DEBUG -> dropped
  }

  const std::string fault_code = generate_fault_code(source_id, msg->msg);

  // Every occurrence of a code that heals counts as "still present", also one
  // the cooldown below or the reporter's local filter holds back, so a code
  // repeating faster than the heal window never heals.
  note_seen(fault_code, source_id, now());

  // ERROR/FATAL bypass each node's LocalFilter and forward immediately, so bound
  // a same-code flood here. WARN is left to the LocalFilter (cooling it would
  // starve its threshold counting). Keyed by severity so a WARN never suppresses
  // a same-message ERROR escalation.
  if (severity >= ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR && !cooldown_allows(fault_code, severity, now())) {
    return;
  }

  // Attribute to the node FQN so the fault associates with the gateway's
  // runtime-discovered entity (and its snapshots/rosbag become reachable).
  auto * reporter = reporter_for(source_id);
  if (reporter == nullptr) {
    return;
  }
  reporter->report(fault_code, severity, msg->msg);
  RCLCPP_DEBUG(get_logger(), "Log %s [lvl=%u] '%s' -> fault %s (severity=%u)", msg->name.c_str(),
               static_cast<unsigned>(msg->level), msg->msg.c_str(), fault_code.c_str(),
               static_cast<unsigned>(severity));
}

std::string LogBridgeNode::node_source_id(const std::string & log_name) {
  // The logger name is the node name, optionally with a sub-logger suffix after
  // '.' (node names themselves cannot contain '.'), so the first dotted segment
  // is the node. Prefix '/' to form the FQN the gateway's entity discovery uses.
  // Caveat: a namespaced node dots its namespace too (robot1.planner_server),
  // indistinguishable from a sub-logger, so this collapses it to '/robot1'.
  // source_id_for() resolves it from the ROS graph when resolve_namespaced_nodes
  // is on. See README (namespaced nodes).
  std::string node = log_name.substr(0, log_name.find('.'));
  if (node.empty()) {
    node = log_name;
  }
  if (node.empty() || node.front() != '/') {
    node = "/" + node;
  }
  return node;
}

std::string LogBridgeNode::source_id_for(const std::string & log_name) {
  if (resolver_) {
    std::string fqn = resolver_->resolve(log_name, NodeNameResolver::Clock::now());
    if (!fqn.empty()) {
      return fqn;
    }
  }
  return node_source_id(log_name);
}

bool LogBridgeNode::is_medkit_stack_logger(const std::string & logger_name) {
  // Match medkit's own infrastructure against the raw logger name so a
  // namespaced node (e.g. "robot1.fault_manager") is still caught, even though
  // node_source_id would collapse its FQN to the namespace.
  static const std::vector<std::string> kMedkitStack = {"fault_manager", "ros2_medkit_gateway", "diagnostic_bridge",
                                                        "action_status_bridge"};
  return contains_substr(kMedkitStack, logger_name);
}

bool LogBridgeNode::skips_medkit_stack(const std::string & logger_name) const {
  return exclude_medkit_stack_ && is_medkit_stack_logger(logger_name);
}

bool LogBridgeNode::node_is_eligible(const std::string & source_id) const {
  if (!include_only_nodes_.empty() && !contains_substr(include_only_nodes_, source_id)) {
    return false;
  }
  if (contains_substr(exclude_nodes_, source_id)) {
    return false;
  }
  return true;
}

bool LogBridgeNode::cooldown_allows(const std::string & fault_code, uint8_t severity, const rclcpp::Time & now) {
  if (report_cooldown_sec_ <= 0.0) {
    return true;
  }
  const std::string key = fault_code + ":" + std::to_string(static_cast<unsigned>(severity));
  const auto window = rclcpp::Duration::from_seconds(report_cooldown_sec_);
  std::lock_guard<std::mutex> lock(cooldown_mutex_);
  auto it = last_forward_.find(key);
  if (it != last_forward_.end() && (now - it->second) < window) {
    return false;
  }
  // Drop entries past their window so the map stays bounded by active codes.
  for (auto e = last_forward_.begin(); e != last_forward_.end();) {
    e = (e->first != key && (now - e->second) >= window) ? last_forward_.erase(e) : std::next(e);
  }
  last_forward_[key] = now;
  return true;
}

bool LogBridgeNode::code_matches(const std::string & pattern, const std::string & fault_code) {
  // Glob with '*' only, iterative: on a mismatch, let the last '*' take one
  // more character. Linear in practice, no recursion.
  size_t p = 0;
  size_t c = 0;
  size_t star = std::string::npos;
  size_t star_c = 0;
  while (c < fault_code.size()) {
    if (p < pattern.size() && pattern[p] == '*') {
      star = p++;
      star_c = c;
    } else if (p < pattern.size() && pattern[p] == fault_code[c]) {
      ++p;
      ++c;
    } else if (star != std::string::npos) {
      p = star + 1;
      c = ++star_c;
    } else {
      return false;
    }
  }
  while (p < pattern.size() && pattern[p] == '*') {
    ++p;
  }
  return p == pattern.size();
}

bool LogBridgeNode::heals(const std::string & fault_code) const {
  if (heal_after_sec_ <= 0.0) {
    return false;
  }
  return std::any_of(heal_codes_.begin(), heal_codes_.end(), [&fault_code](const std::string & pattern) {
    return code_matches(pattern, fault_code);
  });
}

void LogBridgeNode::note_seen(const std::string & fault_code, const std::string & source_id, const rclcpp::Time & now) {
  if (!heals(fault_code)) {
    return;
  }
  std::lock_guard<std::mutex> lock(seen_mutex_);
  seen_[fault_code] = SeenCode{source_id, now};
}

bool LogBridgeNode::is_quiet(const rclcpp::Time & last_seen, const rclcpp::Time & now) const {
  return heal_after_sec_ > 0.0 && (now - last_seen) >= rclcpp::Duration::from_seconds(heal_after_sec_);
}

std::vector<std::pair<std::string, std::string>> LogBridgeNode::quiet_codes(const rclcpp::Time & now) {
  std::vector<std::pair<std::string, std::string>> quiet;
  std::lock_guard<std::mutex> lock(seen_mutex_);
  for (const auto & [fault_code, seen] : seen_) {
    if (is_quiet(seen.last_seen, now)) {
      quiet.emplace_back(fault_code, seen.source_id);
    }
  }
  return quiet;
}

size_t LogBridgeNode::heal_quiet_codes(const rclcpp::Time & now) {
  size_t sent = 0;
  // Held for the whole pass: a line logged meanwhile waits in note_seen, so a
  // code is never healed after an occurrence that has already been counted.
  std::lock_guard<std::mutex> lock(seen_mutex_);
  for (auto it = seen_.begin(); it != seen_.end();) {
    const std::string & fault_code = it->first;
    if (!is_quiet(it->second.last_seen, now)) {
      ++it;
      continue;
    }
    auto * reporter = reporter_for(it->second.source_id, /*touch=*/false);
    // While the fault manager is away (it is starting or restarting) the code
    // stays here, not in the reporter's queue: a line that comes back meanwhile
    // makes the heal wrong. A pass after its return sends the PASSED.
    if (!reporter->is_service_ready()) {
      ++it;
      continue;
    }
    // Exactly one PASSED per heal, past the reporter's local filter: the
    // filtered path forwards only every default_threshold-th call, and after
    // its first forward within the window it forwards every call. This also
    // clears the filter's counts for the code, so a WARN line that comes back
    // is counted from zero again. The reporter drops the PASSED when
    // max_pending of its reports already wait and none of them is a repeat:
    // keep the code then, the next pass sends it again.
    if (!reporter->report_passed_unfiltered(fault_code)) {
      ++it;
      continue;
    }
    // A code that comes back after healing must reach the fault manager at once
    // to confirm it again, so forget when it was last forwarded.
    {
      std::lock_guard<std::mutex> cooldown_lock(cooldown_mutex_);
      for (auto e = last_forward_.begin(); e != last_forward_.end();) {
        e = (e->first.rfind(fault_code + ":", 0) == 0) ? last_forward_.erase(e) : std::next(e);
      }
    }
    RCLCPP_DEBUG(get_logger(), "Fault %s quiet for %.1f s -> PASSED", fault_code.c_str(), heal_after_sec_);
    ++sent;
    it = seen_.erase(it);
  }
  return sent;
}

size_t LogBridgeNode::tracked_seen_count() {
  std::lock_guard<std::mutex> lock(seen_mutex_);
  return seen_.size();
}

ros2_medkit_fault_reporter::FaultReporter * LogBridgeNode::reporter_for(const std::string & source_id, bool touch) {
  std::lock_guard<std::mutex> lock(reporters_mutex_);
  auto it = reporters_.find(source_id);
  if (it != reporters_.end()) {
    if (!touch) {
      return it->second->reporter.get();
    }
    // Touch: move to the back (most-recently-used).
    reporters_lru_.splice(reporters_lru_.end(), reporters_lru_, it->second);
    return it->second->reporter.get();
  }
  // source_id is the ORIGINATING node so faults are attributed correctly.
  // Multiple FaultReporters on one node are safe: the ctor guards parameter
  // declaration with has_parameter().
  auto reporter = std::make_unique<ros2_medkit_fault_reporter::FaultReporter>(this->shared_from_this(), source_id);
  auto * raw = reporter.get();
  if (!touch) {
    // A heal check for a node whose reporter was evicted. It must not evict the
    // reporter of a node that still logs (that node would lose its LocalFilter
    // counts), so the new reporter goes in at the least-recently-used end and
    // nothing is evicted now: the map is over the cap until the next node that
    // logs is added, and this reporter is the first to go then. A report it
    // has queued is still delivered after that (the context holds it).
    reporters_lru_.push_front(ReporterEntry{source_id, std::move(reporter)});
    reporters_[source_id] = reporters_lru_.begin();
    return raw;
  }
  reporters_lru_.push_back(ReporterEntry{source_id, std::move(reporter)});
  reporters_[source_id] = std::prev(reporters_lru_.end());

  // Cap the map: evict the least-recently-used node to bound growth under churn.
  while (static_cast<int>(reporters_lru_.size()) > max_tracked_nodes_) {
    RCLCPP_WARN_ONCE(get_logger(), "max_tracked_nodes (%d) reached; evicting least-recently-used reporters",
                     max_tracked_nodes_);
    reporters_.erase(reporters_lru_.front().source_id);
    reporters_lru_.pop_front();
  }
  return raw;
}

size_t LogBridgeNode::tracked_reporter_count() {
  std::lock_guard<std::mutex> lock(reporters_mutex_);
  return reporters_.size();
}

bool LogBridgeNode::map_level_to_severity(uint8_t log_level, uint8_t severity_floor, uint8_t * severity_out) {
  if (severity_out == nullptr) {
    return false;
  }
  using Fault = ros2_medkit_msgs::msg::Fault;
  if (log_level < severity_floor || log_level <= kLevelInfo) {
    return false;
  }
  switch (log_level) {
    case kLevelWarn:
      *severity_out = Fault::SEVERITY_WARN;
      return true;
    case kLevelError:
      *severity_out = Fault::SEVERITY_ERROR;
      return true;
    case kLevelFatal:
      *severity_out = Fault::SEVERITY_CRITICAL;
      return true;
    default:
      // Unknown level >= floor and above INFO: treat as ERROR rather than drop.
      *severity_out = Fault::SEVERITY_ERROR;
      return true;
  }
}

std::string LogBridgeNode::normalize_message(const std::string & message) {
  // Collapse numbers, punctuation and slashes into single spaces so a message
  // that differs only in its numbers hashes to the same code. Letters are kept,
  // the words of a path and the letters of a hex value included.
  //
  // Every byte of a non-ASCII UTF-8 character is >= 0x80 and is kept as part of
  // a word: a message in Japanese, Arabic or Cyrillic would otherwise lose all
  // its words and share one code with every other such message from the node.
  // Only ASCII letters are lowercased, so ASCII messages normalize as before.
  std::string out;
  out.reserve(message.size());
  bool last_space = true;
  for (char c : message) {
    const auto uc = static_cast<unsigned char>(c);
    if (uc >= 0x80) {
      out += c;
      last_space = false;
    } else if (std::isalpha(uc)) {
      out += static_cast<char>(std::tolower(uc));
      last_space = false;
    } else {
      // digits, punctuation, slashes, whitespace -> a single separator space
      if (!last_space) {
        out += ' ';
        last_space = true;
      }
    }
  }
  // trim trailing space
  if (!out.empty() && out.back() == ' ') {
    out.pop_back();
  }

  // Drop isolated single-letter tokens (e.g. "host A" / "host B" enumerations)
  // so an otherwise-identical message does not fragment into many codes. The
  // length is in bytes, so a one-character non-ASCII word (a CJK word is often
  // one character) is kept.
  std::string filtered;
  filtered.reserve(out.size());
  size_t i = 0;
  while (i < out.size()) {
    size_t j = out.find(' ', i);
    if (j == std::string::npos) {
      j = out.size();
    }
    if (j - i > 1) {
      if (!filtered.empty()) {
        filtered += ' ';
      }
      filtered.append(out, i, j - i);
    }
    i = j + 1;
  }
  return filtered;
}

std::string LogBridgeNode::fnv1a_hex(const std::string & in) {
  // FNV-1a 32-bit, fixed spec: offset basis 2166136261, prime 16777619.
  uint32_t h = 2166136261u;
  for (char c : in) {
    h ^= static_cast<uint8_t>(c);
    h *= 16777619u;
  }
  char buf[9];
  std::snprintf(buf, sizeof(buf), "%08x", h);
  return std::string(buf);
}

std::string LogBridgeNode::to_upper_snake(const std::string & in, size_t max_len) {
  std::string result;
  result.reserve(in.size());
  bool last_sep = true;
  for (char c : in) {
    const auto uc = static_cast<unsigned char>(c);
    if (std::isalnum(uc)) {
      result += static_cast<char>(std::toupper(uc));
      last_sep = false;
    } else if (!last_sep) {
      result += '_';
      last_sep = true;
    }
  }
  while (!result.empty() && result.back() == '_') {
    result.pop_back();
  }
  if (result.size() > max_len) {
    result.resize(max_len);
    while (!result.empty() && result.back() == '_') {
      result.pop_back();
    }
  }
  return result;
}

std::string LogBridgeNode::join_contractions(const std::string & message) {
  // Drop an apostrophe, ASCII ' or typographic U+2019 (UTF-8 E2 80 99), that
  // has at least two ASCII letters before it and one after it, so "can't",
  // "isn't" and "won’t" stay one word. A lone letter before it is not joined:
  // in "Host A's link" the "A" varies per occurrence, and the template drops it
  // with the "s", so joining would spell it into the code ("AS", "BS") while
  // the hash stays the same. Any other apostrophe is kept, and normalize_message
  // treats it as it always did.
  const auto letter = [&message](size_t i) {
    return i < message.size() && std::isalpha(static_cast<unsigned char>(message[i])) != 0;
  };
  std::string out;
  out.reserve(message.size());
  for (size_t i = 0; i < message.size(); ++i) {
    const bool after_letter = i > 1 && letter(i - 1) && letter(i - 2);
    if (message[i] == '\'' && after_letter && letter(i + 1)) {
      continue;
    }
    if (message.compare(i, 3, "\xE2\x80\x99") == 0 && after_letter && letter(i + 3)) {
      i += 2;
      continue;
    }
    out += message[i];
  }
  return out;
}

std::string LogBridgeNode::code_words(const std::string & templ, size_t max_len) {
  // Whole words of the template, in order, joined with '_'. Only words made of
  // ASCII letters alone can be spelled in a code; a word with any other
  // character (non-Latin script, accented letter, symbol) is skipped rather
  // than mangled, so a message with no such word contributes no words.
  std::string out;
  size_t i = 0;
  while (i < templ.size()) {
    size_t j = templ.find(' ', i);
    if (j == std::string::npos) {
      j = templ.size();
    }
    const std::string word = templ.substr(i, j - i);
    i = j + 1;
    const bool ascii_letters = !word.empty() && std::all_of(word.begin(), word.end(), [](char c) {
      const auto uc = static_cast<unsigned char>(c);
      return uc < 0x80 && std::isalpha(uc);
    });
    if (!ascii_letters) {
      continue;
    }
    const size_t needed = word.size() + (out.empty() ? 0 : 1);
    if (out.size() + needed > max_len) {
      break;  // whole words only: stop at the first word that does not fit
    }
    if (!out.empty()) {
      out += '_';
    }
    for (char c : word) {
      out += static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
  }
  return out;
}

std::string LogBridgeNode::generate_fault_code(const std::string & source_id, const std::string & message) const {
  // Node part: fold the namespace into one token so /robot1/planner_server and
  // /robot2/planner_server do not collide. Leading '/' is dropped by
  // to_upper_snake (treated as a separator), '/'-separated segments join with '_'.
  std::string node_part = to_upper_snake(source_id, 48);

  // Stable 8-hex-char hash of the normalized message template. An all-punct /
  // all-digit / empty message normalizes to "" -> substitute a sentinel so such
  // entries do not all collapse onto one hash-of-"" code.
  std::string templ = normalize_message(message);
  if (templ.empty()) {
    templ = "_NOMSG";
  }
  const std::string hashpart = fnv1a_hex(templ);

  // Budget from the hash inward: the 8-hex hash and its '_' separators are
  // sacred (never truncated); trim the node part to fit 64 chars.
  // 64 - prefix - '_' - '_' - 8(hash)
  std::string code = code_prefix_;
  const size_t fixed = code.size() + 2 + hashpart.size();  // prefix + 2 separators + hash
  if (fixed >= 64) {
    // Prefix alone (plus hash) already at budget; keep prefix + hash only.
    return code + '_' + hashpart;
  }
  const size_t node_budget = 64 - fixed;
  if (node_part.size() > node_budget) {
    node_part.resize(node_budget);
    while (!node_part.empty() && node_part.back() == '_') {
      node_part.pop_back();
    }
  }

  // Words of the message go between the node and the hash, in what the node
  // left of the 64 characters. The node keeps the room it had before, so a long
  // node name gets fewer or no words. The words are normalized like the hash
  // template: numbers and lone letters are dropped, so occurrences of one
  // message keep one code. Letters are kept wherever they come from, so the
  // words of a path ("/home/robot/maps" -> HOME_ROBOT_MAPS) and the letters of
  // a hex value go into the code, as they go into the hash. The one difference
  // is a contraction: "can't" and "can" share a template, but not their words.
  std::string words;
  if (readable_codes_) {
    // `fixed` holds two '_': the one before the hash and the one before the
    // node (or, with no node, before the words). With a node, its size and the
    // '_' after it (before the words) are added here. What is left is the room
    // for the words themselves.
    const size_t used = fixed + (node_part.empty() ? 0 : node_part.size() + 1);
    if (used < 64) {
      // Words come from the message with its contractions joined ("can't" ->
      // "cant"). The hash template splits them ("can t") and drops the lone
      // "t", so its words would read "CAN" for "can't": the opposite.
      words = code_words(normalize_message(join_contractions(message)), 64 - used);
    }
  }

  if (!node_part.empty()) {
    code += '_';
    code += node_part;
  }
  if (!words.empty()) {
    code += '_';
    code += words;
  }
  code += '_';
  code += hashpart;
  return code;
}

}  // namespace ros2_medkit_log_bridge
