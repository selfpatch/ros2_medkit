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

#include <chrono>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ros2_medkit_log_bridge {

/// Finds the node that wrote a log line by matching its logger name against the
/// nodes in the ROS graph.
///
/// A logger name dots the namespace and the sub-logger with the same '.'
/// (node /robot1/planner_server logs as "robot1.planner_server", its child
/// logger as "robot1.planner_server.costmap"), so the string alone cannot tell
/// them apart. The graph can: the node is the longest dotted prefix of the
/// logger name that is a known node.
///
/// The node list comes from an injected query, and graph changes from an
/// injected flag, so this class has no ROS dependency and its refresh rule can
/// be tested with an injected clock.
class NodeNameResolver {
 public:
  using Clock = std::chrono::steady_clock;
  /// Returns the fully-qualified names of the nodes in the graph.
  using GraphQuery = std::function<std::vector<std::string>()>;
  /// Returns true when the graph changed since the last call, and clears that
  /// state (like rclcpp::Event::check_and_clear()).
  using GraphChanged = std::function<bool()>;

  /// @param query called to (re)load the node list
  /// @param min_refresh_interval the node list is reloaded at most this often
  /// @param graph_changed checked on every lookup; a graph change reloads the
  ///        node list before matching, so a node that joined later is found
  ///        even when a shorter node already matches. Null: only a miss reloads.
  NodeNameResolver(GraphQuery query, Clock::duration min_refresh_interval, GraphChanged graph_changed = nullptr);

  /// FQN of the node that wrote a log line with this logger name, or "" when no
  /// node in the graph matches (the caller then falls back to its own rule).
  /// A name without '.' is never looked up: it can only be a root-namespace
  /// node, and the caller's rule already gets that right.
  std::string resolve(const std::string & log_name, Clock::time_point now);

  /// Logger name of a node FQN: "/robot1/planner_server" -> "robot1.planner_server",
  /// "/planner_server" -> "planner_server".
  static std::string logger_name_of(const std::string & fqn);

  /// Longest prefix of log_name, ending at a '.' or at the end, that is a key of
  /// known; returns its value, or "" when none is.
  static std::string longest_match(const std::string & log_name,
                                   const std::unordered_map<std::string, std::string> & known);

  /// Number of times the node list was loaded. Exposed for unit testing.
  size_t refresh_count() const;

 private:
  void refresh_locked(Clock::time_point now);

  GraphQuery query_;
  Clock::duration min_refresh_interval_;
  GraphChanged graph_changed_;
  mutable std::mutex mutex_;
  // Logger name -> node FQN, replaced as a whole on each refresh, so it never
  // holds more entries than the graph has nodes.
  std::unordered_map<std::string, std::string> known_;
  bool loaded_{false};
  // A graph change seen within the refresh interval of the last load; the next
  // lookup after the interval reloads.
  bool change_pending_{false};
  Clock::time_point last_refresh_{};
  size_t refresh_count_{0};
};

}  // namespace ros2_medkit_log_bridge
