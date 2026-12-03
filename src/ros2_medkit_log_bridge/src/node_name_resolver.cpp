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

#include "ros2_medkit_log_bridge/node_name_resolver.hpp"

#include <utility>

namespace ros2_medkit_log_bridge {

NodeNameResolver::NodeNameResolver(GraphQuery query, Clock::duration min_refresh_interval)
  : query_(std::move(query)), min_refresh_interval_(min_refresh_interval) {
}

std::string NodeNameResolver::resolve(const std::string & log_name, Clock::time_point now) {
  if (log_name.find('.') == std::string::npos) {
    return "";
  }
  std::lock_guard<std::mutex> lock(mutex_);
  std::string fqn = longest_match(log_name, known_);
  if (!fqn.empty()) {
    return fqn;
  }
  // A miss is usually a node that started after the last load. Reload, but not
  // on every line: a logger that never matches (a node that already left the
  // graph, a non-node logger) would otherwise query the graph on each message.
  if (!loaded_ || now - last_refresh_ >= min_refresh_interval_) {
    refresh_locked(now);
    fqn = longest_match(log_name, known_);
  }
  return fqn;
}

void NodeNameResolver::refresh_locked(Clock::time_point now) {
  // Count the attempt even if the query fails, so a failing query is also held
  // to the refresh interval.
  last_refresh_ = now;
  loaded_ = true;
  ++refresh_count_;
  std::vector<std::string> nodes;
  try {
    nodes = query_();
  } catch (...) {
    // Keep the last good list; the caller falls back to its own rule on a miss.
    return;
  }
  std::unordered_map<std::string, std::string> known;
  known.reserve(nodes.size());
  for (const auto & fqn : nodes) {
    const std::string logger = logger_name_of(fqn);
    if (!logger.empty()) {
      known.emplace(logger, fqn);
    }
  }
  known_ = std::move(known);
}

std::string NodeNameResolver::logger_name_of(const std::string & fqn) {
  std::string out = fqn;
  if (!out.empty() && out.front() == '/') {
    out.erase(0, 1);
  }
  for (char & c : out) {
    if (c == '/') {
      c = '.';
    }
  }
  return out;
}

std::string NodeNameResolver::longest_match(const std::string & log_name,
                                            const std::unordered_map<std::string, std::string> & known) {
  std::string candidate = log_name;
  while (!candidate.empty()) {
    auto it = known.find(candidate);
    if (it != known.end()) {
      return it->second;
    }
    const size_t dot = candidate.rfind('.');
    if (dot == std::string::npos) {
      break;
    }
    candidate.resize(dot);
  }
  return "";
}

size_t NodeNameResolver::refresh_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return refresh_count_;
}

}  // namespace ros2_medkit_log_bridge
