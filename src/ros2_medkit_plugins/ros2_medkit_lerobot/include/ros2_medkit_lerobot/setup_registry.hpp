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

#include <cstddef>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/providers/introspection_provider.hpp"

namespace ros2_medkit_lerobot {

/// One app of a LeRobot setup (the policy, the lerobot-medkit monitor).
struct SetupApp {
  std::string id;
  std::string name;
  std::string description;
  std::vector<std::string> topics;  ///< Topics this app publishes
};

/// What one lerobot-medkit monitor says about the LeRobot it watches.
struct Setup {
  std::string component_id;
  std::string component_name;
  std::string description;
  std::string node;  ///< Fully qualified name of the node that published it
  std::vector<SetupApp> apps;
};

/// Bounds on what a description may hold. A larger one is rejected whole.
struct Limits {
  std::size_t max_bytes{65536};
  std::size_t max_setups{64};
  std::size_t max_apps{16};
  std::size_t max_topics{64};
  std::size_t max_text{1024};  ///< Names and descriptions
};

/// Parse and validate one description (JSON, `version` 1). An error says why it is rejected.
/// Ids follow the gateway's entity id rule: 1 to 256 of [A-Za-z0-9_-].
struct ParseResult {
  bool ok{false};
  Setup setup;
  std::string error;
};
ParseResult parse_setup(const std::string & text, const Limits & limits);

/// The setups heard so far, by component id. Thread-safe: update() runs on the
/// subscription's callback thread, entities() on the gateway's refresh thread.
class SetupRegistry {
 public:
  enum class Outcome { kAdded, kChanged, kUnchanged, kRejected };
  /// kNotSaved: removed here, but the state file was not rewritten (it comes back on restart).
  enum class RemoveOutcome { kRemoved, kNotFound, kOnline, kNotSaved };
  struct UpdateResult {
    Outcome outcome{Outcome::kRejected};
    std::string component_id;
    std::string error;
  };

  explicit SetupRegistry(Limits limits = {});

  /// Store a description, replacing the one with the same component id.
  UpdateResult update(const std::string & text);

  /// The component and apps of every setup, all marked `external`: faults
  /// reported with one of their ids as source_id land on that entity. An app is
  /// online while `online(setup.node)` says the node that described it runs.
  ros2_medkit_gateway::NewEntities entities(const std::function<bool(const std::string &)> & online) const;

  /// Forget the setup of `component_id`, unless `online(setup.node)` says the
  /// node that described it still runs: that monitor would not describe it
  /// again, and its LeRobot would vanish from the tree while it runs.
  RemoveOutcome remove(const std::string & component_id, const std::function<bool(const std::string &)> & online);

  std::size_t size() const;

  /// The description each stored setup was made from, to save and update() again later.
  std::vector<std::string> descriptions() const;
  const Limits & limits() const {
    return limits_;
  }

 private:
  Limits limits_;
  mutable std::mutex mutex_;
  std::map<std::string, Setup> setups_;
  std::map<std::string, std::string> texts_;  ///< component id -> its description
};

}  // namespace ros2_medkit_lerobot
