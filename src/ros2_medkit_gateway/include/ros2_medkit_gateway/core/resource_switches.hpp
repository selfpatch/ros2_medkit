// Copyright 2026 selfpatch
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

#include <array>
#include <optional>
#include <set>
#include <string>
#include <string_view>

namespace ros2_medkit_gateway {

class GatewayServices;

/// The resources this gateway does not serve, decided once at start.
///
/// A resource is not served when its `<param>.enabled` is false, or when the
/// feature behind it is not running (no lock manager, no trigger manager, no
/// update or script backend, no fault-trigger engine). Either way it is "not
/// supported": its routes answer 404 `x-medkit-resource-not-supported`, and it
/// is left out of every entity's `capabilities` and links, the root flags, the
/// root endpoint list and both `/docs` documents. Creating a cyclic
/// subscription or a trigger on it answers 501.
class ResourceSwitches {
 public:
  /// One `<param>.enabled` switch and the resource name it turns off.
  struct Switch {
    std::string_view param;
    std::string_view name;
  };

  /// The `<param>.enabled` switches this class adds. triggers, fault_triggers,
  /// locking and updates have their own `.enabled` already; GatewayNode turns
  /// their resources off from whether the feature is running.
  static constexpr std::array<Switch, 9> kSwitches{{
      {"data", "data"},
      {"operations", "operations"},
      {"configurations", "configurations"},
      {"faults", "faults"},
      {"logs", "logs"},
      {"bulk_data", "bulk-data"},
      {"cyclic_subscriptions", "cyclic-subscriptions"},
      {"scripts", "scripts"},
      {"status", "status"},
  }};

  /// Resources with a feature switch of their own, named as in capabilities.
  static constexpr std::array<std::string_view, 4> kFeatures{{"triggers", "fault-triggers", "locks", "updates"}};

  /// Turn off a resource, by the name capabilities use.
  void turn_off(std::string_view name) {
    off_.emplace(name);
  }

  /// Is the resource a path segment (or capability name) belongs to served?
  /// True for a segment no resource covers.
  bool on(std::string_view segment) const {
    const auto resource = resource_of_segment(segment);
    return !resource || off_.count(*resource) == 0;
  }

  bool any_off() const {
    return !off_.empty();
  }

  const std::set<std::string, std::less<>> & off() const {
    return off_;
  }

  /// The resource a path segment belongs to; nullopt for segments no resource
  /// covers. data-categories and data-groups are part of data.
  static std::optional<std::string> resource_of_segment(std::string_view segment) {
    if (segment == "data-categories" || segment == "data-groups") {
      return std::string("data");
    }
    for (const auto & s : kSwitches) {
      if (s.name == segment) {
        return std::string(s.name);
      }
    }
    for (const auto & name : kFeatures) {
      if (name == segment) {
        return std::string(name);
      }
    }
    return std::nullopt;
  }

  /// The resource a route template belongs to: `/{type}/{id}/<segment>/...` for
  /// the four entity types, `<segment>` of a nested entity
  /// (`/areas/{id}/subareas/{sub_id}/<segment>/...`,
  /// `/components/{id}/subcomponents/{sub_id}/<segment>/...`), and `/faults...`
  /// and `/updates...` at the root. nullopt otherwise.
  static std::optional<std::string> resource_of_path(std::string_view path) {
    std::array<std::string_view, 5> segs{};
    size_t n = 0;
    size_t pos = 0;
    while (n < segs.size() && pos < path.size()) {
      if (path[pos] == '/') {
        ++pos;
        continue;
      }
      const size_t end = path.find('/', pos);
      segs[n++] = path.substr(pos, end == std::string_view::npos ? std::string_view::npos : end - pos);
      pos = end == std::string_view::npos ? path.size() : end;
    }
    if (n == 0) {
      return std::nullopt;
    }
    if (segs[0] == "areas" || segs[0] == "components" || segs[0] == "apps" || segs[0] == "functions") {
      if (n < 3) {
        return std::nullopt;
      }
      if ((segs[2] == "subareas" || segs[2] == "subcomponents") && n >= 5) {
        return resource_of_segment(segs[4]);
      }
      return resource_of_segment(segs[2]);
    }
    if (segs[0] == "faults" || segs[0] == "updates") {
      return std::string(segs[0]);
    }
    return std::nullopt;
  }

 private:
  std::set<std::string, std::less<>> off_;
};

/// Turn off the resources whose feature `services` is not running: `locks`
/// without a lock manager, `triggers` without a trigger manager, `updates`
/// and `scripts` without a backend. Call once every one of those managers
/// exists. `fault-triggers` is not covered: its engine starts after the REST
/// server, so the host decides it from its own configuration.
void turn_off_features_not_running(ResourceSwitches & switches, GatewayServices & services);

}  // namespace ros2_medkit_gateway
