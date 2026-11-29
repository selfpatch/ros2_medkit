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

#include "ros2_medkit_lerobot/setup_registry.hpp"

#include <cstdint>
#include <nlohmann/json.hpp>
#include <set>
#include <utility>

namespace ros2_medkit_lerobot {

namespace {

constexpr std::size_t kMaxIdLength = 256;
constexpr std::size_t kMaxNameLength = 256;  // node and topic names

bool valid_id(const std::string & id) {
  if (id.empty() || id.size() > kMaxIdLength) {
    return false;
  }
  for (char c : id) {
    const bool alnum = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9');
    if (!alnum && c != '_' && c != '-') {
      return false;
    }
  }
  return true;
}

bool valid_ros_name(const std::string & name) {
  return name.size() > 1 && name.size() <= kMaxNameLength && name.front() == '/';
}

/// Read an optional string member. False when it is there and not a string, or too long.
bool read_text(const nlohmann::json & object, const char * key, std::size_t max, std::string & out) {
  const auto it = object.find(key);
  if (it == object.end()) {
    return true;
  }
  if (!it->is_string()) {
    return false;
  }
  out = it->get<std::string>();
  return out.size() <= max;
}

bool same_apps(const std::vector<SetupApp> & a, const std::vector<SetupApp> & b) {
  if (a.size() != b.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id || a[i].name != b[i].name || a[i].description != b[i].description ||
        a[i].topics != b[i].topics) {
      return false;
    }
  }
  return true;
}

bool same_setup(const Setup & a, const Setup & b) {
  return a.component_id == b.component_id && a.component_name == b.component_name && a.description == b.description &&
         a.node == b.node && same_apps(a.apps, b.apps);
}

ParseResult reject(std::string error) {
  ParseResult result;
  result.error = std::move(error);
  return result;
}

}  // namespace

ParseResult parse_setup(const std::string & text, const Limits & limits) {
  if (text.size() > limits.max_bytes) {
    return reject("description of " + std::to_string(text.size()) + " bytes, at most " +
                  std::to_string(limits.max_bytes));
  }
  const auto root = nlohmann::json::parse(text, nullptr, /*allow_exceptions=*/false);
  if (root.is_discarded() || !root.is_object()) {
    return reject("not a JSON object");
  }
  const auto version = root.find("version");
  if (version == root.end() || !version->is_number_integer() || version->get<std::int64_t>() != 1) {
    return reject("version must be 1");
  }

  ParseResult result;
  Setup & setup = result.setup;
  if (!read_text(root, "node", kMaxNameLength, setup.node) || !valid_ros_name(setup.node)) {
    return reject("node must be the fully qualified name of the describing node");
  }
  const auto component = root.find("component");
  if (component == root.end() || !component->is_object()) {
    return reject("component must be an object");
  }
  if (!read_text(*component, "id", kMaxIdLength, setup.component_id) || !valid_id(setup.component_id)) {
    return reject("component.id must be 1 to 256 of A-Z a-z 0-9 _ -");
  }
  if (!read_text(*component, "name", limits.max_text, setup.component_name) ||
      !read_text(*component, "description", limits.max_text, setup.description)) {
    return reject("component name and description must be strings of at most " + std::to_string(limits.max_text) +
                  " bytes");
  }
  if (setup.component_name.empty()) {
    setup.component_name = setup.component_id;
  }

  const auto apps = root.find("apps");
  if (apps != root.end()) {
    if (!apps->is_array() || apps->size() > limits.max_apps) {
      return reject("apps must be an array of at most " + std::to_string(limits.max_apps));
    }
    std::set<std::string> ids{setup.component_id};
    for (const auto & item : *apps) {
      if (!item.is_object()) {
        return reject("each app must be an object");
      }
      SetupApp app;
      if (!read_text(item, "id", kMaxIdLength, app.id) || !valid_id(app.id)) {
        return reject("app id must be 1 to 256 of A-Z a-z 0-9 _ -");
      }
      if (!ids.insert(app.id).second) {
        return reject("id '" + app.id + "' is used twice");
      }
      if (!read_text(item, "name", limits.max_text, app.name) ||
          !read_text(item, "description", limits.max_text, app.description)) {
        return reject("app '" + app.id + "': name and description must be strings of at most " +
                      std::to_string(limits.max_text) + " bytes");
      }
      if (app.name.empty()) {
        app.name = app.id;
      }
      const auto topics = item.find("topics");
      if (topics != item.end()) {
        if (!topics->is_array() || topics->size() > limits.max_topics) {
          return reject("app '" + app.id + "': topics must be an array of at most " +
                        std::to_string(limits.max_topics));
        }
        for (const auto & topic : *topics) {
          if (!topic.is_string() || !valid_ros_name(topic.get<std::string>())) {
            return reject("app '" + app.id + "': each topic must be an absolute topic name");
          }
          app.topics.push_back(topic.get<std::string>());
        }
      }
      setup.apps.push_back(std::move(app));
    }
  }
  result.ok = true;
  return result;
}

SetupRegistry::SetupRegistry(Limits limits) : limits_(limits) {
}

SetupRegistry::UpdateResult SetupRegistry::update(const std::string & text) {
  UpdateResult result;
  auto parsed = parse_setup(text, limits_);
  if (!parsed.ok) {
    result.error = std::move(parsed.error);
    return result;
  }
  Setup & setup = parsed.setup;
  result.component_id = setup.component_id;

  std::lock_guard<std::mutex> lock(mutex_);
  // An id must name one entity: another setup's component or app keeps it.
  for (const auto & [id, other] : setups_) {
    if (id == setup.component_id) {
      continue;
    }
    std::set<std::string> taken{other.component_id};
    for (const auto & app : other.apps) {
      taken.insert(app.id);
    }
    for (const auto & app : setup.apps) {
      if (taken.count(app.id) != 0) {
        result.error = "app id '" + app.id + "' already belongs to component '" + other.component_id + "'";
        return result;
      }
    }
    if (taken.count(setup.component_id) != 0) {
      result.error =
          "component id '" + setup.component_id + "' is already an app of component '" + other.component_id + "'";
      return result;
    }
  }
  auto it = setups_.find(setup.component_id);
  if (it == setups_.end()) {
    if (setups_.size() >= limits_.max_setups) {
      result.error = "already " + std::to_string(setups_.size()) +
                     " setups (max_setups); DELETE /components/<id>/x-medkit-lerobot removes one no longer used";
      return result;
    }
    texts_[setup.component_id] = text;
    setups_.emplace(setup.component_id, std::move(setup));
    result.outcome = Outcome::kAdded;
    return result;
  }
  if (same_setup(it->second, setup)) {
    result.outcome = Outcome::kUnchanged;
    return result;
  }
  texts_[setup.component_id] = text;
  it->second = std::move(setup);
  result.outcome = Outcome::kChanged;
  return result;
}

ros2_medkit_gateway::NewEntities
SetupRegistry::entities(const std::function<bool(const std::string &)> & online) const {
  ros2_medkit_gateway::NewEntities out;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & [id, setup] : setups_) {
    ros2_medkit_gateway::Component component;
    component.id = setup.component_id;
    component.name = setup.component_name;
    component.description = setup.description;
    component.source = "plugin";
    // Fault scope grants an entity its bare id only when it is external: a
    // failed attempt reported with source_id = component id lands here.
    component.external = true;
    out.components.push_back(std::move(component));

    const bool running = online && online(setup.node);
    for (const auto & item : setup.apps) {
      ros2_medkit_gateway::App app;
      app.id = item.id;
      app.name = item.name;
      app.description = item.description;
      app.component_id = setup.component_id;
      app.external = true;
      app.is_online = running;
      app.source = "plugin";
      app.topics.publishes = item.topics;
      out.apps.push_back(std::move(app));
    }
  }
  return out;
}

SetupRegistry::RemoveOutcome SetupRegistry::remove(const std::string & component_id,
                                                   const std::function<bool(const std::string &)> & online) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = setups_.find(component_id);
  if (it == setups_.end()) {
    return RemoveOutcome::kNotFound;
  }
  if (online && online(it->second.node)) {
    return RemoveOutcome::kOnline;
  }
  setups_.erase(it);
  texts_.erase(component_id);
  return RemoveOutcome::kRemoved;
}

std::size_t SetupRegistry::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return setups_.size();
}

std::vector<std::string> SetupRegistry::descriptions() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<std::string> out;
  out.reserve(texts_.size());
  for (const auto & [id, text] : texts_) {
    out.push_back(text);
  }
  return out;
}

}  // namespace ros2_medkit_lerobot
