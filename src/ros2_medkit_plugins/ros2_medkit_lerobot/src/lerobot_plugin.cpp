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

#include "ros2_medkit_lerobot/lerobot_plugin.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/plugins/entity_change_scope.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_http_types.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_types.hpp"

namespace ros2_medkit_lerobot {

namespace {

// QoS depth: one description per monitor, kept for a gateway that joins later.
constexpr std::size_t kHistoryDepth = 64;

}  // namespace

LeRobotPlugin::~LeRobotPlugin() noexcept {
  // Destroying rclcpp resources after the context is gone can throw (Lyrical):
  // nothing may escape a destructor.
  try {
    shutdown();
  } catch (...) {
  }
}

std::string LeRobotPlugin::name() const {
  return "lerobot";
}

void LeRobotPlugin::configure(const nlohmann::json & config) {
  const auto topic = config.find("topic");
  if (topic != config.end()) {
    if (topic->is_string() && !topic->get<std::string>().empty()) {
      topic_ = topic->get<std::string>();
    } else {
      log_warn("topic " + topic->dump() + " is not a topic name, using " + topic_);
    }
  }
  // An integer outside [low, high] becomes the nearer bound; anything else keeps the default.
  auto read = [this, &config](const char * key, std::size_t value, std::int64_t low, std::int64_t high) {
    const auto it = config.find(key);
    if (it == config.end()) {
      return value;
    }
    if (!it->is_number_integer()) {
      log_warn(std::string(key) + " " + it->dump() + " is not an integer, using " + std::to_string(value));
      return value;
    }
    const bool huge = it->is_number_unsigned() && it->get<std::uint64_t>() > static_cast<std::uint64_t>(high);
    const std::int64_t given = huge ? high + 1 : it->get<std::int64_t>();
    const std::int64_t clamped = std::clamp(given, low, high);
    if (clamped != given) {
      log_warn(std::string(key) + " clamped from " + it->dump() + " to " + std::to_string(clamped));
    }
    return static_cast<std::size_t>(clamped);
  };
  Limits limits;
  limits.max_setups = read("max_setups", limits.max_setups, 1, 1024);
  limits.max_apps = read("max_apps", limits.max_apps, 1, 256);
  limits.max_topics = read("max_topics", limits.max_topics, 0, 1024);
  limits.max_bytes = read("max_bytes", limits.max_bytes, 1024, 1048576);
  registry_ = std::make_unique<SetupRegistry>(limits);
  const auto state_file = config.find("state_file");
  if (state_file != config.end()) {
    if (state_file->is_string()) {
      state_file_ = state_file->get<std::string>();
    } else {
      log_warn("state_file " + state_file->dump() + " is not a path, setups are kept in memory only");
    }
  }
  load_state();
}

void LeRobotPlugin::load_state() {
  if (state_file_.empty()) {
    return;
  }
  std::ifstream in(state_file_);
  if (!in) {
    return;  // first start
  }
  // Bounded like the descriptions it holds.
  const auto bound = registry_->limits().max_bytes * registry_->limits().max_setups + 1024;
  std::string text(bound + 1, '\0');
  in.read(&text[0], static_cast<std::streamsize>(text.size()));
  text.resize(static_cast<std::size_t>(in.gcount()));
  const auto saved = nlohmann::json::parse(text, nullptr, /*allow_exceptions=*/false);
  if (text.size() > bound || saved.is_discarded() || !saved.is_array()) {
    log_warn("ignored " + state_file_ + ": not a list of LeRobot setups (or above " + std::to_string(bound) +
             " bytes)");
    return;
  }
  std::size_t loaded = 0;
  for (const auto & item : saved) {
    if (item.is_string() && registry_->update(item.get<std::string>()).outcome != SetupRegistry::Outcome::kRejected) {
      ++loaded;
    }
  }
  log_info("read " + std::to_string(loaded) + " LeRobot setup(s) from " + state_file_);
}

bool LeRobotPlugin::save_state() {
  if (state_file_.empty()) {
    return true;
  }
  // Written whole to a temporary file, then renamed: a crash leaves the old file or the new one.
  std::lock_guard<std::mutex> lock(state_mutex_);
  const std::string temporary = state_file_ + ".tmp";
  {
    std::ofstream out(temporary, std::ios::trunc);
    out << nlohmann::json(registry_->descriptions()).dump();
    if (!out) {
      log_warn("could not write " + temporary + ": LeRobot setups not saved");
      return false;
    }
  }
  if (std::rename(temporary.c_str(), state_file_.c_str()) != 0) {
    log_warn("could not replace " + state_file_ + ": LeRobot setups not saved");
    return false;
  }
  return true;
}

void LeRobotPlugin::set_context(ros2_medkit_gateway::PluginContext & context) {
  context_ = &context;
  node_ = ros2_medkit_gateway::as_ros_plugin_context(context)->node();
  if (node_ == nullptr) {
    log_warn("no ROS 2 node on this gateway: LeRobot setups are not heard");
    return;
  }
  auto qos = rclcpp::QoS(kHistoryDepth).reliable().transient_local();
  subscription_ = node_->create_subscription<std_msgs::msg::String>(
      topic_, qos, [this](const std_msgs::msg::String::ConstSharedPtr & msg) {
        on_description(msg->data);
      });
  log_info("listening for LeRobot setups on " + topic_);
}

void LeRobotPlugin::shutdown() {
  if (shutdown_requested_.exchange(true)) {
    return;
  }
  // The callback captures this; one the executor already took returns early in on_description().
  // ~Subscription can throw on Lyrical when the context was torn down first.
  try {
    subscription_.reset();
  } catch (...) {
  }
}

void LeRobotPlugin::on_description(const std::string & text) {
  if (shutdown_requested_.load()) {
    return;
  }
  const auto result = registry_->update(text);
  if (result.outcome == SetupRegistry::Outcome::kAdded || result.outcome == SetupRegistry::Outcome::kChanged) {
    save_state();
  }
  std::string info;
  std::string warning;
  {
    std::lock_guard<std::mutex> lock(log_mutex_);
    switch (result.outcome) {
      case SetupRegistry::Outcome::kAdded:
      case SetupRegistry::Outcome::kChanged:
        last_rejection_.erase(result.component_id);
        info = std::string(result.outcome == SetupRegistry::Outcome::kAdded ? "added" : "updated") +
               " LeRobot component '" + result.component_id + "'";
        break;
      case SetupRegistry::Outcome::kUnchanged:
        break;
      case SetupRegistry::Outcome::kRejected: {
        auto & last = last_rejection_[result.component_id];
        if (last != result.error) {
          last = result.error;
          const std::string what =
              result.component_id.empty() ? "a LeRobot setup" : "LeRobot component '" + result.component_id + "'";
          warning = "ignored " + what + ": " + result.error;
        }
        if (last_rejection_.size() > registry_->limits().max_setups) {
          last_rejection_.clear();  // bounded: a flood of bad ids is logged again, not kept
        }
        break;
      }
    }
  }
  // Logged after the lock is released.
  if (!info.empty()) {
    log_info(info);
  }
  if (!warning.empty()) {
    log_warn(warning);
  }
}

std::set<std::string> LeRobotPlugin::running_nodes() const {
  std::set<std::string> running;
  if (node_ != nullptr && !shutdown_requested_.load()) {
    for (const auto & name : node_->get_node_names()) {
      running.insert(name);
    }
  }
  return running;
}

ros2_medkit_gateway::IntrospectionResult
LeRobotPlugin::introspect(const ros2_medkit_gateway::IntrospectionInput & /*input*/) {
  ros2_medkit_gateway::IntrospectionResult result;
  const auto running = running_nodes();
  result.new_entities = registry_->entities([&running](const std::string & node) {
    return running.count(node) != 0;
  });
  return result;
}

SetupRegistry::RemoveOutcome LeRobotPlugin::remove_setup(const std::string & component_id) {
  const auto running = running_nodes();
  const auto outcome = registry_->remove(component_id, [&running](const std::string & node) {
    return running.count(node) != 0;
  });
  if (outcome != SetupRegistry::RemoveOutcome::kRemoved) {
    return outcome;
  }
  const bool saved = save_state();
  {
    std::lock_guard<std::mutex> lock(log_mutex_);
    last_rejection_.erase(component_id);
  }
  if (saved) {
    log_info("removed LeRobot component '" + component_id + "'");
  } else {
    log_warn("removed LeRobot component '" + component_id + "' until the gateway restarts: " + state_file_ +
             " was not rewritten, so it is read back then");
  }
  if (context_ != nullptr) {
    // The component and its apps leave the tree now, not at the next refresh.
    context_->notify_entities_changed(ros2_medkit_gateway::EntityChangeScope::for_component(component_id));
  }
  return saved ? outcome : SetupRegistry::RemoveOutcome::kNotSaved;
}

std::vector<ros2_medkit_gateway::GatewayPlugin::PluginRoute> LeRobotPlugin::get_routes() {
  using ros2_medkit_gateway::PluginRequest;
  using ros2_medkit_gateway::PluginResponse;
  return {
      // Forgetting a component's stored setup is what the SOVD clear-data resource is for
      // (PUT /components/{id}/clear-data/cached-data). ros2_medkit does not serve it yet;
      // this route stands in for it until then.
      {"DELETE", R"(components/([^/]+)/x-medkit-lerobot)",
       [this](const PluginRequest & req, PluginResponse & res) {
         const auto id = req.path_param(1);
         switch (remove_setup(id)) {
           case SetupRegistry::RemoveOutcome::kRemoved:
             res.send_json({{"id", id}, {"removed", true}});
             return;
           case SetupRegistry::RemoveOutcome::kOnline:
             res.send_error(409, "x-medkit-lerobot-setup-in-use",
                            "LeRobot component '" + id + "' is described by a node that still runs: stop it first",
                            {{"id", id}});
             return;
           case SetupRegistry::RemoveOutcome::kNotSaved:
             res.send_error(500, ros2_medkit_gateway::ERR_INTERNAL_ERROR,
                            "LeRobot component '" + id +
                                "' is removed until the gateway restarts: the state file could not be rewritten",
                            {{"id", id}});
             return;
           case SetupRegistry::RemoveOutcome::kNotFound:
             res.send_error(404, ros2_medkit_gateway::ERR_RESOURCE_NOT_FOUND,
                            "'" + id + "' is not a LeRobot component this gateway knows", {{"id", id}});
             return;
         }
       }},
  };
}

}  // namespace ros2_medkit_lerobot
