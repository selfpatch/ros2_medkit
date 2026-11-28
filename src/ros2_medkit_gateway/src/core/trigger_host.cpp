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

#include "ros2_medkit_gateway/core/trigger_host.hpp"

#include <algorithm>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/data/polling_data_item_source.hpp"
#include "ros2_medkit_gateway/core/sqlite_trigger_store.hpp"

namespace ros2_medkit_gateway {

namespace {
constexpr int kDefaultMaxTriggers = 1000;
constexpr int64_t kMinPollIntervalMs = 100;
constexpr int64_t kMaxPollIntervalMs = 60000;

std::vector<std::string> apps_under(const ThreadSafeEntityCache & cache, const std::string & entity_id,
                                    const std::string & entity_type) {
  if (entity_type == "components") {
    return cache.get_apps_for_component(entity_id);
  }
  if (entity_type == "areas") {
    std::vector<std::string> all_apps;
    for (const auto & component_id : cache.get_components_for_area(entity_id)) {
      auto apps = cache.get_apps_for_component(component_id);
      all_apps.insert(all_apps.end(), apps.begin(), apps.end());
    }
    return all_apps;
  }
  if (entity_type == "functions") {
    return cache.get_apps_for_function(entity_id);
  }
  return {};
}

/// The trigger collection name of `type`, as apps_under() takes it. Empty for SERVER and UNKNOWN.
std::string trigger_collection_of(SovdEntityType type) {
  switch (type) {
    case SovdEntityType::APP:
      return "apps";
    case SovdEntityType::COMPONENT:
      return "components";
    case SovdEntityType::AREA:
      return "areas";
    case SovdEntityType::FUNCTION:
      return "functions";
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return "";
  }
}

/// The data of the entity of `entity_type` ("apps", "components", "areas",
/// "functions") and `entity_id`. Ids are unique per type only, so the lookup is
/// by both: by id alone, a trigger on a Function read the topics of the Area
/// that shares its id.
AggregatedData data_of(const ThreadSafeEntityCache & cache, const std::string & entity_id,
                       const std::string & entity_type) {
  if (entity_type == "apps") {
    return cache.get_app_data(entity_id);
  }
  if (entity_type == "components") {
    return cache.get_component_data(entity_id);
  }
  if (entity_type == "areas") {
    return cache.get_area_data(entity_id);
  }
  if (entity_type == "functions") {
    return cache.get_function_data(entity_id);
  }
  return {};
}

/// True when the entity of `entity_type` and `entity_id` is in the cache.
bool entity_exists(const ThreadSafeEntityCache & cache, const std::string & entity_id,
                   const std::string & entity_type) {
  if (entity_type == "apps") {
    return cache.has_app(entity_id);
  }
  if (entity_type == "components") {
    return cache.has_component(entity_id);
  }
  if (entity_type == "areas") {
    return cache.has_area(entity_id);
  }
  if (entity_type == "functions") {
    return cache.has_function(entity_id);
  }
  return false;
}
}  // namespace

void register_builtin_conditions(ConditionRegistry & conditions) {
  conditions.register_condition("OnChange", std::make_shared<OnChangeEvaluator>());
  conditions.register_condition("OnChangeTo", std::make_shared<OnChangeToEvaluator>());
  conditions.register_condition("EnterRange", std::make_shared<EnterRangeEvaluator>());
  conditions.register_condition("LeaveRange", std::make_shared<LeaveRangeEvaluator>());
}

std::string resolve_trigger_entity(const ThreadSafeEntityCache & cache, const std::string & node_fqn) {
  auto entity_id = cache.resolve_node_to_app(node_fqn);
  if (entity_id.empty() && !node_fqn.empty() && node_fqn[0] == '/') {
    entity_id = cache.resolve_node_to_app(node_fqn.substr(1));
  }
  return entity_id;
}

std::vector<SovdEntityType> trigger_fault_entity_types(const ThreadSafeEntityCache & cache,
                                                       const std::string & entity_id) {
  auto types = cache.entity_types_of(entity_id);
  if (std::find(types.begin(), types.end(), SovdEntityType::APP) == types.end()) {
    return types;
  }
  const auto app_is_under = [&](SovdEntityType type) {
    const auto apps = apps_under(cache, entity_id, trigger_collection_of(type));
    return std::find(apps.begin(), apps.end(), entity_id) != apps.end();
  };
  types.erase(std::remove_if(types.begin(), types.end(), app_is_under), types.end());
  return types;
}

std::string resolve_trigger_topic(const ThreadSafeEntityCache & cache, const std::string & entity_id,
                                  const std::string & entity_type, const std::string & resource_path) {
  // "//x" is the separator slash followed by the item "/x", whose topic path is "/x".
  const std::string path = resource_path.rfind("//", 0) == 0 ? resource_path.substr(1) : resource_path;
  for (const auto & topic : data_of(cache, entity_id, entity_type).topics) {
    if (topic.name == path || (topic.name.size() > path.size() &&
                               topic.name.compare(topic.name.size() - path.size(), path.size(), path) == 0)) {
      return topic.name;
    }
  }
  return "";
}

TriggerHost make_trigger_host(const TriggerHostConfig & config, ResourceChangeNotifier & notifier,
                              ConditionRegistry & conditions, const TriggerHostWiring & wiring) {
  TriggerHost host;
  if (!config.enabled) {
    return host;
  }
  if (wiring.cache == nullptr) {
    throw std::invalid_argument("make_trigger_host needs an entity cache");
  }
  const ThreadSafeEntityCache * cache = wiring.cache;
  const auto warn = [notice = wiring.warn](const std::string & message) {
    if (notice) {
      notice(message);
    }
  };

  host.store = std::make_unique<SqliteTriggerStore>(config.storage_path.empty() ? ":memory:" : config.storage_path);

  // The limit is compared with a size_t in TriggerManager, so a negative would become a huge bound and the
  // documented 503 at the limit would never come. Checked as int64 before it is narrowed.
  TriggerConfig trigger_config;
  if (config.max_triggers < 1 || config.max_triggers > std::numeric_limits<int>::max()) {
    warn("triggers.max_triggers " + std::to_string(config.max_triggers) + " out of range. Using default " +
         std::to_string(kDefaultMaxTriggers) + ".");
    trigger_config.max_triggers = kDefaultMaxTriggers;
  } else {
    trigger_config.max_triggers = static_cast<int>(config.max_triggers);
  }
  trigger_config.on_restart_behavior = config.on_restart_behavior;
  host.max_triggers = trigger_config.max_triggers;

  host.data_poll_interval_ms = std::clamp(config.data_poll_interval_ms, kMinPollIntervalMs, kMaxPollIntervalMs);
  if (host.data_poll_interval_ms != config.data_poll_interval_ms) {
    warn("triggers.data_poll_interval_ms " + std::to_string(config.data_poll_interval_ms) + " clamped to " +
         std::to_string(host.data_poll_interval_ms));
  }
  if (wiring.polled_plugins != nullptr) {
    host.data_source =
        make_plugin_data_item_source(wiring.polled_plugins, std::chrono::milliseconds(host.data_poll_interval_ms));
  }

  host.manager = std::make_unique<TriggerManager>(notifier, conditions, *host.store, trigger_config,
                                                  wiring.topic_transport, host.data_source);
  host.manager->set_entity_children_fn([cache](const std::string & entity_id, const std::string & entity_type) {
    return apps_under(*cache, entity_id, entity_type);
  });
  // By type and id: a Function whose namesake Area is still discovered has
  // gone all the same, and its trigger is orphaned.
  host.manager->set_entity_exists_fn([cache](const std::string & entity_id, const std::string & entity_type) {
    return entity_exists(*cache, entity_id, entity_type);
  });
  host.manager->set_resolve_topic_fn(
      [cache](const std::string & entity_id, const std::string & entity_type, const std::string & resource_path) {
        return resolve_trigger_topic(*cache, entity_id, entity_type, resource_path);
      });
  host.manager->set_warn_log_fn(warn);
  host.manager->set_unresolved_timeout(wiring.unresolved_timeout);
  if (wiring.log_manager != nullptr) {
    host.manager->set_log_manager(wiring.log_manager);
  }
  host.restored = host.manager->load_persistent_triggers();

  if (wiring.fault_events != nullptr) {
    host.fault_feed = std::make_unique<TriggerFaultFeed>(
        *wiring.fault_events, notifier,
        [cache](const std::string & node_fqn) {
          return resolve_trigger_entity(*cache, node_fqn);
        },
        [cache](const std::string & entity_id) {
          return trigger_fault_entity_types(*cache, entity_id);
        });
  }
  return host;
}

}  // namespace ros2_medkit_gateway
