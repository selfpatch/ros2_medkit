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

#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"

#include <algorithm>

#include "ros2_medkit_gateway/core/http/handlers/capability_builder.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

using Cap = CapabilityBuilder::Capability;

/// The collections and relations each type has, before anything is removed.
/// The order is the order the entity lists them in.
std::vector<Cap> type_capabilities(SovdEntityType type) {
  if (type == SovdEntityType::AREA) {
    return {Cap::SUBAREAS,   Cap::CONTAINS,       Cap::COMPONENTS, Cap::DATA, Cap::DATA_CATEGORIES, Cap::DATA_GROUPS,
            Cap::OPERATIONS, Cap::CONFIGURATIONS, Cap::FAULTS,     Cap::LOGS, Cap::BULK_DATA,       Cap::TRIGGERS};
  }
  if (type == SovdEntityType::COMPONENT) {
    return {Cap::STATUS,        Cap::DATA,           Cap::DATA_CATEGORIES, Cap::DATA_GROUPS,
            Cap::OPERATIONS,    Cap::CONFIGURATIONS, Cap::FAULTS,          Cap::LOGS,
            Cap::SUBCOMPONENTS, Cap::HOSTS,          Cap::BULK_DATA,       Cap::CYCLIC_SUBSCRIPTIONS,
            Cap::TRIGGERS,      Cap::SCRIPTS,        Cap::LOCKS,           Cap::DEPENDS_ON};
  }
  if (type == SovdEntityType::APP) {
    return {Cap::STATUS,
            Cap::DATA,
            Cap::DATA_CATEGORIES,
            Cap::DATA_GROUPS,
            Cap::OPERATIONS,
            Cap::CONFIGURATIONS,
            Cap::FAULTS,
            Cap::FAULT_TRIGGERS,
            Cap::LOGS,
            Cap::BULK_DATA,
            Cap::CYCLIC_SUBSCRIPTIONS,
            Cap::TRIGGERS,
            Cap::IS_LOCATED_ON,
            Cap::BELONGS_TO,
            Cap::DEPENDS_ON,
            Cap::SCRIPTS,
            Cap::LOCKS};
  }
  if (type == SovdEntityType::FUNCTION) {
    return {
        Cap::HOSTS,  Cap::DATA, Cap::DATA_CATEGORIES, Cap::DATA_GROUPS,          Cap::OPERATIONS, Cap::CONFIGURATIONS,
        Cap::FAULTS, Cap::LOGS, Cap::BULK_DATA,       Cap::CYCLIC_SUBSCRIPTIONS, Cap::TRIGGERS};
  }
  return {};
}

const char * route_segment(SovdEntityType type) {
  if (type == SovdEntityType::AREA) {
    return "areas";
  }
  if (type == SovdEntityType::COMPONENT) {
    return "components";
  }
  if (type == SovdEntityType::APP) {
    return "apps";
  }
  if (type == SovdEntityType::FUNCTION) {
    return "functions";
  }
  return "";
}

/// The facts of one entity a capability depends on. nullopt: not in the cache.
struct EntityFacts {
  bool has_component{false};   // app: is-located-on, belongs-to
  bool has_depends_on{false};  // component, app: depends-on
};

std::optional<EntityFacts> entity_facts(SovdEntityType type, const std::string & id,
                                        const ThreadSafeEntityCache & cache) {
  EntityFacts facts;
  if (type == SovdEntityType::AREA) {
    return cache.get_area(id) ? std::optional<EntityFacts>(facts) : std::nullopt;
  }
  if (type == SovdEntityType::FUNCTION) {
    return cache.get_function(id) ? std::optional<EntityFacts>(facts) : std::nullopt;
  }
  if (type == SovdEntityType::COMPONENT) {
    auto comp = cache.get_component(id);
    if (!comp) {
      return std::nullopt;
    }
    facts.has_depends_on = !comp->depends_on.empty();
    return facts;
  }
  if (type == SovdEntityType::APP) {
    auto app = cache.get_app(id);
    if (!app) {
      return std::nullopt;
    }
    facts.has_component = !app->component_id.empty();
    facts.has_depends_on = !app->depends_on.empty();
    return facts;
  }
  return std::nullopt;
}

/// Is `cap` served for this entity on this gateway?
bool served(Cap cap, SovdEntityType type, const std::string & id, const EntityFacts & facts, HandlerContext & ctx) {
  // Switched off, or the feature behind it (triggers, locks, scripts,
  // fault-triggers) is not running: GatewayNode put both in one set.
  if (!ctx.resource_switches().on(CapabilityBuilder::capability_to_name(cap))) {
    return false;
  }
  if (cap == Cap::IS_LOCATED_ON || cap == Cap::BELONGS_TO) {
    return facts.has_component;
  }
  if (cap == Cap::DEPENDS_ON) {
    return facts.has_depends_on;
  }
  // A plugin-owned entity is served /data and /operations by its plugin only.
  auto * pmgr = ctx.services().plugin_manager();
  if (pmgr && pmgr->get_entity_owner(type, id)) {
    if (cap == Cap::DATA && !pmgr->get_data_provider_for_entity(type, id) && !pmgr->has_entity_data_route(type, id)) {
      return false;
    }
    if (cap == Cap::OPERATIONS && !pmgr->get_operation_provider_for_entity(type, id)) {
      return false;
    }
  }
  return true;
}

/// Plugin-added capabilities. A resource the gateway does not serve stays out:
/// the route behind it is the gateway's, and it answers 404.
void append_plugin_capabilities(std::vector<dto::EntityCapability> & capabilities, SovdEntityType type,
                                const std::string & id, HandlerContext & ctx) {
  auto * pmgr = ctx.services().plugin_manager();
  if (!pmgr) {
    return;
  }
  const std::string href_prefix = std::string("/api/v1/") + route_segment(type) + "/" + id + "/";
  const auto & switches = ctx.resource_switches();
  auto add = [&](const std::string & name) {
    if (has_capability(capabilities, name) || !switches.on(name)) {
      return;
    }
    capabilities.push_back(dto::EntityCapability{name, href_prefix + name});
  };
  if (pmgr->get_data_provider_for_entity(type, id)) {
    add("data");
  }
  if (pmgr->get_operation_provider_for_entity(type, id)) {
    add("operations");
  }
  if (pmgr->get_fault_provider_for_entity(type, id)) {
    add("faults");
  }
  auto * plugin_ctx = pmgr->get_context();
  if (!plugin_ctx) {
    return;
  }
  for (const auto & name : plugin_ctx->get_type_capabilities(type)) {
    add(name);
  }
  for (const auto & name : plugin_ctx->get_entity_capabilities(type, id)) {
    add(name);
  }
}

}  // namespace

bool has_capability(const std::vector<dto::EntityCapability> & capabilities, const std::string & name) {
  return std::any_of(capabilities.begin(), capabilities.end(), [&name](const dto::EntityCapability & cap) {
    return cap.name == name;
  });
}

std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx) {
  const auto facts = entity_facts(type, entity_id, ctx.services().entity_cache());
  if (!facts) {
    return {};
  }
  std::vector<Cap> caps;
  for (const auto cap : type_capabilities(type)) {
    if (served(cap, type, entity_id, *facts, ctx)) {
      caps.push_back(cap);
    }
  }
  auto result = CapabilityBuilder::build_capabilities(route_segment(type), entity_id, caps);
  append_plugin_capabilities(result, type, entity_id, ctx);
  return result;
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
