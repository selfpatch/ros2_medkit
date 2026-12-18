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
#include <string_view>
#include <utility>

#include "ros2_medkit_gateway/core/http/handlers/capability_builder.hpp"
#include "ros2_medkit_gateway/core/http/operation_item_id.hpp"
#include "ros2_medkit_gateway/core/models/aggregation_service.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/core_plugin_context.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

using Cap = CapabilityBuilder::Capability;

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
  bool forwarded_app{false};
  bool has_component{false};   // app: is-located-on, belongs-to
  bool has_depends_on{false};  // component, app: depends-on
  std::optional<bool> peer_serves_data;
  std::optional<bool> peer_serves_operations;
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
    // A component with subcomponents is served locally even when a peer
    // contributed to it. Only a routed leaf inherits the peer's decision.
    if (!comp->routed_to.empty()) {
      // Older peers omit the list. Keep their routes discoverable: local
      // declarations cannot establish which types the serving peer has.
      facts.peer_serves_data = comp->peer_serves_data.value_or(true);
      facts.peer_serves_operations = comp->peer_serves_operations.value_or(true);
    }
    return facts;
  }
  if (type == SovdEntityType::APP) {
    auto app = cache.get_app(id);
    if (!app) {
      return std::nullopt;
    }
    facts.has_component = !app->component_id.empty();
    facts.forwarded_app = !app->routed_to.empty();
    facts.has_depends_on = !app->depends_on.empty();
    return facts;
  }
  return std::nullopt;
}

// Empty collections can acquire resources at runtime. Suppress the link
// only when no declared item can be served under its published ID.
bool has_servable_items(Cap cap, SovdEntityType type, const std::string & id, const ThreadSafeEntityCache & cache,
                        const TypeSchemaProvider & schemas, ResourceDiscovery * discovery, RequestTypes * document) {
  RequestTypes local;
  auto & types = document ? *document : local;
  const auto supported = [&](const std::string & name, TypeUse use = TypeUse::Message) {
    return types.available(schemas, name, use);
  };
  // An unavailable local declaration says nothing about a routed
  // Component's own resources. Its direct inventory arrives by area list.
  const auto pending_component = [document](const auto & items) {
    // A complete but empty peer reply can change visibility without
    // changing any resource in the document cache's generation.
    if (document && !items.possible_component_peers.empty()) {
      document->skip_cache = true;
    }
    return std::any_of(items.possible_component_peers.begin(), items.possible_component_peers.end(),
                       [&](const auto & peer) {
                         return !items.peer_changes.confirmed_peers.count(peer);
                       });
  };
  if (cap == Cap::DATA) {
    const auto data = cache.get_entity_data(type, id);
    if (data.hidden_by_owner()) {
      return false;
    }
    // A peer asks for this information in the existing detail read.
    // Only the owner of the ROS graph can report all of its type support.
    if (discovery && discovery->collection == "data" && data.peer_sources.empty() &&
        data.area_component_peers.empty()) {
      auto & topics = discovery->items.topics.emplace();
      const auto requested = http::parse_member_qualified_id(discovery->requested_id, data.is_aggregated);
      const auto topic_id = [](const std::string & name) {
        return !name.empty() && name.front() == '/' ? name.substr(1) : name;
      };
      const auto wanted = topic_id(requested.item_id);
      if (!wanted.empty()) {
        discovery->unavailable = false;
      }
      bool any = data.empty() || pending_component(data) || !data.peer_changes.additional_topics.empty() ||
                 !data.peer_changes.bare_topics.empty();
      for (const auto & topic : data.topics) {
        const bool queried = !wanted.empty() && wanted == topic_id(topic.name);
        if (!wanted.empty() && !queried && any) {
          continue;
        }
        const auto name = cache.get_topic_type(topic.name);
        if (!supported(name)) {
          if (queried) {
            discovery->unavailable = true;
          }
          continue;
        }
        any = true;
        if (wanted.empty() || queried) {
          const auto direction = requested.has_member ? member_topic_direction(data, requested.member_id, topic.name)
                                                      : data.bare_direction(topic);
          if (requested.has_member && direction.empty()) {
            continue;
          }
          auto & item = topics.emplace_back();
          item.topic = topic.name;
          item.direction = direction;
        }
      }
      return any;
    }
    return data.empty() || pending_component(data) || !data.peer_changes.additional_topics.empty() ||
           !data.peer_changes.bare_topics.empty() ||
           std::any_of(data.topics.begin(), data.topics.end(), [&](const TopicData & topic) {
             const auto owners = topic_owners(data, topic.name);
             return !owners.peers.empty() || (owners.local && supported(cache.get_topic_type(topic.name)));
           });
  }

  // Only an actual ROS enumeration can assert an empty list. Plugin
  // providers and forwarded entities must leave the field absent.
  const auto ops = AggregationService(&cache).get_operations(type, id);
  const bool describe = discovery && discovery->collection == "operations";
  if (describe && ops.area_component_peers.empty()) {
    discovery->items.operations.emplace();
    if (!discovery->requested_id.empty()) {
      // An unknown ID retains the generic route even with no visible siblings.
      discovery->unavailable = false;
    }
  }
  const bool live = !ops.peer_changes.additional_operations.empty();
  if (live && document) {
    // The local package can disappear between a peer list and discovery.
    // A group with a new peer operation still has a working collection.
    document->skip_cache = true;
  }
  if (ops.empty()) {
    return !ops.hidden_by_owner();
  }
  // The owner assigns IDs before filtering. The peer cannot infer them from
  // a previous discovery snapshot when a same-name sibling appears or leaves.
  const auto items = http::operation_item_ids(ops);
  const auto requested = http::parse_member_qualified_id(describe ? discovery->requested_id : "", ops.is_aggregated);
  const bool describe_all = describe && requested.item_id.empty();
  std::size_t matches = 0;
  bool any = live || pending_component(ops);
  std::size_t index = 0;
  const auto record = [&](const auto & op, OperationKind kind) {
    const auto copies = std::max<std::size_t>(1, ops.owners_of(kind, op.full_path).size());
    for (std::size_t i = 0; i < copies; ++i, ++index) {
      const auto & item_id = items.ids[index];
      const auto & owner = items.owners[index];
      const bool queried = !requested.item_id.empty() &&
                           http::operation_item_id_names(op.name, op.full_path, requested.item_id) &&
                           (!requested.has_member || owner.id == requested.member_id);
      if (any && !queried && !describe_all) {
        continue;
      }
      const auto owned = ops.for_owner(kind, op, owner);
      const bool available = !items.ambiguous(item_id) && !ops.peer_changes.excludes(owner, op.full_path) &&
                             (member_is_peer_contributed(cache, owner) || supported(owned.type, TypeUse::Operation));
      if (queried && discovery) {
        ++matches;
        if (!available || matches > 1 ||
            (ops.peer_requires_path(owner, op.full_path) && requested.item_id != http::path_item_id(op.full_path))) {
          discovery->unavailable = true;
        }
      }
      if (available) {
        any = true;
        if (describe && (describe_all || queried)) {
          discovery->items.operations->push_back({item_id, op.name, owned.type, kind == OperationKind::ACTION});
        }
      }
    }
  };
  for (const auto & svc : ops.services) {
    record(svc, OperationKind::SERVICE);
  }
  for (const auto & action : ops.actions) {
    record(action, OperationKind::ACTION);
  }
  if (describe && discovery->unavailable.value_or(false)) {
    discovery->items.operations->clear();
  }
  return any;
}

/// Is `cap` served for this entity on this gateway?
bool served(Cap cap, SovdEntityType type, const std::string & id, const EntityFacts & facts, HandlerContext & ctx,
            const ThreadSafeEntityCache & cache, RequestTypes * document, bool specific_item,
            ResourceDiscovery * discovery) {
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
  // Forwarding takes precedence over plugin ownership, including when a
  // plugin discovered a component that was later merged with a peer.
  if (cap == Cap::DATA && facts.peer_serves_data.has_value()) {
    return *facts.peer_serves_data;
  }
  if (cap == Cap::OPERATIONS && facts.peer_serves_operations.has_value()) {
    return *facts.peer_serves_operations;
  }
  // A local plugin-owned entity is served by its plugin only.
  auto * pmgr = ctx.services().plugin_manager();
  if (pmgr && pmgr->get_entity_owner(type, id)) {
    if (cap == Cap::DATA && !pmgr->get_data_provider_for_entity(type, id) && !pmgr->has_entity_data_route(type, id)) {
      return false;
    }
    if (cap == Cap::OPERATIONS && !pmgr->get_operation_provider_for_entity(type, id)) {
      return false;
    }
  } else if (!specific_item && (cap == Cap::DATA || cap == Cap::OPERATIONS)) {
    // An individual document checks its own interface during enrichment.
    // Probing the entire collection first would also load unrelated types.
    const auto * schemas = ctx.services().type_schemas();
    // A parent served by this gateway can originate entirely on a peer.
    // The per-member checks below keep that peer authoritative for its types.
    if (schemas && !facts.forwarded_app && !has_servable_items(cap, type, id, cache, *schemas, discovery, document)) {
      return false;
    }
  }
  return true;
}

/// Plugin-added capabilities. A resource the gateway does not serve stays out:
/// the route behind it is the gateway's, and it answers 404.
void append_plugin_capabilities(std::vector<dto::EntityCapability> & capabilities, SovdEntityType type,
                                const std::string & id, HandlerContext & ctx, const ThreadSafeEntityCache & cache,
                                const EntityFacts & facts) {
  auto * pmgr = ctx.services().plugin_manager();
  if (!pmgr) {
    return;
  }
  const std::string href_prefix = std::string("/api/v1/") + route_segment(type) + "/" + id + "/";
  const auto & switches = ctx.resource_switches();
  auto add = [&](const std::string & name) {
    if ((name == "data" && facts.peer_serves_data.has_value()) ||
        (name == "operations" && facts.peer_serves_operations.has_value()) || has_capability(capabilities, name) ||
        !switches.on(name)) {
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
  const auto * core_ctx = dynamic_cast<const CorePluginContext *>(plugin_ctx);
  const auto entity_capabilities =
      core_ctx ? core_ctx->get_entity_capabilities(type, id, cache) : plugin_ctx->get_entity_capabilities(type, id);
  for (const auto & name : entity_capabilities) {
    add(name);
  }
}

}  // namespace

std::string member_topic_direction(const AggregatedData & data, const std::string & member, const std::string & topic) {
  if (const auto app = data.peer_changes.additional_topics.find(member);
      app != data.peer_changes.additional_topics.end()) {
    if (const auto direction = app->second.find(topic); direction != app->second.end()) {
      return direction->second;
    }
  }
  if (const auto live = data.peer_changes.bare_topics.find(topic); live != data.peer_changes.bare_topics.end()) {
    // A single role applies to all contributors. A merged "both" cannot
    // make an individual publisher writable, even if discovery saw it alone.
    const auto & current = live->second;
    if (!current.members.empty() &&
        std::find(current.members.begin(), current.members.end(), member) == current.members.end()) {
      return {};
    }
    if (current.direction != "both" || (!current.combined && current.members.size() == 1)) {
      return current.direction;
    }
  }
  if (const auto app = data.member_directions.find(member); app != data.member_directions.end()) {
    if (const auto role = app->second.find(topic); role != app->second.end()) {
      return role->second;
    }
  }
  return {};
}

std::string remaining_topic_direction(const AggregatedData & data, const std::vector<std::string> & members,
                                      const std::string & topic) {
  std::string direction;
  for (const auto & member : members) {
    const auto role = member_topic_direction(data, member, topic);
    if (direction.empty()) {
      direction = role;
    } else if (!role.empty() && role != direction) {
      return "both";
    }
  }
  return direction;
}

TopicOwners topic_owners(const AggregatedData & data, const std::string & topic) {
  TopicOwners result;
  result.local = data.local_directions.count(topic);
  std::pair<std::string_view, std::string_view> graph;
  // A shared next hop can forward Apps from different graphs. Compare
  // both parts of the route, including copies reported since discovery.
  const auto add = [&](const std::string & id) {
    std::pair<std::string_view, std::string_view> route;
    if (const auto app = data.peer_sources.find(id); app != data.peer_sources.end()) {
      route.first = app->second;
      if (route.first.substr(0, 5) == "peer:") {
        route.first.remove_prefix(5);
      }
      if (const auto forwarded = data.forwarded_sources.find(id); forwarded != data.forwarded_sources.end()) {
        route.second = forwarded->second;
      }
    } else if (const auto component = data.area_component_peers.find(id);
               component != data.area_component_peers.end()) {
      route.first = component->second;
    } else {
      return false;
    }
    if (!graph.first.empty() && graph != route) {
      result.multiple_peers = true;
    }
    graph = route;
    return true;
  };

  const auto & changes = data.peer_changes;
  const auto live = changes.bare_topics.find(topic);
  const auto declared = data.owners_by_topic.find(topic);
  if (live != changes.bare_topics.end() && !live->second.members.empty()) {
    result.peers = live->second.members;
    for (const auto & id : result.peers) {
      add(id);
    }
  } else if (declared != data.owners_by_topic.end()) {
    for (const auto & id : declared->second) {
      // A withdrawal cannot make the address unambiguous until refresh.
      if (!add(id)) {
        result.local = true;
      } else if (!changes.excludes({SovdEntityType::APP, id}, topic)) {
        result.peers.push_back(id);
      }
    }
  }
  for (const auto & [member, topics] : changes.additional_topics) {
    if (!topics.count(topic) || std::find(result.peers.begin(), result.peers.end(), member) != result.peers.end() ||
        changes.excludes({SovdEntityType::APP, member}, topic)) {
      continue;
    }
    if (add(member)) {
      result.peers.push_back(member);
    }
  }
  if (graph.first.empty() && result.peers.empty()) {
    result.local = true;
  }
  return result;
}

bool has_capability(const std::vector<dto::EntityCapability> & capabilities, const std::string & name) {
  return std::any_of(capabilities.begin(), capabilities.end(), [&name](const dto::EntityCapability & cap) {
    return cap.name == name;
  });
}

std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx, ResourceDiscovery * discovery) {
  return served_capabilities(type, entity_id, ctx, ctx.services().entity_cache(), nullptr, {}, false, nullptr,
                             discovery);
}

std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx, const ThreadSafeEntityCache & cache,
                                                       RequestTypes * document, const std::string & collection,
                                                       bool specific_item, const std::vector<std::string> * live_peer,
                                                       ResourceDiscovery * discovery) {
  auto facts = entity_facts(type, entity_id, cache);
  if (!facts) {
    return {};
  }
  if (live_peer && type == SovdEntityType::COMPONENT) {
    facts->peer_serves_data = std::find(live_peer->begin(), live_peer->end(), "data") != live_peer->end();
    facts->peer_serves_operations = std::find(live_peer->begin(), live_peer->end(), "operations") != live_peer->end();
  }
  std::vector<Cap> caps;
  for (const auto cap : CapabilityBuilder::type_capabilities(type)) {
    if (!collection.empty() && CapabilityBuilder::capability_to_name(cap) != collection) {
      continue;
    }
    if (served(cap, type, entity_id, *facts, ctx, cache, document, specific_item, discovery)) {
      caps.push_back(cap);
    }
  }
  auto result = CapabilityBuilder::build_capabilities(route_segment(type), entity_id, caps);
  append_plugin_capabilities(result, type, entity_id, ctx, cache, *facts);
  return result;
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
