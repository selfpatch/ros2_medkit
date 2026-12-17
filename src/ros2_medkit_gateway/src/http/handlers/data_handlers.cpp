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

#include "ros2_medkit_gateway/core/http/handlers/data_handlers.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>
#include <tl/expected.hpp>

#include "ros2_medkit_gateway/core/data/data_item_reader.hpp"
#include "ros2_medkit_gateway/core/data/topic_data_provider.hpp"
#include "ros2_medkit_gateway/core/exceptions.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/fan_out_helpers.hpp"
#include "ros2_medkit_gateway/core/http/http_utils.hpp"
#include "ros2_medkit_gateway/core/http/member_qualified_id.hpp"
#include "ros2_medkit_gateway/core/http/type_support_error.hpp"
#include "ros2_medkit_gateway/core/managers/data_access_manager.hpp"
#include "ros2_medkit_gateway/core/managers/operation_manager.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/data_provider.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"
#include "ros2_medkit_gateway/dto/json_reader.hpp"
#include "ros2_medkit_gateway/dto/json_writer.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"
#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

using json = nlohmann::json;

// =============================================================================
// Helper free functions
// =============================================================================

/// Read the first positional capture group (entity_id) with the same "missing
/// capture is treated as 400 invalid-request" semantics as the other migrated
/// handlers (matches the legacy `req.matches.size() < N` guard).
tl::expected<std::string, ErrorInfo> read_entity_id(const http::TypedRequest & req) {
  auto raw = req.path_param("1");
  if (raw) {
    return *raw;
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid request"));
}

/// Read the second positional capture group (topic_id; cpp-httplib already
/// percent-decodes the value).
tl::expected<std::string, ErrorInfo> read_topic_id(const http::TypedRequest & req) {
  auto raw = req.path_param("2");
  if (raw) {
    return *raw;
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid request"));
}

/// What one addressed data item resolves to: the ROS topic to act on, the id to
/// echo back to the caller, the member the id named, whether this gateway's own
/// walk records that member as a provider of the topic, and the member the tree
/// dispatches the request through when the id named none.
struct AddressedDataItem {
  std::string full_topic_path;
  std::string item_id;
  std::string member_id;  ///< Empty when the id carried no member half.
  /// The type of the member the id named. A member half names an entity the
  /// aggregation lists among its contributors; an App wins over a Component
  /// sharing its id, because a topic is an App's.
  SovdEntityType member_type{SovdEntityType::APP};
  bool provided_by_named_member{false};  ///< Meaningful only when member_id is set.
  bool unowned{false};                   ///< The group did not declare this bare topic.
  std::string area_peer;
  std::optional<std::string> expected_peer;  ///< Owner at resolution, before any concurrent discovery refresh.
  std::string owner_member_id;               ///< The member a bare id is dispatched through; empty means serve here.
};

/// Resolve the graph a bare topic path is dispatched to.
///
/// A topic with a single provider keeps its bare id in the collection -
/// qualification follows ambiguity, not aggregation - so the bare form is the id
/// a client is handed back, and it has to reach the gateway that has the topic.
/// That is what the owners record makes possible, exactly as
/// `AggregatedOperations::owners_of` makes a bare operation id routable.
///
/// What is settled here is WHERE, and the owner COUNT does not settle it: a
/// topic is one topic on one ROS graph, and its owners are the members that
/// touch it, not several copies of it. Two members of one gateway publishing and
/// subscribing to a topic name one place between them, and either of them
/// addresses it there. So the declarations decide:
///
///   * an owner this gateway runs - the topic is on this graph, serve it here;
///   * every owner on one peer's graph - the topic is on that peer, and any of its
///     members reaches it;
///   * only remote owners, spread across graphs - require a member id.
///
/// A leaf has no members at all: it is its own sole contributor, and there is
/// nothing to hand the request to.
tl::expected<AddressedDataItem, ErrorInfo> address_bare_topic(const AggregatedData & aggregated,
                                                              AddressedDataItem addressed) {
  const auto & full_topic_path = addressed.full_topic_path;
  const auto live = aggregated.peer_changes.bare_topics.find(full_topic_path);
  if (live != aggregated.peer_changes.bare_topics.end() && !live->second.area_peer.empty()) {
    addressed.area_peer = live->second.area_peer;
    return addressed;
  }
  if (!aggregated.is_aggregated && aggregated.aggregation_level == "app") {
    return addressed;
  }
  const auto owners = topic_owners(aggregated, full_topic_path);
  if (owners.local) {
    // This group can outlive its last peer App. Only a positive local
    // declaration permits a read or a write on this graph.
    addressed.unowned = !aggregated.local_directions.count(full_topic_path);
    return addressed;
  }
  if (owners.multiple_peers) {
    return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Ambiguous topic path: use a member-qualified id",
                                          json{{"topic_name", full_topic_path}, {"member_ids", owners.peers}}));
  }
  // Only an App on this route can serve the read. A complete reply can
  // remove the first App before discovery refreshes.
  for (const auto & member : owners.peers) {
    if (const auto app = aggregated.peer_sources.find(member); app != aggregated.peer_sources.end()) {
      addressed.owner_member_id = member;
      addressed.expected_peer = app->second.substr(5);
      return addressed;
    }
  }
  if (!owners.peers.empty()) {
    const auto & member = owners.peers.front();
    const auto component = aggregated.area_component_peers.find(member);
    if (component != aggregated.area_component_peers.end()) {
      addressed.member_type = SovdEntityType::COMPONENT;
      addressed.member_id = member;
      addressed.area_peer = component->second;
      return addressed;
    }
  }
  // When the whole graph has stopped listing the topic, an explicit
  // request must still reach its owner for the actual error response.
  const auto declared = aggregated.owners_by_topic.find(full_topic_path);
  if (owners.peers.empty() && declared != aggregated.owners_by_topic.end() && !declared->second.empty()) {
    for (const auto & member : declared->second) {
      if (const auto app = aggregated.peer_sources.find(member); app != aggregated.peer_sources.end()) {
        addressed.owner_member_id = member;
        addressed.expected_peer = app->second.substr(5);
        return addressed;
      }
    }
  }
  return tl::make_unexpected(
      make_error(404, ERR_RESOURCE_NOT_FOUND, "Topic owner changed", json{{"topic_name", full_topic_path}}));
}

/// Resolve the id in the route against the entity, for reads and writes alike.
///
/// A qualified id is answered exactly, because the member set is known here: an
/// id naming a member the entity does not have is a miss. Without that check the
/// gateway samples the local graph, finds nothing, and returns 200 with an empty
/// body and status `metadata_only` - a typo reported as success.
///
/// Whether the named member provides the item is REPORTED, not decided: this
/// gateway's walk holds a member another gateway runs only as that gateway last
/// reported it, so a member whose report has not arrived yet would have every
/// one of its items read as a miss. The caller settles ownership first - a
/// member another gateway runs is answered by that gateway - and only reads the
/// flag for a member it serves itself.
///
/// A ROS topic name cannot contain a colon, so one in the id can only be the
/// member separator. A bare id addresses a topic path, which names one topic on
/// its own; it still has an owner, and `resolve_owner` says whether finding it
/// can change where the request is served. Walking the entity is not free, so a
/// gateway with no peers - where every member is served here anyway - skips it.
tl::expected<AddressedDataItem, ErrorInfo> address_data_item(const ThreadSafeEntityCache & cache,
                                                             SovdEntityType entity_type, const std::string & entity_id,
                                                             const std::string & topic_name, bool resolve_owner) {
  AddressedDataItem addressed;
  addressed.full_topic_path = to_full_topic_path(topic_name);
  addressed.item_id = addressed.full_topic_path;

  if (topic_name.find(':') == std::string::npos) {
    if (resolve_owner) {
      return address_bare_topic(cache.get_entity_data(entity_type, entity_id), std::move(addressed));
    }
    return addressed;
  }

  auto aggregated = cache.get_entity_data(entity_type, entity_id);
  auto parsed = http::parse_member_qualified_id(topic_name, aggregated.is_aggregated);
  if (!parsed.has_member) {
    if (resolve_owner) {
      return address_bare_topic(aggregated, std::move(addressed));
    }
    return addressed;
  }

  std::optional<SovdEntityType> named_type;
  for (size_t i = 0; i < aggregated.source_ids.size() && i < aggregated.source_types.size(); ++i) {
    if (aggregated.source_ids[i] == parsed.member_id &&
        (!named_type || aggregated.source_types[i] == SovdEntityType::APP)) {
      named_type = aggregated.source_types[i];
    }
  }
  if (!named_type) {
    return tl::make_unexpected(
        make_error(404, ERR_RESOURCE_NOT_FOUND, "Member not found in entity",
                   json{{"entity_id", entity_id}, {"id", topic_name}, {"member_id", parsed.member_id}}));
  }

  // An id whose member half is followed by nothing names no item. Carried
  // further it would address the member's data COLLECTION - the route that
  // answers a request with one trailing slash fewer - and hand back a list to a
  // caller that asked for a single value.
  if (parsed.item_id.empty()) {
    return tl::make_unexpected(make_error(
        404, ERR_RESOURCE_NOT_FOUND, "Data item not provided by member",
        json{{"entity_id", entity_id}, {"id", topic_name}, {"member_id", parsed.member_id}, {"topic_name", ""}}));
  }

  addressed.member_id = parsed.member_id;
  addressed.member_type = *named_type;
  if (*named_type == SovdEntityType::APP) {
    const auto peer = aggregated.peer_sources.find(parsed.member_id);
    addressed.expected_peer = peer == aggregated.peer_sources.end() ? std::string{} : peer->second.substr(5);
  }
  addressed.full_topic_path = to_full_topic_path(parsed.item_id);
  auto owners = aggregated.owners_by_topic.find(addressed.full_topic_path);
  addressed.provided_by_named_member =
      owners != aggregated.owners_by_topic.end() &&
      std::find(owners->second.begin(), owners->second.end(), parsed.member_id) != owners->second.end();
  if (*named_type == SovdEntityType::COMPONENT && entity_type == SovdEntityType::AREA) {
    const auto direct = aggregated.area_component_topics.find(addressed.full_topic_path);
    addressed.provided_by_named_member =
        direct != aggregated.area_component_topics.end() &&
        std::find(direct->second.begin(), direct->second.end(), parsed.member_id) != direct->second.end();
    const auto peer = aggregated.area_component_peers.find(parsed.member_id);
    if (peer != aggregated.area_component_peers.end()) {
      addressed.expected_peer = peer->second;
    }
    const auto live = aggregated.peer_changes.additional_topics.find(parsed.member_id);
    if (peer != aggregated.area_component_peers.end() && live != aggregated.peer_changes.additional_topics.end() &&
        live->second.count(addressed.full_topic_path)) {
      addressed.area_peer = peer->second;
    }
  }

  addressed.item_id = http::make_member_qualified_id(parsed.member_id, addressed.full_topic_path);
  return addressed;
}

/// The member's own data route for the topic an id addressed. A qualified id
/// with an empty item half is refused before this point, so `full_topic_path`
/// always opens with the slash `to_full_topic_path` guarantees and the
/// concatenation carries exactly one separator.
std::string member_data_resource_path(const std::string & full_topic_path) {
  return "data" + full_topic_path;
}

/// Settle where an addressed data item is served, and hand the request over when
/// that is another gateway. Reads and writes share it because they address the
/// item identically and the owner of the topic is the same either way.
///
/// Returns the answer the handler must return - including the sentinel that says
/// the owning peer has already committed the wire - or nullopt when this gateway
/// serves the item itself. The "member does not provide it" refusal is decided
/// here rather than while addressing, because it rests on the local walk, and
/// the walk only describes a member another gateway runs as well as that
/// gateway's last report did.
///
/// An id that named a member is served by that member. An id that named none is
/// served by the member the tree says owns the topic, so the bare form a
/// single-provider item is listed under reaches the same gateway the qualified
/// form does. Where neither applies the entity serves it itself.
std::optional<ErrorInfo> dispatch_data_item(const HandlerContext & ctx, const http::TypedRequest & req,
                                            const EntityInfo & entity, const std::string & topic_name,
                                            const AddressedDataItem & addressed) {
  const auto & entity_id = entity.id;
  if (addressed.unowned) {
    return make_error(404, ERR_RESOURCE_NOT_FOUND, "Topic has no known owner in this group",
                      json{{"topic_name", addressed.full_topic_path}});
  }
  // The member the id named, by the type it was resolved to, or else the owner
  // the tree records for the topic, which is an App: topics are collected from
  // Apps.
  const MemberRef serving_member = addressed.member_id.empty()
                                       ? MemberRef{SovdEntityType::APP, addressed.owner_member_id}
                                       : MemberRef{addressed.member_type, addressed.member_id};
  // Use the area that actually advertised a direct component topic. Its
  // plugin-owned component need not have a data provider of its own.
  if (!addressed.area_peer.empty() && (addressed.member_id.empty() || ctx.is_member_available(serving_member))) {
    const auto target = std::find_if(entity.peer_targets.begin(), entity.peer_targets.end(), [&](const auto & entry) {
      return entry.peer == addressed.area_peer;
    });
    if (target == entity.peer_targets.end()) {
      return make_error(404, ERR_RESOURCE_NOT_FOUND, "Area topic owner changed");
    }
    auto path = member_data_resource_path(addressed.full_topic_path);
    if (!addressed.member_id.empty()) {
      const auto component = ctx.peer_route_of_member(serving_member);
      if (!component || component->peer != target->peer) {
        return make_error(404, ERR_RESOURCE_NOT_FOUND, "Area topic owner changed");
      }
      path = "data/" + http::make_member_qualified_id(component->member_id, addressed.full_topic_path);
    }
    auto answer = ctx.dispatch_to_peer_route(req, {target->peer, "areas", target->id}, path);
    if (!answer) {
      return answer.error();
    }
    return HandlerContext::forwarded_sentinel_error();
  }
  auto dispatch =
      ctx.dispatch_to_member(req, serving_member, member_data_resource_path(addressed.full_topic_path),
                             json{{"entity_id", entity_id}, {"id", topic_name}}, nullptr, addressed.expected_peer);
  if (!dispatch) {
    return dispatch.error();
  }
  if (*dispatch == MemberDispatch::kForwarded) {
    return HandlerContext::forwarded_sentinel_error();
  }
  if (!addressed.member_id.empty() && !addressed.provided_by_named_member) {
    return make_error(404, ERR_RESOURCE_NOT_FOUND, "Data item not provided by member",
                      json{{"entity_id", entity_id},
                           {"id", topic_name},
                           {"member_id", addressed.member_id},
                           {"topic_name", addressed.full_topic_path}});
  }
  return std::nullopt;
}

/// Build the typed x-medkit per-item payload for the list endpoint.
dto::XMedkitDataItem build_list_item_xmedkit(const std::string & topic_name, const std::string & direction,
                                             const std::string & topic_type, TypeSchemaProvider & type_schemas) {
  dto::XMedkitDataItem item_xm;
  dto::XMedkitRos2 ros2_meta;
  ros2_meta.topic = topic_name;
  ros2_meta.direction = direction;
  if (!topic_type.empty()) {
    ros2_meta.type = topic_type;
    if (auto type_info = type_schemas.type_info(topic_type)) {
      item_xm.type_info = std::move(*type_info);
    } else {
      MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Could not get type info for topic '%s' (type '%s')",
                       topic_name.c_str(), topic_type.c_str());
    }
  }
  item_xm.ros2 = ros2_meta;
  return item_xm;
}

/// Fold typed fan-out observability (partial / failed_peers / dropped items)
/// into the list-level x-medkit. Mirrors the legacy `merge_peer_items`
/// post-processing path.
void apply_fan_out_observability(dto::DataListXMedkit & xm, const FanOutResult<dto::DataItem> & fan_out) {
  if (fan_out.partial) {
    xm.partial = true;
    xm.failed_peers = fan_out.failed_peers;
    xm.peer_failures = fan_out.peer_failures;
  }
  if (!fan_out.dropped_items.empty()) {
    xm.peer_dropped_items = fan_out.dropped_items;
  }
}

/// Build a `DataValue` whose `content` matches the wire shape produced by the
/// legacy `handle_get_data_item` (top-level `id`, `data`, `x-medkit`).
/// `item_id` is the id the caller addressed - a qualified id when it named a
/// member, the topic path otherwise - and is echoed so a caller can keep using
/// the id it read out of the collection. `full_topic_path` is the ROS topic
/// that was actually sampled.
dto::DataValue build_read_response(const std::string & item_id, const std::string & full_topic_path,
                                   const TopicSampleResult & sample, const std::string & entity_id,
                                   TypeSchemaProvider & type_schemas) {
  json response;
  response["id"] = item_id;
  if (sample.has_data && sample.data) {
    response["data"] = *sample.data;
  } else {
    response["data"] = json::object();
  }

  dto::XMedkitDataItem xm;
  dto::XMedkitRos2 ros2_meta;
  ros2_meta.topic = full_topic_path;
  xm.entity_id = entity_id;
  if (!sample.message_type.empty()) {
    ros2_meta.type = sample.message_type;
    if (auto type_info = type_schemas.type_info(sample.message_type)) {
      xm.type_info = std::move(*type_info);
    } else {
      MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Could not get type info for topic '%s' (type '%s')",
                       full_topic_path.c_str(), sample.message_type.c_str());
    }
  }
  xm.ros2 = ros2_meta;
  xm.timestamp = sample.timestamp_ns;
  xm.publisher_count = static_cast<std::int64_t>(sample.publisher_count);
  xm.subscriber_count = static_cast<std::int64_t>(sample.subscriber_count);
  xm.status = json(sample.has_data ? "data" : "metadata_only");
  response["x-medkit"] = dto::JsonWriter<dto::XMedkitDataItem>::write(xm);

  dto::DataValue value;
  value.content = std::move(response);
  return value;
}

/// Build a `DataValue` whose `content` matches the wire shape produced by the
/// legacy `handle_put_data_item` write echo (top-level `id`, `data`,
/// `x-medkit`).
dto::DataValue build_write_response(const std::string & item_id, const std::string & full_topic_path,
                                    const std::string & msg_type, const std::string & entity_id, const json & data,
                                    const json & publish_result) {
  json response;
  response["id"] = item_id;
  response["data"] = data;  // Echo back the written data

  dto::XMedkitDataItem xm;
  dto::XMedkitRos2 ros2_meta;
  ros2_meta.topic = full_topic_path;
  ros2_meta.type = msg_type;
  xm.ros2 = ros2_meta;
  xm.entity_id = entity_id;
  if (publish_result.contains("status")) {
    xm.status = publish_result["status"];
  }
  if (publish_result.contains("publisher_created") && publish_result["publisher_created"].is_boolean()) {
    xm.publisher_created = publish_result["publisher_created"].get<bool>();
  }
  response["x-medkit"] = dto::JsonWriter<dto::XMedkitDataItem>::write(xm);

  dto::DataValue value;
  value.content = std::move(response);
  return value;
}

}  // namespace

// =============================================================================
// GET /{entity}/data - list data items
// =============================================================================

http::Result<dto::DataListResult> DataHandlers::list_data(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
  if (!entity_result) {
    return tl::make_unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto entity_info = *entity_result;

  // Delegate to plugin DataProvider for plugin-owned entities.
  if (entity_info.is_plugin) {
    auto * pmgr = ctx_.services().plugin_manager();
    auto * data_prov = pmgr ? pmgr->get_data_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
    if (data_prov == nullptr) {
      // PLC bridges serve live values through their own x-plc-data route
      // instead of a DataProvider - dispatch it in-process (same path the
      // freeze-frame capture uses) so /data works for them too. The vendor
      // shape differs from the DataProvider one (name = data name, no id, no
      // category), and SOVD requires id on every item - normalize here so
      // /data items always carry id/name/category regardless of which plugin
      // path produced them; vendor extras pass through untouched.
      if (auto via_route = pmgr
                               ? pmgr->fetch_entity_data_via_route(entity_info.sovd_type(), entity_id, "", req.caller())
                               : std::nullopt) {
        if (via_route->contains("items") && (*via_route)["items"].is_array()) {
          for (auto & item : (*via_route)["items"]) {
            if (!item.is_object()) {
              continue;
            }
            if (!item.contains("id") && item.contains("name")) {
              item["id"] = item["name"];
            }
            if (!item.contains("category")) {
              item["category"] = "currentData";
            }
          }
        }
        return dto::DataListResult{std::move(*via_route)};
      }
      return tl::make_unexpected(
          make_error(404, ERR_RESOURCE_NOT_FOUND, "No data provider for plugin entity '" + entity_id + "'"));
    }
    try {
      auto result = data_prov->list_data(entity_id);
      if (!result) {
        return tl::make_unexpected(make_provider_error(result.error(), entity_id));
      }
      // The plugin returns an opaque `DataListResult`. Pass it through verbatim:
      // the per-item shape is decided by the plugin (the in-tree OPC-UA plugin
      // adds value/unit/data_type/writable), so re-parsing it into the typed
      // `Collection<DataItem>` would silently drop every field outside
      // {id,name,category} (JsonReader is lenient). The opaque envelope is the
      // contract for exactly this case.
      return std::move(*result);
    } catch (const std::exception & e) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin DataProvider threw for entity '%s': %s", entity_id.c_str(),
                       e.what());
      return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
    } catch (...) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin DataProvider threw unknown exception for entity '%s'",
                       entity_id.c_str());
      return tl::make_unexpected(
          make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
    }
  }

  try {
    // Use unified cache method to get aggregated data.
    const auto & cache = ctx_.services().entity_cache();
    auto aggregated = cache.get_entity_data(entity_info.sovd_type(), entity_id);
    // Re-evaluate the whole declaration, including copies that can recover
    // or fall back to their last known metadata when a peer goes silent.
    aggregated.peer_changes = {};

    auto & type_schemas = *ctx_.services().type_schemas();
    RequestTypes types;

    dto::Collection<dto::DataItem, dto::DataListXMedkit> response;
    // A peer's topics are held here so ownership can be settled without asking
    // anyone. They are not reported from this walk while the peer is reachable -
    // the gateway that owns an item is the one that reports it, and its copy
    // carries the message type and the sample metadata this one cannot - so they
    // are set aside and only fall back into the list below, when the fan-out
    // that should have carried them did not.
    std::vector<dto::DataItem> retained_from_peers;
    struct BarePeer {
      std::string source;
      std::string direction;
    };
    std::unordered_map<std::string, BarePeer> bare_peer;
    for (const auto & topic : aggregated.topics) {
      dto::DataItem di;
      di.id = topic.name;
      di.name = topic.name;
      di.category = "currentData";
      const auto owners = topic_owners(aggregated, topic.name);
      const auto topic_type = owners.local ? cache.get_topic_type(topic.name) : std::string{};
      if (owners.local || owners.multiple_peers) {
        // A bare id routes here. Retain each remote copy separately.
        for (const auto & member : owners.peers) {
          const auto direction = member_topic_direction(aggregated, member, topic.name);
          if (direction.empty()) {
            continue;
          }
          di.id = http::make_member_qualified_id(member, topic.name);
          di.x_medkit = build_list_item_xmedkit(topic.name, direction, {}, type_schemas);
          di.x_medkit->member_ids = std::vector<std::string>{member};
          retained_from_peers.push_back(di);
        }
        if (!owners.local || !types.available(type_schemas, topic_type)) {
          continue;
        }
        di.id = topic.name;
      } else if (!owners.peers.empty()) {
        // A forwarded copy still needs qualification if a second graph
        // appears. No local-only reply can replace it.
        const auto & member = owners.peers.front();
        const auto source =
            aggregated.forwarded_sources.count(member) ? std::string{} : aggregated.peer_sources.at(member);
        bare_peer.emplace(topic.name, BarePeer{source, topic.direction});
      }
      di.x_medkit = build_list_item_xmedkit(topic.name, aggregated.bare_direction(topic), topic_type, type_schemas);
      // Attribute the item to the members that contribute it. Only a grouping
      // has members to name; on a leaf the entity is the sole contributor and
      // the field stays absent rather than repeating the entity id.
      if (auto declared = aggregated.owners_by_topic.find(topic.name);
          declared != aggregated.owners_by_topic.end() && aggregated.is_aggregated) {
        std::vector<std::string> members;
        for (const auto & member : declared->second) {
          if (!owners.local || !aggregated.peer_sources.count(member)) {
            members.push_back(member);
          }
        }
        if (!members.empty()) {
          di.x_medkit->member_ids = std::move(members);
        }
      }
      if (owners.local) {
        const auto direct = aggregated.area_component_topics.find(topic.name);
        if (direct != aggregated.area_component_topics.end()) {
          auto & members = di.x_medkit->member_ids;
          if (!members) {
            members.emplace();
          }
          members->insert(members->end(), direct->second.begin(), direct->second.end());
        }
      }
      (owners.local ? response.items : retained_from_peers).push_back(std::move(di));
    }

    // Typed fan-out for the data list. Replaces the legacy raw-JSON
    // `merge_peer_items` mutator: peer items come back as parsed
    // `dto::DataItem` values via `JsonReader<DataItem>`, malformed peer items
    // are surfaced as `dropped_items` (folded into xm.peer_dropped_items
    // below), and partial/failed_peers go into the typed xm fields.
    // `fan_out_collection` still operates on the raw cpp-httplib request
    // (path + headers) - the typed-request raw escape hatch is used
    // deliberately here; a later commit will accept the typed request
    // directly.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
    // Two different reasons a peer's copy can be missing, and they are not the
    // same answer. The caller asking for no fan-out means the peers were never
    // consulted, and reporting their items anyway is what turns a
    // bidirectionally peered pair into a bounce. A fan-out that ran and came
    // back without them means the peer is not answering, and the tree still
    // knows what it declared.
    const bool fan_out_suppressed = raw_req.has_header("X-Medkit-No-Fan-Out");
    // Components without an App have no independent topic inventory in
    // peer discovery. Keep their roles when a topic is shared.
    if (fan_out_suppressed) {
      for (auto & item : response.items) {
        auto & ext = *item.x_medkit;
        if (ext.member_ids && ext.member_ids->size() > 1 && ext.ros2 && ext.ros2->direction == "both") {
          auto & directions = ext.member_directions.emplace();
          for (const auto & member : *ext.member_ids) {
            directions.push_back(member_topic_direction(aggregated, member, item.id));
          }
        }
      }
    }
    auto * agg = ctx_.aggregation_manager();
    const auto request = cache.begin_peer_collection(entity_info.peer_ids);
    auto fan_out = fan_out_collection<dto::DataItem>(agg, raw_req, &entity_info.peer_targets);
    const MemberRef group{entity_info.sovd_type(), entity_id};
    auto observations = complete_observations(request, fan_out.complete_collections);
    aggregated.peer_changes = cache.retained_peer_changes(entity_info.peer_ids, group, PeerCollection::Data,
                                                          fan_out.complete_collections, request.declaration);
    const auto & previous = aggregated.peer_changes;

    // The ROS topic an item names. Empty when the item names none, which is
    // what a peer's malformed item - or a plugin's data point - looks like.
    const auto topic_of = [](const dto::DataItem & item) -> std::string {
      if (!item.x_medkit.has_value() || !item.x_medkit->ros2.has_value()) {
        return {};
      }
      return item.x_medkit->ros2->topic.value_or(std::string{});
    };

    // A peer names its members as its own tree names them, and an App whose id
    // collided with a local one was merged under `<peer>__<id>` - so the name
    // the peer sends names the LOCAL leaf here. Re-emitted verbatim it
    // attributes the peer's topic to a member that does not publish it, and
    // every id built from that attribution - by this gateway or by a client
    // reading the list - is resolved against the wrong member: the member half
    // of a qualified id (`x:/topic`) is read against this gateway's members, so
    // a write to it would publish on the local member's topic.
    std::unordered_set<std::string> topics_from_peers;
    for (size_t index = 0; index < fan_out.items.size(); ++index) {
      auto & item = fan_out.items[index];
      bool combined = item.x_medkit && item.x_medkit->member_ids && item.x_medkit->member_ids->size() > 1;
      std::unordered_map<std::string, std::string> directions;
      const std::string peer_name = index < fan_out.item_peers.size() ? fan_out.item_peers[index] : std::string{};
      if (agg != nullptr && !peer_name.empty()) {
        const auto topic = topic_of(item);
        const auto in_group = [&](const std::string & member) {
          if (!aggregated.is_aggregated || topic.empty()) {
            return true;
          }
          const auto app = aggregated.peer_sources.find(member);
          const auto component = aggregated.area_component_peers.find(member);
          return (app != aggregated.peer_sources.end() && app->second == "peer:" + peer_name) ||
                 (component != aggregated.area_component_peers.end() && component->second == peer_name);
        };
        // A member the merge dropped, or one the peer never declared, is not
        // served here, and its id names whatever holds it here: it is removed,
        // not re-addressed, and an item none of whose members is served here
        // is left out, as is one whose id is qualified by such a member. Read
        // against the index of the generation the request was validated
        // against, which is the one the fan-out targeted.
        if (item.x_medkit.has_value() && item.x_medkit->member_ids.has_value()) {
          std::vector<std::string> members;
          const auto & ids = *item.x_medkit->member_ids;
          const auto & roles = item.x_medkit->member_directions;
          for (size_t i = 0; i < ids.size(); ++i) {
            const auto & member_id = ids[i];
            if (auto served = served_member_id(entity_info.peer_ids, peer_name, member_id);
                served && in_group(*served)) {
              if (combined && roles && roles->size() == ids.size()) {
                const auto & role = roles->at(i);
                if (role == "publish" || role == "subscribe" || role == "both") {
                  directions.emplace(*served, role);
                }
              }
              members.push_back(std::move(*served));
            }
          }
          if (members.empty() && !item.x_medkit->member_ids->empty()) {
            continue;
          }
          // A merged area may contain only the publisher or only the
          // subscriber. The peer's combined role covered both of them.
          if (members.size() != ids.size() && !topic.empty() && item.x_medkit->ros2->direction == "both") {
            std::string direction;
            for (const auto & member : members) {
              const auto role = directions.find(member);
              const auto value =
                  role != directions.end() ? role->second : member_topic_direction(aggregated, member, topic);
              if (!value.empty()) {
                direction = direction.empty() || value == direction ? value : "both";
              }
            }
            if (direction.empty()) {
              item.x_medkit->ros2->direction.reset();
            } else {
              item.x_medkit->ros2->direction = direction;
            }
          }
          combined = members.size() > 1;
          item.x_medkit->member_ids = std::move(members);
        }
        auto id = served_member_qualified_id(entity_info.peer_ids, peer_name, item.id);
        if (!id) {
          continue;
        }
        const auto parsed = http::parse_member_qualified_id(*id, aggregated.is_aggregated);
        if (parsed.has_member && !in_group(parsed.member_id)) {
          continue;
        }
        item.id = std::move(*id);
      }
      if (item.x_medkit) {
        item.x_medkit->member_directions.reset();
      }
      if (auto topic = topic_of(item); !topic.empty()) {
        // Recovery can precede discovery. The bare ID would then route to
        // this gateway or a different graph that still owns a cached copy.
        const auto bare = bare_peer.find(topic);
        auto observed = observations.find(peer_name);
        // The bare route was discovered through an App. A complete
        // component-only list cannot keep that App as its address. Use
        // the direct area route and let the normal fallback reconciliation
        // withdraw the missing App. Older peers can omit membership.
        const auto & contributors = item.x_medkit->member_ids;
        const auto direct_member = [&](const auto & id) {
          const auto component = aggregated.area_component_peers.find(id);
          return component != aggregated.area_component_peers.end() && component->second == peer_name;
        };
        const bool direct_only = contributors && !contributors->empty() &&
                                 std::all_of(contributors->begin(), contributors->end(), direct_member);
        // The area route may be the only known address. Older gateways
        // omitted membership for direct components, and a shared topic
        // can appear on that graph before discovery sees the App's copy.
        if (entity_info.sovd_type() == SovdEntityType::AREA && entity_info.peer_targets.size() == 1 &&
            entity_info.peer_targets.front().peer == peer_name && !aggregated.local_directions.count(topic) &&
            !aggregated.owners_by_topic.count(topic) && item.id == topic) {
          if (previous.bare_topics.count(topic)) {
            continue;  // A partial reply cannot split the last complete route.
          }
          const auto & direction = item.x_medkit->ros2->direction;
          const bool mixed =
              contributors && !direct_only && std::any_of(contributors->begin(), contributors->end(), direct_member) &&
              std::all_of(contributors->begin(), contributors->end(), [&](const auto & id) {
                const auto source = aggregated.peer_sources.find(id);
                return direct_member(id) ||
                       (source != aggregated.peer_sources.end() && source->second == "peer:" + peer_name);
              });
          if (observed != observations.end() && (!contributors || mixed) &&
              (direction == "publish" || direction == "subscribe" || direction == "both")) {
            auto & change = observed->second;
            auto & route = change.bare_topics[topic];
            route.direction = *direction;
            route.area_peer = peer_name;
            if (mixed) {
              route.members = *contributors;
              route.combined = true;
              for (const auto & member : route.members) {
                const auto role = directions.find(member);
                change.additional_topics[member][topic] = direction != "both" ? *direction
                                                          : role != directions.end()
                                                              ? role->second
                                                              : member_topic_direction(aggregated, member, topic);
              }
            }
            topics_from_peers.insert(topic);
            response.items.push_back(std::move(item));
            continue;
          }
        }
        if (aggregated.is_aggregated && !peer_name.empty() &&
            (direct_only || bare == bare_peer.end() || bare->second.source != "peer:" + peer_name)) {
          // A live answer may combine publishers and subscribers on
          // one graph. Qualify each copy with its own direction, just as
          // the fallback and /docs do for a peer without this grouping.
          if (item.id == topic) {
            const auto & members = item.x_medkit->member_ids;
            if (!members) {
              continue;
            }
            for (const auto & member : *members) {
              const auto source = aggregated.peer_sources.find(member);
              const auto component = aggregated.area_component_peers.find(member);
              const bool direct = component != aggregated.area_component_peers.end() && component->second == peer_name;
              if (direct && observed == observations.end()) {
                // Only a complete reply can establish an area route. The
                // fallback below supplies previously confirmed copies.
                continue;
              }
              if (!direct && (source == aggregated.peer_sources.end() || source->second != "peer:" + peer_name)) {
                continue;
              }
              if (previous.excludes({SovdEntityType::APP, member}, topic)) {
                continue;
              }
              // A stale partial can still name a copy that appeared and
              // disappeared entirely between two discovery refreshes.
              if (previous.confirmed_peers.count(peer_name) &&
                  (direct || !aggregated.member_directions.count(member) ||
                   !aggregated.member_directions.at(member).count(topic)) &&
                  !(previous.additional_topics.count(member) && previous.additional_topics.at(member).count(topic))) {
                continue;
              }
              auto copy = item;
              copy.id = http::make_member_qualified_id(member, topic);
              copy.x_medkit->member_ids = std::vector<std::string>{member};
              // A single role is authoritative even before cache refresh.
              // Only a merged "both" needs per-member disambiguation.
              if ((combined && copy.x_medkit->ros2->direction == "both") || previous.confirmed_peers.count(peer_name)) {
                const auto role = directions.find(member);
                const auto direction = observed != observations.end() && role != directions.end()
                                           ? role->second
                                           : member_topic_direction(aggregated, member, topic);
                if (direction.empty()) {
                  copy.x_medkit->ros2->direction.reset();
                } else {
                  copy.x_medkit->ros2->direction = direction;
                }
              }
              // A new member's direction can be unknown when the live
              // item combines a publisher and subscriber. Keep its GET
              // visible without inferring that this member accepts PUT.
              const auto known = member_topic_direction(aggregated, member, topic);
              if (observed != observations.end() &&
                  (known.empty() || known != copy.x_medkit->ros2->direction.value_or(""))) {
                observed->second.additional_topics[member][topic] = copy.x_medkit->ros2->direction.value_or("");
              }
              topics_from_peers.insert(copy.id);
              response.items.push_back(std::move(copy));
            }
            continue;
          }
          topics_from_peers.insert(item.id);
        } else {
          if (bare != bare_peer.end() && previous.bare_topics.count(topic)) {
            continue;  // A partial reply cannot split confirmed mixed membership.
          }
          if (bare != bare_peer.end() && previous.confirmed_peers.count(peer_name)) {
            // The retained copy below carries the last complete membership
            // and direction, or is omitted if that peer withdrew it.
            const auto & declared = aggregated.owners_by_topic.at(topic);
            if (item.x_medkit->ros2->direction != bare->second.direction ||
                (item.x_medkit->member_ids && *item.x_medkit->member_ids != declared) ||
                std::any_of(declared.begin(), declared.end(), [&](const auto & id) {
                  return previous.excludes({SovdEntityType::APP, id}, topic);
                })) {
              continue;
            }
          }
          if (bare != bare_peer.end() && observed != observations.end() && item.x_medkit->ros2->direction) {
            std::vector<std::string> members;
            if (item.x_medkit->member_ids) {
              for (const auto & member : *item.x_medkit->member_ids) {
                auto source = aggregated.peer_sources.find(member);
                const auto component = aggregated.area_component_peers.find(member);
                const auto role = directions.find(member);
                if (component != aggregated.area_component_peers.end() && component->second == peer_name) {
                  members.push_back(member);
                  const auto & direction = *item.x_medkit->ros2->direction;
                  observed->second.additional_topics[member][topic] =
                      combined && direction == "both" ? (role == directions.end() ? "" : role->second) : direction;
                }
                if (source != aggregated.peer_sources.end() && source->second == bare->second.source) {
                  members.push_back(member);
                  // Preserve this member's role before adding contributors
                  // from other groups on the same graph. Only a merged
                  // "both" needs the optional per-member breakdown.
                  const auto & direction = *item.x_medkit->ros2->direction;
                  if (combined && direction == "both" && role == directions.end()) {
                    continue;
                  }
                  const auto & current = combined && direction == "both" ? role->second : direction;
                  if (current != member_topic_direction(aggregated, member, topic)) {
                    observed->second.additional_topics[member][topic] = current;
                  }
                }
              }
            }
            const auto & declared = aggregated.owners_by_topic.at(topic);
            auto & direction = *item.x_medkit->ros2->direction;
            if (!members.empty() && members != declared) {
              const std::unordered_set<std::string> present(members.begin(), members.end());
              for (const auto & member : declared) {
                if (present.count(member)) {
                  continue;
                }
                const MemberRef owner{SovdEntityType::APP, member};
                if (auto * reply = owner_observation(cache, owner, observations, group)) {
                  reply->withdrawn[owner].insert(topic);
                } else {
                  // A contributor in a different grouping on the same
                  // graph still shares the topic and keeps its role.
                  members.push_back(member);
                  item.x_medkit->member_ids->push_back(member);
                  const auto role = member_topic_direction(aggregated, member, topic);
                  if (!role.empty() && role != direction) {
                    direction = "both";
                  }
                }
              }
            }
            if (direction != bare->second.direction || (!members.empty() && members != declared) ||
                (combined && declared.size() == 1)) {
              observed->second.bare_topics.emplace(
                  topic, PeerCollectionChanges::BareTopic{direction, std::move(members), combined});
            }
          }
          topics_from_peers.insert(std::move(topic));
        }
      }
      response.items.push_back(std::move(item));
    }

    // An ordinary retained id is the full topic path. When an unavailable
    // local copy forced qualification, the member is part of the key too.
    if (!fan_out_suppressed) {
      for (const auto & [topic, route] : previous.bare_topics) {
        if (route.area_peer.empty() || topics_from_peers.count(topic)) {
          continue;
        }
        dto::DataItem item;
        item.id = topic;
        item.name = topic;
        item.category = "currentData";
        item.x_medkit = build_list_item_xmedkit(topic, route.direction, {}, type_schemas);
        if (!route.members.empty()) {
          item.x_medkit->member_ids = route.members;
        } else if (agg) {
          const auto peers = agg->healthy_peer_endpoints();
          if (std::none_of(peers.begin(), peers.end(), [&](const auto & peer) {
                return peer.name == route.area_peer;
              })) {
            item.x_medkit->available = false;
          }
        }
        retained_from_peers.push_back(std::move(item));
      }
      // Include topics that appeared on an existing route after discovery.
      // Their last complete role remains authoritative during a partial read.
      for (const auto & [member, topics] : previous.additional_topics) {
        for (const auto & [topic, direction] : topics) {
          // A bare item on a different ROS graph does not cover this member.
          if (previous.listed_in_bare_topic(topic, member)) {
            continue;
          }
          auto id = http::make_member_qualified_id(member, topic);
          const auto declared = aggregated.member_directions.find(member);
          if (topics_from_peers.count(id) ||
              (declared != aggregated.member_directions.end() && declared->second.count(topic))) {
            continue;
          }
          dto::DataItem item;
          item.id = std::move(id);
          item.name = topic;
          item.category = "currentData";
          item.x_medkit = build_list_item_xmedkit(topic, direction, {}, type_schemas);
          if (direction.empty()) {
            item.x_medkit->ros2->direction.reset();
          }
          item.x_medkit->member_ids = std::vector<std::string>{member};
          retained_from_peers.push_back(std::move(item));
        }
      }
      for (auto & item : retained_from_peers) {
        if (topics_from_peers.count(item.id) > 0u) {
          continue;  // the owner answered for itself, which is the better copy
        }
        // `available` is a statement about the MEMBER, not about the fan-out:
        // false means the gateway that owns the item is not answering, so a
        // request for it cannot be served. A fan-out reaching this gateway with
        // nothing for this topic says nothing on its own - it also never ran
        // when no peer contributes this entity. The member's own reachability
        // is what a request for the item will meet, and it is the same reading
        // `dispatch_to_member` acts on, so the listing and the read cannot
        // disagree.
        if (auto & members = item.x_medkit->member_ids; members && !members->empty()) {
          const auto topic = topic_of(item);
          if (const auto live = previous.bare_topics.find(item.id); live != previous.bare_topics.end()) {
            item.x_medkit->ros2->direction = live->second.direction;
            if (!live->second.members.empty()) {
              *members = live->second.members;
            }
          } else if (members->size() == 1) {
            const auto & member = members->front();
            if (auto extra = previous.additional_topics.find(member);
                extra != previous.additional_topics.end() && extra->second.count(topic)) {
              item.x_medkit->ros2->direction = extra->second.at(topic);
              if (item.x_medkit->ros2->direction->empty()) {
                item.x_medkit->ros2->direction.reset();
              }
            }
          }
          PeerCollectionChanges * withdrawal = nullptr;
          members->erase(std::remove_if(members->begin(), members->end(),
                                        [&](const std::string & id) {
                                          const MemberRef owner{aggregated.area_component_peers.count(id)
                                                                    ? SovdEntityType::COMPONENT
                                                                    : SovdEntityType::APP,
                                                                id};
                                          if (previous.excludes(owner, topic)) {
                                            return true;
                                          }
                                          if (auto * observed = owner_observation(cache, owner, observations, group);
                                              observed && !topic.empty()) {
                                            observed->withdrawn[owner].insert(topic);
                                            withdrawal = observed;
                                            return true;
                                          }
                                          return false;
                                        }),
                         members->end());
          if (members->empty()) {
            continue;
          }
          // Other members on this graph may be in a different group at the
          // peer. Keep their roles for this list, partial reads and documents.
          if (withdrawal && item.id == topic) {
            const auto direction = remaining_topic_direction(aggregated, *members, topic);
            item.x_medkit->ros2->direction = direction;
            withdrawal->bare_topics[topic] = {direction, *members, members->size() > 1};
          }
          const bool any_unreachable =
              std::any_of(members->begin(), members->end(), [this, &aggregated](const std::string & member_id) {
                return !ctx_.is_member_available(MemberRef{
                    aggregated.area_component_peers.count(member_id) ? SovdEntityType::COMPONENT : SovdEntityType::APP,
                    member_id});
              });
          if (any_unreachable) {
            item.x_medkit->available = false;
          }
        }
        response.items.push_back(std::move(item));
      }
      // A late second graph can make a previously bare peer path
      // ambiguous. Qualify its original copy too, using the same snapshot
      // of the replies that subsequent reads and documents will use.
      if (!bare_peer.empty()) {
        auto & changes = aggregated.peer_changes;
        for (const auto & entry : observations) {
          const auto & change = entry.second;
          changes.additional_topics.insert(change.additional_topics.begin(), change.additional_topics.end());
          changes.bare_topics.insert(change.bare_topics.begin(), change.bare_topics.end());
        }
        std::vector<dto::DataItem> extra;
        for (auto & item : response.items) {
          if (!bare_peer.count(item.id) || !item.x_medkit || !item.x_medkit->ros2 || !item.x_medkit->member_ids ||
              item.x_medkit->member_ids->empty() || !topic_owners(aggregated, item.id).multiple_peers) {
            continue;
          }
          const auto topic = item.id;
          auto members = std::move(*item.x_medkit->member_ids);
          const auto qualify = [&](dto::DataItem & copy, const std::string & member) {
            copy.id = http::make_member_qualified_id(member, topic);
            if (members.size() > 1 && copy.x_medkit->ros2->direction == "both") {
              const auto role = member_topic_direction(aggregated, member, topic);
              if (role.empty()) {
                copy.x_medkit->ros2->direction.reset();
              } else {
                copy.x_medkit->ros2->direction = role;
              }
            }
            copy.x_medkit->member_ids = std::vector<std::string>{member};
          };
          for (size_t i = 1; i < members.size(); ++i) {
            qualify(extra.emplace_back(item), members[i]);
          }
          qualify(item, members.front());
        }
        response.items.insert(response.items.end(), std::make_move_iterator(extra.begin()),
                              std::make_move_iterator(extra.end()));
      }
      if (!entity_info.peer_targets.empty()) {
        cache.observe_peer_collection(entity_info.peer_ids, group, PeerCollection::Data, std::move(observations));
      }
    }

    // A topic path names one topic however many members publish and subscribe
    // to it - those merge into a single item, whose contributors are already
    // named in member_ids - so nothing here is qualified in the ordinary case.
    // Two gateways each contributing an item under one path is the case that
    // is genuinely ambiguous, and it is the case this catches.
    http::qualify_ambiguous_ids(response.items, [](const dto::DataItem & item) {
      return item.x_medkit.has_value() && item.x_medkit->member_ids.has_value() ? &*item.x_medkit->member_ids : nullptr;
    });

    dto::DataListXMedkit xm;
    xm.entity_id = entity_id;
    if (aggregated.is_aggregated) {
      xm.aggregated = true;
      xm.aggregation_sources = aggregated.source_ids;
      xm.aggregation_level = aggregated.aggregation_level;
    }
    xm.total_count = response.items.size();
    apply_fan_out_observability(xm, fan_out);
    response.x_medkit = std::move(xm);
    // Serialize the typed runtime collection into the opaque envelope. The wire
    // shape ({items:[...], x-medkit:{...}}) is byte-identical to the previous
    // typed return; only the published OpenAPI schema for this route is now the
    // opaque DataListResult (consistent with the fault list route).
    return dto::DataListResult{dto::JsonWriter<dto::Collection<dto::DataItem, dto::DataListXMedkit>>::write(response)};
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in list_data for entity '%s': %s", entity_id.c_str(), e.what());
    return tl::make_unexpected(make_error(500, ERR_INTERNAL_ERROR, "Failed to retrieve entity data",
                                          json{{"details", e.what()}, {"entity_id", entity_id}}));
  }
}

// =============================================================================
// GET /{entity}/data/{topic} - read data item
// =============================================================================

http::Result<dto::DataValue> DataHandlers::get_data_item(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto topic_result = read_topic_id(req);
  if (!topic_result) {
    return tl::make_unexpected(topic_result.error());
  }
  const std::string topic_name = *topic_result;

  auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
  if (!entity_result) {
    return tl::make_unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto entity_info = *entity_result;

  // Delegate to plugin DataProvider for plugin-owned entities.
  if (entity_info.is_plugin) {
    return read_plugin_data_item(ctx_.services().plugin_manager(), entity_info.sovd_type(), entity_id, topic_name,
                                 req.caller());
  }

  try {
    auto addressed = address_data_item(ctx_.services().entity_cache(), entity_info.sovd_type(), entity_id, topic_name,
                                       ctx_.aggregation_manager() != nullptr);
    if (!addressed) {
      return tl::make_unexpected(addressed.error());
    }

    // A bare typo returns empty metadata. Discovery can lag behind the
    // graph, so check for an unrelated local topic without sampling it.
    if (addressed->unowned && ctx_.services().entity_cache().get_topic_type(addressed->full_topic_path).empty()) {
      auto * provider = ctx_.services().data_access_manager()->get_topic_data_provider();
      if (!provider) {
        return tl::make_unexpected(make_error(503, ERR_SERVICE_UNAVAILABLE, "Topic sampling is not configured"));
      }
      auto lookup = provider->lookup_topic_info(addressed->full_topic_path);
      if (!lookup) {
        return tl::make_unexpected(lookup.error());
      }
      if (!lookup->has_value()) {
        return build_read_response(addressed->item_id, addressed->full_topic_path, TopicSampleResult{}, entity_id,
                                   *ctx_.services().type_schemas());
      }
    }
    if (auto answered = dispatch_data_item(ctx_, req, entity_info, topic_name, *addressed)) {
      return tl::make_unexpected(*answered);
    }
    const std::string & full_topic_path = addressed->full_topic_path;

    auto r = sample_data_topic(*ctx_.services().data_access_manager(), full_topic_path);
    if (!r) {
      // Propagate the provider's ErrorInfo verbatim: http_status, code (SOVD
      // constant or x-medkit-*), message, and structured params. Collapsing
      // all errors to metadata-only (previous behaviour) would mask 503s
      // (gateway shutdown, cold-wait cap) and 500s (subscribe failed) as
      // successful metadata-only responses, which breaks retry-on-5xx clients.
      const auto & err = r.error();
      json params = err.params;
      params["entity_id"] = entity_id;
      params["topic_name"] = topic_name;
      const std::string code = err.code.empty() ? std::string{ERR_INTERNAL_ERROR} : err.code;
      const int status = (err.http_status >= 400 && err.http_status < 600) ? err.http_status : 500;
      return tl::make_unexpected(make_error(status, code, err.message, std::move(params)));
    }

    auto & schemas = *ctx_.services().type_schemas();
    // A publisher may have disappeared since discovery. Use the cached
    // declaration only when the live graph has no type for this read.
    if (r->message_type.empty()) {
      r->message_type = ctx_.services().entity_cache().get_topic_type(full_topic_path);
      if (!schemas.type_available(r->message_type)) {
        return tl::make_unexpected(
            type_support_error(r->message_type, {{"entity_id", entity_id}, {"topic_name", topic_name}}));
      }
    }
    return build_read_response(addressed->item_id, full_topic_path, *r, entity_id, schemas);
  } catch (const TopicNotAvailableException & e) {
    MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Topic not available for entity '%s', topic '%s': %s", entity_id.c_str(),
                     topic_name.c_str(), e.what());
    return tl::make_unexpected(make_error(404, ERR_X_MEDKIT_ROS2_TOPIC_UNAVAILABLE, "Topic not found",
                                          json{{"entity_id", entity_id}, {"topic_name", topic_name}}));
  } catch (const ProviderErrorException & e) {
    // Provider returned a non-404 ErrorInfo via DAM (shutdown, subscribe
    // failed, pool saturation). Preserve the original http_status / code so
    // 5xx surfaces to retry-on-5xx clients instead of looking like 404.
    const auto & info = e.info();
    json params = info.params;
    params["entity_id"] = entity_id;
    params["topic_name"] = topic_name;
    const std::string code = info.code.empty() ? std::string{ERR_INTERNAL_ERROR} : info.code;
    const int status = (info.http_status >= 400 && info.http_status < 600) ? info.http_status : 500;
    MEDKIT_LOG_WARN(HandlerContext::logger(), "Provider error for entity '%s', topic '%s': %s [%d]", entity_id.c_str(),
                    topic_name.c_str(), info.message.c_str(), info.http_status);
    return tl::make_unexpected(make_error(status, code, info.message, std::move(params)));
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in get_data_item for entity '%s', topic '%s': %s",
                     entity_id.c_str(), topic_name.c_str(), e.what());
    return tl::make_unexpected(
        make_error(500, ERR_INTERNAL_ERROR, "Failed to retrieve topic data",
                   json{{"details", e.what()}, {"entity_id", entity_id}, {"topic_name", topic_name}}));
  }
}

// =============================================================================
// PUT /{entity}/data/{topic} - write data item
// =============================================================================

http::Result<dto::DataValue> DataHandlers::put_data_item(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto topic_result = read_topic_id(req);
  if (!topic_result) {
    return tl::make_unexpected(topic_result.error());
  }
  const std::string topic_name = *topic_result;

  auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
  if (!entity_result) {
    return tl::make_unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto entity_info = *entity_result;

  // Lock access for data (before plugin delegation - locks apply to all entities).
  if (auto lock_err = ctx_.validate_lock_access(req, entity_info, "data"); !lock_err) {
    return tl::make_unexpected(lock_err.error());
  }

  // Body is parsed manually because plugin-owned entities accept free-form
  // JSON (e.g. UDS sends a bare hex-encoded string), while the ROS path
  // requires the strict `DataWriteRequest` shape. Auto-binding
  // `DataWriteRequest` at the framework level would break plugin
  // compatibility. The typed-request raw escape hatch is used deliberately
  // here; a later commit will expose `body_raw()` on the typed request.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const std::string & raw_body = req.raw_for_framework().body;
#pragma GCC diagnostic pop

  // Delegate to plugin DataProvider for plugin-owned entities.
  if (entity_info.is_plugin) {
    auto * pmgr = ctx_.services().plugin_manager();
    auto * data_prov = pmgr ? pmgr->get_data_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
    if (data_prov == nullptr) {
      return tl::make_unexpected(
          make_error(404, ERR_RESOURCE_NOT_FOUND, "No data provider for plugin entity '" + entity_id + "'"));
    }
    json value;
    if (!raw_body.empty()) {
      value = json::parse(raw_body, nullptr, false);
      if (value.is_discarded()) {
        return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid JSON body"));
      }
    }
    try {
      auto result = data_prov->write_data(entity_id, topic_name, value);
      if (!result) {
        return tl::make_unexpected(make_provider_error(result.error(), entity_id));
      }
      dto::DataValue data_value;
      data_value.content = std::move(result->content);
      return data_value;
    } catch (const std::exception & e) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin DataProvider threw for entity '%s': %s", entity_id.c_str(),
                       e.what());
      return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
    } catch (...) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin DataProvider threw unknown exception for entity '%s'",
                       entity_id.c_str());
      return tl::make_unexpected(
          make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
    }
  }

  // ROS path: enforce the strict `DataWriteRequest` shape via JsonReader.
  // Matches the legacy `parse_body<DataWriteRequest>` semantics byte-for-byte:
  // - Malformed JSON renders as 400 ERR_INVALID_REQUEST with message
  //   "Request body is not valid JSON".
  // - Field-validation failure renders as 400 ERR_INVALID_REQUEST with the
  //   joined field-error string as the message (so integration tests that
  //   grep for "data" / "type" in the message keep passing).
  json body_json;
  try {
    body_json = json::parse(raw_body);
  } catch (const json::parse_error &) {
    return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Request body is not valid JSON"));
  }
  auto parsed = dto::JsonReader<dto::DataWriteRequest>::read(body_json);
  if (!parsed) {
    std::string detail;
    for (const auto & err : parsed.error()) {
      if (!detail.empty()) {
        detail += "; ";
      }
      detail += err.field + ": " + err.message;
    }
    return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, std::move(detail)));
  }
  dto::DataWriteRequest body = std::move(*parsed);

  try {
    const std::string & msg_type = body.type;
    const json & data = body.data;

    // Validate message type format (e.g., std_msgs/msg/Float32).
    if (msg_type.find("/msg/") == std::string::npos || !OperationManager::is_valid_message_type(msg_type)) {
      return tl::make_unexpected(
          make_error(400, ERR_INVALID_PARAMETER, "Invalid message type format",
                     json{{"details", "Message type should be in format: package/msg/Type"}, {"type", msg_type}}));
    }

    // A write addresses the same item a read does, so it resolves the same way -
    // including which gateway publishes it. Publishing here for a member another
    // gateway runs would create a publisher on a graph that member is not on.
    auto addressed = address_data_item(ctx_.services().entity_cache(), entity_info.sovd_type(), entity_id, topic_name,
                                       ctx_.aggregation_manager() != nullptr);
    if (!addressed) {
      return tl::make_unexpected(addressed.error());
    }

    if (auto answered = dispatch_data_item(ctx_, req, entity_info, topic_name, *addressed)) {
      return tl::make_unexpected(*answered);
    }
    const std::string & full_topic_path = addressed->full_topic_path;

    if (!ctx_.services().type_schemas()->type_available(msg_type)) {
      return tl::make_unexpected(type_support_error(msg_type, {{"entity_id", entity_id}, {"topic_name", topic_name}}));
    }

    // Publish data using DataAccessManager.
    auto data_access_mgr = ctx_.services().data_access_manager();
    json publish_result = data_access_mgr->publish_to_topic(full_topic_path, msg_type, data);
    return build_write_response(addressed->item_id, full_topic_path, msg_type, entity_id, data, publish_result);
  } catch (const InvalidMessageDataException & e) {
    // `data` does not fit `type`; nothing was published. `fields` names every
    // field, as for a body that fails the DTO check (`make_body_parse_error`);
    // InvalidMessageError cut the message at 512 bytes and escaped the control
    // characters in it.
    return tl::make_unexpected(make_error(
        400, ERR_INVALID_PARAMETER, e.what(),
        json{{"fields", e.errors()}, {"type", body.type}, {"entity_id", entity_id}, {"topic_name", topic_name}}));
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in put_data_item for entity '%s', topic '%s': %s",
                     entity_id.c_str(), topic_name.c_str(), e.what());
    return tl::make_unexpected(
        make_error(500, ERR_INTERNAL_ERROR, "Failed to publish to topic",
                   json{{"details", e.what()}, {"entity_id", entity_id}, {"topic_name", topic_name}}));
  }
}

// =============================================================================
// GET /{entity}/data-categories - 501 Not Implemented
// =============================================================================

http::Result<dto::DataValue> DataHandlers::data_categories(const http::TypedRequest & /*req*/) {
  return tl::make_unexpected(make_error(501, ERR_NOT_IMPLEMENTED, "Data categories are not implemented for ROS 2",
                                        json{{"feature", "data-categories"}}));
}

// =============================================================================
// GET /{entity}/data-groups - 501 Not Implemented
// =============================================================================

http::Result<dto::DataValue> DataHandlers::data_groups(const http::TypedRequest & /*req*/) {
  return tl::make_unexpected(make_error(501, ERR_NOT_IMPLEMENTED, "Data groups are not implemented for ROS 2",
                                        json{{"feature", "data-groups"}}));
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
