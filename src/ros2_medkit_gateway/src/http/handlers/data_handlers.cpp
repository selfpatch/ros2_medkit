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
#include <map>
#include <optional>
#include <string>
#include <type_traits>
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
#include "ros2_medkit_gateway/core/managers/data_access_manager.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/data_provider.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"
#include "ros2_medkit_gateway/dto/json_reader.hpp"
#include "ros2_medkit_gateway/dto/json_writer.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"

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

using GroupDefinitions = std::optional<std::vector<DataGroupDefinition>>;

GroupDefinitions data_group_definitions(const ThreadSafeEntityCache & cache, SovdEntityType type,
                                        const std::string & id) {
  if (type == SovdEntityType::APP) {
    if (auto app = cache.get_app(id)) {
      return app->data_groups;
    }
  } else if (type == SovdEntityType::COMPONENT) {
    if (auto component = cache.get_component(id)) {
      return component->data_groups;
    }
  }
  return std::nullopt;
}

bool has_any(const json & values, const std::vector<std::string> & requested) {
  return values.is_array() && std::any_of(requested.begin(), requested.end(), [&](const auto & value) {
           return std::find(values.begin(), values.end(), json(value)) != values.end();
         });
}

void assign_groups(json & item, const GroupDefinitions & definitions) {
  if (!item.is_object() || !item.contains("id") || !item["id"].is_string()) {
    return;
  }
  const auto id = item["id"].get<std::string>();
  if (definitions) {
    json groups = json::array();
    for (const auto & definition : *definitions) {
      if (std::find(definition.data_ids.begin(), definition.data_ids.end(), id) != definition.data_ids.end()) {
        groups.push_back(definition.id);
      }
    }
    item["groups"] = std::move(groups);
    return;
  }
  // Explicit provider metadata wins over namespace inference.
  if (item.contains("groups")) {
    return;
  }
  auto topic = id;
  if (item.contains("x-medkit") && item["x-medkit"].is_object()) {
    const auto & extension = item["x-medkit"];
    if (extension.contains("ros2") && extension["ros2"].is_object() && extension["ros2"].contains("topic") &&
        extension["ros2"]["topic"].is_string()) {
      topic = extension["ros2"]["topic"].get<std::string>();
    }
  }
  const auto slash = topic.rfind('/');
  if (!topic.empty() && topic.front() == '/' && slash != std::string::npos && slash > 0) {
    const auto parent = topic.rfind('/', slash - 1);
    item["groups"] = json::array({topic.substr(parent + 1, slash - parent - 1)});
  }
}

void apply_data_groups(json & response, const GroupDefinitions & definitions, const http::TypedRequest & req,
                       bool listing_groups) {
  if (!response.contains("items") || !response["items"].is_array()) {
    return;
  }
  auto & items = response["items"];
  for (auto & item : items) {
    assign_groups(item, definitions);
  }
  if (!listing_groups) {
    const auto query = req.query<dto::DataListQuery>();
    const auto & groups = query.groups;
    const auto & categories = query.categories;
    const auto & tags = query.tags;
    if (!groups.empty() || !categories.empty() || !tags.empty()) {
      items.erase(
          std::remove_if(items.begin(), items.end(),
                         [&](const auto & item) {
                           if (!item.is_object()) {
                             return true;
                           }
                           if (!groups.empty()) {
                             if (!item.contains("groups") || !has_any(item["groups"], groups)) {
                               return true;
                             }
                           } else if (!categories.empty() &&
                                      (!item.contains("category") || !item["category"].is_string() ||
                                       std::find(categories.begin(), categories.end(),
                                                 item["category"].template get<std::string>()) == categories.end())) {
                             return true;
                           }
                           return !tags.empty() && (!item.contains("tags") || !has_any(item["tags"], tags));
                         }),
          items.end());
    }
  }
  if (response.contains("x-medkit") && response["x-medkit"].is_object() &&
      response["x-medkit"].contains("total_count")) {
    response["x-medkit"]["total_count"] = items.size();
  }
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
  std::string owner_member_id;           ///< The member a bare id is dispatched through; empty means serve here.
};

/// The member a BARE id is dispatched through, or empty when this gateway is the
/// one that serves it.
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
///   * every owner on one peer - the topic is on that peer, and any of its
///     members reaches it;
///   * owners spread across gateways - the bare id names no single place, and
///     the local walk answers, which is what it has always done.
///
/// A leaf has no members at all: it is its own sole contributor, and there is
/// nothing to hand the request to.
std::string serving_member_for_topic(const ThreadSafeEntityCache & cache, const AggregatedData & aggregated,
                                     const std::string & full_topic_path) {
  if (!aggregated.is_aggregated) {
    return {};
  }
  auto owners = aggregated.owners_by_topic.find(full_topic_path);
  if (owners == aggregated.owners_by_topic.end() || owners->second.empty()) {
    return {};
  }
  std::string peer;
  for (const auto & owner : owners->second) {
    const std::string owner_peer = peer_source_of_member(cache, MemberRef{SovdEntityType::APP, owner});
    if (owner_peer.empty() || (!peer.empty() && owner_peer != peer)) {
      return {};
    }
    peer = owner_peer;
  }
  return owners->second.front();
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
      addressed.owner_member_id =
          serving_member_for_topic(cache, cache.get_entity_data(entity_type, entity_id), addressed.full_topic_path);
    }
    return addressed;
  }

  auto aggregated = cache.get_entity_data(entity_type, entity_id);
  auto parsed = http::parse_member_qualified_id(topic_name, aggregated.is_aggregated);
  if (!parsed.has_member) {
    if (resolve_owner) {
      addressed.owner_member_id = serving_member_for_topic(cache, aggregated, addressed.full_topic_path);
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
  addressed.full_topic_path = to_full_topic_path(parsed.item_id);
  auto owners = aggregated.owners_by_topic.find(addressed.full_topic_path);
  addressed.provided_by_named_member =
      owners != aggregated.owners_by_topic.end() &&
      std::find(owners->second.begin(), owners->second.end(), parsed.member_id) != owners->second.end();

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
                                            const std::string & entity_id, const std::string & topic_name,
                                            const AddressedDataItem & addressed) {
  // The member the id named, by the type it was resolved to, or else the owner
  // the tree records for the topic, which is an App: topics are collected from
  // Apps.
  const MemberRef serving_member = addressed.member_id.empty()
                                       ? MemberRef{SovdEntityType::APP, addressed.owner_member_id}
                                       : MemberRef{addressed.member_type, addressed.member_id};
  auto dispatch = ctx.dispatch_to_member(req, serving_member, member_data_resource_path(addressed.full_topic_path),
                                         json{{"entity_id", entity_id}, {"id", topic_name}});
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
  return list_data_impl(req, false);
}

http::Result<dto::DataListResult> DataHandlers::list_data_impl(const http::TypedRequest & req, bool listing_groups) {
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

  const auto definitions = data_group_definitions(ctx_.services().entity_cache(), entity_info.sovd_type(), entity_id);
  auto finish = [&](json content) {
    apply_data_groups(content, definitions, req, listing_groups);
    return dto::DataListResult{std::move(content)};
  };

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
        return finish(std::move(*via_route));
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
      return finish(std::move(result->content));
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

    auto & type_schemas = *ctx_.services().type_schemas();

    // True for a topic every one of whose providers is a member another gateway
    // runs. The owners are a list because a topic can be published by one member
    // and subscribed by another, and a single local provider is enough to make
    // this gateway's walk the account of the item - so it is "all", not "any".
    const auto served_only_by_peers = [&aggregated, &cache](const std::string & topic_name) {
      auto owners = aggregated.owners_by_topic.find(topic_name);
      if (owners == aggregated.owners_by_topic.end() || owners->second.empty()) {
        return false;
      }
      return std::all_of(owners->second.begin(), owners->second.end(), [&cache](const std::string & member_id) {
        return member_is_peer_contributed(cache, MemberRef{SovdEntityType::APP, member_id});
      });
    };

    dto::Collection<dto::DataItem, dto::DataListXMedkit> response;
    // A peer's topics are held here so ownership can be settled without asking
    // anyone. They are not reported from this walk while the peer is reachable -
    // the gateway that owns an item is the one that reports it, and its copy
    // carries the message type and the sample metadata this one cannot - so they
    // are set aside and only fall back into the list below, when the fan-out
    // that should have carried them did not.
    std::vector<dto::DataItem> retained_from_peers;
    for (const auto & topic : aggregated.topics) {
      dto::DataItem di;
      di.id = topic.name;
      di.name = topic.name;
      di.category = "currentData";
      const std::string topic_type = cache.get_topic_type(topic.name);
      di.x_medkit = build_list_item_xmedkit(topic.name, topic.direction, topic_type, type_schemas);
      // Attribute the item to the members that contribute it. Only a grouping
      // has members to name; on a leaf the entity is the sole contributor and
      // the field stays absent rather than repeating the entity id.
      if (auto owners = aggregated.owners_by_topic.find(topic.name);
          owners != aggregated.owners_by_topic.end() && aggregated.is_aggregated) {
        di.x_medkit->member_ids = owners->second;
      }
      (served_only_by_peers(topic.name) ? retained_from_peers : response.items).push_back(std::move(di));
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
    auto raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
    // Two different reasons a peer's copy can be missing, and they are not the
    // same answer. The caller asking for no fan-out means the peers were never
    // consulted, and reporting their items anyway is what turns a
    // bidirectionally peered pair into a bounce. A fan-out that ran and came
    // back without them means the peer is not answering, and the tree still
    // knows what it declared.
    if (listing_groups) {
      const auto suffix = raw_req.path.rfind("/data-groups");
      if (suffix != std::string::npos) {
        raw_req.path.replace(suffix, std::string("/data-groups").size(), "/data");
      }
    }
    for (const auto * param : {"groups", "categories", "tags", "category"}) {
      raw_req.params.erase(param);
    }
    const bool fan_out_suppressed = raw_req.has_header("X-Medkit-No-Fan-Out");
    auto * agg = ctx_.aggregation_manager();
    auto fan_out = fan_out_collection<dto::DataItem>(agg, raw_req, &entity_info.peer_targets);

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
      const std::string peer_name = index < fan_out.item_peers.size() ? fan_out.item_peers[index] : std::string{};
      if (agg != nullptr && !peer_name.empty()) {
        // A member the merge dropped, or one the peer never declared, is not
        // served here, and its id names whatever holds it here: it is removed,
        // not re-addressed, and an item none of whose members is served here
        // is left out, as is one whose id is qualified by such a member. Read
        // against the index of the generation the request was validated
        // against, which is the one the fan-out targeted.
        if (item.x_medkit.has_value() && item.x_medkit->member_ids.has_value()) {
          std::vector<std::string> members;
          for (const auto & member_id : *item.x_medkit->member_ids) {
            if (auto served = served_member_id(entity_info.peer_ids, peer_name, member_id)) {
              members.push_back(std::move(*served));
            }
          }
          if (members.empty() && !item.x_medkit->member_ids->empty()) {
            continue;
          }
          item.x_medkit->member_ids = std::move(members);
        }
        auto id = served_member_qualified_id(entity_info.peer_ids, peer_name, item.id);
        if (!id) {
          continue;
        }
        item.id = std::move(*id);
      }
      if (auto topic = topic_of(item); !topic.empty()) {
        topics_from_peers.insert(std::move(topic));
      }
      response.items.push_back(std::move(item));
    }

    // The full ROS topic path is the key, because that is what makes two copies
    // one item: the wire id is that same path, and a topic is held once per ROS
    // graph, so a path arriving from the owner and a path held here from its
    // declaration describe the same topic. Without it both are listed, and the
    // duplicate ids are then qualified into two items that address one topic.
    if (!fan_out_suppressed) {
      for (auto & item : retained_from_peers) {
        const std::string topic = topic_of(item);
        if (!topic.empty() && topics_from_peers.count(topic) > 0u) {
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
        if (auto owners = aggregated.owners_by_topic.find(topic); owners != aggregated.owners_by_topic.end()) {
          const bool any_unreachable =
              std::any_of(owners->second.begin(), owners->second.end(), [this](const std::string & member_id) {
                return !ctx_.is_member_available(MemberRef{SovdEntityType::APP, member_id});
              });
          if (any_unreachable) {
            item.x_medkit->available = false;
          }
        }
        response.items.push_back(std::move(item));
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
    return finish(dto::JsonWriter<dto::Collection<dto::DataItem, dto::DataListXMedkit>>::write(response));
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

    if (auto answered = dispatch_data_item(ctx_, req, entity_id, topic_name, *addressed)) {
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

    return build_read_response(addressed->item_id, full_topic_path, *r, entity_id, *ctx_.services().type_schemas());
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
    auto slash_count = static_cast<size_t>(std::count(msg_type.begin(), msg_type.end(), '/'));
    size_t msg_pos = msg_type.find("/msg/");
    bool valid_format =
        (slash_count == 2) && (msg_pos != std::string::npos) && (msg_pos > 0) && (msg_pos + 5 < msg_type.length());
    if (!valid_format) {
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

    if (auto answered = dispatch_data_item(ctx_, req, entity_id, topic_name, *addressed)) {
      return tl::make_unexpected(*answered);
    }
    const std::string & full_topic_path = addressed->full_topic_path;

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
// GET /{entity}/data-groups - list logical collections
// =============================================================================

http::Result<dto::DataGroupList> DataHandlers::data_groups(const http::TypedRequest & req) {
  auto id = read_entity_id(req);
  if (!id) {
    return tl::make_unexpected(id.error());
  }
  auto entity = ctx_.validate_entity_for_route(req, *id);
  if (!entity) {
    return tl::make_unexpected(flatten_validator_error(entity.error()));
  }
  const auto definitions = data_group_definitions(ctx_.services().entity_cache(), entity->sovd_type(), *id);
  auto data = list_data_impl(req, true);
  if (!data) {
    return tl::make_unexpected(data.error());
  }

  const auto category = req.query<dto::DataGroupListQuery>().category;
  std::map<std::string, dto::DataGroupReference> groups;
  if (definitions) {
    for (const auto & definition : *definitions) {
      dto::DataGroupReference group{definition.id, definition.name, std::nullopt};
      if (!definition.translation_id.empty()) {
        group.translation_id = definition.translation_id;
      }
      groups.emplace(definition.id, std::move(group));
    }
  }
  std::unordered_set<std::string> matching;
  for (const auto & item : data->content.value("items", json::array())) {
    if (!item.is_object() || !item.contains("groups") || !item["groups"].is_array()) {
      continue;
    }
    for (const auto & value : item["groups"]) {
      if (!value.is_string()) {
        continue;
      }
      const auto group_id = value.get<std::string>();
      groups.try_emplace(group_id, dto::DataGroupReference{group_id, group_id, std::nullopt});
      if (!category || (item.contains("category") && item["category"] == *category)) {
        matching.insert(group_id);
      }
    }
  }
  dto::DataGroupList response;
  for (const auto & [group_id, group] : groups) {
    if (!category || matching.count(group_id)) {
      response.items.push_back(group);
    }
  }
  if (data->content.contains("x-medkit") && data->content["x-medkit"].is_object()) {
    auto extension = data->content["x-medkit"];
    if (extension.contains("total_count")) {
      extension["total_count"] = response.items.size();
    }
    response.x_medkit = std::move(extension);
  }
  return response;
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
