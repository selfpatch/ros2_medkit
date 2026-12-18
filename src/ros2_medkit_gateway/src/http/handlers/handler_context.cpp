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

#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/core/auth/auth_middleware.hpp"
#include "ros2_medkit_gateway/core/entity_validation.hpp"
#include "ros2_medkit_gateway/core/faults/fault_scope.hpp"
#include "ros2_medkit_gateway/core/gateway_services.hpp"
#include "ros2_medkit_gateway/core/http/entity_path_utils.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/handlers/trigger_handlers.hpp"
#include "ros2_medkit_gateway/core/managers/lock_manager.hpp"
#include "ros2_medkit_gateway/core/models/entity_capabilities.hpp"
#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/core/models/error_info.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/http/detail/forward_response_scope.hpp"
#include "ros2_medkit_gateway/http/handlers/list_filter.hpp"

using json = nlohmann::json;

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

/// Whether a request addressed to `entity` can arrive: false for an entity in
/// the tree only from the declaration of a silent gateway (AggregationManager
/// marks it on the refresh that found the gateway unreachable).
template <class Entity>
bool entity_available(const Entity & entity) {
  return entity.available;
}

/// An Area or a Function is a grouping: a view over members, built from what
/// this gateway holds.
bool is_grouping(SovdEntityType type) {
  return type == SovdEntityType::AREA || type == SovdEntityType::FUNCTION;
}

/// True when `path` addresses a resource collection an entity of `type` holds
/// itself (triggers, bulk data), not one it serves from its members.
bool is_own_collection_route(const std::string & path, SovdEntityType type) {
  const auto parsed = parse_entity_path(path);
  if (!parsed || parsed->resource_path.size() < 2u) {
    return false;
  }
  const std::string & rest = parsed->resource_path;
  const auto collection = parse_resource_collection(rest.substr(1, rest.find('/', 1) - 1));
  if (!collection) {
    return false;
  }
  const auto caps = EntityCapabilities::for_type(type);
  return caps.supports_collection(*collection) && !caps.is_aggregated(*collection);
}

}  // namespace

tl::expected<void, std::string> HandlerContext::validate_entity_id(const std::string & entity_id) const {
  return ::ros2_medkit_gateway::validate_entity_id(entity_id);
}

tl::expected<std::string, std::string>
HandlerContext::get_component_namespace_path(const std::string & component_id) const {
  const auto & cache = services_.entity_cache();
  auto component = cache.get_component(component_id);
  if (component) {
    return component->namespace_path;
  }
  return tl::unexpected("Component not found");
}

EntityInfo HandlerContext::get_entity_info(const std::string & entity_id, SovdEntityType expected_type) const {
  return get_entity_info(entity_id, expected_type, services_.entity_cache());
}

EntityInfo HandlerContext::get_entity_info(const std::string & entity_id, SovdEntityType expected_type,
                                           const ThreadSafeEntityCache & cache) const {
  EntityInfo info;
  info.id = entity_id;

  // Helper: the aggregation metadata of the entity found, read off that entity:
  // the peer it is forwarded to and the peers it fans out to come from the same
  // cache generation as the entity itself, and a local entity sharing a routed
  // id stays local.
  auto apply_routing = [this](EntityInfo & ei, const auto & entity) {
    ei.available = entity_available(entity);
    if (aggregation_mgr_) {
      auto peer = aggregation_mgr_->find_owning_peer(entity);
      if (peer) {
        ei.is_remote = true;
        ei.peer_name = *peer;
        ei.peer_url = aggregation_mgr_->get_peer_url(*peer);
      }
      ei.peer_targets = peer_targets_of(entity);
    }
    // Check plugin ownership (only if not already a remote entity)
    if (!ei.is_remote) {
      auto * pmgr = services_.plugin_manager();
      if (pmgr) {
        auto owner = pmgr->get_entity_owner(ei.sovd_type(), ei.id);
        if (owner) {
          ei.is_plugin = true;
          ei.plugin_name = *owner;
        }
      }
    }
  };

  // If expected_type is specified, search ONLY in that collection
  // This prevents ID collisions (e.g., Area "powertrain" vs Component "powertrain")
  if (expected_type != SovdEntityType::UNKNOWN) {
    switch (expected_type) {
      case SovdEntityType::COMPONENT:
        if (auto component = cache.get_component(entity_id)) {
          info.type = EntityType::COMPONENT;
          info.namespace_path = component->namespace_path;
          info.fqn = component->fqn;
          info.id_field = "component_id";
          info.error_name = "Component";
          apply_routing(info, *component);
          return info;
        }
        break;

      case SovdEntityType::APP:
        if (auto app = cache.get_app(entity_id)) {
          info.type = EntityType::APP;
          auto fqn = app->effective_fqn();
          info.namespace_path = fqn;
          info.fqn = fqn;
          info.id_field = "app_id";
          info.error_name = "App";
          apply_routing(info, *app);
          return info;
        }
        break;

      case SovdEntityType::AREA:
        if (auto area = cache.get_area(entity_id)) {
          info.type = EntityType::AREA;
          info.namespace_path = area->namespace_path;
          info.fqn = area->namespace_path;
          info.id_field = "area_id";
          info.error_name = "Area";
          apply_routing(info, *area);
          return info;
        }
        break;

      case SovdEntityType::FUNCTION:
        if (auto func = cache.get_function(entity_id)) {
          info.type = EntityType::FUNCTION;
          info.namespace_path = "";
          info.fqn = "";
          info.id_field = "function_id";
          info.error_name = "Function";
          apply_routing(info, *func);
          return info;
        }
        break;

      case SovdEntityType::SERVER:
      case SovdEntityType::UNKNOWN:
      default:
        break;
    }
    // Not found in expected collection
    info.type = EntityType::UNKNOWN;
    info.error_name = "Entity";
    return info;
  }

  // No expected_type specified - search all collections in order (legacy behavior)
  // Search components first (O(1) lookup)
  if (auto component = cache.get_component(entity_id)) {
    info.type = EntityType::COMPONENT;
    info.namespace_path = component->namespace_path;
    info.fqn = component->fqn;
    info.id_field = "component_id";
    info.error_name = "Component";
    apply_routing(info, *component);
    return info;
  }

  // Search apps (O(1) lookup)
  if (auto app = cache.get_app(entity_id)) {
    info.type = EntityType::APP;
    auto fqn = app->effective_fqn();
    info.namespace_path = fqn;
    info.fqn = fqn;
    info.id_field = "app_id";
    info.error_name = "App";
    apply_routing(info, *app);
    return info;
  }

  // Search areas (O(1) lookup)
  if (auto area = cache.get_area(entity_id)) {
    info.type = EntityType::AREA;
    info.namespace_path = area->namespace_path;  // Use area's namespace for fault filtering
    info.fqn = area->namespace_path;
    info.id_field = "area_id";
    info.error_name = "Area";
    apply_routing(info, *area);
    return info;
  }

  // Search functions (O(1) lookup)
  if (auto func = cache.get_function(entity_id)) {
    info.type = EntityType::FUNCTION;
    info.namespace_path = "";
    info.fqn = "";
    info.id_field = "function_id";
    info.error_name = "Function";
    apply_routing(info, *func);
    return info;
  }

  // Not found - return UNKNOWN type
  info.type = EntityType::UNKNOWN;
  info.error_name = "Entity";
  return info;
}

tl::expected<void, ErrorInfo> HandlerContext::validate_collection_access_typed(const EntityInfo & entity,
                                                                               ResourceCollection collection) {
  auto caps = EntityCapabilities::for_type(entity.sovd_type());
  if (caps.supports_collection(collection)) {
    return {};
  }
  ErrorInfo err;
  err.code = ERR_COLLECTION_NOT_SUPPORTED;
  err.message = entity.error_name + " entities do not support " + to_string(collection) + " collection";
  err.http_status = 400;
  err.params = json{{"entity_id", entity.id}, {"collection", to_string(collection)}};
  return tl::unexpected(std::move(err));
}

tl::expected<void, ErrorInfo> HandlerContext::validate_lock_access(const http::TypedRequest & req,
                                                                   const EntityInfo & entity,
                                                                   const std::string & collection) {
  return validate_lock_access(req, entity.sovd_type(), entity.id, collection);
}

tl::expected<void, ErrorInfo> HandlerContext::validate_lock_access(const http::TypedRequest & req,
                                                                   const std::string & entity_id,
                                                                   const std::string & collection) {
  // Of the entities that hold this id, the first in the cache's order stands
  // for them: for the shared collections check_lock_access() checks them all.
  const auto types = services_.entity_cache().entity_types_of(entity_id);
  return validate_lock_access(req, types.empty() ? SovdEntityType::APP : types.front(), entity_id, collection);
}

tl::expected<void, ErrorInfo> HandlerContext::validate_lock_access(const http::TypedRequest & req,
                                                                   SovdEntityType entity_type,
                                                                   const std::string & entity_id,
                                                                   const std::string & collection) {
  // Phase 1: If locking disabled, allow all access.
  auto * lock_mgr = services_.lock_manager();
  if (!lock_mgr) {
    return {};
  }

  // Phase 2: Extract client_id from X-Client-Id header. TypedRequest::header
  // returns nullopt when the header is missing; LockManager::check_access
  // historically received the empty-string fall-back, so we preserve that.
  auto client_id_opt = req.header("X-Client-Id");
  std::string client_id = client_id_opt.value_or(std::string{});

  // Phase 3: Check lock access.
  const auto result = check_lock_access(entity_type, entity_id, client_id, collection);
  if (result.allowed) {
    return {};
  }

  ErrorInfo err;
  err.http_status = 409;
  err.message = result.denied_reason;
  if (result.denied_code == "lock-required") {
    err.code = ERR_INVALID_REQUEST;
    err.params = json{{"details", "A lock must be held to modify this resource collection"},
                      {"entity_id", entity_id},
                      {"collection", collection}};
  } else {
    err.code = ERR_LOCK_BROKEN;
    err.params = json{{"entity_id", entity_id}, {"collection", collection}};
    if (!result.denied_by_lock_id.empty()) {
      err.params["lock_id"] = result.denied_by_lock_id;
    }
  }
  return tl::unexpected(std::move(err));
}

LockAccessResult HandlerContext::check_lock_access(SovdEntityType entity_type, const std::string & entity_id,
                                                   const std::string & client_id,
                                                   const std::string & collection) const {
  auto * lock_mgr = services_.lock_manager();
  if (!lock_mgr) {
    return LockAccessResult{true, "", "", ""};
  }
  // Bulk data and log configuration are stored by id alone, and a fault
  // reported under an id is listed on the external entities of that id, so the
  // entities that share an id share them: a lock on any of those entities
  // guards them, and meets a lock requirement of each of them.
  if (collection != "bulk-data" && collection != "logs" && collection != "faults") {
    return lock_mgr->check_access(entity_type, entity_id, client_id, collection);
  }
  std::vector<SovdEntityType> types{entity_type};
  for (auto type : services_.entity_cache().entity_types_of(entity_id)) {
    if (type != entity_type) {
      types.push_back(type);
    }
  }
  return lock_mgr->check_shared_access(types, entity_id, client_id, collection);
}

namespace {

using http::detail::tl_forward_response;

/// `path` as sent to the peer `entity` is routed to: the entity it names is
/// named by the id that peer knows it by. That id is read off the entity's
/// recorded rename (its peer targets), so an entity this gateway renamed on
/// collision is asked for under its original id and a peer's own entity
/// whose id merely starts with `<peer>__` under that id.
std::string path_on_peer(const std::string & path, const EntityInfo & entity) {
  auto segment = locate_entity_segment(path);
  if (segment && path.compare(segment->id_pos, segment->id_len, entity.id) != 0) {
    // A nested route names the entity in its child segment; the parent stays as served.
    segment = locate_nested_entity_segment(path, *segment);
  }
  if (!segment || path.compare(segment->id_pos, segment->id_len, entity.id) != 0) {
    return path;
  }
  for (const auto & target : entity.peer_targets) {
    if (target.peer == entity.peer_name) {
      return with_entity_id(path, *segment, target.id);
    }
  }
  return path;
}

/// `peer_path` with the member half of a configuration id
/// (`<entity>/configurations/<member>:<name>`) named by the id `entity`'s peer
/// knows the member by. A forwarded configuration list names the member by its
/// served id (rewrite_resource_to_served_ids), and the peer splits the id
/// against the members of the entity. Only an Area, a Component or a Function
/// has members; a half that names no member of `entity` routed to that peer is
/// part of the parameter's name and goes as it came.
std::string configuration_on_peer(const std::string & peer_path, const EntityInfo & entity,
                                  const ThreadSafeEntityCache & cache) {
  if (entity.type != EntityType::AREA && entity.type != EntityType::COMPONENT && entity.type != EntityType::FUNCTION) {
    return peer_path;
  }
  auto segment = locate_entity_segment(peer_path);
  if (segment) {
    if (auto nested = locate_nested_entity_segment(peer_path, *segment)) {
      segment = nested;
    }
  }
  static constexpr std::string_view kConfigurations = "/configurations/";
  if (!segment || !segment->has_subpath ||
      peer_path.compare(segment->id_pos + segment->id_len, kConfigurations.size(), kConfigurations) != 0) {
    return peer_path;
  }
  const size_t member_pos = segment->id_pos + segment->id_len + kConfigurations.size();
  const size_t colon = peer_path.find(':', member_pos);
  if (colon == std::string::npos) {
    return peer_path;
  }
  const std::string member = peer_path.substr(member_pos, colon - member_pos);
  if (!validate_entity_id(member)) {
    return peer_path;
  }
  // The half names a member by its id only: an App and a Component of `entity`
  // may share it, and each is read as its own type, the App first.
  const auto members = cache.get_members(entity.sovd_type(), entity.id);
  const auto is_member = [&members, &member](SovdEntityType type) {
    return std::find(members.begin(), members.end(), MemberRef{type, member}) != members.end();
  };
  // routed_to is the peer the merge routes the entity to (find_owning_peer).
  const std::string & peer = entity.peer_name;
  std::string on_peer;
  if (auto app = is_member(SovdEntityType::APP) ? cache.get_app(member) : std::nullopt; app && app->routed_to == peer) {
    on_peer = peer_entity_id(*app, peer);
  } else if (auto component = is_member(SovdEntityType::COMPONENT) ? cache.get_component(member) : std::nullopt;
             component && component->routed_to == peer) {
    on_peer = peer_entity_id(*component, peer);
  }
  if (on_peer.empty() || on_peer == member) {
    return peer_path;
  }
  return peer_path.substr(0, member_pos) + on_peer + peer_path.substr(colon);
}

/// The body `req` goes to the peer `entity` is routed to with, when it is not
/// the one the client sent. The `resource` of a trigger or a cyclic
/// subscription it creates (`POST <entity>/triggers`,
/// `POST <entity>/cyclic-subscriptions`) is an entity URI the peer requires to
/// name the entity of its route, so it names the entity by the id that peer
/// knows it by (path_on_peer). std::nullopt when the body goes as it came.
std::optional<std::string> body_on_peer(const httplib::Request & req, const EntityInfo & entity) {
  if (req.method != "POST") {
    return std::nullopt;
  }
  const std::string route = without_route_trailing_slash(req.path);
  const auto segment = locate_entity_segment(route);
  if (!segment || !segment->has_subpath) {
    return std::nullopt;
  }
  const std::string_view collection = std::string_view(route).substr(segment->id_pos + segment->id_len + 1);
  if (collection != "triggers" && collection != "cyclic-subscriptions") {
    return std::nullopt;
  }
  // Judged before it is parsed: serializing a deep body recurses once per level.
  if (judge_peer_json(req.body) != PeerJsonShape::kAcceptable) {
    return std::nullopt;
  }
  auto body = json::parse(req.body, nullptr, false);
  if (!body.is_object() || !body.contains("resource") || !body["resource"].is_string()) {
    return std::nullopt;
  }
  const std::string resource = body["resource"].get<std::string>();
  std::string resource_on_peer = path_on_peer(resource, entity);
  if (resource_on_peer == resource) {
    return std::nullopt;
  }
  body["resource"] = std::move(resource_on_peer);
  return body.dump();
}

/// The `type` an entity detail of the collection `type` names itself by.
std::string route_type_name(SovdEntityType type) {
  switch (type) {
    case SovdEntityType::AREA:
      return "area";
    case SovdEntityType::COMPONENT:
      return "component";
    case SovdEntityType::APP:
      return "app";
    case SovdEntityType::FUNCTION:
      return "function";
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
      break;
  }
  return "";
}

/// Replace a forwarded answer with a 502 saying why it is not served. The peer
/// answered, and the same request gets the same answer, so the code is
/// x-medkit-peer-invalid-response: x-medkit-peer-unavailable says nothing
/// answered, which a client retries. The peer's headers that describe its body
/// go with it.
void refuse_forwarded_answer(httplib::Response & res, const std::string & message) {
  for (const char * header : {"ETag", "Cache-Control", "Last-Modified", "Location", "X-Medkit-Local-Only"}) {
    res.headers.erase(header);
  }
  json error_body;
  error_body["error_code"] = ERR_VENDOR_ERROR;
  error_body["vendor_code"] = ERR_X_MEDKIT_PEER_INVALID_RESPONSE;
  error_body["message"] = message;
  res.status = 502;
  res.set_content(error_body.dump(), "application/json");
}

/// refuse_forwarded_answer for a discovery response: `what` the body does,
/// after the peer's name.
void refuse_forwarded_discovery(httplib::Response & res, const std::string & peer, const std::string & what) {
  refuse_forwarded_answer(res, "Discovery response from peer '" + peer + "' " + what + " and is not served");
}

/// Remove from a capability array the entries of resources that are off here.
/// True when anything was removed; the array is left as it was otherwise.
bool drop_unserved_capabilities(nlohmann::json & caps, const ResourceSwitches & switches) {
  if (!caps.is_array()) {
    return false;
  }
  nlohmann::json kept = nlohmann::json::array();
  for (const auto & cap : caps) {
    const auto name = cap.is_object() ? cap.find("name") : cap.end();
    if (name != cap.end() && name->is_string() && !switches.on(name->get<std::string>())) {
      continue;
    }
    // A copy: `caps` is kept as it is when nothing is dropped.
    kept.push_back(cap);
  }
  if (kept.size() == caps.size()) {
    return false;
  }
  caps = std::move(kept);
  return true;
}

/// Remove from a forwarded entity detail what this gateway does not serve: a
/// `capabilities` entry and a link field for each resource that is off here,
/// also in `x-medkit.capabilities`, the copy a Component detail carries.
/// The peer may serve it, but the request for it reaches this gateway first,
/// and this gateway answers it 404. True when anything was removed.
bool drop_unserved_resources(nlohmann::json & body, const ResourceSwitches & switches) {
  if (!switches.any_off() || !body.is_object()) {
    return false;
  }
  bool dropped = false;
  for (const auto & name : switches.off()) {
    dropped = body.erase(name) > 0 || dropped;
  }
  for (const char * part_of_data : {"data-categories", "data-groups"}) {
    if (!switches.on(part_of_data)) {
      dropped = body.erase(part_of_data) > 0 || dropped;
    }
  }
  if (const auto caps = body.find("capabilities"); caps != body.end()) {
    dropped = drop_unserved_capabilities(*caps, switches) || dropped;
  }
  if (const auto x_medkit = body.find("x-medkit"); x_medkit != body.end() && x_medkit->is_object()) {
    if (const auto caps = x_medkit->find("capabilities"); caps != x_medkit->end()) {
      dropped = drop_unserved_capabilities(*caps, switches) || dropped;
    }
  }
  return dropped;
}

/// A discovery response `peer` answered for a forwarded GET, with every entity
/// it names named by the id this gateway serves it under, and attributed as
/// this gateway attributes it (its x-medkit source and contributors, not the
/// peer's own, which name the peer "local"). The peer describes
/// its own tree in its own ids, and an entity this gateway renamed on
/// collision is another entity here under the peer's id, so its self link,
/// resource links and relationships would lead a client following them to the
/// wrong entity. A response whose body changes loses the peer's ETag, which
/// describes the body the peer sent.
///
/// A body nested deeper than kMaxPeerJsonDepth, or holding more than
/// kMaxPeerJsonValues values, is refused (502), not passed through: it cannot
/// be walked safely or parsed cheaply, and served untranslated it would name
/// entities by the peer's ids as if they were this gateway's, which is the
/// answer the rewrite exists to prevent. No discovery response comes near
/// either bound, so only a broken or hostile peer is refused. The text is
/// judged before it is parsed, so no deep or huge value is built. So is a body
/// whose rewrite would add more than kMaxServedIdRewriteGrowth bytes: one that
/// names a renamed entity in far more objects than its size accounts for.
///
/// The detail of an entity, `peer_path` without a resource after the id (the
/// trailing slash every route accepts is none), has to describe the entity it
/// was asked for: an `id` other than the peer's id
/// for it, or a `type` other than the route's - a `type` that is not a string
/// included - is refused (502). Served, a detail of the peer's App `sensor`
/// saying it is App `admin` would present as this gateway's account of
/// whichever entity holds `admin` here. A detail that names no type is of the
/// route's, and its `id` and `name` are rewritten as that type's. The id and
/// type the peer said go into the message through quote_peer_text.
void rewrite_forwarded_discovery(const std::string & peer_path, const std::string & peer, const std::string & peer_url,
                                 httplib::Response & res, const std::shared_ptr<const PeerIdIndex> & peer_ids,
                                 const ResourceSwitches & switches) {
  if (const auto shape = judge_peer_json(res.body); shape != PeerJsonShape::kAcceptable) {
    refuse_forwarded_discovery(res, peer, describe_peer_json_shape(shape));
    return;
  }
  auto body = nlohmann::json::parse(res.body, nullptr, false);
  if (body.is_discarded()) {
    return;
  }
  std::optional<SovdEntityType> detail_type;
  const std::string peer_route = without_route_trailing_slash(peer_path);
  if (const auto segment = locate_entity_segment(peer_route); segment && !segment->has_subpath) {
    const std::string asked = peer_route.substr(segment->id_pos, segment->id_len);
    const auto id = body.is_object() ? body.find("id") : body.end();
    const std::string said = id != body.end() && id->is_string() ? id->get<std::string>() : std::string{};
    if (said != asked) {
      refuse_forwarded_discovery(res, peer,
                                 said.empty() ? "names no entity for '" + asked + "'"
                                              : "describes entity '" + quote_peer_text(said) + "' rather than the '" +
                                                    asked + "' it was asked for");
      return;
    }
    const auto type = body.find("type");
    if (type != body.end() && !type->is_string()) {
      refuse_forwarded_discovery(res, peer,
                                 "describes '" + asked + "' with a type that is not a string, not as '" +
                                     route_type_name(segment->type) + "'");
      return;
    }
    if (type != body.end() && type->get<std::string>() != route_type_name(segment->type)) {
      refuse_forwarded_discovery(res, peer,
                                 "describes '" + asked + "' as '" + quote_peer_text(type->get<std::string>()) +
                                     "' rather than '" + route_type_name(segment->type) + "'");
      return;
    }
    detail_type = segment->type;
  }
  const bool dropped = detail_type && drop_unserved_resources(body, switches);
  // The items of a relationship collection are of the type the relationship
  // lists when they name none the walk recognizes.
  switch (rewrite_to_served_ids(body, peer, peer_url, peer_ids, detail_type, relationship_items(peer_path))) {
    case ServedIdRewrite::kUnchanged:
      if (!dropped) {
        return;
      }
      break;
    case ServedIdRewrite::kTooDeep:
      refuse_forwarded_discovery(res, peer, describe_peer_json_shape(PeerJsonShape::kTooDeep));
      return;
    case ServedIdRewrite::kTooLarge:
      refuse_forwarded_discovery(res, peer,
                                 "would grow by more than " + std::to_string(kMaxServedIdRewriteGrowth) +
                                     " bytes when named by the IDs served here");
      return;
    case ServedIdRewrite::kRewritten:
      break;
  }
  auto content_type = res.get_header_value("Content-Type");
  res.set_content(body.dump(), content_type.empty() ? "application/json" : content_type);
  res.headers.erase("ETag");
}

/// The `Location` `peer` answered a forwarded request with, naming the entity
/// it addresses by the id this gateway serves it under (served_entity_uri),
/// read against `peer_ids`, the index of the generation the forward was
/// resolved in. The peer builds it from the route it received, which names
/// the entity by the peer's id: for an entity this gateway renamed on
/// collision that id is the local namesake's here, and an async execution or
/// a lock followed through it would be looked up on the wrong entity. A
/// `Location` naming an entity this gateway does not serve is removed.
void translate_forwarded_location(httplib::Response & res, const std::string & peer, const std::string & peer_url,
                                  const std::shared_ptr<const PeerIdIndex> & peer_ids) {
  if (!res.has_header("Location")) {
    return;
  }
  const auto location = res.get_header_value("Location");
  auto served = served_entity_uri(peer_ids, peer, peer_url, location);
  if (served && *served == location) {
    return;
  }
  res.headers.erase("Location");
  if (served) {
    res.set_header("Location", *served);
  }
}

/// True for a route under an entity's `bulk-data`, the entity of a nested
/// route (`/components/<parent>/subcomponents/<child>/bulk-data/...`) included.
bool is_bulk_data_route(const std::string & path) {
  auto segment = locate_entity_segment(path);
  if (segment) {
    if (auto nested = locate_nested_entity_segment(path, *segment)) {
      segment = nested;
    }
  }
  if (!segment || !segment->has_subpath) {
    return false;
  }
  static constexpr std::string_view kBulkData = "/bulk-data";
  const std::string_view rest = std::string_view(path).substr(segment->id_pos + segment->id_len);
  return rest.substr(0, kBulkData.size()) == kBulkData &&
         (rest.size() == kBulkData.size() || rest[kBulkData.size()] == '/');
}

/// The answer `peer` gave to a forwarded request on a resource route, sent to
/// `peer_path` there, with the fields that name an entity naming it by the id
/// this gateway serves it under (rewrite_resource_to_served_ids lists them).
/// By the peer's id, an entity this gateway renamed on collision is the local
/// namesake here. Only a JSON body is read (is_json_media_type), and under
/// `bulk-data` only an error: a download is the peer's file, which may itself
/// be JSON. A body past kMaxPeerJsonDepth or kMaxPeerJsonValues cannot be
/// parsed and serialized safely, and a large ROS message value, an image read,
/// is an answer that reaches them: its fields are rewritten in its text
/// (rewrite_resource_text_to_served_ids), and its payload is passed on as
/// sent. One whose rewrite would add more than kMaxServedIdRewriteGrowth is
/// refused (502). A rewritten body loses the peer's ETag.
void rewrite_forwarded_resource(const std::string & peer_path, const std::string & peer, const std::string & peer_url,
                                httplib::Response & res, const std::shared_ptr<const PeerIdIndex> & peer_ids) {
  const auto content_type = res.get_header_value("Content-Type");
  if (!is_json_media_type(content_type) || (res.status < 400 && is_bulk_data_route(peer_path))) {
    return;
  }
  auto rewrite = ServedIdRewrite::kUnchanged;
  if (judge_peer_json(res.body) != PeerJsonShape::kAcceptable) {
    rewrite = rewrite_resource_text_to_served_ids(res.body, peer_path, res.status, peer, peer_url, peer_ids);
  } else {
    auto body = nlohmann::json::parse(res.body, nullptr, false);
    if (body.is_discarded()) {
      return;
    }
    rewrite = rewrite_resource_to_served_ids(body, peer_path, res.status, peer, peer_url, peer_ids);
    if (rewrite == ServedIdRewrite::kRewritten) {
      res.set_content(body.dump(), content_type);
    }
  }
  switch (rewrite) {
    case ServedIdRewrite::kUnchanged:
    case ServedIdRewrite::kTooDeep:
      return;
    case ServedIdRewrite::kTooLarge:
      refuse_forwarded_answer(res, "Response from peer '" + peer + "' would grow by more than " +
                                       std::to_string(kMaxServedIdRewriteGrowth) +
                                       " bytes when named by the IDs served here and is not served");
      return;
    case ServedIdRewrite::kRewritten:
      res.headers.erase("ETag");
      return;
  }
}

/// A forwarded fault detail without the snapshots this gateway cannot serve:
/// with bulk-data off here, a rosbag snapshot's `bulk_data_uri` answers 404 at
/// this gateway, so the snapshot is dropped, as for a local fault.
/// Only a JSON object with `environment_data.snapshots` is read.
void drop_unserved_snapshots(httplib::Response & res, const ResourceSwitches & switches) {
  if (switches.on("bulk-data") || res.status >= 400 || !is_json_media_type(res.get_header_value("Content-Type")) ||
      judge_peer_json(res.body) != PeerJsonShape::kAcceptable) {
    return;
  }
  auto body = nlohmann::json::parse(res.body, nullptr, false);
  if (!body.is_object()) {
    return;
  }
  const auto env = body.find("environment_data");
  if (env == body.end() || !env->is_object()) {
    return;
  }
  const auto snapshots = env->find("snapshots");
  if (snapshots == env->end() || !snapshots->is_array()) {
    return;
  }
  nlohmann::json kept = nlohmann::json::array();
  for (const auto & snapshot : *snapshots) {
    if (snapshot.is_object() && snapshot.contains("bulk_data_uri")) {
      continue;
    }
    kept.push_back(snapshot);
  }
  if (kept.size() == snapshots->size()) {
    return;
  }
  *snapshots = std::move(kept);
  res.set_content(body.dump(), res.get_header_value("Content-Type"));
  res.headers.erase("ETag");
}

/// A route of a watcher collection (`cyclic-subscriptions`, `triggers`) of an
/// entity: the list, `<entity>/<collection>`, or one watcher,
/// `<entity>/<collection>/<id>` and its `/events`.
struct WatcherRoute {
  std::string collection;
  /// Empty for the list.
  std::string id;
  /// The path of the watcher's detail, `<entity>/<collection>/<id>` (no `/events`).
  std::string detail_path;
};

/// The watcher route `path` is, if it is one. The segment two before the
/// collection must be an entity type, so an entity whose id is `triggers`
/// (`/apps/triggers`) is not taken for a list.
std::optional<WatcherRoute> watcher_route(const std::string & path) {
  std::vector<std::string> segments;
  size_t start = 0;
  while (start <= path.size()) {
    const size_t slash = path.find('/', start);
    const size_t end = slash == std::string::npos ? path.size() : slash;
    if (end > start) {
      segments.push_back(path.substr(start, end - start));
    }
    if (slash == std::string::npos) {
      break;
    }
    start = slash + 1;
  }
  static const std::unordered_set<std::string> entity_types = {"areas",         "subareas", "components",
                                                               "subcomponents", "apps",     "functions"};
  auto is_watcher_collection = [](const std::string & segment) {
    return segment == "cyclic-subscriptions" || segment == "triggers";
  };
  const size_t n = segments.size();
  auto at = [&](size_t from_end) -> const std::string & {
    return segments[n - 1 - from_end];
  };
  auto route_at = [&](size_t collection_from_end) -> std::optional<WatcherRoute> {
    if (n < collection_from_end + 3 || !is_watcher_collection(at(collection_from_end)) ||
        entity_types.count(at(collection_from_end + 2)) == 0) {
      return std::nullopt;
    }
    WatcherRoute route;
    route.collection = at(collection_from_end);
    if (collection_from_end > 0) {
      route.id = at(collection_from_end - 1);
      const size_t cut = collection_from_end == 2 ? path.rfind('/') : std::string::npos;
      route.detail_path = path.substr(0, cut);
    }
    return route;
  };
  if (auto list = route_at(0)) {
    return list;
  }
  if (auto one = route_at(1)) {
    return one;
  }
  if (n > 0 && at(0) == "events") {
    return route_at(2);
  }
  return std::nullopt;
}

/// True when `watcher`, a subscription or trigger as a peer lists it, observes
/// a resource that is off on this gateway (its `observed_resource` names the
/// collection).
bool watches_unserved(const nlohmann::json & watcher, const ResourceSwitches & switches) {
  if (!watcher.is_object()) {
    return false;
  }
  const auto observed = watcher.find("observed_resource");
  if (observed == watcher.end() || !observed->is_string()) {
    return false;
  }
  const auto parsed = handlers::TriggerHandlers::parse_resource_uri(observed->get<std::string>());
  return parsed && !parsed->collection.empty() && !switches.on(parsed->collection);
}

/// A forwarded watcher list without the watchers of resources that are off on
/// this gateway: their routes answer 404 here (see
/// HandlerContext::validate_entity_for_route), so they are not listed either.
void drop_unserved_watchers(httplib::Response & res, const ResourceSwitches & switches) {
  if (res.status != 200 || !is_json_media_type(res.get_header_value("Content-Type")) ||
      judge_peer_json(res.body) != PeerJsonShape::kAcceptable) {
    return;
  }
  auto body = nlohmann::json::parse(res.body, nullptr, false);
  if (!body.is_object()) {
    return;
  }
  const auto items = body.find("items");
  if (items == body.end() || !items->is_array()) {
    return;
  }
  nlohmann::json kept = nlohmann::json::array();
  for (const auto & item : *items) {
    if (!watches_unserved(item, switches)) {
      kept.push_back(item);
    }
  }
  if (kept.size() == items->size()) {
    return;
  }
  *items = std::move(kept);
  res.set_content(body.dump(), res.get_header_value("Content-Type"));
  res.headers.erase("ETag");
}

/// The answer `peer` gave to the forward of `req`, sent to `peer_path` there,
/// made this gateway's: a discovery response (a GET of a discovery route
/// answered 200) through rewrite_forwarded_discovery, any other answer through
/// rewrite_forwarded_resource, and the `Location` through
/// translate_forwarded_location. `peer_url` is the peer's base URL: an
/// absolute URI is the peer's entity URI only on its scheme, host and port.
void serve_forwarded_answer(const httplib::Request & req, const std::string & peer_path, const std::string & peer,
                            const std::string & peer_url, httplib::Response & res,
                            const std::shared_ptr<const PeerIdIndex> & peer_ids, const ResourceSwitches & switches) {
  if (req.method == "GET" && res.status == 200 && is_discovery_route(req.path)) {
    rewrite_forwarded_discovery(peer_path, peer, peer_url, res, peer_ids, switches);
  } else {
    if (req.method == "GET" && switches.any_off()) {
      if (const auto route = watcher_route(req.path); route && route->id.empty()) {
        drop_unserved_watchers(res, switches);
      }
    }
    rewrite_forwarded_resource(peer_path, peer, peer_url, res, peer_ids);
    // Only a fault detail carries rosbag snapshots; every other answer is passed on unchanged.
    if (req.method == "GET" && req.path.find("/faults/") != std::string::npos) {
      drop_unserved_snapshots(res, switches);
    }
  }
  translate_forwarded_location(res, peer, peer_url, peer_ids);
}

constexpr std::array<const char *, 4> kForwardedCollections = {"data", "operations", "configurations", "faults"};

bool is_forwarded_collection(const std::string & family) {
  return std::any_of(kForwardedCollections.begin(), kForwardedCollections.end(), [&](const char * name) {
    return family == name;
  });
}

/// The entity types a relation list names, by the family of the list.
std::vector<const char *> relation_targets(const std::string & entity_type, const std::string & family) {
  if (family == "subareas" || family == "belongs-to") {
    return {"areas"};
  }
  if (family == "components" || family == "contains" || family == "subcomponents" || family == "is-located-on") {
    return {"components"};
  }
  if (family == "hosts") {
    return entity_type == "functions" ? std::vector<const char *>{"apps", "components"}
                                      : std::vector<const char *>{"apps"};
  }
  if (family == "depends-on") {
    return {entity_type == "apps" ? "apps" : "components"};
  }
  return {};
}

std::string item_key(const json & item, const char * id_key) {
  if (item.is_string()) {
    return item.get<std::string>();
  }
  if (item.is_object()) {
    return item.value(id_key, std::string());
  }
  return std::string();
}

/// Cuts a list-level array of names down to the ones in `shown`.
void keep_in_array(json & body, const char * key, const std::unordered_set<std::string> & shown) {
  if (!body.contains(key) || !body[key].is_array()) {
    return;
  }
  json kept = json::array();
  for (const auto & name : body[key]) {
    if (name.is_string() && shown.count(name.get<std::string>()) != 0) {
      kept.push_back(name);
    }
  }
  if (kept.empty()) {
    body.erase(key);
  } else {
    body[key] = std::move(kept);
  }
}

/// Filters the list of a collection a peer answered, by the view of this gateway. False when the
/// list has an element without a usable ID and the caller does not hold the whole collection.
bool filter_forwarded_collection(const auth::RoleView & view, const std::string & type, const std::string & id,
                                 const std::string & family, json & body) {
  const auth::RolePolicy::Collection collection = view.collection(type, id, family);
  if (collection.holds_all()) {
    return true;
  }
  const char * id_key = family == "faults" ? "fault_code" : "id";
  if (!body.is_object() || !body.contains("items") || !body["items"].is_array()) {
    return false;
  }
  json kept = json::array();
  std::unordered_set<std::string> shown_ids;
  for (const auto & item : body["items"]) {
    const std::string key = item_key(item, id_key);
    if (key.empty()) {
      return false;
    }
    if (collection.reads(key)) {
      kept.push_back(item);
      shown_ids.insert(key);
    }
  }
  body["items"] = std::move(kept);

  json * xm = body.contains("x-medkit") && body["x-medkit"].is_object() ? &body["x-medkit"] : nullptr;
  if (xm == nullptr) {
    return true;
  }
  const int64_t count = static_cast<int64_t>(body["items"].size());
  for (const char * key : {"count", "total_count"}) {
    if (xm->contains(key)) {
      (*xm)[key] = count;
    }
  }

  // Members and nodes named by what is left.
  std::unordered_set<std::string> members;
  std::unordered_set<std::string> nodes;
  std::set<std::pair<std::string, std::string>> shown_parameters;
  const auto add_sources = [&members](const json & sources) {
    if (sources.is_array()) {
      for (const auto & source : sources) {
        if (source.is_string()) {
          members.insert(source.get<std::string>());
        }
      }
    }
  };
  for (const auto & item : body["items"]) {
    if (!item.is_object()) {
      continue;
    }
    // A fault carries its reporting sources at the top level, other items under `x-medkit`.
    if (item.contains("reporting_sources")) {
      add_sources(item["reporting_sources"]);
    }
    if (!item.contains("x-medkit") || !item["x-medkit"].is_object()) {
      continue;
    }
    const auto & item_xm = item["x-medkit"];
    if (item_xm.contains("source") && item_xm["source"].is_string()) {
      members.insert(item_xm["source"].get<std::string>());
    }
    if (item_xm.contains("member_ids")) {
      add_sources(item_xm["member_ids"]);
    }
    if (item_xm.contains("reporting_sources")) {
      add_sources(item_xm["reporting_sources"]);
    }
  }
  if (xm->contains("parameters") && (*xm)["parameters"].is_array()) {
    json kept_parameters = json::array();
    for (const auto & parameter : (*xm)["parameters"]) {
      const std::string name = parameter.is_object() ? parameter.value("name", std::string()) : std::string();
      std::string source;
      std::string node;
      if (parameter.is_object() && parameter.contains("x-medkit") && parameter["x-medkit"].is_object()) {
        source = parameter["x-medkit"].value("source", std::string());
        node = parameter["x-medkit"].value("node", std::string());
      }
      std::string aggregated = name;
      if (!source.empty()) {
        aggregated = source;
        aggregated.append(":").append(name);
      }
      if (name.empty() || shown_ids.count(name) != 0 || shown_ids.count(aggregated) != 0) {
        kept_parameters.push_back(parameter);
        nodes.insert(node);
        if (!source.empty()) {
          members.insert(source);
        }
      }
    }
    (*xm)["parameters"] = std::move(kept_parameters);
  }
  const bool had_sources = xm->contains("aggregation_sources") && (*xm)["aggregation_sources"].is_array();
  for (const char * key : {"source_ids", "aggregation_sources"}) {
    keep_in_array(*xm, key, members);
  }
  if (had_sources) {
    const int64_t sources = xm->contains("aggregation_sources")
                                ? static_cast<int64_t>((*xm)["aggregation_sources"].size())
                                : static_cast<int64_t>(0);
    for (const char * key : {"app_count", "host_count"}) {
      if (xm->contains(key)) {
        (*xm)[key] = sources;
      }
    }
    // Components of an area cannot be told apart from the sources here.
    xm->erase("component_count");
  }
  keep_in_array(*xm, "queried_nodes", nodes);
  // A node that did not answer owns no item that can be told apart here.
  xm->erase("unavailable_nodes");
  xm->erase("failed_nodes");
  if (xm->contains("peer_dropped_items") && (*xm)["peer_dropped_items"].is_array()) {
    json kept_dropped = json::array();
    for (const auto & dropped : (*xm)["peer_dropped_items"]) {
      const std::string source = dropped.is_object() ? dropped.value("source_id", std::string()) : std::string();
      if (source.empty() || collection.reads(source)) {
        kept_dropped.push_back(dropped);
      }
    }
    (*xm)["peer_dropped_items"] = std::move(kept_dropped);
  }
  // Only what this gateway recomputes stays: the rest of the metadata may name a hidden item.
  static const std::set<std::string> kRecomputed = {"count",      "total_count",         "parameters",
                                                    "source_ids", "aggregation_sources", "queried_nodes",
                                                    "app_count",  "host_count",          "peer_dropped_items"};
  for (auto it = xm->begin(); it != xm->end();) {
    it = kRecomputed.count(it.key()) != 0 ? std::next(it) : xm->erase(it);
  }
  return true;
}

/// Filters what a peer answered for a remote entity by the view of this gateway: the entity's
/// capabilities, a relation list and a resource list. False when the answer cannot be filtered.
bool filter_forwarded_response(const auth::RolePolicy & policy, const auth::RoleView & view,
                               const httplib::Request & req, const std::string & type, const std::string & id,
                               httplib::Response & res) {
  if (req.method != "GET") {
    return true;
  }
  const auth::Address address = policy.classify("GET", req.path);
  if (address.kind != auth::AddressKind::kEntity || address.docs) {
    return true;
  }
  const bool relation = !relation_targets(address.entity_type, address.family).empty();
  const bool collection =
      address.resource_id.empty() && !address.family.empty() && is_forwarded_collection(address.family);
  if (!address.family.empty() && !relation && !collection) {
    return true;
  }
  json body = json::parse(res.body, nullptr, false);
  if (res.status != 200) {
    // An answer of a collection the caller does not hold whole keeps its status and the code of a
    // JSON error, and says nothing else: its text may name hidden members and nodes.
    if (collection && !view.collection(type, id, address.family).holds_all()) {
      json scrubbed = json::object();
      if (body.is_object() && body.contains("error_code")) {
        scrubbed["error_code"] = body["error_code"];
      }
      scrubbed["message"] = "The request failed";
      for (const char * header : {"content-type", "etag", "last-modified"}) {
        res.headers.erase(header);
      }
      res.set_content(scrubbed.dump(), "application/json");
    }
    return true;
  }
  if (body.is_discarded() || !body.is_object()) {
    // What cannot be read cannot be filtered.
    return false;
  }

  if (address.family.empty()) {
    const auto keep = [&](json & capabilities) {
      if (!capabilities.is_array()) {
        return;
      }
      json kept = json::array();
      for (const auto & capability : capabilities) {
        const std::string name = capability.is_object() ? capability.value("name", std::string()) : std::string();
        if (!name.empty() && view.sees_family(type, id, name)) {
          kept.push_back(capability);
        }
      }
      capabilities = std::move(kept);
    };
    if (body.contains("capabilities")) {
      keep(body["capabilities"]);
    }
    if (body.contains("x-medkit") && body["x-medkit"].is_object() && body["x-medkit"].contains("capabilities")) {
      keep(body["x-medkit"]["capabilities"]);
    }
    // A function names its hosts: only those the role sees stay.
    if (address.entity_type == "functions" && body.contains("x-medkit") && body["x-medkit"].is_object() &&
        body["x-medkit"].contains("hosts")) {
      json & hosts = body["x-medkit"]["hosts"];
      json kept = json::array();
      if (hosts.is_array()) {
        for (const auto & host : hosts) {
          const std::string local = host.is_string() ? host.get<std::string>() : std::string();
          if (!local.empty() && (view.sees_entity("apps", local) || view.sees_entity("components", local))) {
            kept.push_back(local);
          }
        }
      }
      if (kept.empty()) {
        body["x-medkit"].erase("hosts");
      } else {
        hosts = std::move(kept);
      }
    }
  } else if (relation) {
    if (!body.contains("items") || !body["items"].is_array()) {
      return true;
    }
    const auto targets = relation_targets(address.entity_type, address.family);
    json kept = json::array();
    for (const auto & item : body["items"]) {
      const std::string key = item_key(item, "id");
      const bool shown = !key.empty() && std::any_of(targets.begin(), targets.end(), [&](const char * target) {
        return view.sees_entity(target, key);
      });
      if (shown) {
        kept.push_back(item);
      }
    }
    body["items"] = std::move(kept);
    if (body.contains("x-medkit") && body["x-medkit"].is_object()) {
      for (const char * count : {"count", "total_count"}) {
        if (body["x-medkit"].contains(count)) {
          body["x-medkit"][count] = static_cast<int64_t>(body["items"].size());
        }
      }
    }
  } else if (!filter_forwarded_collection(view, type, id, address.family, body)) {
    return false;
  }
  res.body = body.dump();
  return true;
}

}  // namespace

tl::expected<std::optional<HandlerContext::Caller>, ErrorInfo>
HandlerContext::caller(const http::TypedRequest & req) const {
  if (auth_manager_ == nullptr || !auth_config_.enabled) {
    return std::nullopt;
  }
  const auth::RolePolicy * policy = auth_manager_->role_policy();
  if (policy == nullptr || policy->is_default()) {
    return std::nullopt;
  }
  const auto header = req.header("Authorization");
  const auto token = header ? AuthMiddleware::extract_bearer_token(*header) : std::nullopt;
  if (!token) {
    return tl::make_unexpected(rbac_refusal(401, "Missing or malformed Authorization header"));
  }
  const auto validation = auth_manager_->validate_token(*token);
  if (!validation.valid || !validation.claims) {
    return tl::make_unexpected(rbac_refusal(401, validation.error));
  }
  return Caller{validation.claims->role, policy->narrowed(validation.claims->role)};
}

tl::expected<auth::RoleView, ErrorInfo> HandlerContext::view(const http::TypedRequest & req) const {
  if (auth_manager_ == nullptr || !auth_config_.enabled) {
    return auth::RoleView();
  }
  const auth::RolePolicy * policy = auth_manager_->role_policy();
  if (policy == nullptr || !policy->hide_inaccessible()) {
    return auth::RoleView();
  }
  const auto who = caller(req);
  if (!who) {
    return tl::make_unexpected(who.error());
  }
  if (!who->has_value()) {
    return auth::RoleView();
  }
  // The decision of this request may already have read the tree; filter with that state.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const void * request_id = &req.raw_for_framework();
#pragma GCC diagnostic pop
  return auth::RoleView(*policy, (*who)->role, &services_.entity_cache(), auth_manager_->request_view(request_id));
}

http::ValidatorResult<EntityInfo> HandlerContext::validate_entity_for_route(const http::TypedRequest & req,
                                                                            const std::string & entity_id,
                                                                            RetainedAccess retained) const {
  using ErrorVariant = std::variant<ErrorInfo, http::Forwarded>;

  // Step 1: Validate entity ID format.
  auto validation_result = validate_entity_id(entity_id);
  if (!validation_result) {
    ErrorInfo err;
    err.code = ERR_INVALID_PARAMETER;
    err.message = "Invalid entity ID";
    err.http_status = 400;
    err.params = json{{"details", validation_result.error()}, {"entity_id", entity_id}};
    return tl::unexpected(ErrorVariant{std::move(err)});
  }

  // Step 2: Get expected type from route path and look up entity. The raw
  // request is accessed through the framework-internal escape hatch on
  // TypedRequest because the path heuristic is part of the framework's
  // route-dispatch layer, not a handler concern. The deprecated-warning
  // suppression is intentional - the framework is the only legitimate caller
  // of raw_for_framework().
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  auto expected_type = extract_entity_type_from_path(raw_req.path);
  // The entity and the peer ID index an answer from its peer is read against
  // come from one cache generation. A refresh replaces both under one lock, so
  // an index that is the same before and after the lookup is the one the
  // entity was published with; a different one means a refresh landed in
  // between, and the lookup is made again. Each retry needs a whole refresh
  // to complete between two reads of a pointer, so the loop ends.
  const auto & cache = services_.entity_cache();
  auto peer_ids = cache.get_peer_id_index();
  auto entity_info = get_entity_info(entity_id, expected_type);
  for (auto latest = cache.get_peer_id_index(); latest != peer_ids; latest = cache.get_peer_id_index()) {
    peer_ids = std::move(latest);
    entity_info = get_entity_info(entity_id, expected_type);
  }
  entity_info.peer_ids = std::move(peer_ids);

  if (entity_info.type == EntityType::UNKNOWN) {
    // Step 3: Check if entity exists in ANY collection (for better error message).
    auto any_entity = get_entity_info(entity_id);
    ErrorInfo err;
    if (any_entity.type != EntityType::UNKNOWN) {
      // Entity exists but wrong type for this route -> 400.
      err.code = ERR_INVALID_PARAMETER;
      err.message = "Invalid entity type for route: expected " + to_string(expected_type) + ", got " +
                    to_string(any_entity.sovd_type());
      err.http_status = 400;
      err.params = json{{"entity_id", entity_id},
                        {"expected_type", to_string(expected_type)},
                        {"actual_type", to_string(any_entity.sovd_type())}};
    } else {
      // Entity doesn't exist at all -> 404.
      err.code = ERR_ENTITY_NOT_FOUND;
      err.message = "Entity not found";
      err.http_status = 404;
      err.params = json{{"entity_id", entity_id}};
    }
    return tl::unexpected(ErrorVariant{std::move(err)});
  }

  // Step 4: Forward to peer if entity is remote. This is the one place the
  // typed validator still mutates the underlying httplib::Response - peer
  // proxying needs to stream the response back, so the wire commit happens
  // inside the validator and the caller is signalled via Forwarded that no
  // further response work is allowed. The proxy response sink is supplied by
  // the framework via the thread-local set just before this call; when no
  // sink is set (e.g. a unit test that exercises the typed API without
  // aggregation) the forwarding path returns Forwarded without mutating any
  // wire - the framework guarantees a sink whenever aggregation is active.
  if (entity_info.is_remote && aggregation_mgr_) {
    // A retained entity is one its peer declared and is no longer answering
    // for. Forwarding to that peer produces a connection failure dressed as a
    // 502, which says the gateway had a problem rather than that the thing
    // asked for is not reachable. The retained declaration is exactly the
    // information needed to answer properly, so answer here. The reachability
    // is the found entity's own, so an App sharing the id cannot stand in for it.
    //
    // A grouping is served here instead, for reads only. Its detail and its
    // structure come from the retained declaration. The collections it serves
    // from its members are its members' resources: while one of its members can
    // be reached they are served from the members, each answering for itself -
    // a member another peer serves is asked on its own route there
    // (member_routes) - and when none can the grouping answers as they would,
    // "not responding".
    // The collections it holds itself, and every write, are refused the same
    // way: they are held by the silent peer, and this gateway's own store holds
    // none of it. A handler that answers a leaf from the declaration says so,
    // and is handed the entity too.
    const bool read = raw_req.method == "GET" || raw_req.method == "HEAD";
    if (!entity_info.available && read && is_grouping(entity_info.sovd_type()) &&
        !is_own_collection_route(raw_req.path, entity_info.sovd_type()) &&
        (is_discovery_route(raw_req.path) || has_available_member(entity_info))) {
      if (!is_discovery_route(raw_req.path)) {
        entity_info.member_routes = reachable_peer_member_routes(entity_info);
      }
      return entity_info;
    }
    if (!entity_info.available && retained == RetainedAccess::kServeDeclaration) {
      return entity_info;
    }
    if (!entity_info.available) {
      ErrorInfo err;
      err.code = ERR_NOT_RESPONDING;
      err.message = "Member '" + entity_id + "' is not available";
      err.http_status = 504;
      err.params = json{{"entity_id", entity_id},
                        {"peer", entity_info.peer_name},
                        {"details",
                         "The gateway contributing this entity is not answering; it is retained from its "
                         "last known declaration"}};
      return tl::unexpected(ErrorVariant{std::move(err)});
    }
    auto role_view = view(req);
    if (!role_view) {
      return tl::unexpected(ErrorVariant{role_view.error()});
    }
    if (tl_forward_response != nullptr) {
      const std::string peer_path = configuration_on_peer(path_on_peer(raw_req.path, entity_info), entity_info, cache);
      // A subscription or trigger the peer holds on a resource that is off here
      // (created before this gateway turned it off) is not served: the list
      // leaves it out (serve_forwarded_answer), and each of its routes answers
      // 404 like a watcher that does not exist, also its event stream. The peer
      // is asked for the watcher's detail first, to learn what it observes.
      if (resource_switches_.any_off()) {
        if (const auto route = watcher_route(peer_path); route && !route->id.empty()) {
          httplib::Request probe = raw_req;
          probe.method = "GET";
          probe.body.clear();
          probe.params.clear();
          for (const char * header : {"Accept", "Content-Type", "Content-Length"}) {
            probe.headers.erase(header);
          }
          httplib::Response probe_res;
          aggregation_mgr_->forward_request(entity_info.peer_name, probe, probe_res, route->detail_path);
          if (probe_res.status == 200 && judge_peer_json(probe_res.body) == PeerJsonShape::kAcceptable &&
              watches_unserved(nlohmann::json::parse(probe_res.body, nullptr, false), resource_switches_)) {
            const bool trigger = route->collection == "triggers";
            ErrorInfo err;
            err.code = ERR_RESOURCE_NOT_FOUND;
            err.message = trigger ? "Trigger not found" : "Subscription not found";
            err.http_status = 404;
            err.params = json{{trigger ? "trigger_id" : "subscription_id", route->id}};
            return tl::unexpected(ErrorVariant{std::move(err)});
          }
        }
      }
      if (auto body = body_on_peer(raw_req, entity_info)) {
        httplib::Request on_peer = raw_req;
        on_peer.body = std::move(*body);
        aggregation_mgr_->forward_request(entity_info.peer_name, on_peer, *tl_forward_response, peer_path);
      } else {
        aggregation_mgr_->forward_request(entity_info.peer_name, raw_req, *tl_forward_response, peer_path);
      }
      serve_forwarded_answer(raw_req, peer_path, entity_info.peer_name, entity_info.peer_url, *tl_forward_response,
                             entity_info.peer_ids, resource_switches_);
      if (role_view->filtering() && auth_manager_ != nullptr && auth_manager_->role_policy() != nullptr) {
        const std::string type = entity_collection_name(entity_info.type);
        if (!filter_forwarded_response(*auth_manager_->role_policy(), *role_view, raw_req, type, entity_info.id,
                                       *tl_forward_response)) {
          // Nothing the peer sent reaches the caller.
          tl_forward_response->body.clear();
          tl_forward_response->status = 200;
          for (const char * header : {"content-type", "etag", "cache-control", "last-modified", "location"}) {
            tl_forward_response->headers.erase(header);
          }
          return tl::unexpected(ErrorVariant{rbac_refusal(403, "The list of this collection cannot be filtered")});
        }
      }
    }
    return tl::unexpected(ErrorVariant{http::Forwarded{}});
  }

  return entity_info;
}

http::Result<MemberDispatch> HandlerContext::dispatch_to_member(const http::TypedRequest & req,
                                                                const MemberRef & member,
                                                                const std::string & member_resource_path,
                                                                json error_params,
                                                                PeerMemberRoute * forwarded_to) const {
  const std::string & member_id = member.id;
  if (member_id.empty()) {
    return MemberDispatch::kServeLocally;
  }

  // Reachability first, and unconditionally: a retained member is answered from
  // what it declared, never by asking the gateway that stopped answering.
  if (!is_member_available(member)) {
    ErrorInfo err;
    err.code = ERR_NOT_RESPONDING;
    err.message = "Member '" + member_id + "' is not available";
    err.http_status = 504;
    error_params["details"] =
        "The gateway contributing this member is not answering; it is retained from its last known declaration";
    error_params["member_id"] = member_id;
    err.params = std::move(error_params);
    return tl::unexpected(std::move(err));
  }

  if (aggregation_mgr_ == nullptr) {
    return MemberDispatch::kServeLocally;
  }

  // Only an App or a Component can be addressed on the peer; those are the two
  // collections a resource route exists under. A member that is neither names
  // nothing this gateway can re-address, so the local path answers for it. The
  // owner is read off the member found, not off its id alone, so a local member
  // whose id a peer's entity also routes under stays local.
  //
  // The member is addressed on the peer by the id that peer knows it by, read
  // off the member's recorded rename like its owner.
  //
  // The member and the peer ID index the peer's answer is read against come
  // from one cache generation, the same way validate_entity_for_route reads
  // them: an index that is the same before and after the lookup is the one
  // the member was published with.
  const auto & cache = services_.entity_cache();
  std::string collection;
  std::optional<std::string> peer;
  std::string member_on_peer;
  const auto look_up_member = [&]() {
    collection.clear();
    peer.reset();
    member_on_peer.clear();
    // By the member's type: an App and a Component sharing an id are two
    // members, possibly owned by two gateways.
    if (member.type == SovdEntityType::APP) {
      if (auto app = cache.get_app(member_id)) {
        collection = "apps";
        peer = aggregation_mgr_->find_owning_peer(*app);
        member_on_peer = peer ? peer_entity_id(*app, *peer) : member_id;
      }
    } else if (member.type == SovdEntityType::COMPONENT) {
      if (auto component = cache.get_component(member_id)) {
        collection = "components";
        peer = aggregation_mgr_->find_owning_peer(*component);
        member_on_peer = peer ? peer_entity_id(*component, *peer) : member_id;
      }
    }
  };
  auto peer_ids = cache.get_peer_id_index();
  look_up_member();
  for (auto latest = cache.get_peer_id_index(); latest != peer_ids; latest = cache.get_peer_id_index()) {
    peer_ids = std::move(latest);
    look_up_member();
  }
  if (collection.empty() || !peer) {
    return MemberDispatch::kServeLocally;
  }
  if (forwarded_to != nullptr) {
    *forwarded_to = PeerMemberRoute{*peer, collection, member_on_peer};
  }

  // Same escape hatch, and same justification, as the remote-entity branch of
  // validate_entity_for_route: proxying commits the wire, and the sink is the
  // framework's, not the handler's.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  if (tl_forward_response != nullptr) {
    const std::string peer_path = api_path("/" + collection + "/" + member_on_peer + "/" + member_resource_path);
    aggregation_mgr_->forward_request(*peer, raw_req, *tl_forward_response, peer_path);
    serve_forwarded_answer(raw_req, peer_path, *peer, aggregation_mgr_->get_peer_url(*peer), *tl_forward_response,
                           peer_ids, resource_switches_);
  }
  return MemberDispatch::kForwarded;
}

const httplib::Response * HandlerContext::forwarded_answer() const {
  return tl_forward_response;
}

http::Result<MemberDispatch> HandlerContext::dispatch_to_peer_route(const http::TypedRequest & req,
                                                                    const PeerMemberRoute & route,
                                                                    const std::string & member_resource_path) const {
  if (aggregation_mgr_ == nullptr) {
    return MemberDispatch::kServeLocally;
  }
  // Same escape hatch, and same justification, as dispatch_to_member.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  if (tl_forward_response != nullptr) {
    const std::string peer_path = api_path("/" + route.collection + "/" + route.member_id + "/" + member_resource_path);
    aggregation_mgr_->forward_request(route.peer, raw_req, *tl_forward_response, peer_path);
    serve_forwarded_answer(raw_req, peer_path, route.peer, aggregation_mgr_->get_peer_url(route.peer),
                           *tl_forward_response, services_.entity_cache().get_peer_id_index(), resource_switches_);
  }
  return MemberDispatch::kForwarded;
}

bool HandlerContext::has_available_member(const EntityInfo & entity) const {
  const auto members = services_.entity_cache().get_members(entity.sovd_type(), entity.id);
  return std::any_of(members.begin(), members.end(), [this](const MemberRef & member) {
    return is_member_available(member);
  });
}

std::optional<PeerMemberRoute> HandlerContext::peer_route_of_member(const MemberRef & member) const {
  if (aggregation_mgr_ == nullptr || member.id.empty()) {
    return std::nullopt;
  }
  // By the member's type, as dispatch_to_member looks it up.
  const auto & cache = services_.entity_cache();
  if (member.type == SovdEntityType::APP) {
    if (auto app = cache.get_app(member.id)) {
      if (auto peer = aggregation_mgr_->find_owning_peer(*app)) {
        return PeerMemberRoute{*peer, "apps", peer_entity_id(*app, *peer)};
      }
    }
  } else if (member.type == SovdEntityType::COMPONENT) {
    if (auto component = cache.get_component(member.id)) {
      if (auto peer = aggregation_mgr_->find_owning_peer(*component)) {
        return PeerMemberRoute{*peer, "components", peer_entity_id(*component, *peer)};
      }
    }
  }
  return std::nullopt;
}

std::vector<PeerMemberRoute> HandlerContext::reachable_peer_member_routes(const EntityInfo & entity) const {
  const auto & cache = services_.entity_cache();
  std::vector<std::pair<MemberRef, PeerMemberRoute>> routed;
  for (const auto & member : cache.get_members(entity.sovd_type(), entity.id)) {
    if (!is_member_available(member)) {
      continue;
    }
    if (auto route = peer_route_of_member(member)) {
      routed.emplace_back(member, std::move(*route));
    }
  }
  // Keyed `<peer>\n<component id>`.
  std::unordered_set<std::string> components_asked;
  for (const auto & [member, route] : routed) {
    if (member.type == SovdEntityType::COMPONENT) {
      components_asked.insert(route.peer + '\n' + member.id);
    }
  }
  std::vector<PeerMemberRoute> routes;
  for (auto & [member, route] : routed) {
    if (member.type == SovdEntityType::APP) {
      const auto app = cache.get_app(member.id);
      if (app && components_asked.count(route.peer + '\n' + app->component_id) > 0u) {
        continue;
      }
    }
    routes.push_back(std::move(route));
  }
  return routes;
}

/// False when the member is present only because its peer's declaration is
/// being retained. A member this gateway has never heard of is not "not
/// available" - it is absent, and the caller already got a 404 for it.
bool HandlerContext::is_member_available(const MemberRef & member) const {
  const auto & cache = services_.entity_cache();
  switch (member.type) {
    case SovdEntityType::APP:
      if (auto app = cache.get_app(member.id)) {
        return entity_available(*app);
      }
      return true;
    case SovdEntityType::COMPONENT:
      if (auto component = cache.get_component(member.id)) {
        return entity_available(*component);
      }
      return true;
    case SovdEntityType::AREA:
      if (auto area = cache.get_area(member.id)) {
        return entity_available(*area);
      }
      return true;
    case SovdEntityType::FUNCTION:
      if (auto function = cache.get_function(member.id)) {
        return entity_available(*function);
      }
      return true;
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
      return true;
  }
  return true;
}

void HandlerContext::set_cors_headers(httplib::Response & res, const std::string & origin) const {
  res.set_header("Access-Control-Allow-Origin", origin);

  // Use pre-built header strings from CorsConfig
  if (!cors_config_.methods_header.empty()) {
    res.set_header("Access-Control-Allow-Methods", cors_config_.methods_header);
  }
  if (!cors_config_.headers_header.empty()) {
    res.set_header("Access-Control-Allow-Headers", cors_config_.headers_header);
  }

  // Expose headers that JavaScript needs access to (e.g., for file downloads)
  res.set_header("Access-Control-Expose-Headers", "Content-Disposition, Content-Length");

  // Set credentials header if enabled
  if (cors_config_.allow_credentials) {
    res.set_header("Access-Control-Allow-Credentials", "true");
  }
}

bool HandlerContext::is_origin_allowed(const std::string & origin) const {
  // Check if origin matches any allowed origin
  // Note: Wildcard "*" is allowed here but credentials+wildcard is blocked at startup
  // (see gateway_node.cpp validation). When wildcard is used, we echo back the actual
  // origin for security, as browsers require exact origin match with credentials.
  for (const auto & allowed : cors_config_.allowed_origins) {
    if (allowed == "*" || allowed == origin) {
      return true;
    }
  }
  return false;
}

std::set<std::string> HandlerContext::resolve_entity_source_fqns(const ThreadSafeEntityCache & cache,
                                                                 const EntityInfo & entity) {
  // Delegate to the neutral core helper so the HTTP fault handlers and the
  // ROS 2 plugin-context fault path share one entity -> source-FQN resolution.
  SovdEntityType type = SovdEntityType::UNKNOWN;
  switch (entity.type) {
    case EntityType::APP:
      type = SovdEntityType::APP;
      break;
    case EntityType::COMPONENT:
      type = SovdEntityType::COMPONENT;
      break;
    case EntityType::AREA:
      type = SovdEntityType::AREA;
      break;
    case EntityType::FUNCTION:
      type = SovdEntityType::FUNCTION;
      break;
    case EntityType::UNKNOWN:
      break;
  }
  return faults::resolve_entity_source_fqns(cache, type, entity.id);
}

std::vector<std::string> HandlerContext::resolve_app_host_fqns(const ThreadSafeEntityCache & cache,
                                                               const std::vector<std::string> & app_ids) {
  // Order-preserving dedup: two app_ids that resolve to the same effective_fqn
  // (e.g. manifest + runtime double-bind to the same node) must not produce
  // duplicate filters - downstream callers (LogManager::get_logs, bulkdata
  // source filters) would either query twice and merge, or dedup silently;
  // either way the duplicates are wasted CPU.
  std::vector<std::string> fqns;
  fqns.reserve(app_ids.size());
  std::unordered_set<std::string> seen;
  for (const auto & app_id : app_ids) {
    // Same app -> source resolution as the fault-scope path, so a plugin app
    // (external, no ROS binding) keeps its bare entity id here too. Resolving
    // by effective_fqn() alone dropped it, and the empty filter set made every
    // rosbag download and log query for its component match nothing.
    auto fqn = faults::resolve_app_source_fqn(cache, app_id);
    if (fqn.empty()) {
      continue;
    }
    if (seen.insert(fqn).second) {
      fqns.push_back(std::move(fqn));
    }
  }
  return fqns;
}

std::optional<std::vector<std::string>> HandlerContext::peer_capability_names(const EntityInfo & entity,
                                                                              const std::string & auth_header) const {
  if (aggregation_mgr_ == nullptr || !entity.is_remote || !entity.available) {
    return std::nullopt;
  }
  const char * collection = nullptr;
  switch (entity.sovd_type()) {
    case SovdEntityType::AREA:
      collection = "areas";
      break;
    case SovdEntityType::COMPONENT:
      collection = "components";
      break;
    case SovdEntityType::APP:
      collection = "apps";
      break;
    case SovdEntityType::FUNCTION:
      collection = "functions";
      break;
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
      return std::nullopt;
  }
  const std::string peer_path = path_on_peer(std::string("/api/v1/") + collection + "/" + entity.id, entity);
  const auto detail = aggregation_mgr_->get_json_from_peer(entity.peer_name, peer_path, auth_header);
  if (!detail.has_value() || !detail->is_object()) {
    return std::nullopt;
  }
  const auto caps = detail->find("capabilities");
  if (caps == detail->end() || !caps->is_array()) {
    return std::nullopt;
  }
  std::vector<std::string> names;
  for (const auto & cap : *caps) {
    const auto name = cap.is_object() ? cap.find("name") : cap.end();
    if (name != cap.end() && name->is_string()) {
      names.push_back(name->get<std::string>());
    }
  }
  return names;
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
