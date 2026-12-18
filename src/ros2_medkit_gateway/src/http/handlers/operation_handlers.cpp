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

#include "ros2_medkit_gateway/core/http/handlers/operation_handlers.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"
#include "ros2_medkit_gateway/core/models/aggregation_service.hpp"

#include <algorithm>
#include <cctype>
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

#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/fan_out_helpers.hpp"
#include "ros2_medkit_gateway/core/http/http_utils.hpp"
#include "ros2_medkit_gateway/core/http/member_qualified_id.hpp"
#include "ros2_medkit_gateway/core/http/operation_item_id.hpp"
#include "ros2_medkit_gateway/core/http/type_support_error.hpp"
#include "ros2_medkit_gateway/core/managers/data_access_manager.hpp"
#include "ros2_medkit_gateway/core/managers/operation_manager.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/operation_provider.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"
#include "ros2_medkit_gateway/dto/json_writer.hpp"
#include "ros2_medkit_gateway/dto/operations.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"
#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

using json = nlohmann::json;

// =============================================================================
// Helper free functions
// =============================================================================

/// Sanitize a plugin-supplied error into the standard `x-medkit-plugin-error`
/// shape: clamp HTTP status to [400, 599] and truncate message at 512 chars.
ErrorInfo make_plugin_error(int http_status, const std::string & message, json extra_params = {}) {
  static constexpr size_t kMaxMessageLength = 512;
  int status = http_status < 400 ? 400 : (http_status > 599 ? 599 : http_status);
  std::string msg = message.size() > kMaxMessageLength ? message.substr(0, kMaxMessageLength) + "..." : message;
  return make_error(status, ERR_PLUGIN_ERROR, std::move(msg), std::move(extra_params));
}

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

/// Read the second positional capture group (operation_id).
tl::expected<std::string, ErrorInfo> read_operation_id(const http::TypedRequest & req) {
  auto raw = req.path_param("2");
  if (raw) {
    return *raw;
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid request"));
}

/// Read the third positional capture group (execution_id).
tl::expected<std::string, ErrorInfo> read_execution_id(const http::TypedRequest & req) {
  auto raw = req.path_param("3");
  if (raw) {
    return *raw;
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid request"));
}

/// Look up the entity_id -> EntityType -> AggregatedOperations triple. The
/// SOVD entity hierarchy (areas, components, apps, functions) all expose
/// operations but the cache lookup is per-type. Returns a typed error if the
/// entity type does not support operations (e.g. SERVER / UNKNOWN).
struct EntityOpsLookup {
  AggregatedOperations ops;
  std::string entity_type;  ///< "component" | "app" | "area" | "function"
};

tl::expected<EntityOpsLookup, ErrorInfo> resolve_entity_operations(const ThreadSafeEntityCache & cache,
                                                                   SovdEntityType type, const std::string & entity_id) {
  EntityOpsLookup out;
  out.ops = AggregationService(&cache).get_operations(type, entity_id);
  switch (type) {
    case SovdEntityType::COMPONENT:
      out.entity_type = "component";
      return out;
    case SovdEntityType::APP:
      out.entity_type = "app";
      return out;
    case SovdEntityType::AREA:
      out.entity_type = "area";
      return out;
    case SovdEntityType::FUNCTION:
      out.entity_type = "function";
      return out;
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return tl::make_unexpected(make_error(404, ERR_ENTITY_NOT_FOUND, "Entity type does not support operations",
                                            json{{"entity_id", entity_id}}));
  }
}

/// True when `member_id` is one of the members that contributed to `ops`.
///
/// `source_ids` also carries the aggregating entity's own id, which is
/// harmless here: an id naming the entity itself resolves against exactly the
/// operations the entity contributed under its own name.
bool names_a_member(const AggregatedOperations & ops, const std::string & member_id) {
  return std::find(ops.source_ids.begin(), ops.source_ids.end(), member_id) != ops.source_ids.end();
}

/// True when `member`, by type and id, is one of the members that contributed
/// to `ops`: an App and a Component may share an id.
bool names_a_member(const AggregatedOperations & ops, const MemberRef & member) {
  for (size_t i = 0; i < ops.source_ids.size() && i < ops.source_types.size(); ++i) {
    if (ops.source_types[i] == member.type && ops.source_ids[i] == member.id) {
      return true;
    }
  }
  return false;
}

// The merge admits every contributor to a shared leaf. Only the serving
// peer can list that Component's operations. Apps have independent routes.
bool reports_member(const AggregatedOperations & ops, const MemberRef & member, const std::string & peer) {
  if (member.type == SovdEntityType::COMPONENT && ops.aggregation_level == "area") {
    const auto owner = ops.area_component_peers.find(member.id);
    if (owner == ops.area_component_peers.end() || owner->second != peer) {
      return false;
    }
  }
  return names_a_member(ops, member);
}

/// The member of `ops` that the member half `member_id` names, by type and id.
/// An App wins over a Component that shares its id, as for every member half.
/// Nullopt when no member of `ops` has the id.
std::optional<MemberRef> named_member(const AggregatedOperations & ops, const std::string & member_id) {
  std::optional<MemberRef> named;
  for (size_t i = 0; i < ops.source_ids.size() && i < ops.source_types.size(); ++i) {
    if (ops.source_ids[i] == member_id && (!named || ops.source_types[i] == SovdEntityType::APP)) {
      named = MemberRef{ops.source_types[i], member_id};
    }
  }
  return named;
}

/// True when `goal` is one of the executions of the entity of `entity_type`
/// and `entity_id`, whose operations are `ops`, addressed by the operation id
/// `parsed`: it was started through that entity, or through the member the
/// qualified id names.
///
/// Both compare the type with the id. Ids are unique per type only - a
/// namespace Function beside a manifest Area of that name shares its id - and
/// by id alone a goal started through the Area was read, stopped and
/// cancelled through the Function. The member has to be one of `ops`' own
/// members, of the goal's type: parsing a member half only proves the
/// addressed entity aggregates, not that the member named is one of its
/// members, and an App and a Component may share an id too.
bool goal_belongs_to(const ActionGoalInfo & goal, SovdEntityType entity_type, const std::string & entity_id,
                     const AggregatedOperations & ops, const http::MemberQualifiedId & parsed) {
  if (goal.entity_type == entity_type && goal.entity_id == entity_id) {
    return true;
  }
  if (!parsed.has_member || goal.entity_id != parsed.member_id) {
    return false;
  }
  for (size_t i = 0; i < ops.source_ids.size() && i < ops.source_types.size(); ++i) {
    if (ops.source_types[i] == goal.entity_type && ops.source_ids[i] == goal.entity_id) {
      return true;
    }
  }
  return false;
}

/// The name a tracked goal's operation is listed under: the last segment of
/// its action's path. A goal is tracked only for an action of this gateway's
/// own ROS graph, and runtime introspection names every such action so.
std::string goal_operation_name(const ActionGoalInfo & goal) {
  const auto slash = goal.action_path.rfind('/');
  return slash == std::string::npos ? goal.action_path : goal.action_path.substr(slash + 1);
}

/// True when `goal` is an execution of the operation `parsed` names on the
/// entity of `entity_type` and `entity_id`, whose operations are `ops`.
///
/// An execution belongs to the operation that started it as well as to the
/// entity: the item half has to name the goal's operation, by its name or its
/// ROS path, so `operations/missing/executions/{goal}` - or another operation's
/// executions - is no address of it. A member half has to name the member that
/// holds the operation: the one the goal was started on, or the one recorded
/// as the owner of its action when the goal was sent (ActionGoalInfo::
/// owner_id). The goal's own record is what is matched, not the operations
/// the cache lists now, so the execution of an action server that has gone
/// stays answerable under each of its ids - its status, and a cancel that
/// reports the server unavailable.
bool is_execution_of(const ActionGoalInfo & goal, SovdEntityType entity_type, const std::string & entity_id,
                     const AggregatedOperations & ops, const http::MemberQualifiedId & parsed) {
  if (!http::operation_item_id_names(goal_operation_name(goal), goal.action_path, parsed.item_id) ||
      !goal_belongs_to(goal, entity_type, entity_id, ops, parsed)) {
    return false;
  }
  if (!parsed.has_member) {
    return true;
  }
  const bool started_here = goal.entity_type == entity_type && goal.entity_id == entity_id;
  if (!started_here && goal.entity_id == parsed.member_id) {
    return true;
  }
  return started_here && !goal.owner_id.empty() && goal.owner_id == parsed.member_id;
}

/// The goals tracked here that the execution routes answer under
/// `operation_id` on the entity of `entity_type` and `entity_id`, whose
/// operations are `ops`, newest first. Each goal is read as owned_goal reads
/// it, so this is the list of an operation, or of an entity, the cache no
/// longer holds.
dto::Collection<dto::ExecutionId> tracked_executions(const OperationManager & mgr, SovdEntityType entity_type,
                                                     const std::string & entity_id, const AggregatedOperations & ops,
                                                     const std::string & operation_id) {
  std::vector<ActionGoalInfo> goals;
  for (auto & goal : mgr.list_tracked_goals()) {
    const auto parsed = http::parse_member_qualified_id(operation_id, ops.is_aggregated || !goal.owner_id.empty());
    if (is_execution_of(goal, entity_type, entity_id, ops, parsed)) {
      goals.push_back(std::move(goal));
    }
  }
  std::stable_sort(goals.begin(), goals.end(), [](const ActionGoalInfo & a, const ActionGoalInfo & b) {
    return a.created_at > b.created_at;
  });
  dto::Collection<dto::ExecutionId> tracked;
  for (const auto & goal : goals) {
    dto::ExecutionId item;
    item.id = goal.goal_id;
    tracked.items.push_back(std::move(item));
  }
  return tracked;
}

/// True when the forwarded goal `record` was started through the entity of
/// `entity_type` and `entity_id`, under an operation `item_id` names.
bool forwarded_under(const ForwardedGoalInfo & record, SovdEntityType entity_type, const std::string & entity_id,
                     const std::string & item_id) {
  return record.entity_type == entity_type && record.entity_id == entity_id &&
         http::operation_item_id_names(record.operation_name, record.action_path, item_id);
}

/// The newest record of the goals the entity forwarded under `item_id`, when
/// they all went to one member: to the member `member_id` names when one is
/// given. Nullopt when none did, or, with no member given, when they went to
/// more than one member: the bare id then names no single member. A record
/// names its member by type and id; `member_id` is a member half, which
/// carries the id only.
std::optional<ForwardedGoalInfo> sole_forwarded_record(const OperationManager & mgr, SovdEntityType entity_type,
                                                       const std::string & entity_id, const std::string & item_id,
                                                       const std::string & member_id = std::string{}) {
  std::optional<ForwardedGoalInfo> newest;
  for (auto & record : mgr.list_forwarded_goals()) {
    if (!forwarded_under(record, entity_type, entity_id, item_id) ||
        (!member_id.empty() && record.member_id != member_id)) {
      continue;
    }
    if (newest.has_value() && (newest->member_type != record.member_type || newest->member_id != record.member_id)) {
      return std::nullopt;
    }
    newest = std::move(record);
  }
  return newest;
}

/// True when a goal the entity of `entity_type` and `entity_id` forwarded is
/// still recorded. The entity grouped members when it forwarded the goal, and
/// its qualified ids still name them once the last of them left.
bool has_forwarded_record(const OperationManager & mgr, SovdEntityType entity_type, const std::string & entity_id) {
  const auto records = mgr.list_forwarded_goals();
  return std::any_of(records.begin(), records.end(), [&](const ForwardedGoalInfo & record) {
    return record.entity_type == entity_type && record.entity_id == entity_id;
  });
}

/// The operation an item id resolves to inside one entity's operations.
struct ResolvedOperation {
  std::optional<ServiceInfo> service;
  std::optional<ActionInfo> action;

  bool found() const {
    return service.has_value() || action.has_value();
  }

  /// The kind of the operation found. Meaningful only when found().
  OperationKind kind() const {
    return service.has_value() ? OperationKind::SERVICE : OperationKind::ACTION;
  }
};

MemberRef owner_for(const AggregatedOperations & ops, OperationKind kind, const std::string & full_path,
                    const http::MemberQualifiedId & parsed);

std::string owner_operation_id(const AggregatedOperations & ops, const MemberRef & owner, const std::string & name,
                               const std::string & path) {
  return ops.peer_requires_path(owner, path) ? http::path_item_id(path) : name;
}

/// Resolve `parsed` against the entity's operations.
///
/// A member half selects among same-named operations using the owners recorded
/// per kind and full ROS path, and an item half that is a ROS path selects one
/// outright. A bare short name keeps the first match, which is the only thing
/// it can mean when it is unique.
ResolvedOperation resolve_operation(const AggregatedOperations & ops, const http::MemberQualifiedId & parsed) {
  const auto owned_by_target = [&ops, &parsed](OperationKind kind, const std::string & full_path) {
    if (!parsed.has_member) {
      return true;
    }
    const auto owners = ops.owners_of(kind, full_path);
    return std::any_of(owners.begin(), owners.end(), [&parsed](const MemberRef & owner) {
      return owner.id == parsed.member_id;
    });
  };

  ResolvedOperation resolved;
  for (const auto & svc : ops.services) {
    if (http::operation_item_id_names(svc.name, svc.full_path, parsed.item_id) &&
        owned_by_target(OperationKind::SERVICE, svc.full_path)) {
      resolved.service =
          ops.for_owner(OperationKind::SERVICE, svc, owner_for(ops, OperationKind::SERVICE, svc.full_path, parsed));
      return resolved;
    }
  }
  for (const auto & act : ops.actions) {
    if (http::operation_item_id_names(act.name, act.full_path, parsed.item_id) &&
        owned_by_target(OperationKind::ACTION, act.full_path)) {
      resolved.action =
          ops.for_owner(OperationKind::ACTION, act, owner_for(ops, OperationKind::ACTION, act.full_path, parsed));
      return resolved;
    }
  }
  return resolved;
}

/// One operation `parsed` names: its ROS path, and the member that owns it if
/// the entity has members at all.
struct OperationMatch {
  std::string full_path;
  std::string member_id;  ///< empty when the entity exposes its operations directly
  /// The type of that member: an App and a Component may share an id.
  SovdEntityType member_type{SovdEntityType::UNKNOWN};
  std::string type;
  std::string live_id{};
};

/// Everything `parsed` names, in collection order, using the same predicate
/// `resolve_operation` walks - so what is counted here is exactly what would
/// have been run. More than one match means the id does not identify an
/// operation, whether the extra copies belong to different members, at one
/// ROS path or at two, or to one member that uses the same short name at two
/// ROS paths.
std::vector<OperationMatch> matching_operations(const AggregatedOperations & ops,
                                                const http::MemberQualifiedId & parsed) {
  std::vector<OperationMatch> matches;
  const auto record = [&ops, &parsed, &matches](OperationKind kind, const auto & op) {
    auto owners = ops.owners_of(kind, op.full_path);
    if (owners.empty()) {
      owners.emplace_back();
    }
    for (const auto & member : owners) {
      if (parsed.has_member && member.id != parsed.member_id) {
        continue;
      }
      matches.push_back(OperationMatch{op.full_path, member.id, member.type, ops.for_owner(kind, op, member).type});
    }
  };
  for (const auto & svc : ops.services) {
    if (http::operation_item_id_names(svc.name, svc.full_path, parsed.item_id)) {
      record(OperationKind::SERVICE, svc);
    }
  }
  for (const auto & act : ops.actions) {
    if (http::operation_item_id_names(act.name, act.full_path, parsed.item_id)) {
      record(OperationKind::ACTION, act);
    }
  }
  return matches;
}

/// The member that owns the `kind` operation at `full_path` for `parsed`: the
/// one its member half names when that member is one of its owners, else the
/// first owner. An empty id for an entity that exposes its own operations. A
/// member half carries the id only: of two owners sharing it, the App wins.
MemberRef owner_for(const AggregatedOperations & ops, OperationKind kind, const std::string & full_path,
                    const http::MemberQualifiedId & parsed) {
  const auto owners = ops.owners_of(kind, full_path);
  if (parsed.has_member) {
    std::optional<MemberRef> named;
    for (const auto & owner : owners) {
      if (owner.id == parsed.member_id && (!named || owner.type == SovdEntityType::APP)) {
        named = owner;
      }
    }
    if (named.has_value()) {
      return *named;
    }
  }
  return owners.empty() ? MemberRef{} : owners.front();
}

/// True when `ops` holds an operation `item_id` names under `member`: its own,
/// or one of an App the member, a Component, hosts. The owner of each match is
/// read with its type: an App and a Component may share an id.
bool member_holds_operation_named(const ThreadSafeEntityCache & cache, const AggregatedOperations & ops,
                                  const MemberRef & member, const std::string & item_id) {
  // An area can list a routed Component's own operation alongside one
  // of its hosted Apps. The App must not mask that confirmed peer path.
  if (member.type == SovdEntityType::COMPONENT && ops.area_component_peers.count(member.id)) {
    const auto listed = ops.peer_changes.additional_operations.find(member.id);
    if (listed != ops.peer_changes.additional_operations.end()) {
      for (const auto & [path, id] : listed->second) {
        if (http::parse_member_qualified_id(id, true).item_id == item_id || http::path_item_id(path) == item_id) {
          return false;
        }
      }
    }
  }
  for (const auto & match : matching_operations(ops, http::MemberQualifiedId{std::string{}, item_id, false})) {
    const MemberRef owner{match.member_type, match.member_id};
    if (owner.id.empty()) {
      continue;
    }
    if (owner == member) {
      return true;
    }
    if (member.type != SovdEntityType::COMPONENT || owner.type != SovdEntityType::APP) {
      continue;
    }
    if (auto app = cache.get_app(owner.id); app.has_value() && app->component_id == member.id) {
      return true;
    }
  }
  return false;
}

/// The distinct members among `matches`, dropping the empty owner an entity
/// that exposes its own operations reports.
std::vector<std::string> distinct_members(const std::vector<OperationMatch> & matches) {
  // A set beside the list, so each match costs one lookup: a peer reports the
  // operations these matches come from, and searching the list for each one
  // cost the square of their number.
  std::vector<std::string> members;
  std::unordered_set<std::string> seen;
  for (const auto & match : matches) {
    if (!match.member_id.empty() && seen.insert(match.member_id).second) {
      members.push_back(match.member_id);
    }
  }
  return members;
}

enum class OperationAccess { Describe, Start };

/// Reject withdrawn or ambiguous operation IDs on this entity.
///
/// One construction for every route that resolves an operation id. A route that
/// accepted an id another route refuses would serve one of several operations
/// without ever saying which, and two separately built messages for the same
/// collision drift apart, so the caller is told a different remedy depending on
/// which verb it used.
///
/// `parameters.operation_ids` carries the ids that DO address what collided,
/// built by the rule the collection lists them under, so a caller sends one of
/// them back instead of deriving the form itself.
std::optional<ErrorInfo> operation_address_error(const AggregatedOperations & ops,
                                                 const http::MemberQualifiedId & parsed, const std::string & entity_id,
                                                 const std::string & operation_id, const HandlerContext * ctx = nullptr,
                                                 OperationAccess access = OperationAccess::Describe) {
  auto matches = matching_operations(ops, parsed);
  if (!matches.empty()) {
    http::visit_new_providers(ops, parsed, [&](const std::string & id, const std::string & path) {
      const auto member = http::parse_member_qualified_id(id, true).member_id;
      matches.push_back({path, member, SovdEntityType::UNKNOWN, {}, id});
    });
  }
  const auto needs_path = [&ops](const OperationMatch & match) {
    return ops.peer_requires_path({match.member_type, match.member_id}, match.full_path);
  };
  if (matches.size() == 1) {
    const auto & match = matches.front();
    // Only the owner can distinguish a vanished operation from a missing
    // package. Forward an unambiguous start to that exact path below.
    if (access == OperationAccess::Describe &&
        ops.peer_changes.excludes({match.member_type, match.member_id}, match.full_path)) {
      return make_error(404, ERR_OPERATION_NOT_FOUND, "Operation not found",
                        json{{"entity_id", entity_id}, {"operation_id", operation_id}});
    }
  }
  if (matches.empty() || (matches.size() == 1 && (!needs_path(matches.front()) ||
                                                  parsed.item_id == http::path_item_id(matches.front().full_path)))) {
    return std::nullopt;
  }

  // Refuse the ambiguous address even if a sibling is currently hidden.
  // Suggest only IDs that unambiguously select a visible operation. A live
  // peer has already filtered its own list and needs no local type check.
  const auto ids = http::operation_item_ids(ops);
  const auto addressed_by_path = http::operation_paths_addressed_by_path(ops);
  const auto * schemas = ctx ? ctx->services().type_schemas() : nullptr;
  RequestTypes types;
  std::vector<std::string> paths;
  std::vector<std::string> addressable;
  std::vector<OperationMatch> visible;
  for (const auto & match : matches) {
    if (!match.live_id.empty()) {
      paths.push_back(match.full_path);
      addressable.push_back(match.live_id);
      visible.push_back(match);
      continue;
    }
    auto item = needs_path(match) ? http::path_item_id(match.full_path)
                                  : http::operation_item_half(parsed.item_id, match.full_path, addressed_by_path);
    if (ops.is_aggregated && !match.member_id.empty()) {
      item = http::make_member_qualified_id(match.member_id, item);
    }
    if (ids.ambiguous(item) || ops.peer_changes.excludes({match.member_type, match.member_id}, match.full_path) ||
        (schemas && !member_is_peer_contributed(ctx->services().entity_cache(), {match.member_type, match.member_id}) &&
         !types.available(*schemas, match.type, TypeUse::Operation))) {
      continue;
    }
    paths.push_back(match.full_path);
    addressable.push_back(std::move(item));
    visible.push_back(match);
  }
  const auto members = distinct_members(visible);
  json params{
      {"entity_id", entity_id}, {"operation_id", operation_id}, {"ros2_paths", paths}, {"operation_ids", addressable}};
  if (!members.empty()) {
    params["member_ids"] = members;
  }

  if (members.size() > 1) {
    params["details"] = "Use format 'member_id:operation_id' to name the member that runs it";
    return make_error(400, ERR_INVALID_REQUEST, "Ambiguous operation id: more than one member provides it", params);
  }
  params["details"] =
      "Use an operation id from the operations collection. A nested ROS path is written without its "
      "leading slash. Keep the slash for a root path such as /reset.";
  return make_error(400, ERR_INVALID_REQUEST, "Ambiguous operation id: it names more than one operation", params);
}

/// The entity type the route names: `/functions/{id}/...` addresses a
/// Function, whatever else holds that id. An Area and a Function may share an
/// id - a namespace Function next to a manifest Area of that name - and a
/// lookup by id alone finds the Area first.
SovdEntityType route_entity_type(const http::TypedRequest & req) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  return extract_entity_type_from_path(raw_req.path);
}

/// What the peers that contribute a grouping list as its operations now.
struct LivePeerOperations {
  /// Each operation owned by its member as served here.
  AggregatedOperations ops;
  /// The contributing peers this read did not hear from: not asked because
  /// they are unhealthy, or asked and failed. Any of them may list the id too.
  std::vector<std::string> unanswered_peers;
};

/// The member `peer` names `member_id` in a fan-out item, as served here and
/// by its type: the peer's App when it declared an App by that id, else its
/// Component, the rule served_member_id() resolves the id by. Nullopt for a
/// member that is not served here.
std::optional<MemberRef> served_member(const std::shared_ptr<const PeerIdIndex> & peer_ids, const std::string & peer,
                                       const std::string & member_id) {
  auto served = served_member_id(peer_ids, peer, member_id);
  if (!served) {
    return std::nullopt;
  }
  const bool app = served_entity_id(peer_ids, SovdEntityType::APP, peer, member_id).has_value();
  return MemberRef{app ? SovdEntityType::APP : SovdEntityType::COMPONENT, *served};
}

/// The fan-out read the collection makes for the grouping `entity_info`,
/// without this gateway's cache. An item that names no single member, or a
/// member that is not served here, is left out, as the collection leaves it
/// out. With `X-Medkit-No-Fan-Out` no peer is asked, and none is unanswered.
LivePeerOperations live_peer_operations(const HandlerContext & ctx, const http::TypedRequest & req,
                                        const EntityInfo & entity_info, const AggregatedOperations & group) {
  LivePeerOperations live;
  live.ops.is_aggregated = true;
  auto * agg = ctx.aggregation_manager();
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  const auto segment = locate_entity_segment(raw_req.path);
  if (agg == nullptr || !segment || raw_req.has_header("X-Medkit-No-Fan-Out")) {
    return live;
  }
  httplib::Request listing;
  listing.method = "GET";
  listing.path = raw_req.path.substr(0, segment->id_pos + segment->id_len) + "/operations";
  if (raw_req.has_header("Authorization")) {
    listing.set_header("Authorization", raw_req.get_header_value("Authorization"));
  }
  auto fan_out = fan_out_collection<dto::OperationItem>(agg, listing, &entity_info.peer_targets);

  // The fan-out skips an unhealthy peer without a word.
  const auto healthy = agg->healthy_peer_endpoints();
  for (const auto & target : entity_info.peer_targets) {
    const bool asked = std::any_of(healthy.begin(), healthy.end(), [&target](const PeerEndpoint & peer) {
      return peer.name == target.peer;
    });
    const bool failed =
        std::find(fan_out.failed_peers.begin(), fan_out.failed_peers.end(), target.peer) != fan_out.failed_peers.end();
    if ((!asked || failed) && std::find(live.unanswered_peers.begin(), live.unanswered_peers.end(), target.peer) ==
                                  live.unanswered_peers.end()) {
      live.unanswered_peers.push_back(target.peer);
    }
  }

  for (size_t index = 0; index < fan_out.items.size() && index < fan_out.item_peers.size(); ++index) {
    const auto & item = fan_out.items[index];
    if (!item.x_medkit.has_value() || !item.x_medkit->ros2.has_value() || !item.x_medkit->member_ids.has_value() ||
        item.x_medkit->member_ids->size() != 1 || fan_out.item_peers[index].empty()) {
      continue;
    }
    auto member = served_member(entity_info.peer_ids, fan_out.item_peers[index], item.x_medkit->member_ids->front());
    if (!member || !reports_member(group, *member, fan_out.item_peers[index])) {
      continue;
    }
    // One path two members list is one entry with two owners, as in the cache;
    // a service and an action at one path are two entries.
    const auto & ros2 = *item.x_medkit->ros2;
    // The owner can require a path before the next discovery refresh.
    // Check the advertised item half against this member's declared path.
    const auto parsed = http::parse_member_qualified_id(item.id, true);
    const auto & path = ros2.action ? ros2.action : ros2.service;
    if (path && (!parsed.has_member || parsed.member_id == item.x_medkit->member_ids->front()) &&
        parsed.item_id != item.name && parsed.item_id == http::path_item_id(*path)) {
      live.ops.peer_operation_paths[*member].insert(*path);
    }
    if (ros2.action.has_value()) {
      if (live.ops.owners_of(OperationKind::ACTION, *ros2.action).empty()) {
        ActionInfo act;
        act.name = item.name;
        act.full_path = *ros2.action;
        act.type = ros2.type.value_or(std::string{});
        live.ops.actions.push_back(std::move(act));
      }
      live.ops.add_typed_owner(OperationKind::ACTION, *ros2.action, *member, ros2.type.value_or(std::string{}));
    } else if (ros2.service.has_value()) {
      if (live.ops.owners_of(OperationKind::SERVICE, *ros2.service).empty()) {
        ServiceInfo svc;
        svc.name = item.name;
        svc.full_path = *ros2.service;
        svc.type = ros2.type.value_or(std::string{});
        live.ops.services.push_back(std::move(svc));
      }
      live.ops.add_typed_owner(OperationKind::SERVICE, *ros2.service, *member, ros2.type.value_or(std::string{}));
    }
  }
  return live;
}

/// Record the member a grouping forwarded a goal's start to, when the member
/// accepted the goal: the forwarded answer is a 202 that carries the
/// execution id. `record` names everything else. `route` is the peer route the
/// start went to (dispatch_to_member), read with the member it forwarded: the
/// member can leave the cache before its peer answers.
void record_forwarded_start(const HandlerContext & ctx, ForwardedGoalInfo record, PeerMemberRoute route) {
  const auto * answer = ctx.forwarded_answer();
  if (answer == nullptr || answer->status != 202) {
    return;
  }
  const auto body = json::parse(answer->body, nullptr, false);
  if (!body.is_object() || !body.contains("id") || !body.at("id").is_string()) {
    return;
  }
  record.goal_id = body.at("id").get<std::string>();
  record.peer_name = std::move(route.peer);
  record.peer_collection = std::move(route.collection);
  record.peer_member_id = std::move(route.member_id);
  ctx.services().operation_manager()->record_forwarded_goal(std::move(record));
}

/// A goal remains on the original peer even if discovery reassigns its member.
http::Result<MemberDispatch> dispatch_to_forwarded_member(const HandlerContext & ctx, const http::TypedRequest & req,
                                                          const ForwardedGoalInfo & record, json error_params,
                                                          const std::string & execution_id = {}) {
  // Follow-ups use the item id the owner accepted for the start. In
  // particular, retain a path id when the owner required one.
  const auto target = !record.peer_operation_id.empty() ? record.peer_operation_id : record.operation_name;
  auto member_resource_path = "operations/" + target + "/executions";
  if (!execution_id.empty()) {
    member_resource_path += "/" + execution_id;
  }
  const MemberRef member{record.member_type, record.member_id};
  if (!record.peer_name.empty()) {
    // Keep the 504 for a retained, unreachable member of this same peer.
    const auto route = ctx.peer_route_of_member(member);
    if (route && route->peer == record.peer_name && route->member_id == record.peer_member_id &&
        !ctx.is_member_available(member)) {
      return ctx.dispatch_to_member(req, member, member_resource_path, std::move(error_params), nullptr,
                                    record.peer_name);
    }
    return ctx.dispatch_to_peer_route(
        req, PeerMemberRoute{record.peer_name, record.peer_collection, record.peer_member_id}, member_resource_path);
  }
  return ctx.dispatch_to_member(req, member, member_resource_path, std::move(error_params));
}

/// Settle which gateway holds the execution this request addresses.
///
/// An execution lives on the gateway that started it, which is the gateway that
/// owns the member behind the operation id - the same one POST was dispatched
/// to. The operation id is in the route, so the owner is resolvable by the rule
/// the executions collection already resolves it by, and the three follow-up
/// verbs reach the goals the collection hands out.
///
/// An entity routed whole to a peer is that peer's, and so are its executions
/// and the operations they run: the request is forwarded to it whole, as every
/// other route of the entity is (validate_entity_for_route), without reading
/// this gateway's cached operations. Resolved from the cache instead, an
/// operation it does not list - a plugin operation with no ROS path, one the
/// peer added since the last refresh - was started through this gateway, since
/// the POST is forwarded whole, and its status, stop and cancel then found no
/// owner here and answered a local 404. The cache picks the owner only for a
/// grouping entity, whose member holds the execution.
///
/// A goal this entity forwarded goes to the member its start went to, by the
/// record of the goal (OperationManager::get_forwarded_goal), before the cache
/// is asked: the execution id names that one goal, and the cache may list the
/// id under another member now, under two, or under none. An id the cache
/// does not resolve, as once the operation's server is gone, still reaches the
/// member a qualified id names. Any other id this gateway cannot resolve to
/// exactly one owned operation is left to the local path: the execution id is
/// the key there, and the answer it gives for an id naming no goal is the
/// answer this route already owes. Resolving is how the owner is found, never
/// a second place for the route to refuse.
///
/// The entity is the one the route names, looked up by the route's type: by id
/// alone a Function follow-up resolved against an Area sharing the id and was
/// dispatched to a peer member of the Area.
http::Result<MemberDispatch> dispatch_execution_to_owner(const HandlerContext & ctx, const http::TypedRequest & req,
                                                         const std::string & entity_id,
                                                         const std::string & operation_id,
                                                         const std::string & execution_id) {
  auto entity_info = ctx.get_entity_info(entity_id, route_entity_type(req));
  if (entity_info.is_remote) {
    auto routed = ctx.validate_entity_for_route(req, entity_id);
    if (!routed) {
      return tl::unexpected(flatten_validator_error(routed.error()));
    }
    // A refresh landed in between and the entity is served here now: the
    // entity validation found is resolved below like any local one.
    entity_info = std::move(*routed);
  }
  const auto & cache = ctx.services().entity_cache();
  auto lookup = resolve_entity_operations(cache, entity_info.sovd_type(), entity_id);
  if (!lookup) {
    return MemberDispatch::kServeLocally;
  }
  const auto & ops = lookup->ops;

  // A record of this entity also keeps its qualified ids: a Component that
  // lost its last App aggregates nothing now, and still forwarded the goal.
  auto record = ctx.services().operation_manager()->get_forwarded_goal(execution_id);
  const bool recorded_here =
      record.has_value() && record->entity_type == entity_info.sovd_type() && record->entity_id == entity_id;
  auto parsed = http::parse_member_qualified_id(operation_id, ops.is_aggregated || recorded_here);
  const std::string resource = "operations/" + parsed.item_id + "/executions/" + execution_id;
  const json params{{"entity_id", entity_id}, {"operation_id", operation_id}, {"execution_id", execution_id}};
  if (recorded_here && forwarded_under(*record, entity_info.sovd_type(), entity_id, parsed.item_id) &&
      (!parsed.has_member || record->member_id == parsed.member_id)) {
    return dispatch_to_forwarded_member(ctx, req, *record, params, execution_id);
  }

  auto resolved = resolve_operation(ops, parsed);
  if (!resolved.found() && !parsed.item_id.empty() && parsed.has_member && names_a_member(ops, parsed.member_id)) {
    // The operation left the cache, for instance with its action server, but
    // the execution lives on the member the qualified id names. A member half
    // followed by nothing names no operation and stays on the local path. The
    // half carries the id only: of two members sharing it, the App wins.
    if (const auto member = named_member(ops, parsed.member_id)) {
      return ctx.dispatch_to_member(req, *member, resource, params, nullptr, ops.expected_peer(*member));
    }
  }
  if (!resolved.found() || matching_operations(ops, parsed).size() > 1u) {
    return MemberDispatch::kServeLocally;
  }

  const std::string & full_path =
      resolved.service.has_value() ? resolved.service->full_path : resolved.action->full_path;
  // An App's operations are its own and name no member: the App owns them,
  // and the goal of a peer's App lives on that peer. Left to the local path,
  // which holds no goal of it, the status, stop and cancel of every execution
  // a peer's App was asked for answered 404 here, and so did the `Location`
  // its start handed out.
  MemberRef owner = owner_for(ops, resolved.kind(), full_path, parsed);
  if (owner.id.empty() && !ops.is_aggregated) {
    owner = MemberRef{entity_info.sovd_type(), entity_id};
  }
  if (owner.id.empty()) {
    return MemberDispatch::kServeLocally;
  }
  const auto target =
      owner_operation_id(ops, owner, resolved.action ? resolved.action->name : resolved.service->name, full_path);
  return ctx.dispatch_to_member(req, owner, "operations/" + target + "/executions/" + execution_id, params, nullptr,
                                ops.expected_peer(owner));
}

/// True for a member that is in the tree but whose gateway is silent.
///
/// A retained member is kept precisely so that the answer to a request does not
/// change when a link drops: the item is still addressable, and asking for it
/// says why it cannot be served right now. The alternatives are what this
/// replaces - quietly running a different member's operation, or a 200 with
/// nothing in it.
bool member_is_unreachable(const HandlerContext & ctx, const MemberRef & member) {
  return !ctx.is_member_available(member);
}

/// Convert a ROS 2 action goal status into the SOVD `ExecutionStatus` enum
/// the gateway emits on the wire. Identical mapping to the legacy helper.
std::string sovd_status_from_ros2(ActionGoalStatus status) {
  switch (status) {
    case ActionGoalStatus::ACCEPTED:
    case ActionGoalStatus::EXECUTING:
    case ActionGoalStatus::CANCELING:
      return "running";
    case ActionGoalStatus::SUCCEEDED:
      return "completed";
    case ActionGoalStatus::CANCELED:
    case ActionGoalStatus::ABORTED:
      return "failed";
    case ActionGoalStatus::UNKNOWN:
    default:
      return "running";
  }
}

/// Build the `XMedkitOperationItem` block that decorates every OperationItem
/// returned by the runtime discovery branch. Shared by list_operations and
/// get_operation so the wire shape is identical for both.
dto::XMedkitOperationItem build_service_xmedkit(const ServiceInfo & svc, const std::string & entity_id,
                                                TypeSchemaProvider & type_schemas) {
  dto::XMedkitRos2 ros2;
  ros2.service = svc.full_path;
  ros2.type = svc.type;
  ros2.kind = "service";

  dto::XMedkitOperationItem x_medkit;
  x_medkit.ros2 = ros2;
  x_medkit.entity_id = entity_id;
  x_medkit.source = "ros2_medkit_gateway";

  if (!svc.type.empty()) {
    // The provider caches the schemas per type and shares them, so repeated
    // /operations requests do not rebuild them.
    try {
      if (auto type_info = type_schemas.service_type_info(svc.type)) {
        x_medkit.type_info = *type_info;
      } else {
        MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Could not get type info for service '%s'", svc.type.c_str());
      }
    } catch (const std::exception & e) {
      MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Could not get type info for service '%s': %s", svc.type.c_str(),
                       e.what());
    }
  }
  return x_medkit;
}

dto::XMedkitOperationItem build_action_xmedkit(const ActionInfo & act, const std::string & entity_id,
                                               TypeSchemaProvider & type_schemas) {
  dto::XMedkitRos2 ros2;
  ros2.action = act.full_path;
  ros2.type = act.type;
  ros2.kind = "action";

  dto::XMedkitOperationItem x_medkit;
  x_medkit.ros2 = ros2;
  x_medkit.entity_id = entity_id;
  x_medkit.source = "ros2_medkit_gateway";

  if (!act.type.empty()) {
    try {
      if (auto type_info = type_schemas.action_type_info(act.type)) {
        x_medkit.type_info = *type_info;
      } else {
        MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Could not get type info for action '%s'", act.type.c_str());
      }
    } catch (const std::exception & e) {
      MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Could not get type info for action '%s': %s", act.type.c_str(),
                       e.what());
    }
  }
  return x_medkit;
}

/// Look up a tracked action goal, and refuse it through any entity other than
/// the one it was started on, by type and id, and under any operation but its
/// own (is_execution_of).
///
/// `ActionGoalInfo` carries the owning entity, so the check costs nothing -
/// and without it a goal id is a global handle: an execution started on one
/// app can be read, stopped and cancelled through a completely unrelated
/// entity's URI, and `GET /apps/a/operations/x/executions/{id}` happily
/// answers 200 for an execution belonging to a function. A caller that
/// addresses the wrong entity gets the same "not found" it would get for a
/// wrong id, which is the answer that keeps entity boundaries meaningful.
tl::expected<ActionGoalInfo, ErrorInfo> owned_goal(const HandlerContext & ctx, OperationManager * operation_mgr,
                                                   SovdEntityType entity_type, const std::string & entity_id,
                                                   const std::string & operation_id, const std::string & execution_id) {
  auto goal_info = operation_mgr->get_tracked_goal(execution_id);
  if (goal_info.has_value()) {
    // The executions collection lists a goal under the member a qualified id
    // names, so the item routes have to accept that same id: a client that
    // reads the collection and follows an id it was handed must not be told
    // the execution does not exist.
    //
    // The member half of `goal_belongs_to` is what makes this safe, and the
    // collection applies it too. Parsing a member half only proves the
    // ADDRESSED entity aggregates - not that the member named is one of its
    // members. Without this gate any aggregate could name the owner of
    // someone else's goal and read, stop or cancel it from an unrelated URI.
    //
    // The entity the route names, by its type (route_entity_type). One the
    // cache no longer holds has no operations and no members, and answers
    // only for the goals started through it.
    const auto entity_info = ctx.get_entity_info(entity_id, entity_type);
    const auto & cache = ctx.services().entity_cache();
    AggregatedOperations ops;
    if (auto lookup = resolve_entity_operations(cache, entity_info.sovd_type(), entity_id)) {
      ops = std::move(lookup->ops);
    }
    // A goal with a recorded owner was started through a grouping, whose
    // qualified ids stay its addresses after its members are gone.
    const auto parsed =
        http::parse_member_qualified_id(operation_id, ops.is_aggregated || !goal_info->owner_id.empty());
    if (is_execution_of(*goal_info, entity_type, entity_id, ops, parsed)) {
      return *goal_info;
    }
  }
  return tl::make_unexpected(
      make_error(404, ERR_RESOURCE_NOT_FOUND, "Execution not found",
                 json{{"entity_id", entity_id}, {"operation_id", operation_id}, {"execution_id", execution_id}}));
}

/// Map an `OperationProviderErrorInfo` (from the typed plugin ABI) into the
/// SOVD `x-medkit-plugin-error` wire shape via `make_plugin_error`.
ErrorInfo make_provider_error(const OperationProviderErrorInfo & info, const std::string & entity_id,
                              const std::optional<std::string> & operation_id = std::nullopt) {
  json params{{"entity_id", entity_id}};
  if (operation_id.has_value()) {
    params["operation_id"] = *operation_id;
  }
  return make_plugin_error(info.http_status, info.message, std::move(params));
}

}  // namespace

namespace detail {

/// Shared outcome mapping for the two cancel entry points (DELETE execution
/// and PUT-stop) - issue #576:
/// - kOk: success.
/// - kTimeout: the CancelGoal response did not arrive, so the outcome is
///   UNKNOWN, not a rejection. Reconcile against the tracked goal fed by the
///   /_action/status stream: if the stream already shows CANCELING/CANCELED
///   the cancellation is in fact happening -> success. Otherwise 504 +
///   standard `not-responding` (SOVD: "no response from the underlying
///   entity in time"). The tracked status is NOT written on this path - the
///   status stream stays the authority.
/// - kServiceUnavailable: 503 - the action server is gone; retry may help.
/// - kTransportError: 500 - the request could not be delivered/parsed.
/// - kErrorResponse: 400 + `x-medkit-ros2-action-rejected` - the server
///   answered and definitively refused (return_code 1/2/3). This function is
///   the ONLY place that words those three codes: the transport deliberately
///   keeps no second copy, because only the HTTP layer knows whether the
///   client asked to cancel or to stop, and two hand-maintained tables for
///   the same protocol constants drift silently.
/// - kNotTracked: 404 - the execution no longer exists (evicted between the
///   handler's lookup and the manager's re-check); no request ever reached
///   the action server, so an availability code would misdirect the operator.
///
/// @param verb "Cancel" or "Stop" - keeps each entry point's message wording.
///   Every sentence this function builds is worded from `verb`: the same
///   mapping serves both routes, and a stop request answered with "the action
///   server did not answer the cancel request" names an operation the client
///   never issued. Where the underlying ROS 2 mechanism has to be named - a
///   stop IS carried out as an action cancel - it is named as the cause, after
///   the verb the client used, never in place of it.
/// One table for both execute paths: what the transport could not do decides
/// the status, not the fact that it did not do it. `ERR_NOT_RESPONDING` is the
/// standard code reserved for "no response from the underlying entity in time"
/// and was previously returned from the cancel path alone, while an execute
/// that ran out of time answered the same 500 as one that could not serialize
/// its request.
ErrorInfo map_call_failure(CallOutcome outcome, const std::string & detail, const char * unavailable_code,
                           const char * generic_message, json params, const json & field_errors) {
  params["details"] = detail;
  switch (outcome) {
    case CallOutcome::kInvalidRequest:
      // The client's parameters do not fit the request type, so nothing was
      // sent. `fields` names every field, as for a body that fails the DTO
      // check (`make_body_parse_error`); InvalidMessageError cut `detail` at
      // 512 bytes and escaped the control characters in it.
      params["fields"] = field_errors;
      return make_error(400, ERR_INVALID_PARAMETER, detail, std::move(params));
    case CallOutcome::kTimeout:
      // The message carries the budget the transport measured against, which
      // is the one thing a client can act on: raise it, or stop waiting.
      return make_error(504, ERR_NOT_RESPONDING,
                        detail.empty() ? std::string("The underlying entity did not answer in time") : detail,
                        std::move(params));
    case CallOutcome::kServiceUnavailable:
      return make_error(503, unavailable_code, detail.empty() ? std::string(generic_message) : detail,
                        std::move(params));
    case CallOutcome::kOk:
    case CallOutcome::kTransportError:
      break;
  }
  return make_error(500, unavailable_code, generic_message, std::move(params));
}

std::optional<CancelFailure> map_cancel_result(const ActionCancelResult & result, OperationManager & operation_mgr,
                                               const std::string & execution_id, const char * verb) {
  // Derived rather than passed as a second parameter, so no call site can hand
  // in a verb and a noun that disagree.
  std::string lower_verb(verb);
  if (!lower_verb.empty()) {
    lower_verb[0] = static_cast<char>(std::tolower(static_cast<unsigned char>(lower_verb[0])));
  }
  // "<Verb> failed: <cause>" - keeps the transport's diagnostic, which names
  // the ROS 2 entity that failed, while the sentence still opens on what the
  // client asked for. `fallback` is defensive: every producer of these outcomes
  // sets `error_message`, so it stands in only for a future one that forgets.
  auto attributed = [&result, verb](const char * fallback) {
    return std::string(verb) + " failed: " + (result.error_message.empty() ? fallback : result.error_message);
  };

  switch (result.outcome) {
    case CancelOutcome::kOk:
      return std::nullopt;
    case CancelOutcome::kTimeout: {
      auto tracked = operation_mgr.get_tracked_goal(execution_id);
      if (tracked.has_value() &&
          (tracked->status == ActionGoalStatus::CANCELING || tracked->status == ActionGoalStatus::CANCELED)) {
        return std::nullopt;
      }
      std::string message = std::string(verb) + " outcome unknown: the action server did not answer in time. ";
      // CANCELED already reconciled above, so a terminal status here means
      // the goal finished on its own. Telling the client to watch for
      // progress would describe something that cannot happen - say what the
      // gateway already knows instead, in the vocabulary the resource being
      // named actually answers in (`sovd_status_from_ros2`, not the raw ROS
      // word: the execution resource never emits "succeeded"/"aborted").
      if (tracked.has_value() &&
          (tracked->status == ActionGoalStatus::SUCCEEDED || tracked->status == ActionGoalStatus::ABORTED)) {
        message += "The execution status resource already reports the goal as " +
                   sovd_status_from_ros2(tracked->status) + ", so there is nothing left to " + lower_verb + ".";
      } else {
        // `status` alone cannot express the answer the client is asking for -
        // it renders CANCELED and ABORTED identically as "failed" - so name
        // the field that can.
        message += "Poll the execution status resource and read x-medkit.ros2_status to learn the goal's outcome.";
      }
      return CancelFailure{504, ERR_NOT_RESPONDING, std::move(message)};
    }
    case CancelOutcome::kServiceUnavailable:
      return CancelFailure{503, ERR_X_MEDKIT_ROS2_ACTION_UNAVAILABLE,
                           attributed("the action server's cancel service is not available")};
    case CancelOutcome::kTransportError:
      return CancelFailure{500, ERR_X_MEDKIT_ROS2_ACTION_UNAVAILABLE,
                           attributed("the cancel request could not be completed")};
    case CancelOutcome::kNotTracked:
      return CancelFailure{404, ERR_RESOURCE_NOT_FOUND, "Execution not found"};
    case CancelOutcome::kErrorResponse:
      break;
  }
  std::string message;
  switch (result.return_code) {
    case 1:
      message = std::string(verb) + " request rejected";
      break;
    case 2:
      message = "Unknown execution ID";
      break;
    case 3:
      message = "Execution already terminated";
      break;
    default:
      // A code CancelGoal does not define. The transport's diagnostic quotes
      // the raw code and is the only thing that identifies it, so it is kept
      // as the cause - but it is worded around the action's own cancel, and on
      // the stop route that is not the operation the client issued.
      message = attributed("the action server refused it with a return code the protocol does not define");
  }
  return CancelFailure{400, ERR_X_MEDKIT_ROS2_ACTION_REJECTED, std::move(message)};
}

}  // namespace detail

// =============================================================================
// GET /{entity}/operations - list operations
// =============================================================================

http::Result<dto::Collection<dto::OperationItem>> OperationHandlers::list_operations(const http::TypedRequest & req) {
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

  // Delegate to plugin OperationProvider for plugin-owned entities.
  if (entity_info.is_plugin) {
    auto * pmgr = ctx_.services().plugin_manager();
    auto * op_prov = pmgr ? pmgr->get_operation_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
    if (op_prov == nullptr) {
      return tl::make_unexpected(
          make_error(404, ERR_RESOURCE_NOT_FOUND, "No operation provider for plugin entity '" + entity_id + "'"));
    }
    try {
      auto result = op_prov->list_operations(entity_id);
      if (!result) {
        return tl::make_unexpected(make_provider_error(result.error(), entity_id));
      }
      return *result;
    } catch (const std::exception & e) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw for entity '%s': %s",
                       entity_id.c_str(), e.what());
      return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
    } catch (...) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw unknown exception for entity '%s'",
                       entity_id.c_str());
      return tl::make_unexpected(
          make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
    }
  }

  const auto & cache = ctx_.services().entity_cache();
  auto lookup = resolve_entity_operations(cache, entity_info.sovd_type(), entity_id);
  if (!lookup) {
    return tl::make_unexpected(lookup.error());
  }
  // Typed fan-out for the operations list. Replacement for the legacy raw-JSON
  // `merge_peer_items` mutator: peer items are parsed as `dto::OperationItem`
  // via JsonReader, malformed items are surfaced through `peer_dropped_items`
  // on the standard XMedkitCollection. The fan_out_collection helper still
  // operates on the raw cpp-httplib request - we use the typed-request escape
  // hatch deliberately here; a later commit will accept the typed request
  // directly.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
  // Two different reasons a peer's copy can be missing, and they are not the
  // same answer. The caller asking for no fan-out means the peers were never
  // consulted, and reporting their items anyway is what turns a bidirectionally
  // peered pair into a bounce. A fan-out that ran and came back without them
  // means the peer is not answering, and the tree still knows what it declared.
  const bool fan_out_suppressed = raw_req.has_header("X-Medkit-No-Fan-Out");
  auto * agg = ctx_.aggregation_manager();
  const auto request = cache.begin_peer_collection(entity_info.peer_ids);
  auto fan_out =
      fan_out_collection<dto::OperationItem>(agg, raw_req, &entity_info.peer_targets, &entity_info.member_routes);

  const MemberRef group{entity_info.sovd_type(), entity_id};
  auto observations = complete_observations(request, fan_out.complete_collections);
  // Read after fan-out so a concurrent complete reply can supply the
  // fallback. Only complete replies will be published, independently.
  lookup->ops.peer_changes = cache.retained_peer_changes(entity_info.peer_ids, group, PeerCollection::Operations,
                                                         fan_out.complete_collections, request.declaration);
  const auto & ops = lookup->ops;
  MEDKIT_LOG_DEBUG(HandlerContext::logger(), "Listing operations for %s '%s': %zu services, %zu actions",
                   lookup->entity_type.c_str(), entity_id.c_str(), ops.services.size(), ops.actions.size());

  // Build OperationItem list (services + actions). The wire shape is shared
  // with handle_get_operation so build_service_xmedkit / build_action_xmedkit
  // are factored out into the anon-ns helpers above.
  dto::Collection<dto::OperationItem> collection;
  auto & type_schemas = *ctx_.services().type_schemas();
  RequestTypes types;

  // Use the canonical IDs computed before type filtering, exactly as OpenAPI does.
  const auto item_ids = http::operation_item_ids(ops);
  std::size_t next_index = 0;

  const auto owner_is_remote = [&cache](const MemberRef & owner) {
    return !owner.id.empty() && member_is_peer_contributed(cache, owner);
  };

  // The ROS path an item names, in the form an id carries it. Empty when the
  // item names no path, which is what a peer's malformed item looks like.
  const auto path_half_of = [](const dto::OperationItem & item) -> std::string {
    if (!item.x_medkit.has_value() || !item.x_medkit->ros2.has_value()) {
      return {};
    }
    const auto & ros2 = *item.x_medkit->ros2;
    return http::path_item_id(ros2.service.value_or(ros2.action.value_or(std::string{})));
  };

  // Qualify from the declared tree rather than by counting copies in this
  // response. A response can be short a copy - the caller suppressed fan-out,
  // or a peer did not answer - and counting copies would then hand back a bare
  // id that the execution refuses.
  //
  // The member half goes in front of whichever item half the id already
  // carries, short name or path, so an item this gateway addressed by path is
  // still addressed to the member that owns it.
  std::unordered_map<std::string, std::unordered_set<std::string>> declared_paths;
  const auto qualify_from_declared_tree = [&](dto::OperationItem & item) {
    const std::string path_half = path_half_of(item);
    if (!item.x_medkit || !item.x_medkit->member_ids || item.x_medkit->member_ids->size() != 1) {
      return;
    }
    const auto & member = item.x_medkit->member_ids->front();
    const auto parsed = http::parse_member_qualified_id(item.id, true);
    if (const auto it = declared_paths.find(member + '\n' + item.name);
        it != declared_paths.end() && !path_half.empty() && !it->second.count(path_half) &&
        parsed.item_id == item.name && (!parsed.has_member || parsed.member_id == member)) {
      // The short name on this member still resolves to its old path.
      // The new path reaches the normal uncached member dispatch instead.
      item.id = http::make_member_qualified_id(member, path_half);
      return;
    }
    if (parsed.has_member || (item.id != item.name && item.id != path_half)) {
      return;
    }
    const auto count = item_ids.short_name_counts.find(item.name);
    // A name can move to another member while discovery still resolves its
    // bare form to the previous owner. Always address the live owner then.
    if (item.id == item.name && (count == item_ids.short_name_counts.end() ||
                                 (count->second == 1 && declared_paths.count(member + '\n' + item.name)))) {
      return;
    }
    item.id = http::make_member_qualified_id(member, item.id);
  };

  const auto build_item = [&](const auto & op, bool asynchronous, const MemberRef & owner,
                              const std::string & item_id) {
    dto::OperationItem item;
    item.id = item_id;
    item.name = op.name;
    item.proximity_proof_required = false;
    item.asynchronous_execution = asynchronous;
    if constexpr (std::is_same_v<std::decay_t<decltype(op)>, ServiceInfo>) {
      item.x_medkit = build_service_xmedkit(op, entity_id, type_schemas);
    } else {
      item.x_medkit = build_action_xmedkit(op, entity_id, type_schemas);
    }
    if (!owner.id.empty() && ops.is_aggregated) {
      item.x_medkit->member_ids = std::vector<std::string>{owner.id};
    }
    return item;
  };

  // A peer's operations are held here so ambiguity can be decided without
  // asking anyone. They are not reported from this walk while the peer is
  // reachable - the gateway that owns an operation is the one that reports it -
  // so they are set aside and only fall back into the list below, when the
  // fan-out that should have carried them did not.
  //
  // One item per owner: a path several members expose is each member's own
  // operation.
  std::vector<dto::OperationItem> retained_from_peers;
  /// The owner of each item of `retained_from_peers`, at the same index.
  std::vector<MemberRef> retained_owners;
  const auto copy_key = [](const std::string & member, const std::string & path) {
    return member + '\n' + path;
  };
  std::unordered_map<std::string, std::size_t> declared_peer_items;
  const auto add_items = [&](const auto & op, OperationKind kind) {
    const bool asynchronous = kind == OperationKind::ACTION;
    auto owners = ops.owners_of(kind, op.full_path);
    if (owners.empty()) {
      owners.emplace_back();
    }
    for (const auto & owner : owners) {
      const auto & item_id = item_ids.ids[next_index++];
      declared_paths[copy_key(owner.id, op.name)].insert(http::path_item_id(op.full_path));
      if (item_ids.ambiguous(item_id)) {
        continue;
      }
      const bool remote = owner_is_remote(owner);
      const auto owned = ops.for_owner(kind, op, owner);
      if (!remote && !types.available(type_schemas, owned.type, TypeUse::Operation)) {
        // A live peer may already offer this name before the next refresh.
        // Its bare id would still resolve to the unavailable local copy.
        continue;
      }
      auto item = build_item(owned, asynchronous, owner, item_id);
      if (remote) {
        declared_peer_items.emplace(copy_key(owner.id, op.full_path), retained_from_peers.size());
        retained_from_peers.push_back(std::move(item));
        retained_owners.push_back(owner);
      } else {
        collection.items.push_back(std::move(item));
      }
    }
  };
  for (const auto & svc : ops.services) {
    add_items(svc, OperationKind::SERVICE);
  }
  for (const auto & act : ops.actions) {
    add_items(act, OperationKind::ACTION);
  }

  // Only a group without an available local operation needs a peer
  // observation to keep its link. A normal list read of a visible group
  // must not advance the cache generation when a peer adds an item.
  const bool needs_peer_visibility = (!ops.empty() || ops.peer_filtered_operations) && collection.items.empty();

  // A peer names its members as its own tree names them, and an App whose id
  // collided with a local one was merged under `<peer>__<id>` - so the name the
  // peer sends names the LOCAL leaf here. Re-emitted verbatim it attributes the
  // peer's operation to a member that does not own it, and every id built from
  // that attribution - by this gateway or by a client reading the list - is
  // resolved against the wrong member. The member half of an id the peer
  // already qualified (`x:calibrate`) is read against this gateway's members
  // too, with or without member_ids beside it, and is rewritten the same way.
  // A member the merge dropped, or one the peer never declared, is not served
  // here at all, and neither is any operation of it: returns false for an item
  // whose id is qualified by such a member, or none of whose members is served,
  // which is left out of the list. Read against the peer ID index of the
  // generation the request was validated against, which is the one the fan-out
  // targeted.
  const auto retarget_to_local_member = [agg, &entity_info, &ops](dto::OperationItem & item,
                                                                  const std::string & peer_name) {
    if (agg == nullptr || peer_name.empty()) {
      return true;
    }
    if (item.x_medkit.has_value() && item.x_medkit->member_ids.has_value()) {
      std::vector<std::string> members;
      for (const auto & reported : *item.x_medkit->member_ids) {
        // The merge can place a component in another area. A globally
        // admitted member may not be addressable through this grouping.
        if (auto local = served_member(entity_info.peer_ids, peer_name, reported);
            local && (!ops.is_aggregated || reports_member(ops, *local, peer_name))) {
          members.push_back(std::move(local->id));
        }
      }
      if (members.empty() && !item.x_medkit->member_ids->empty()) {
        return false;
      }
      item.x_medkit->member_ids = std::move(members);
    }
    const auto parsed = http::parse_member_qualified_id(item.id, ops.is_aggregated);
    if (parsed.has_member) {
      const auto member = served_member(entity_info.peer_ids, peer_name, parsed.member_id);
      if (!member || !reports_member(ops, *member, peer_name)) {
        return false;
      }
    }
    auto id = served_member_qualified_id(entity_info.peer_ids, peer_name, item.id);
    if (!id) {
      return false;
    }
    item.id = std::move(*id);
    return true;
  };

  // The copies the peers reported, as `<member>\n<path>`, the member empty for
  // an item that names no single member.
  std::unordered_set<std::string> copies_from_peers;
  std::unordered_set<std::string> paths_from_peers;
  std::unordered_set<std::string> newly_shared;
  PeerObservations partial_providers;
  for (size_t index = 0; index < fan_out.items.size(); ++index) {
    auto & item = fan_out.items[index];
    const auto peer = index < fan_out.item_peers.size() ? fan_out.item_peers[index] : std::string{};
    if (!retarget_to_local_member(item, peer)) {
      continue;
    }
    if (item.x_medkit.has_value() && item.x_medkit->ros2.has_value()) {
      const auto & ros2 = *item.x_medkit->ros2;
      auto path = ros2.service.value_or(ros2.action.value_or(std::string{}));
      if (!path.empty()) {
        const bool one_member = item.x_medkit->member_ids.has_value() && item.x_medkit->member_ids->size() == 1;
        const auto key = copy_key(one_member ? item.x_medkit->member_ids->front() : std::string{}, path);
        const auto known = declared_peer_items.find(key);
        auto observed = observations.find(peer);
        if (one_member && known != declared_peer_items.end()) {
          const auto & owner = retained_owners[known->second];
          const auto & confirmed_id = retained_from_peers[known->second].id;
          const auto parsed = http::parse_member_qualified_id(item.id, true);
          if (observed == observations.end()) {
            // A partial reply can also carry a stale copy, including a
            // different ID for the same path or an already withdrawn path.
            if (ops.peer_changes.excludes(owner, path)) {
              continue;
            }
            if (ops.peer_changes.confirmed_peers.count(peer) || confirmed_id != item.name) {
              item.id = confirmed_id;
            }
          } else if (parsed.item_id == item.name && (!parsed.has_member || parsed.member_id == owner.id)) {
            const auto declared = declared_paths.find(copy_key(owner.id, item.name));
            if (ops.peer_requires_path(owner, path) && declared != declared_paths.end() &&
                declared->second.size() == 1) {
              observed->second.unqualified[owner].insert(path);
            } else if (confirmed_id != item.name) {
              item.id = confirmed_id;
            }
          }
        } else if (one_member && observed == observations.end() && ops.peer_changes.confirmed_peers.count(peer)) {
          const auto & ids = ops.peer_changes.additional_operations;
          const auto confirmed = ids.find(item.x_medkit->member_ids->front());
          if (confirmed == ids.end() || !confirmed->second.count(path)) {
            continue;
          }
          item.id = confirmed->second.at(path);
        } else if (one_member && !peer.empty()) {
          const bool partial = observed == observations.end();
          auto & change = partial ? partial_providers.try_emplace(peer, request).first->second : observed->second;
          change.positive_only = partial;
          const auto & member = item.x_medkit->member_ids->front();
          change.additional_operations[member][path] = item.id;
          change.restores_operation_link = needs_peer_visibility;
          if (ops.is_aggregated && item_ids.short_name_counts.count(item.name) &&
              !declared_paths.count(copy_key(member, item.name))) {
            const auto half = http::parse_member_qualified_id(item.id, true).item_id;
            change.shared_operations[item.name][http::make_member_qualified_id(member, half)] = path;
            newly_shared.insert(item.name);
          }
        }
        // Starting an undiscovered bare operation needs a reply from
        // every contributing peer. Its member ID addresses the responding
        // owner even when another gateway has gone silent.
        if (one_member && known == declared_peer_items.end() && ops.is_aggregated &&
            entity_info.peer_targets.size() > 1 && fan_out.partial &&
            !http::parse_member_qualified_id(item.id, true).has_member) {
          item.id = http::make_member_qualified_id(item.x_medkit->member_ids->front(), item.id);
        }
        copies_from_peers.insert(key);
        if (http::parse_member_qualified_id(item.id, true).item_id == http::path_item_id(path)) {
          paths_from_peers.insert(key);
        }
      }
    }
    qualify_from_declared_tree(item);
    collection.items.push_back(std::move(item));
  }

  if (!fan_out_suppressed) {
    for (size_t index = 0; index < retained_from_peers.size(); ++index) {
      auto & item = retained_from_peers[index];
      const auto & ros2 = *item.x_medkit->ros2;
      auto path = ros2.service.value_or(ros2.action.value_or(std::string{}));
      const std::string owner = item.x_medkit->member_ids.has_value() && !item.x_medkit->member_ids->empty()
                                    ? item.x_medkit->member_ids->front()
                                    : std::string{};
      const auto & member = retained_owners[index];
      const auto key = copy_key(owner, path);
      if (ops.peer_changes.excludes(member, path)) {
        continue;
      }
      auto * observed = owner_observation(cache, member, observations, group, PeerCollection::Operations);
      if (!path.empty() && (copies_from_peers.count(key) || copies_from_peers.count(copy_key({}, path)))) {
        const auto declared = ops.peer_operation_paths.find(member);
        const bool already_qualified = declared != ops.peer_operation_paths.end() && declared->second.count(path);
        if (!already_qualified && paths_from_peers.count(key) && observed) {
          observed->qualified[member].insert(path);
        }
        continue;
      }
      if (!path.empty() && observed) {
        observed->withdrawn[member].insert(path);
        continue;
      }
      // `available` is a statement about the MEMBER, not about the fan-out:
      // false means the gateway that owns the item is not answering, so a
      // request for it cannot be served. A fan-out reaching this gateway with
      // nothing for this path says nothing on its own - it also never ran when
      // no peer contributes this entity, which is the ordinary shape of a
      // grouping declared here that hosts a member another gateway runs. The
      // member's own reachability is what a request for the item will meet,
      // and it is the same reading `dispatch_to_member` acts on, so the listing
      // and the execution cannot disagree.
      if (!member.id.empty() && member_is_unreachable(ctx_, member)) {
        item.x_medkit->available = false;
      }
      collection.items.push_back(std::move(item));
    }
    if (!entity_info.peer_targets.empty()) {
      // Add incomplete observations only after deciding withdrawals.
      observations.merge(partial_providers);
      cache.observe_peer_collection(entity_info.peer_ids, group, PeerCollection::Operations, std::move(observations));
    }
  }

  // Two live providers may already use different ids for the same short
  // name (one owner needs a path). A bare id would still be ambiguous.
  if (ops.is_aggregated) {
    std::unordered_set<std::string> names;
    for (const auto & item : collection.items) {
      if (!names.insert(item.name).second) {
        newly_shared.insert(item.name);
      }
    }
  }
  if (!newly_shared.empty()) {
    for (auto & item : collection.items) {
      if (item.id == item.name && newly_shared.count(item.name) && item.x_medkit && item.x_medkit->member_ids &&
          item.x_medkit->member_ids->size() == 1) {
        item.id = http::make_member_qualified_id(item.x_medkit->member_ids->front(), item.id);
      }
    }
  }
  // Catches ambiguity the declared tree has not seen: a copy that only reached
  // this gateway through the fan-out, from a member whose operations are not in
  // the local cache yet. An id only one item carries is left alone - it already
  // names one thing, and rewriting it would break every client sending it.
  http::qualify_ambiguous_ids(collection.items, [](const dto::OperationItem & item) {
    return item.x_medkit.has_value() && item.x_medkit->member_ids.has_value() ? &*item.x_medkit->member_ids : nullptr;
  });

  if (fan_out.partial || !fan_out.dropped_items.empty()) {
    dto::XMedkitCollection xm;
    if (fan_out.partial) {
      xm.partial = true;
      xm.failed_peers = fan_out.failed_peers;
      xm.peer_failures = fan_out.peer_failures;
    }
    if (!fan_out.dropped_items.empty()) {
      xm.peer_dropped_items = fan_out.dropped_items;
    }
    collection.x_medkit = std::move(xm);
  }
  return collection;
}

// =============================================================================
// GET /{entity}/operations/{op_id} - get operation details
// =============================================================================

http::Result<dto::OperationDetail> OperationHandlers::get_operation(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto op_id_result = read_operation_id(req);
  if (!op_id_result) {
    return tl::make_unexpected(op_id_result.error());
  }
  const std::string operation_id = *op_id_result;

  auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
  if (!entity_result) {
    return tl::make_unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto entity_info = *entity_result;

  if (entity_info.is_plugin) {
    auto * pmgr = ctx_.services().plugin_manager();
    auto * op_prov = pmgr ? pmgr->get_operation_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
    if (op_prov == nullptr) {
      return tl::make_unexpected(
          make_error(404, ERR_OPERATION_NOT_FOUND, "No operation provider for plugin entity '" + entity_id + "'"));
    }
    try {
      auto result = op_prov->get_operation(entity_id, operation_id);
      if (!result) {
        return tl::make_unexpected(make_provider_error(result.error(), entity_id, operation_id));
      }
      dto::OperationDetail detail;
      detail.item = std::move(*result);
      return detail;
    } catch (const std::exception & e) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw for entity '%s': %s",
                       entity_id.c_str(), e.what());
      return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
    } catch (...) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw unknown exception for entity '%s'",
                       entity_id.c_str());
      return tl::make_unexpected(
          make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
    }
  }

  const auto & cache = ctx_.services().entity_cache();
  auto lookup = resolve_entity_operations(cache, entity_info.sovd_type(), entity_id);
  if (!lookup) {
    return tl::make_unexpected(lookup.error());
  }
  const auto & ops = lookup->ops;

  // A qualified id is accepted wherever the entity has members to name.
  // A bare id must resolve uniquely, including recovered peer providers.
  auto parsed = http::parse_member_qualified_id(operation_id, ops.is_aggregated);
  if (parsed.has_member && !names_a_member(ops, parsed.member_id)) {
    return tl::make_unexpected(
        make_error(404, ERR_RESOURCE_NOT_FOUND, "Member not found in entity",
                   json{{"entity_id", entity_id}, {"operation_id", operation_id}, {"member_id", parsed.member_id}}));
  }

  auto resolved = resolve_operation(ops, parsed);
  if (!resolved.found()) {
    return tl::make_unexpected(make_error(404, ERR_OPERATION_NOT_FOUND, "Operation not found",
                                          json{{"entity_id", entity_id}, {"operation_id", operation_id}}));
  }

  // A read refuses exactly what an execution refuses. Describing one of several
  // operations under an id that names them all tells the caller it holds an
  // address it does not hold, and the next thing it does with that id is run
  // it - where the same id is a 400. The collection no longer offers such an
  // id, so only a stale one arrives here, and it leaves with the ids that work.
  if (auto error = operation_address_error(ops, parsed, entity_id, operation_id, &ctx_); error.has_value()) {
    return tl::make_unexpected(std::move(*error));
  }

  auto & type_schemas = *ctx_.services().type_schemas();

  const auto & full_path = resolved.service ? resolved.service->full_path : resolved.action->full_path;
  const auto & type = resolved.service ? resolved.service->type : resolved.action->type;
  const auto owner = owner_for(ops, resolved.kind(), full_path, parsed);
  if ((owner.id.empty() || !member_is_peer_contributed(cache, owner)) &&
      !type_schemas.type_available(type, TypeUse::Operation)) {
    return tl::make_unexpected(type_support_error(type, {{"entity_id", entity_id}, {"operation_id", operation_id}}));
  }

  dto::OperationDetail detail;
  // The id echoes what was requested, so a caller that took a qualified id out
  // of the collection sees the same id come back and can keep using it.
  detail.item.id = operation_id;
  if (resolved.service.has_value()) {
    detail.item.name = resolved.service->name;
    detail.item.proximity_proof_required = false;
    detail.item.asynchronous_execution = false;
    detail.item.x_medkit = build_service_xmedkit(*resolved.service, entity_id, type_schemas);
  } else {
    detail.item.name = resolved.action->name;
    detail.item.proximity_proof_required = false;
    detail.item.asynchronous_execution = true;
    detail.item.x_medkit = build_action_xmedkit(*resolved.action, entity_id, type_schemas);
  }

  // A retained member's operation is still described, because the description
  // is what was retained - but it says it cannot be served, so a client reading
  // the item on its own learns what the collection already told it, instead of
  // an absent field that means the opposite.
  if (!owner.id.empty() && member_is_unreachable(ctx_, owner)) {
    detail.item.x_medkit->available = false;
  }
  return detail;
}

// =============================================================================
// POST /{entity}/operations/{op_id}/executions - start execution
// =============================================================================

http::Result<
    std::pair<std::variant<dto::OperationExecutionResult, dto::ExecutionCreateAsync>, http::ResponseAttachments>>
OperationHandlers::create_execution(const http::TypedRequest & req, dto::ExecutionCreateRequest body) {
  using ResultVariant = std::variant<dto::OperationExecutionResult, dto::ExecutionCreateAsync>;
  using SuccessPair = std::pair<ResultVariant, http::ResponseAttachments>;

  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto op_id_result = read_operation_id(req);
  if (!op_id_result) {
    return tl::make_unexpected(op_id_result.error());
  }
  const std::string operation_id = *op_id_result;

  auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
  if (!entity_result) {
    return tl::make_unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto entity_info = *entity_result;

  // Locks gate all mutating operations, including plugin-owned entities.
  if (auto lock_err = ctx_.validate_lock_access(req, entity_info, "operations"); !lock_err) {
    return tl::make_unexpected(lock_err.error());
  }

  // Plugin delegation: the plugin's `execute_operation` returns the typed
  // `OperationExecutionResult` envelope. Pre-typed plugins kept the raw JSON
  // body shape, so the wire format is unchanged.
  if (entity_info.is_plugin) {
    auto * pmgr = ctx_.services().plugin_manager();
    auto * op_prov = pmgr ? pmgr->get_operation_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
    if (op_prov == nullptr) {
      return tl::make_unexpected(
          make_error(404, ERR_OPERATION_NOT_FOUND, "No operation provider for plugin entity '" + entity_id + "'"));
    }
    // Plugin ABI takes the raw parameter payload. Pre-typed handlers passed
    // the full request body JSON through (plugins read their own operation-
    // specific keys, e.g. OPC-UA reads `fault_code` / `comment`, UDS reads
    // `session_type` / `reset_type`). Preserve that contract by re-parsing
    // the raw body so callers do not have to wrap operation parameters in
    // a `parameters` / `goal` / `request` envelope when targeting plugin
    // entities. The typed `ExecutionCreateRequest` DTO still drives the ROS
    // runtime path below where the envelope is the SOVD-conforming shape.
    json params = json::object();
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
    if (!raw_req.body.empty()) {
      auto parsed = json::parse(raw_req.body, nullptr, false);
      if (!parsed.is_discarded() && parsed.is_object()) {
        params = std::move(parsed);
      }
    }
    try {
      auto result = op_prov->execute_operation(entity_id, operation_id, params);
      if (!result) {
        return tl::make_unexpected(make_provider_error(result.error(), entity_id, operation_id));
      }
      return SuccessPair{ResultVariant{std::move(*result)}, http::ResponseAttachments{}};
    } catch (const std::exception & e) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw for entity '%s': %s",
                       entity_id.c_str(), e.what());
      return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
    } catch (...) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw unknown exception for entity '%s'",
                       entity_id.c_str());
      return tl::make_unexpected(
          make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
    }
  }

  // Runtime discovery branch.
  const auto & cache = ctx_.services().entity_cache();
  auto lookup = resolve_entity_operations(cache, entity_info.sovd_type(), entity_id);
  if (!lookup) {
    return tl::make_unexpected(lookup.error());
  }
  const auto & ops = lookup->ops;
  // `EntityInfo` already carries the right key for all four types; the previous
  // "app_id if it is an app, else component_id" put `component_id` in the error
  // params of every area and function caller whose goal was rejected, naming a
  // field the caller never sent.
  const std::string & id_field = entity_info.id_field;

  auto parsed = http::parse_member_qualified_id(operation_id, ops.is_aggregated);
  if (parsed.has_member && !names_a_member(ops, parsed.member_id)) {
    return tl::make_unexpected(
        make_error(404, ERR_RESOURCE_NOT_FOUND, "Member not found in entity",
                   json{{"entity_id", entity_id}, {"operation_id", operation_id}, {"member_id", parsed.member_id}}));
  }

  auto resolved = resolve_operation(ops, parsed);
  if (!resolved.found() && ops.is_aggregated && !parsed.item_id.empty()) {
    // The listing offers a peer member's operation through the fan-out before
    // this cache holds it, so the start goes to that member. Only as a
    // fallback: an operation the cache holds under the named member, as one
    // of an App a named Component hosts, has its owner and is not forwarded.
    std::string target = parsed.item_id;
    ForwardedGoalInfo start;
    start.entity_type = entity_info.sovd_type();
    start.entity_id = entity_id;
    if (parsed.has_member) {
      if (const auto member = named_member(ops, parsed.member_id);
          member.has_value() && !member_holds_operation_named(cache, ops, *member, parsed.item_id)) {
        // The member answers 404 itself for an operation it lacks.
        start.member_id = member->id;
        start.member_type = member->type;
        const auto slash = parsed.item_id.rfind('/');
        start.operation_name = slash == std::string::npos ? parsed.item_id : parsed.item_id.substr(slash + 1);
        if (slash != std::string::npos) {
          start.action_path = parsed.item_id.front() == '/' ? parsed.item_id : "/" + parsed.item_id;
        } else if (auto listed = ops.peer_changes.additional_operations.find(member->id);
                   listed != ops.peer_changes.additional_operations.end()) {
          // A recovered action has no discovery entry yet. Retain the
          // path the owner listed for this short id, including for goals
          // that outlive a server replacement at a different path.
          for (const auto & [path, id] : listed->second) {
            if (http::parse_member_qualified_id(id, true).item_id == parsed.item_id) {
              if (!start.action_path.empty()) {
                return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Ambiguous operation id",
                                                      json{{"entity_id", entity_id}, {"operation_id", operation_id}}));
              }
              start.action_path = path;
            }
          }
        }
      }
    } else if (!entity_info.peer_targets.empty()) {
      // A bare id names the member the listing shows it under: one read of
      // the peers' operations, made only on this miss, settles which member
      // that is, or that several are and the id is ambiguous. A peer the read
      // did not hear from may list the id too, so nothing is started then.
      const auto live = live_peer_operations(ctx_, req, entity_info, ops);
      if (!live.unanswered_peers.empty()) {
        return tl::make_unexpected(make_error(
            504, ERR_NOT_RESPONDING, "A peer did not answer the lookup of the operation",
            json{{"entity_id", entity_id},
                 {"operation_id", operation_id},
                 {"failed_peers", live.unanswered_peers},
                 {"details",
                  "A bare id this gateway's cache does not hold is looked up on the peers that contribute the "
                  "entity; retry, or name the member with a qualified id"}}));
      }
      const auto live_resolved = resolve_operation(live.ops, parsed);
      if (live_resolved.found()) {
        if (auto error = operation_address_error(live.ops, parsed, entity_id, operation_id); error.has_value()) {
          return tl::make_unexpected(std::move(*error));
        }
        start.operation_name = live_resolved.action ? live_resolved.action->name : live_resolved.service->name;
        start.action_path = live_resolved.action ? live_resolved.action->full_path : std::string{};
        const std::string & path =
            live_resolved.action ? live_resolved.action->full_path : live_resolved.service->full_path;
        if (auto owner = owner_for(live.ops, live_resolved.kind(), path, parsed); names_a_member(ops, owner)) {
          start.member_id = owner.id;
          start.member_type = owner.type;
          target = owner_operation_id(live.ops, owner, start.operation_name, path);
        }
      }
    }
    if (!start.member_id.empty()) {
      PeerMemberRoute route;
      const MemberRef member{start.member_type, start.member_id};
      auto dispatch = ctx_.dispatch_to_member(req, member, "operations/" + target + "/executions",
                                              json{{"entity_id", entity_id}, {"operation_id", operation_id}}, &route,
                                              ops.expected_peer(member));
      if (!dispatch) {
        return tl::make_unexpected(dispatch.error());
      }
      if (*dispatch == MemberDispatch::kForwarded) {
        start.peer_operation_id = target;
        record_forwarded_start(ctx_, std::move(start), std::move(route));
        return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
      }
    }
  }
  if (!resolved.found()) {
    return tl::make_unexpected(make_error(404, ERR_OPERATION_NOT_FOUND, "Operation not found",
                                          json{{"entity_id", entity_id}, {"operation_id", operation_id}}));
  }

  // An id that names more than one operation would run whichever was walked
  // first, and the caller would never learn which. An id that names a single
  // operation still executes, which is what every current client sends, and an
  // id that names nothing was already answered as not found above.
  //
  // The qualified form is checked too. Naming the member narrows the set, but
  // one member that uses the same short name at two ROS paths is still not
  // identified by it - there the item half has to be the ROS path, which is the
  // form the collection offers for exactly those copies.
  if (auto error = operation_address_error(ops, parsed, entity_id, operation_id, &ctx_, OperationAccess::Start);
      error.has_value()) {
    return tl::make_unexpected(std::move(*error));
  }

  // Whoever ends up owning the resolved operation must be reachable, and must
  // run it themselves when they are another gateway. The service behind this id
  // lives on the owner's ROS graph; calling it from here finds nothing and
  // reports the member's own operation as unavailable.
  {
    const std::string & full_path =
        resolved.service.has_value() ? resolved.service->full_path : resolved.action->full_path;
    if (const MemberRef owner = owner_for(ops, resolved.kind(), full_path, parsed); !owner.id.empty()) {
      PeerMemberRoute route;
      // Use the item id the owner advertised. Older peers accept only the
      // short name; peers that disambiguate a hidden sibling require a path.
      const auto target =
          owner_operation_id(ops, owner, resolved.action ? resolved.action->name : resolved.service->name, full_path);
      auto dispatch = ctx_.dispatch_to_member(req, owner, "operations/" + target + "/executions",
                                              json{{"entity_id", entity_id}, {"operation_id", operation_id}}, &route,
                                              ops.expected_peer(owner));
      if (!dispatch) {
        return tl::make_unexpected(dispatch.error());
      }
      if (*dispatch == MemberDispatch::kForwarded) {
        if (ops.is_aggregated && resolved.action.has_value()) {
          ForwardedGoalInfo start;
          start.entity_type = entity_info.sovd_type();
          start.entity_id = entity_id;
          start.member_id = owner.id;
          start.member_type = owner.type;
          start.operation_name = resolved.action->name;
          start.action_path = full_path;
          start.peer_operation_id = target;
          record_forwarded_start(ctx_, std::move(start), std::move(route));
        }
        return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
      }
    }
  }

  const std::optional<ServiceInfo> & service_info = resolved.service;
  const std::optional<ActionInfo> & action_info = resolved.action;

  // A forwarded operation runs with the owner's installed interfaces. Check
  // only after dispatch, using the very type the local client will load.
  const std::string & type = body.type ? *body.type : (action_info ? action_info->type : service_info->type);
  if (body.type &&
      (!OperationManager::is_valid_message_type(type) ||
       !(action_info ? OperationManager::is_action_type(type) : OperationManager::is_service_type(type)))) {
    return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid operation type format",
                                          json{{"type", type}, {"operation_id", operation_id}}));
  }
  if (!ctx_.services().type_schemas()->type_available(type, TypeUse::Operation)) {
    return tl::make_unexpected(type_support_error(type, {{id_field, entity_id}, {"operation_id", operation_id}}));
  }

  auto * operation_mgr = ctx_.services().operation_manager();

  // ---- Action (asynchronous: 202 + Location) ----
  if (action_info.has_value()) {
    json goal_data = json::object();
    if (body.parameters.has_value()) {
      goal_data = *body.parameters;
    } else if (body.goal.has_value()) {
      goal_data = *body.goal;
    }

    // The member that owns the action, for a grouping entity - the one whose
    // operation ids can be qualified: recorded with the goal, as the grouping
    // stops listing the action when its server goes.
    const std::string owner_id =
        ops.is_aggregated ? owner_for(ops, OperationKind::ACTION, action_info->full_path, parsed).id : std::string{};
    auto action_result = operation_mgr->send_action_goal(action_info->full_path, type, goal_data, entity_id,
                                                         entity_info.sovd_type(), owner_id);

    if (action_result.success && action_result.goal_accepted) {
      dto::ExecutionCreateAsync async_dto;
      async_dto.id = action_result.goal_id;
      async_dto.status = "running";

      // The created execution is a sub-resource of the collection this POST
      // targeted, so append the new id to the request path. Hand-building the
      // prefix from an apps/components pair points areas and functions
      // clients - the route is registered for all four entity types - into
      // the components collection, and bypasses api_path() besides.
      // child_resource_path drops a caller trailing slash, which would
      // otherwise make the Location a double slash that answers 404.
      const std::string location = child_resource_path(req.path(), action_result.goal_id);

      http::ResponseAttachments att;
      att.with_location(location);
      // dto_alternate_status<ExecutionCreateAsync> == 202, so the framework
      // emits the 202 status without an explicit override here.
      return SuccessPair{ResultVariant{std::move(async_dto)}, std::move(att)};
    }
    if (action_result.success && !action_result.goal_accepted) {
      return tl::make_unexpected(make_error(
          400, ERR_X_MEDKIT_ROS2_ACTION_REJECTED, "Goal rejected",
          json{{id_field, entity_id},
               {"operation_id", operation_id},
               {"details", action_result.error_message.empty() ? "Goal rejected" : action_result.error_message}}));
    }
    return tl::make_unexpected(detail::map_call_failure(action_result.outcome, action_result.error_message,
                                                        ERR_X_MEDKIT_ROS2_ACTION_UNAVAILABLE, "Action execution failed",
                                                        json{{id_field, entity_id}, {"operation_id", operation_id}},
                                                        action_result.field_errors));
  }

  // ---- Service (synchronous: 200) ----
  // service_info.has_value() is guaranteed here because the !service && !action
  // 404 branch returned earlier.
  json request_data = json::object();
  if (body.parameters.has_value()) {
    request_data = *body.parameters;
  } else if (body.request.has_value()) {
    request_data = *body.request;
  }

  auto svc_result = operation_mgr->call_service(service_info->full_path, type, request_data);
  if (svc_result.success) {
    // Wire shape: `{"parameters": <ros_response>}`. The DTO envelope
    // `OperationExecutionResult` is opaque so the bare object is emitted
    // verbatim by `JsonWriter<OperationExecutionResult>`.
    dto::OperationExecutionResult sync_result;
    sync_result.content = json{{"parameters", svc_result.response}};
    return SuccessPair{ResultVariant{std::move(sync_result)}, http::ResponseAttachments{}};
  }
  // Inline service-error path is replaced with the framework error channel:
  // `make_error` produces a SOVD GenericError that the typed wrapper renders.
  return tl::make_unexpected(detail::map_call_failure(
      svc_result.outcome, svc_result.error_message, ERR_X_MEDKIT_ROS2_SERVICE_UNAVAILABLE, "Service call failed",
      json{{id_field, entity_id}, {"operation_id", operation_id}}, svc_result.field_errors));
}

// =============================================================================
// GET /{entity}/operations/{op_id}/executions - list executions
// =============================================================================

http::Result<dto::Collection<dto::ExecutionId>> OperationHandlers::list_executions(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto op_id_result = read_operation_id(req);
  if (!op_id_result) {
    return tl::make_unexpected(op_id_result.error());
  }
  const std::string operation_id = *op_id_result;
  auto * operation_mgr = ctx_.services().operation_manager();

  auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
  if (!entity_result) {
    auto error = flatten_validator_error(entity_result.error());
    // An entity that left the cache, as an App does with its node in runtime
    // discovery, still has the goals started through it, and its execution
    // routes answer them: whether the id is gone, or held by an entity of
    // another type, which the route refuses as the wrong type.
    const bool absent = error.http_status == 404 && error.code == ERR_ENTITY_NOT_FOUND;
    const bool held_by_another_type =
        error.http_status == 400 && error.code == ERR_INVALID_PARAMETER && error.params.contains("actual_type");
    if (absent || held_by_another_type) {
      auto tracked =
          tracked_executions(*operation_mgr, route_entity_type(req), entity_id, AggregatedOperations{}, operation_id);
      if (!tracked.items.empty()) {
        return tracked;
      }
    }
    return tl::make_unexpected(std::move(error));
  }
  const auto entity_info = *entity_result;

  // Typed Collection<ExecutionId>; the wire shape is `{"items": [{"id": "..."}]}`
  // per JsonWriter<Collection<ExecutionId>>::write.
  dto::Collection<dto::ExecutionId> collection;

  // A plugin operation runs to completion inside execute_operation, so nothing
  // is ever tracked for it and the collection is empty by construction. The
  // provider still decides whether the operation exists at all, so a typo is a
  // miss here and not an empty success.
  if (entity_info.is_plugin) {
    auto * pmgr = ctx_.services().plugin_manager();
    auto * op_prov = pmgr ? pmgr->get_operation_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
    if (op_prov == nullptr) {
      return tl::make_unexpected(
          make_error(404, ERR_OPERATION_NOT_FOUND, "No operation provider for plugin entity '" + entity_id + "'"));
    }
    try {
      auto result = op_prov->get_operation(entity_id, operation_id);
      if (!result) {
        return tl::make_unexpected(make_provider_error(result.error(), entity_id, operation_id));
      }
      return collection;
    } catch (const std::exception & e) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw for entity '%s': %s",
                       entity_id.c_str(), e.what());
      return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
    } catch (...) {
      MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin OperationProvider threw unknown exception for entity '%s'",
                       entity_id.c_str());
      return tl::make_unexpected(
          make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
    }
  }

  // The route is mounted on all four entity types, so the lookup has to cover
  // all four. It used to reach for the component cache and then the app cache
  // and 404 otherwise, which made an area or a function report that the entity
  // did not exist - immediately after the same entity listed the operation.
  // `resolve_entity_operations` is the same lookup `list_operations` uses, so
  // the two endpoints now agree on what an entity's operations are.
  const auto & cache = ctx_.services().entity_cache();
  auto lookup = resolve_entity_operations(cache, entity_info.sovd_type(), entity_id);
  if (!lookup) {
    return tl::make_unexpected(lookup.error());
  }
  const auto & ops = lookup->ops;

  // The executions of an operation are addressed by the id that addresses the
  // operation, resolved by the one rule the collection lists it under. Deriving
  // a ROS path by joining the entity's namespace to the id instead names a path
  // no member need have: an id can carry a member half or be a ROS path, and a
  // member's namespace is its own, not the aggregate's. A Component that lost
  // its last App aggregates nothing now, and the goals it forwarded keep its
  // qualified ids.
  auto parsed = http::parse_member_qualified_id(
      operation_id, ops.is_aggregated || has_forwarded_record(*operation_mgr, entity_info.sovd_type(), entity_id));
  if (parsed.has_member && !names_a_member(ops, parsed.member_id)) {
    // A member that left the cache, as an App does with its node in runtime
    // discovery, still names the goals started through this entity on it:
    // those tracked here, and those forwarded to it, still on its peer.
    auto tracked = tracked_executions(*operation_mgr, entity_info.sovd_type(), entity_id, ops, operation_id);
    if (!tracked.items.empty()) {
      return tracked;
    }
    if (auto record = parsed.item_id.empty() ? std::nullopt
                                             : sole_forwarded_record(*operation_mgr, entity_info.sovd_type(), entity_id,
                                                                     parsed.item_id, parsed.member_id)) {
      auto dispatch = dispatch_to_forwarded_member(ctx_, req, *record,
                                                   json{{"entity_id", entity_id}, {"operation_id", operation_id}});
      if (!dispatch) {
        return tl::make_unexpected(dispatch.error());
      }
      if (*dispatch == MemberDispatch::kForwarded) {
        return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
      }
    }
    return tl::make_unexpected(
        make_error(404, ERR_RESOURCE_NOT_FOUND, "Member not found in entity",
                   json{{"entity_id", entity_id}, {"operation_id", operation_id}, {"member_id", parsed.member_id}}));
  }

  auto resolved = resolve_operation(ops, parsed);
  const auto resolution_error = operation_address_error(ops, parsed, entity_id, operation_id, &ctx_);
  if (!resolved.found() || (resolution_error && resolution_error->http_status == 404)) {
    // An operation whose action server is gone still has its tracked goals,
    // and the item routes answer them: the list answers them too. A goal lives
    // on the gateway that sent it, so the list goes to the member that holds
    // the goals: the one a qualified id names, or, for a bare id, the one
    // member this entity forwarded goals to under it, on its recorded peer
    // route once the member left the cache. A member half followed by nothing
    // names no operation.
    const std::string resource = "operations/" + parsed.item_id + "/executions";
    const json params{{"entity_id", entity_id}, {"operation_id", operation_id}};
    auto tracked = tracked_executions(*operation_mgr, entity_info.sovd_type(), entity_id, ops, operation_id);
    std::optional<http::Result<MemberDispatch>> dispatched;
    if (tracked.items.empty() && !parsed.item_id.empty()) {
      const auto target = resolved.action ? http::path_item_id(resolved.action->full_path) : parsed.item_id;
      if (auto record =
              sole_forwarded_record(*operation_mgr, entity_info.sovd_type(), entity_id, target, parsed.member_id)) {
        dispatched = dispatch_to_forwarded_member(ctx_, req, *record, params);
      } else if (parsed.has_member && !resolution_error) {
        if (const auto member = named_member(ops, parsed.member_id)) {
          dispatched = ctx_.dispatch_to_member(req, *member, resource, params, nullptr, ops.expected_peer(*member));
        }
      }
    }
    if (dispatched.has_value()) {
      const auto & dispatch = *dispatched;
      if (!dispatch) {
        return tl::make_unexpected(dispatch.error());
      }
      if (*dispatch == MemberDispatch::kForwarded) {
        return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
      }
    }
    if (!tracked.items.empty()) {
      return tracked;
    }
    return tl::make_unexpected(make_error(404, ERR_OPERATION_NOT_FOUND, "Operation not found",
                                          json{{"entity_id", entity_id}, {"operation_id", operation_id}}));
  }

  if (resolution_error) {
    return tl::make_unexpected(*resolution_error);
  }

  // The goals of an operation live on the gateway that sent them, which is the
  // one that owns the member - the same gateway POST reached to create them.
  // Answering from the local tracking map instead reports an empty collection
  // for goals that exist.
  const std::string & full_path =
      resolved.service.has_value() ? resolved.service->full_path : resolved.action->full_path;
  if (const MemberRef owner = owner_for(ops, resolved.kind(), full_path, parsed); !owner.id.empty()) {
    const auto target =
        owner_operation_id(ops, owner, resolved.action ? resolved.action->name : resolved.service->name, full_path);
    auto dispatch = ctx_.dispatch_to_member(req, owner, "operations/" + target + "/executions",
                                            json{{"entity_id", entity_id}, {"operation_id", operation_id}}, nullptr,
                                            ops.expected_peer(owner));
    if (!dispatch) {
      return tl::make_unexpected(dispatch.error());
    }
    if (*dispatch == MemberDispatch::kForwarded) {
      return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
    }
  }

  // Only an action produces an execution resource: a service call returns its
  // result inside the POST and leaves nothing to address afterwards. Its
  // executions collection therefore exists and is empty, which is a different
  // answer from the 404 an id naming no operation gets above - and the two have
  // to stay different, because a client reading a collection of executions
  // cannot otherwise tell a synchronous operation from a mistyped id.
  if (resolved.action.has_value()) {
    for (const auto & goal : operation_mgr->get_goals_for_action(resolved.action->full_path)) {
      // An action reachable through several entities is one action with one
      // set of goals, so the collection has to say whose executions it lists.
      // `create_execution` records the goal under the entity the POST
      // addressed, which is the aggregate when the caller started it through
      // one; the same execution is also reachable under the member a
      // qualified id names, because that member is how the caller selects it.
      // Both readings are legitimate, so either match keeps the execution -
      // testing only one of them empties the collection for the other - and
      // each is by type and id and by the operation, the rule the execution's
      // own routes answer by.
      if (!is_execution_of(goal, entity_info.sovd_type(), entity_id, ops, parsed)) {
        continue;
      }
      dto::ExecutionId item;
      item.id = goal.goal_id;
      collection.items.push_back(std::move(item));
    }
  }
  return collection;
}

// =============================================================================
// GET /{entity}/operations/{op_id}/executions/{exec_id} - execution status
// =============================================================================

http::Result<dto::OperationExecution> OperationHandlers::get_execution(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto op_id_result = read_operation_id(req);
  if (!op_id_result) {
    return tl::make_unexpected(op_id_result.error());
  }
  const std::string operation_id = *op_id_result;

  auto exec_id_result = read_execution_id(req);
  if (!exec_id_result) {
    return tl::make_unexpected(exec_id_result.error());
  }
  const std::string execution_id = *exec_id_result;

  if (auto vr = ctx_.validate_entity_id(entity_id); !vr) {
    return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid entity ID",
                                          json{{"details", vr.error()}, {"entity_id", entity_id}}));
  }

  {
    auto dispatch = dispatch_execution_to_owner(ctx_, req, entity_id, operation_id, execution_id);
    if (!dispatch) {
      return tl::make_unexpected(dispatch.error());
    }
    if (*dispatch == MemberDispatch::kForwarded) {
      return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
    }
  }

  auto * operation_mgr = ctx_.services().operation_manager();
  auto goal_info = owned_goal(ctx_, operation_mgr, route_entity_type(req), entity_id, operation_id, execution_id);
  if (!goal_info) {
    return tl::make_unexpected(goal_info.error());
  }

  dto::OperationExecution exec_dto;
  exec_dto.status = sovd_status_from_ros2(goal_info->status);
  exec_dto.capability = "execute";

  if (!goal_info->last_feedback.is_null() && !goal_info->last_feedback.empty()) {
    exec_dto.parameters = goal_info->last_feedback;
  }

  dto::XMedkitRos2 exec_ros2;
  exec_ros2.action = goal_info->action_path;
  exec_ros2.type = goal_info->action_type;

  dto::XMedkitOperationExecution exec_x_medkit;
  exec_x_medkit.goal_id = execution_id;
  exec_x_medkit.ros2_status = action_status_to_string(goal_info->status);
  exec_x_medkit.ros2 = exec_ros2;
  exec_dto.x_medkit = exec_x_medkit;
  return exec_dto;
}

// =============================================================================
// DELETE /{entity}/operations/{op_id}/executions/{exec_id} - cancel
// =============================================================================

http::Result<http::NoContent> OperationHandlers::cancel_execution(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto op_id_result = read_operation_id(req);
  if (!op_id_result) {
    return tl::make_unexpected(op_id_result.error());
  }
  const std::string operation_id = *op_id_result;

  auto exec_id_result = read_execution_id(req);
  if (!exec_id_result) {
    return tl::make_unexpected(exec_id_result.error());
  }
  const std::string execution_id = *exec_id_result;

  if (auto vr = ctx_.validate_entity_id(entity_id); !vr) {
    return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid entity ID",
                                          json{{"details", vr.error()}, {"entity_id", entity_id}}));
  }

  // Lock-check against the resolved entity (best-effort - if the entity
  // cannot be resolved here we still let the operation manager produce the
  // canonical 404 below). The entity the route names, by its type.
  const auto entity_info = ctx_.get_entity_info(entity_id, route_entity_type(req));
  if (auto lock_err = ctx_.validate_lock_access(req, entity_info, "operations"); !lock_err) {
    return tl::make_unexpected(lock_err.error());
  }

  {
    auto dispatch = dispatch_execution_to_owner(ctx_, req, entity_id, operation_id, execution_id);
    if (!dispatch) {
      return tl::make_unexpected(dispatch.error());
    }
    if (*dispatch == MemberDispatch::kForwarded) {
      return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
    }
  }

  auto * operation_mgr = ctx_.services().operation_manager();
  auto goal_info = owned_goal(ctx_, operation_mgr, route_entity_type(req), entity_id, operation_id, execution_id);
  if (!goal_info) {
    return tl::make_unexpected(goal_info.error());
  }

  auto result = operation_mgr->cancel_action_goal(goal_info->action_path, execution_id);
  auto failure = detail::map_cancel_result(result, *operation_mgr, execution_id, "Cancel");
  if (!failure.has_value()) {
    return http::NoContent{};
  }
  json params{{"entity_id", entity_id}, {"operation_id", operation_id}, {"execution_id", execution_id}};
  // `return_code` only means something when the action server actually
  // answered; carrying a hardcoded 0 on the timeout / unavailable / guard
  // paths is exactly the ambiguity issue #576 is about.
  if (result.outcome == CancelOutcome::kErrorResponse) {
    params["return_code"] = result.return_code;
  }
  return tl::make_unexpected(
      make_error(failure->http_status, failure->error_code, failure->message, std::move(params)));
}

// =============================================================================
// PUT /{entity}/operations/{op_id}/executions/{exec_id} - update execution
// =============================================================================

http::Result<std::pair<http::Accepted<dto::OperationExecution>, http::ResponseAttachments>>
OperationHandlers::update_execution(const http::TypedRequest & req, const dto::ExecutionUpdateRequest & body) {
  using SuccessPair = std::pair<http::Accepted<dto::OperationExecution>, http::ResponseAttachments>;

  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto op_id_result = read_operation_id(req);
  if (!op_id_result) {
    return tl::make_unexpected(op_id_result.error());
  }
  const std::string operation_id = *op_id_result;

  auto exec_id_result = read_execution_id(req);
  if (!exec_id_result) {
    return tl::make_unexpected(exec_id_result.error());
  }
  const std::string execution_id = *exec_id_result;

  if (auto vr = ctx_.validate_entity_id(entity_id); !vr) {
    return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid entity ID",
                                          json{{"details", vr.error()}, {"entity_id", entity_id}}));
  }

  const auto entity_info = ctx_.get_entity_info(entity_id, route_entity_type(req));
  if (auto lock_err = ctx_.validate_lock_access(req, entity_info, "operations"); !lock_err) {
    return tl::make_unexpected(lock_err.error());
  }

  {
    auto dispatch = dispatch_execution_to_owner(ctx_, req, entity_id, operation_id, execution_id);
    if (!dispatch) {
      return tl::make_unexpected(dispatch.error());
    }
    if (*dispatch == MemberDispatch::kForwarded) {
      return tl::make_unexpected(HandlerContext::forwarded_sentinel_error());
    }
  }

  const std::string capability = body.capability;

  auto * operation_mgr = ctx_.services().operation_manager();
  auto goal_info = owned_goal(ctx_, operation_mgr, route_entity_type(req), entity_id, operation_id, execution_id);
  if (!goal_info) {
    return tl::make_unexpected(goal_info.error());
  }

  // SOVD capabilities: execute, freeze, reset, stop. ROS 2 actions only
  // implement stop (maps to cancel); the rest are 400 with an explicit
  // supported_capabilities hint.
  if (capability == "stop") {
    auto result = operation_mgr->cancel_action_goal(goal_info->action_path, execution_id);
    auto failure = detail::map_cancel_result(result, *operation_mgr, execution_id, "Stop");
    if (!failure.has_value()) {
      // The execution resource IS the request target for PUT, so echo the
      // requested path: the route is registered for apps, components, areas
      // and functions alike, and a hand-built apps/components pair sends an
      // areas client into the wrong collection. Canonicalised so the header
      // does not echo a caller's trailing slash.
      const std::string location = canonical_request_path(req.path());

      // Render the tracked status rather than assuming "running": the
      // reconcile set includes CANCELED, which GET reports as "failed", and
      // a 202 body must not contradict the resource Location points at.
      //
      // If the goal is gone by now - the cleanup timer can evict it between
      // the mapper's read and this one - then there is no status to render
      // and the Location we would hand out answers 404. Say that instead of
      // inventing "running", which would reproduce exactly the contradiction
      // this branch removed.
      auto tracked = operation_mgr->get_tracked_goal(execution_id);
      if (!tracked.has_value()) {
        return tl::make_unexpected(
            make_error(404, ERR_RESOURCE_NOT_FOUND, "Execution not found",
                       json{{"entity_id", entity_id}, {"operation_id", operation_id}, {"execution_id", execution_id}}));
      }

      dto::OperationExecution exec_dto;
      exec_dto.id = execution_id;
      exec_dto.status = sovd_status_from_ros2(tracked->status);

      http::ResponseAttachments att;
      att.with_location(location);
      return SuccessPair{http::Accepted<dto::OperationExecution>{std::move(exec_dto)}, std::move(att)};
    }
    json params{{"entity_id", entity_id},
                {"operation_id", operation_id},
                {"execution_id", execution_id},
                {"capability", capability}};
    if (result.outcome == CancelOutcome::kErrorResponse) {
      params["return_code"] = result.return_code;
    }
    return tl::make_unexpected(
        make_error(failure->http_status, failure->error_code, failure->message, std::move(params)));
  }
  if (capability == "execute") {
    // `precondition-not-fulfilled` is the SOVD standard code for "prerequisites
    // not met" and is what the gateway already answers its lifecycle 409 with;
    // `invalid-request` is not in the standard code list at all.
    return tl::make_unexpected(
        make_error(409, ERR_PRECONDITION_NOT_FULFILLED,
                   "Cannot re-execute while operation is running. Cancel first, then start new execution.",
                   json{{"entity_id", entity_id},
                        {"operation_id", operation_id},
                        {"execution_id", execution_id},
                        {"capability", capability}}));
  }
  if (capability == "freeze" || capability == "reset") {
    return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Capability not supported for ROS 2 actions",
                                          json{{"entity_id", entity_id},
                                               {"operation_id", operation_id},
                                               {"execution_id", execution_id},
                                               {"capability", capability},
                                               {"supported_capabilities", json::array({"stop"})}}));
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Unknown capability",
                                        json{{"entity_id", entity_id},
                                             {"operation_id", operation_id},
                                             {"execution_id", execution_id},
                                             {"capability", capability},
                                             {"supported_capabilities", json::array({"stop"})}}));
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
