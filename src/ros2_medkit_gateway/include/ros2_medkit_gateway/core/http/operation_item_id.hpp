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

#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/http/member_qualified_id.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"

namespace ros2_medkit_gateway {
namespace http {

/**
 * @brief Which item half an operation's id carries.
 *
 * An operation's wire id is the last segment of its ROS path, so a short name
 * is unique only as far as its provider's own graph makes it so. Two axes
 * decide the id, and they are independent:
 *
 *  - the MEMBER half, from `member_qualified_id.hpp`, separates copies that
 *    belong to different members;
 *  - the ITEM half, decided here, separates copies that belong to the SAME
 *    member - there the member half names one member twice and separates
 *    nothing, so the ROS path stands in for the short name.
 *
 * Everything that emits an operation id - the collection, the per-entity
 * OpenAPI document - and everything that resolves one has to read the same
 * rule, or the gateway documents and lists a request it then refuses.
 */

/// The full paths whose short name their OWN provider carries more than once.
///
/// Every other operation keeps its short name, which is the id every current
/// client and the generated OpenAPI document send.
///
/// An entity that exposes its operations directly records no owner for them.
/// The empty owner is one provider, which is exactly what a plain App is. A
/// path several members expose counts once for each of them.
inline std::unordered_set<std::string> operation_paths_addressed_by_path(const AggregatedOperations & ops) {
  std::map<std::pair<std::string, std::string>, std::vector<std::string>> paths_by_provider;
  const auto record = [&ops, &paths_by_provider](OperationKind kind, const std::string & name,
                                                 const std::string & full_path) {
    auto owners = ops.owners_of(kind, full_path);
    if (owners.empty()) {
      owners.emplace_back();
    }
    // By the member's id: a member half on the wire carries only the id.
    for (const auto & member : owners) {
      paths_by_provider[std::make_pair(member.id, name)].push_back(full_path);
    }
  };
  for (const auto & svc : ops.services) {
    record(OperationKind::SERVICE, svc.name, svc.full_path);
  }
  for (const auto & act : ops.actions) {
    record(OperationKind::ACTION, act.name, act.full_path);
  }

  std::unordered_set<std::string> shared;
  for (const auto & entry : paths_by_provider) {
    if (entry.second.size() < 2) {
      continue;
    }
    shared.insert(entry.second.begin(), entry.second.end());
  }
  return shared;
}

/// The item half `full_path` is addressed by, given the paths its provider
/// carries under a shared short name.
inline std::string operation_item_half(const std::string & name, const std::string & full_path,
                                       const std::unordered_set<std::string> & addressed_by_path) {
  return addressed_by_path.count(full_path) > 0u ? path_item_id(full_path) : name;
}

/// The id an operation is addressed by, and how many operations each id names.
///
/// One function for both because the two answers have to agree: the id is the
/// item half qualified with its owning member when more than one member of the
/// entity carries that short name, and a count above one means no caller can
/// reach the operation under it - `refuse_if_ambiguous` answers 400. Neither
/// half of the scheme separates a service from an action that ONE provider
/// carries under one short name AND one ROS path, so such a pair collapses to
/// one id here, and a producer that publishes it would be describing a request
/// that cannot succeed.
struct OperationItemIds {
  /// Addressable id per operation and owner, services first and then actions,
  /// in the order they appear in `ops`, each once per owner in `owners_of`
  /// order: a path several members expose is each member's own operation.
  std::vector<std::string> ids;
  /// The member each id is for, by type and id, parallel to `ids`. An empty
  /// id for an entity that exposes its operations directly.
  std::vector<MemberRef> owners;
  /// How many operations each id names.
  std::map<std::string, std::size_t> counts;
  /// Declared providers before filtering, including members missing from a live fan-out.
  std::map<std::string, std::size_t> short_name_counts;

  /// True when `id` names more than one operation, so nothing can be served
  /// under it.
  bool ambiguous(const std::string & id) const {
    auto it = counts.find(id);
    return it != counts.end() && it->second > 1u;
  }
};

inline OperationItemIds operation_item_ids(const AggregatedOperations & ops) {
  const auto owners_or_none = [&ops](OperationKind kind, const std::string & full_path) {
    auto owners = ops.owners_of(kind, full_path);
    if (owners.empty()) {
      owners.emplace_back();
    }
    return owners;
  };
  OperationItemIds result;
  for (const auto & svc : ops.services) {
    result.short_name_counts[svc.name] += owners_or_none(OperationKind::SERVICE, svc.full_path).size();
  }
  for (const auto & act : ops.actions) {
    result.short_name_counts[act.name] += owners_or_none(OperationKind::ACTION, act.full_path).size();
  }
  for (const auto & [name, providers] : ops.peer_changes.shared_operations) {
    result.short_name_counts[name] += providers.size();
  }
  const auto addressed_by_path = operation_paths_addressed_by_path(ops);

  const auto add = [&](OperationKind kind, const std::string & name, const std::string & full_path) {
    for (const auto & member : owners_or_none(kind, full_path)) {
      const bool by_path = ops.peer_requires_path(member, full_path);
      std::string id = by_path ? path_item_id(full_path) : operation_item_half(name, full_path, addressed_by_path);
      // A standalone component records itself as owner, but accepts no member prefix.
      if (ops.is_aggregated && !member.id.empty() && (result.short_name_counts.at(name) >= 2u || by_path)) {
        id = make_member_qualified_id(member.id, id);
      }
      result.ids.push_back(std::move(id));
      result.owners.push_back(member);
    }
  };
  for (const auto & svc : ops.services) {
    add(OperationKind::SERVICE, svc.name, svc.full_path);
  }
  for (const auto & act : ops.actions) {
    add(OperationKind::ACTION, act.name, act.full_path);
  }
  for (const auto & id : result.ids) {
    ++result.counts[id];
  }
  return result;
}

/// True when `item_id` addresses this operation.
///
/// Two forms, both exact: the short name and the path item ID. The latter
/// always contains a slash, including for a service in the root namespace.
inline bool operation_item_id_names(const std::string & name, const std::string & full_path,
                                    const std::string & item_id) {
  return item_id == name || item_id == path_item_id(full_path);
}

/// A provider that appeared after discovery can collide with a declared
/// short name or path. It cannot change a different member's qualified id.
template <class Visitor>
void visit_new_providers(const AggregatedOperations & ops, const MemberQualifiedId & requested, Visitor visit) {
  if (requested.has_member || ops.peer_changes.shared_operations.empty()) {
    return;
  }
  const auto & id = requested.item_id;
  const auto slash = id.rfind('/');
  const auto name = slash == std::string::npos ? id : id.substr(slash + 1);
  const auto providers = ops.peer_changes.shared_operations.find(name);
  if (providers != ops.peer_changes.shared_operations.end()) {
    for (const auto & [qualified, path] : providers->second) {
      if (operation_item_id_names(name, path, id)) {
        visit(qualified, path);
      }
    }
  }
}

}  // namespace http
}  // namespace ros2_medkit_gateway
