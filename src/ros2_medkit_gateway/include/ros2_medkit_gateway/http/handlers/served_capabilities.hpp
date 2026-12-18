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

#pragma once

#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"
#include "ros2_medkit_gateway/dto/entity_capability.hpp"
#include "ros2_medkit_gateway/dto/x_medkit.hpp"

namespace ros2_medkit_gateway {
struct AggregatedData;
class ThreadSafeEntityCache;
namespace handlers {

class HandlerContext;

/// A peer's types need only be installed on the gateway that serves it.
struct TopicOwners {
  bool local{true};
  bool multiple_peers{false};
  std::vector<std::string> peers;
};

TopicOwners topic_owners(const AggregatedData & data, const std::string & topic);

/// Only the named member's subscribers make its qualified topic writable.
std::string member_topic_direction(const AggregatedData & data, const std::string & member, const std::string & topic);

/// Recompute a shared topic's role after a peer withdrew some of its members.
std::string remaining_topic_direction(const AggregatedData & data, const std::vector<std::string> & members,
                                      const std::string & topic);

/// Addressing facts returned with a peer's existing entity-detail request.
/// A queried ID that the owner does not recognize keeps the generic route.
struct ResourceDiscovery {
  std::string collection;
  std::string requested_id;
  std::optional<bool> unavailable;
  dto::ResourceDescriptions items;
};

/// Share successful checks within one request. Documents retain the keys
/// for revalidation, since installations can change independently of ROS.
struct RequestTypes {
  std::set<std::pair<std::string, TypeUse>> required;
  bool skip_cache{false};

  bool available(const TypeSchemaProvider & schemas, const std::string & name, TypeUse use = TypeUse::Message) {
    if (required.count({name, use})) {
      return true;
    }
    if (!schemas.type_available(name, use)) {
      skip_cache = true;
      return false;
    }
    if (!name.empty()) {
      required.emplace(name, use);
    }
    return true;
  }
};

/// The capabilities one entity lists: what its type has, less what this gateway
/// does not serve (a resource turned off, a manager that is not running, a
/// plugin entity with no provider, a relation the entity does not have), plus
/// what plugins add. The entity's `capabilities`, its detail URIs and its
/// `/docs` document are all built from this one list, so they cannot disagree.
///
/// Empty for an entity the cache does not hold.
/// Optionally describe the visible resources for the requested entity.
std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx, ResourceDiscovery * discovery = nullptr);

/// Same calculation, using the caller's captured entity-cache generation.
/// When requested, collect type dependencies for the document cache.
/// Such a document may change without a new graph generation. For scoped
/// documents, check only the requested collection's type support. When a
/// document already fetched live peer capabilities, prefer them to discovery.
std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx, const ThreadSafeEntityCache & cache,
                                                       RequestTypes * document = nullptr,
                                                       const std::string & collection = {}, bool specific_item = false,
                                                       const std::vector<std::string> * live_peer = nullptr,
                                                       ResourceDiscovery * discovery = nullptr);

/// Is `name` in `capabilities`?
bool has_capability(const std::vector<dto::EntityCapability> & capabilities, const std::string & name);

}  // namespace handlers
}  // namespace ros2_medkit_gateway
