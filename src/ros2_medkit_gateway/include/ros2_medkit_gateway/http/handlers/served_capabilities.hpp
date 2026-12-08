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

#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/dto/entity_capability.hpp"

namespace ros2_medkit_gateway {
class ThreadSafeEntityCache;
namespace handlers {

class HandlerContext;

/// The capabilities one entity lists: what its type has, less what this gateway
/// does not serve (a resource turned off, a manager that is not running, a
/// plugin entity with no provider, a relation the entity does not have), plus
/// what plugins add. The entity's `capabilities`, its detail URIs and its
/// `/docs` document are all built from this one list, so they cannot disagree.
///
/// Empty for an entity the cache does not hold.
std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx);

/// Same calculation, using the caller's captured entity-cache generation.
std::vector<dto::EntityCapability> served_capabilities(SovdEntityType type, const std::string & entity_id,
                                                       HandlerContext & ctx, const ThreadSafeEntityCache & cache);

/// Is `name` in `capabilities`?
bool has_capability(const std::vector<dto::EntityCapability> & capabilities, const std::string & name);

}  // namespace handlers
}  // namespace ros2_medkit_gateway
