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
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/core/providers/introspection_provider.hpp"

namespace ros2_medkit_gateway {

/// An entity a plugin introspected under an id an earlier entity of another
/// type in the same introspection already holds.
struct CrossTypeDuplicate {
  SovdEntityType kept_type{SovdEntityType::UNKNOWN};     ///< Type of the entity that keeps the id
  SovdEntityType dropped_type{SovdEntityType::UNKNOWN};  ///< Type of the entity left out
  std::string id;
};

/**
 * @brief Leave out each entity of a plugin's introspection whose id an earlier
 * entity of another type in it holds.
 *
 * A plugin's providers are called with an entity id alone, so the id has to
 * name one of the plugin's entities. The first entity in the order Areas,
 * Components, Apps, Functions keeps the id; a later one of another type is
 * removed from `entities`. A plugin entity sharing an id with an entity the
 * plugin did not introspect is not affected: their types keep them apart.
 *
 * @return The entities removed, in that order.
 */
std::vector<CrossTypeDuplicate> drop_cross_type_duplicates(NewEntities & entities);

/// The log line for one dropped duplicate of plugin `plugin_name`.
std::string describe_cross_type_duplicate(const std::string & plugin_name, const CrossTypeDuplicate & duplicate);

/// Default of `discovery.plugin_max_entities`.
inline constexpr std::size_t kDefaultPluginMaxEntities = 10000;

/// Longest texts kept on an entity a plugin introspected. Lengths are in bytes.
inline constexpr std::size_t kMaxPluginEntityNameLength = 256;
inline constexpr std::size_t kMaxPluginEntityDescriptionLength = 4096;
inline constexpr std::size_t kMaxPluginEntityTags = 100;
inline constexpr std::size_t kMaxPluginEntityTagLength = 256;

/**
 * @brief Cut a plugin's introspection down to what the gateway takes from it.
 *
 * Over `max_entities`, Areas are kept before Components, Apps and Functions, and
 * within a type the smallest ids, each after its parent. So a kept entity never
 * lacks a parent the plugin gave it, and the choice does not depend on the order
 * the plugin lists them in. An entity with an invalid id takes no place and
 * stays in `entities` for the caller to reject. Call it after
 * drop_cross_type_duplicates, so a duplicate takes no place either.
 *
 * On every entity, shortens `name`, `description` and `tags` to the limits
 * above, never inside a UTF-8 character. A text the plugin was given in `input`
 * and returns unchanged is not its own and stays as it is.
 *
 * @param input What the plugin was called with.
 * @return A log line for each kind of limit exceeded, empty when none was. The
 * lines carry no counts, so a plugin over a limit gives the same ones on every
 * refresh and a caller can log each once.
 */
std::vector<std::string> limit_plugin_entities(const std::string & plugin_name, NewEntities & entities,
                                               std::size_t max_entities, const IntrospectionInput & input);

}  // namespace ros2_medkit_gateway
