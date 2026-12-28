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

#include "ros2_medkit_gateway/core/plugins/plugin_entities.hpp"

#include <algorithm>
#include <cstddef>
#include <unordered_map>
#include <utility>

#include "ros2_medkit_gateway/core/entity_validation.hpp"

namespace ros2_medkit_gateway {

namespace {

/// Remove from `list` every entity whose id `held` gives to another type, and
/// claim the ids of the rest for `type`.
template <class Entity>
void drop_held(std::vector<Entity> & list, SovdEntityType type, std::unordered_map<std::string, SovdEntityType> & held,
               std::vector<CrossTypeDuplicate> & dropped) {
  auto kept_end = std::remove_if(list.begin(), list.end(), [&](const Entity & entity) {
    auto [it, inserted] = held.emplace(entity.id, type);
    if (inserted || it->second == type) {
      return false;
    }
    dropped.push_back(CrossTypeDuplicate{it->second, type, entity.id});
    return true;
  });
  list.erase(kept_end, list.end());
}

/// Id of the entity above `entity` in a list of its own type; empty when there is none.
const std::string & parent_id(const Area & area) {
  return area.parent_area_id;
}
const std::string & parent_id(const Component & component) {
  return component.parent_component_id;
}
template <class Entity>
const std::string & parent_id(const Entity & /*entity*/) {
  static const std::string none;
  return none;
}

/// Keep `room` entities of `list` (see limit_plugin_entities) in their order and
/// take them off `room`. True when some were left out.
template <class Entity>
bool keep_within(std::vector<Entity> & list, std::size_t & room) {
  std::vector<std::size_t> usable;
  usable.reserve(list.size());
  for (std::size_t i = 0; i < list.size(); ++i) {
    if (validate_entity_id(list[i].id)) {
      usable.push_back(i);
    }
  }
  if (usable.size() <= room) {
    room -= usable.size();
    return false;
  }

  std::sort(usable.begin(), usable.end(), [&list](std::size_t a, std::size_t b) {
    return list[a].id < list[b].id;
  });
  std::unordered_map<std::string, std::size_t> by_id;
  for (const auto i : usable) {
    by_id.emplace(list[i].id, i);
  }

  std::vector<bool> keep(list.size(), true);
  for (const auto i : usable) {
    keep[i] = false;
  }
  std::vector<bool> visited(list.size(), false);
  std::vector<std::size_t> chain;
  for (auto next = usable.begin(); room > 0; ++next) {
    // The entity and the parents not kept yet. A visited one ends the walk, so
    // parents that form a cycle do too.
    chain.clear();
    std::size_t at = *next;
    while (!visited[at]) {
      visited[at] = true;
      chain.push_back(at);
      const auto parent = by_id.find(parent_id(list[at]));
      if (parent == by_id.end()) {
        break;
      }
      at = parent->second;
    }
    for (auto it = chain.rbegin(); it != chain.rend() && room > 0; ++it, --room) {
      keep[*it] = true;
    }
  }

  std::vector<Entity> kept_entities;
  for (std::size_t i = 0; i < list.size(); ++i) {
    if (keep[i]) {
      kept_entities.push_back(std::move(list[i]));
    }
  }
  list = std::move(kept_entities);
  return true;
}

/// Cut `text` to at most `limit` bytes. Never inside a UTF-8 character, which
/// would leave a string that cannot be serialized to JSON. True when it was cut.
bool shorten(std::string & text, std::size_t limit) {
  if (text.size() <= limit) {
    return false;
  }
  std::size_t end = limit;
  // Step back over continuation bytes (10xxxxxx) to the start of a character.
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0U) == 0x80U) {
    --end;
  }
  text.resize(end);
  text.shrink_to_fit();
  return true;
}

/// Bring `tags` within the limits, leaving those in `given` alone. True when any
/// was left out or shortened.
bool limit_tags(std::vector<std::string> & tags, const std::vector<std::string> & given) {
  bool limited = false;
  std::size_t own = 0;
  std::vector<std::string> kept;
  for (auto & tag : tags) {
    if (std::find(given.begin(), given.end(), tag) == given.end()) {
      if (own == kMaxPluginEntityTags) {
        limited = true;
        continue;
      }
      ++own;
      limited |= shorten(tag, kMaxPluginEntityTagLength);
    }
    kept.push_back(std::move(tag));
  }
  tags = std::move(kept);
  return limited;
}

/// Bring the texts of every entity in `list` within the limits. `given` holds
/// the entities of this type the plugin was called with. True when any was cut.
template <class Entity>
bool limit_texts(std::vector<Entity> & list, const std::vector<Entity> & given) {
  const Entity none{};
  std::unordered_map<std::string, const Entity *> given_by_id;  // filled for the first entity over a limit
  bool limited = false;
  for (auto & entity : list) {
    const bool over = entity.name.size() > kMaxPluginEntityNameLength ||
                      entity.description.size() > kMaxPluginEntityDescriptionLength ||
                      entity.tags.size() > kMaxPluginEntityTags ||
                      std::any_of(entity.tags.begin(), entity.tags.end(), [](const std::string & tag) {
                        return tag.size() > kMaxPluginEntityTagLength;
                      });
    if (!over) {
      continue;
    }
    if (given_by_id.empty()) {
      for (const auto & known : given) {
        given_by_id.emplace(known.id, &known);
      }
    }
    const auto same = given_by_id.find(entity.id);
    const Entity & known = same == given_by_id.end() ? none : *same->second;
    if (entity.name != known.name) {
      limited |= shorten(entity.name, kMaxPluginEntityNameLength);
    }
    if (entity.description != known.description) {
      limited |= shorten(entity.description, kMaxPluginEntityDescriptionLength);
    }
    limited |= limit_tags(entity.tags, known.tags);
  }
  return limited;
}

}  // namespace

std::vector<CrossTypeDuplicate> drop_cross_type_duplicates(NewEntities & entities) {
  std::unordered_map<std::string, SovdEntityType> held;
  std::vector<CrossTypeDuplicate> dropped;
  drop_held(entities.areas, SovdEntityType::AREA, held, dropped);
  drop_held(entities.components, SovdEntityType::COMPONENT, held, dropped);
  drop_held(entities.apps, SovdEntityType::APP, held, dropped);
  drop_held(entities.functions, SovdEntityType::FUNCTION, held, dropped);
  return dropped;
}

std::string describe_cross_type_duplicate(const std::string & plugin_name, const CrossTypeDuplicate & duplicate) {
  const std::string kept = to_string(duplicate.kept_type);
  const std::string dropped = to_string(duplicate.dropped_type);
  return "Plugin '" + plugin_name + "' introspects both " + kept + " '" + duplicate.id + "' and " + dropped + " '" +
         duplicate.id + "'; the " + dropped + " is not served, since a plugin's providers are called with the id " +
         "alone and it has to name one entity";
}

std::vector<std::string> limit_plugin_entities(const std::string & plugin_name, NewEntities & entities,
                                               std::size_t max_entities, const IntrospectionInput & input) {
  std::vector<std::string> lines;

  std::size_t room = max_entities;
  bool over = keep_within(entities.areas, room);
  over |= keep_within(entities.components, room);
  over |= keep_within(entities.apps, room);
  over |= keep_within(entities.functions, room);
  if (over) {
    lines.push_back("Plugin '" + plugin_name + "' introspects more than " + std::to_string(max_entities) +
                    " entities (discovery.plugin_max_entities); the rest are not served");
  }

  bool limited = limit_texts(entities.areas, input.areas);
  limited |= limit_texts(entities.components, input.components);
  limited |= limit_texts(entities.apps, input.apps);
  limited |= limit_texts(entities.functions, input.functions);
  if (limited) {
    lines.push_back("Plugin '" + plugin_name + "' introspects entities with an oversized name, description or tags; " +
                    "they are cut to " + std::to_string(kMaxPluginEntityNameLength) + " bytes, " +
                    std::to_string(kMaxPluginEntityDescriptionLength) + " bytes and " +
                    std::to_string(kMaxPluginEntityTags) + " tags of " + std::to_string(kMaxPluginEntityTagLength) +
                    " bytes");
  }
  return lines;
}

}  // namespace ros2_medkit_gateway
