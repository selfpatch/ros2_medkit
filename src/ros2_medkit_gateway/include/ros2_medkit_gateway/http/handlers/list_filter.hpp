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

#include <algorithm>
#include <iterator>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "ros2_medkit_gateway/core/auth/role_view.hpp"
#include "ros2_medkit_gateway/dto/aggregation.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

/// The route segment of an entity type.
inline const char * entity_collection_name(EntityType type) {
  switch (type) {
    case EntityType::AREA:
      return "areas";
    case EntityType::COMPONENT:
      return "components";
    case EntityType::APP:
      return "apps";
    case EntityType::FUNCTION:
      return "functions";
    case EntityType::UNKNOWN:
      break;
  }
  return "";
}

/// Filters the elements of one resource list by what the caller may `GET`. Built from the
/// request's view; a filter made without one keeps everything.
class ListFilter {
 public:
  ListFilter() = default;

  ListFilter(const auth::RoleView & view, EntityType type, const std::string & entity_id, std::string_view family)
    : collection_(view.collection(entity_collection_name(type), entity_id, family)) {
  }

  /// Some element may be left out.
  bool active() const {
    return !collection_.holds_all();
  }

  bool holds_all() const {
    return collection_.holds_all();
  }

  /// A `GET` of the resource is not refused.
  bool keeps(std::string_view resource_id) const {
    return collection_.reads(resource_id);
  }

  /// A grant of the collection can name a resource owned by this member.
  bool may_query(std::string_view member) const {
    return collection_.names_member(member);
  }

  /// An entry names this member itself, so a failure of its node may be reported.
  bool names(std::string_view member) const {
    return collection_.names_member_explicitly(member);
  }

  /// Removes the elements whose ID the caller may not `GET`.
  template <typename T, typename IdOf>
  void keep_in(std::vector<T> & items, IdOf id_of) const {
    if (!active()) {
      return;
    }
    items.erase(std::remove_if(items.begin(), items.end(),
                               [&](const T & item) {
                                 return !keeps(id_of(item));
                               }),
                items.end());
  }

  /// Filters a JSON array whose elements are strings or objects carrying `id_key`. Returns false,
  /// leaving `items` untouched, when it is not an array or an element has no usable ID and the
  /// caller does not hold the whole collection.
  bool keep_in_json(nlohmann::json & items, const char * id_key) const {
    if (!active()) {
      return true;
    }
    if (!items.is_array()) {
      return false;
    }
    nlohmann::json kept = nlohmann::json::array();
    for (const auto & item : items) {
      const nlohmann::json * id = nullptr;
      if (item.is_string()) {
        id = &item;
      } else if (item.is_object()) {
        const auto found = item.find(id_key);
        if (found != item.end() && found->is_string() && !found->get_ref<const std::string &>().empty()) {
          id = &*found;
        }
      }
      if (id == nullptr) {
        return false;
      }
      if (keeps(id->get_ref<const std::string &>())) {
        kept.push_back(item);
      }
    }
    items = std::move(kept);
    return true;
  }

 private:
  auth::RolePolicy::Collection collection_;
};

/// A response body `{items: [...], x-medkit: {...}}` cut down to the elements the caller may `GET`.
/// The counts of the body follow. False when an element has no usable ID and the caller does not
/// hold the whole collection: the list can then be served to no one who holds less.
inline bool filter_list_body(const ListFilter & filter, nlohmann::json & body, const char * id_key) {
  if (!filter.active()) {
    return true;
  }
  if (!body.is_object() || !body.contains("items") || !filter.keep_in_json(body["items"], id_key)) {
    return false;
  }
  if (body.contains("x-medkit") && body["x-medkit"].is_object()) {
    auto & xm = body["x-medkit"];
    for (const char * count : {"count", "total_count"}) {
      if (xm.contains(count)) {
        xm[count] = static_cast<int64_t>(body["items"].size());
      }
    }
    // Only what this gateway recomputes stays: the rest of the metadata may name a hidden item.
    for (auto it = xm.begin(); it != xm.end();) {
      const std::string & key = it.key();
      it = (key == "count" || key == "total_count" || key == "peer_dropped_items") ? std::next(it) : xm.erase(it);
    }
    if (xm.contains("peer_dropped_items") && xm["peer_dropped_items"].is_array()) {
      nlohmann::json kept = nlohmann::json::array();
      for (const auto & entry : xm["peer_dropped_items"]) {
        const std::string source = entry.is_object() ? entry.value("source_id", std::string()) : std::string();
        if (source.empty() || filter.keeps(source)) {
          kept.push_back(entry);
        }
      }
      xm["peer_dropped_items"] = std::move(kept);
    }
  }
  return true;
}

/// Peer items that failed to parse name the resource they were meant to be; a hidden one is not named.
inline void keep_shown_dropped(std::vector<dto::DroppedItem> & dropped, const ListFilter & filter) {
  if (!filter.active()) {
    return;
  }
  dropped.erase(std::remove_if(dropped.begin(), dropped.end(),
                               [&](const dto::DroppedItem & item) {
                                 return !item.source_id.empty() && !filter.keeps(item.source_id);
                               }),
                dropped.end());
}

/// An error of a collection the caller does not hold whole keeps its status and code and says nothing else.
inline ErrorInfo scrubbed(ErrorInfo error, const ListFilter & filter) {
  if (filter.active()) {
    error.message = "The request failed";
    error.params = nlohmann::json();
  }
  return error;
}

/// A list-level array that names members or nodes, cut down to the ones named by `shown`.
inline void keep_named(std::vector<std::string> & names, const std::unordered_set<std::string> & shown) {
  names.erase(std::remove_if(names.begin(), names.end(),
                             [&](const std::string & name) {
                               return shown.count(name) == 0;
                             }),
              names.end());
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
