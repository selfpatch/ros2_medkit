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

#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/aggregation/peer_id_index.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/core/entity_validation.hpp"

namespace ros2_medkit_gateway {

namespace {

SovdEntityType entity_type_named(const std::string & name) {
  if (name == "area") {
    return SovdEntityType::AREA;
  }
  if (name == "component") {
    return SovdEntityType::COMPONENT;
  }
  if (name == "app") {
    return SovdEntityType::APP;
  }
  if (name == "function") {
    return SovdEntityType::FUNCTION;
  }
  return SovdEntityType::UNKNOWN;
}

/// What the merge did to one ID of one peer.
struct Fate {
  enum Kind {
    kKept,     ///< Admitted under the peer's own ID.
    kRenamed,  ///< Admitted under `renamed->id`.
    kDropped,  ///< Left out; the ID names another entity here.
    kUnknown,  ///< Never declared by the peer; here it names whatever holds it.
  };
  Kind kind{kKept};
  const PeerIdIndex::Renamed * renamed{nullptr};  ///< Set for kRenamed
};

/// The fate of `peer_id` among `ids`, one type of one peer's IDs; nullptr
/// when no index was published, in which case every ID is taken as it is.
Fate fate_of(const PeerIdIndex::Ids * ids, const std::string & peer_id) {
  if (ids == nullptr) {
    return Fate{};
  }
  if (auto it = ids->renamed.find(peer_id); it != ids->renamed.end()) {
    return Fate{Fate::kRenamed, &it->second};
  }
  if (ids->dropped.count(peer_id) > 0u) {
    return Fate{Fate::kDropped, nullptr};
  }
  if (ids->admitted.count(peer_id) > 0u) {
    return Fate{};
  }
  return Fate{Fate::kUnknown, nullptr};
}

/// A member names the peer's App when the peer declared an App by that ID,
/// and its Component otherwise.
Fate member_fate_of(const PeerIdIndex::Peer * ids, const std::string & member_id) {
  if (ids == nullptr) {
    return Fate{};
  }
  auto as_app = fate_of(&ids->apps, member_id);
  return as_app.kind != Fate::kUnknown ? as_app : fate_of(&ids->components, member_id);
}

/// The ID index of `peer` in the snapshot `index` (an empty one for a peer
/// that declared nothing), or nullptr when there is no snapshot.
const PeerIdIndex::Peer * peer_ids_of(const std::shared_ptr<const PeerIdIndex> & index, const std::string & peer) {
  return index ? &index->peer(peer) : nullptr;
}

/// The IDs of `type` in `ids`, or nullptr when there is no index.
const PeerIdIndex::Ids * ids_of(const PeerIdIndex::Peer * ids, SovdEntityType type) {
  return ids != nullptr ? &ids->of(type) : nullptr;
}

/// The API prefix every entity URI carries, on a peer as here.
constexpr std::string_view kApi = "/api/v1/";

std::string ascii_lower(std::string_view text) {
  std::string lower(text);
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return lower;
}

/// Where the path of the absolute http(s) URI `uri` starts, and its origin:
/// the scheme and host in lower case and the port, the scheme's default when
/// none is written (`http://Peer:80` is `http://peer:80`). std::nullopt for a
/// string that is no such URI, or names a user before the host.
struct UriOrigin {
  std::string origin;
  size_t path_pos{0};
};

std::optional<UriOrigin> uri_origin(std::string_view uri) {
  const size_t separator = uri.find("://");
  if (separator == std::string_view::npos) {
    return std::nullopt;
  }
  const std::string scheme = ascii_lower(uri.substr(0, separator));
  std::string port;
  if (scheme == "http") {
    port = "80";
  } else if (scheme == "https") {
    port = "443";
  } else {
    return std::nullopt;
  }
  const size_t authority_pos = separator + 3;
  const size_t authority_end = std::min(uri.find_first_of("/?#", authority_pos), uri.size());
  const std::string_view authority = uri.substr(authority_pos, authority_end - authority_pos);
  if (authority.empty() || authority.find('@') != std::string_view::npos) {
    return std::nullopt;
  }
  std::string_view host = authority;
  std::string_view port_text;
  if (authority.front() == '[') {
    const size_t close = authority.find(']');
    if (close == std::string_view::npos || (close + 1 < authority.size() && authority[close + 1] != ':')) {
      return std::nullopt;
    }
    host = authority.substr(0, close + 1);
    port_text = close + 1 < authority.size() ? authority.substr(close + 2) : std::string_view{};
  } else if (const size_t colon = authority.rfind(':'); colon != std::string_view::npos) {
    host = authority.substr(0, colon);
    port_text = authority.substr(colon + 1);
  }
  if (host.empty() || !std::all_of(port_text.begin(), port_text.end(), [](unsigned char c) {
        return std::isdigit(c) != 0;
      })) {
    return std::nullopt;
  }
  if (!port_text.empty()) {
    const size_t first = port_text.find_first_not_of('0');
    port = first == std::string_view::npos ? "0" : std::string(port_text.substr(first));
  }
  return UriOrigin{scheme + "://" + ascii_lower(host) + ":" + port, authority_end};
}

/// The entity segment of `text` when it is an entity URI - `/api/v1/<collection>/<id>...`,
/// or the same behind the scheme, host and port `peer_origin` holds - and
/// std::nullopt for any other string. An absolute URI on another origin is a
/// link elsewhere, an external manual, and is left as sent.
std::optional<EntitySegment> entity_uri_segment(const std::string & text,
                                                const std::optional<std::string> & peer_origin) {
  const auto api = text.find(kApi);
  if (api == std::string::npos) {
    return std::nullopt;
  }
  if (api != 0) {
    const auto origin = peer_origin ? uri_origin(text) : std::nullopt;
    if (!origin || origin->origin != *peer_origin || origin->path_pos != api) {
      return std::nullopt;
    }
  }
  // The collection has to follow the API prefix directly, as in every route.
  auto segment = locate_entity_segment(text);
  if (!segment || segment->collection_pos != api + kApi.size() - 1) {
    return std::nullopt;
  }
  return segment;
}

/// The origin of `peer_url`, the peer's base URL, or std::nullopt when it has
/// none: then no absolute URI is the peer's.
std::optional<std::string> peer_origin_of(const std::string & peer_url) {
  auto origin = uri_origin(peer_url);
  return origin ? std::optional<std::string>(std::move(origin->origin)) : std::nullopt;
}

/// The entity ID in the segment `segment` of `uri` locates, percent-decoded:
/// RFC 3986 makes `camera%5Fdriver` and `camera_driver` one ID. std::nullopt
/// when an escape is malformed or the decoded ID is not a valid entity ID.
std::optional<std::string> segment_entity_id(const std::string & uri, const EntitySegment & segment) {
  const std::string_view raw = std::string_view(uri).substr(segment.id_pos, segment.id_len);
  std::string id;
  id.reserve(raw.size());
  const auto hex = [](char c) -> int {
    if (c >= '0' && c <= '9') {
      return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
      return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
      return c - 'A' + 10;
    }
    return -1;
  };
  for (size_t i = 0; i < raw.size(); ++i) {
    if (raw[i] != '%') {
      id += raw[i];
      continue;
    }
    const int high = i + 2 < raw.size() ? hex(raw[i + 1]) : -1;
    const int low = i + 2 < raw.size() ? hex(raw[i + 2]) : -1;
    if (high < 0 || low < 0) {
      return std::nullopt;
    }
    id += static_cast<char>(high * 16 + low);
    i += 2;
  }
  if (!validate_entity_id(id)) {
    return std::nullopt;
  }
  return id;
}

/// Where the API prefix starts in an entity URI entity_uri_segment located
/// `segment` in: 0 for a path, past the scheme and authority for an absolute
/// URI.
size_t api_offset(const EntitySegment & segment) {
  return segment.collection_pos + 1 - kApi.size();
}

/// `uri`, an entity URI entity_uri_segment located `segment` in, as a path on
/// this gateway naming the entity by `id`. An absolute URI loses its scheme and
/// authority: the link names the peer's entity as this gateway serves it, and
/// only through this gateway does it resolve - the peer does not know an ID
/// served here, and a client may not reach the peer at all. The query and
/// fragment are kept as sent.
std::string served_path(const std::string & uri, EntitySegment segment, const std::string & id) {
  const size_t api = api_offset(segment);
  segment.collection_pos -= api;
  segment.id_pos -= api;
  return with_entity_id(uri.substr(api), segment, id);
}

std::optional<std::string> served(const Fate & fate, const std::string & peer_id) {
  switch (fate.kind) {
    case Fate::kRenamed:
      return fate.renamed->id;
    case Fate::kDropped:
    case Fate::kUnknown:
      return std::nullopt;
    case Fate::kKept:
      break;
  }
  return peer_id;
}

/// The walk rewrite_to_served_ids makes over a body, against one snapshot of
/// one peer's IDs. It descends at most kMaxPeerJsonDepth levels; a deeper body
/// stops the walk and is reported as too deep, never as rewritten in part.
class ServedIdWalk {
 public:
  /// `index` gives this gateway's provenance of a served entity, or nullptr to
  /// leave the peer's as sent. `origin` is the peer's (peer_origin_of).
  /// `root_type`, when given, is the type of the entity the body describes when
  /// it names none itself: a detail route's. `items`, when given, is what the
  /// relationship collection the body is lists.
  ServedIdWalk(const PeerIdIndex * index, const PeerIdIndex::Peer * ids, std::optional<std::string> origin,
               std::optional<SovdEntityType> root_type = std::nullopt,
               std::optional<RelationshipItems> items = std::nullopt)
    : index_(index), ids_(ids), origin_(std::move(origin)), root_type_(root_type), items_(items) {
  }

  ServedIdRewrite run(nlohmann::json & body) {
    // The body itself cannot be removed; a body that is one dropped reference
    // is not a discovery response this gateway asks for.
    (void)node(body, 0);
    if (too_deep_) {
      return ServedIdRewrite::kTooDeep;
    }
    if (too_large_) {
      return ServedIdRewrite::kTooLarge;
    }
    return changed_ ? ServedIdRewrite::kRewritten : ServedIdRewrite::kUnchanged;
  }

  /// What a resource answer is read against: the route entity's type, the ID
  /// the peer knows it by, the collection after it in the route, what follows
  /// the collection, and whether the answer is an error.
  struct ResourceRoute {
    SovdEntityType type{SovdEntityType::UNKNOWN};
    std::string id;
    std::string collection;
    std::string item;  ///< After `/<collection>/`; empty for the collection itself
    bool error{false};
  };

  /// Set what the walk removes - a field, an entry of a list - to null
  /// instead: the body keeps its shape, and each value is where it was found
  /// (rewrite_resource_text_to_served_ids).
  void keep_shape() {
    keep_shape_ = true;
  }

  /// The fields rewrite_resource_to_served_ids lists, and no others.
  ServedIdRewrite run_resource(nlohmann::json & body, const ResourceRoute & route) {
    if (!body.is_object()) {
      return ServedIdRewrite::kUnchanged;
    }
    if (route.error) {
      if (body.contains("parameters") && body["parameters"].is_object()) {
        error_parameters(body["parameters"], route);
      }
    } else {
      envelope(body, route);
    }
    if (too_large_) {
      return ServedIdRewrite::kTooLarge;
    }
    return changed_ ? ServedIdRewrite::kRewritten : ServedIdRewrite::kUnchanged;
  }

 private:
  /// Remove `key` from the object `holder` when `rewrite` says its value
  /// names an entity not served here.
  template <class Rewrite>
  void field(nlohmann::json & holder, const char * key, Rewrite rewrite) {
    if (!halted() && holder.contains(key) && rewrite(holder[key])) {
      remove_member(holder, key);
    }
  }

  /// Remove `key` from the object `holder`, or set it to null (keep_shape).
  void remove_member(nlohmann::json & holder, const std::string & key) const {
    if (keep_shape_) {
      holder[key] = nullptr;
    } else {
      holder.erase(key);
    }
  }

  /// The `x-medkit` object of `record`, or nullptr.
  static nlohmann::json * x_medkit_of(nlohmann::json & record) {
    return record.is_object() && record.contains("x-medkit") && record["x-medkit"].is_object() ? &record["x-medkit"]
                                                                                               : nullptr;
  }

  /// Call `read` on each object of the `items` array of `body`.
  template <class Read>
  void for_each_item(nlohmann::json & body, Read read) {
    if (!body.contains("items") || !body["items"].is_array()) {
      return;
    }
    for (auto & item : body["items"]) {
      if (item.is_object() && !halted()) {
        read(item);
      }
    }
  }

  /// True for an execution route below an operation or a script:
  /// `<id>/executions` and what follows it.
  static bool is_execution(const std::string & item) {
    static constexpr std::string_view kExecutions = "/executions";
    const size_t at = item.find(kExecutions);
    return at != std::string::npos && (at + kExecutions.size() == item.size() || item[at + kExecutions.size()] == '/');
  }

  /// The SOVD envelope fields of a successful answer, by its route.
  void envelope(nlohmann::json & body, const ResourceRoute & route) {
    const std::string & collection = route.collection;
    const bool list = route.item.empty();
    const auto entity_ids = [this, &route](nlohmann::json & record, bool with_members) {
      if (auto * xm = x_medkit_of(record)) {
        field(*xm, "entity_id", [this, &route](nlohmann::json & value) {
          return id(value, route.type);
        });
        if (with_members && xm->contains("member_ids")) {
          erase_from((*xm)["member_ids"], [this](nlohmann::json & entry) {
            return !halted() && member(entry);
          });
        }
      }
    };
    const auto members_of = [&entity_ids](nlohmann::json & record) {
      entity_ids(record, true);
    };
    if (collection == "data") {
      entity_ids(body, false);
      if (list) {
        related_list(body, "aggregation_sources", route, true);
        for_each_item(body, members_of);
      }
    } else if (collection == "operations") {
      if (list) {
        entity_ids(body, false);
        for_each_item(body, members_of);
      } else if (!is_execution(route.item) && body.contains("item") && body["item"].is_object()) {
        entity_ids(body["item"], true);
      }
    } else if (collection == "configurations") {
      entity_ids(body, false);
      if (list) {
        configuration_list(body, route);
      } else {
        member_qualified(body, "source_app");
      }
    } else if (collection == "faults") {
      entity_ids(body, false);
      if (list) {
        related_list(body, "aggregation_sources", route, scope_names_itself(route.type));
      } else {
        snapshots(body);
      }
    } else if (collection == "logs") {
      entity_ids(body, false);
      if (list) {
        related_list(body, "aggregation_sources", route, scope_names_itself(route.type));
      }
    } else if (collection == "triggers" || collection == "cyclic-subscriptions") {
      const auto resources = [this](nlohmann::json & record) {
        uri_fields(record, {"observed_resource", "event_source"});
      };
      resources(body);
      for_each_item(body, resources);
    } else if (collection == "scripts" && !is_execution(route.item)) {
      const auto links = [this](nlohmann::json & record) {
        uri_fields(record, {"href"});
        link_values(record);
      };
      links(body);
      for_each_item(body, links);
    }
  }

  /// The entity URIs `keys` of `record`.
  void uri_fields(nlohmann::json & record, std::initializer_list<const char *> keys) {
    for (const char * key : keys) {
      field(record, key, [this](nlohmann::json & value) {
        return value.is_string() && uri(value);
      });
    }
  }

  /// The entity URIs a `_links` object of `record` holds.
  void link_values(nlohmann::json & record) {
    if (!record.contains("_links") || !record["_links"].is_object()) {
      return;
    }
    auto & links = record["_links"];
    std::vector<std::string> removed;
    for (auto it = links.begin(); it != links.end() && !halted(); ++it) {
      if (it.value().is_string() && uri(it.value())) {
        removed.push_back(it.key());
      }
    }
    for (const auto & key : removed) {
      remove_member(links, key);
    }
  }

  /// True when the log or fault scope of an entity of `type` holds the
  /// entity's own ID: an external App or Component owns its scope by ID. The
  /// scope of an Area or a Function is that of its members, so an entry of its
  /// ID names a member (a Component `x` in Area `x`).
  static bool scope_names_itself(SovdEntityType type) {
    return type == SovdEntityType::APP || type == SovdEntityType::COMPONENT;
  }

  /// The entries of `x-medkit.<key>` of `record` that name the route entity or
  /// a member; an entry of the route's ID names the route entity when
  /// `lists_route` is set, else a member. A node FQN (`/ns/node`, a log or fault
  /// source) is no entity ID and stays.
  void related_list(nlohmann::json & record, const char * key, const ResourceRoute & route, bool lists_route) {
    auto * xm = x_medkit_of(record);
    if (xm == nullptr || !xm->contains(key)) {
      return;
    }
    erase_from((*xm)[key], [this, &route, lists_route](nlohmann::json & entry) {
      if (entry.is_string() && entry.get_ref<const std::string &>().rfind('/', 0) == 0) {
        return false;
      }
      return !halted() && route_or_member(entry, route, lists_route);
    });
  }

  /// A configuration list: its `x-medkit.parameters` and `x-medkit.source_ids`,
  /// each item, and the fields of a reset's multi-status.
  void configuration_list(nlohmann::json & body, const ResourceRoute & route) {
    if (auto * xm = x_medkit_of(body); xm != nullptr && xm->contains("parameters") && (*xm)["parameters"].is_array()) {
      for (auto & parameter : (*xm)["parameters"]) {
        if (auto * parameter_xm = x_medkit_of(parameter)) {
          field(*parameter_xm, "source", [this](nlohmann::json & value) {
            return member(value);
          });
        }
      }
    }
    related_list(body, "source_ids", route, true);
    for_each_item(body, [this](nlohmann::json & item) {
      configuration_item(item);
    });
    field(body, "entity_id", [this, &route](nlohmann::json & value) {
      return id(value, route.type);
    });
    if (body.contains("results") && body["results"].is_array()) {
      for (auto & result : body["results"]) {
        if (result.is_object()) {
          field(result, "app_id", [this](nlohmann::json & value) {
            return id(value, SovdEntityType::APP);
          });
        }
      }
    }
  }

  /// A configuration item: `x-medkit.source` names its member, and an `id`
  /// qualified by that source (`<source>:<name>`) names it in its member half,
  /// which takes the served member too: the single-item routes split the id the
  /// same way.
  void configuration_item(nlohmann::json & item) {
    member_qualified(item, "source");
  }

  /// `x-medkit.<key>` of `record`, the member a configuration is read from
  /// (`source` of an item, `source_app` of a value), and the member half of
  /// the record's `id` when that member qualifies it. A value echoes the id
  /// the peer was sent (configuration_on_peer), so it takes the served member.
  void member_qualified(nlohmann::json & record, const char * key) {
    auto * xm = x_medkit_of(record);
    if (xm == nullptr || !xm->contains(key) || !(*xm)[key].is_string()) {
      return;
    }
    const std::string source = (*xm)[key].get<std::string>();
    if (member((*xm)[key])) {
      remove_member(*xm, key);
      return;
    }
    const std::string & served = (*xm)[key].get_ref<const std::string &>();
    if (served == source || !record.contains("id") || !record["id"].is_string()) {
      return;
    }
    const std::string & qualified = record["id"].get_ref<const std::string &>();
    if (qualified.size() <= source.size() || qualified.compare(0, source.size(), source) != 0 ||
        qualified[source.size()] != ':') {
      return;
    }
    std::string served_id = served + qualified.substr(source.size());
    if (!charge(qualified, served_id)) {
      return;
    }
    record["id"] = std::move(served_id);
  }

  /// The `bulk_data_uri` of each snapshot of a fault's `environment_data`.
  void snapshots(nlohmann::json & body) {
    if (!body.contains("environment_data") || !body["environment_data"].is_object() ||
        !body["environment_data"].contains("snapshots") || !body["environment_data"]["snapshots"].is_array()) {
      return;
    }
    for (auto & snapshot : body["environment_data"]["snapshots"]) {
      if (snapshot.is_object()) {
        field(snapshot, "bulk_data_uri", [this](nlohmann::json & value) {
          return api_relative_uri(value);
        });
      }
    }
  }

  /// The IDs an error body's `parameters` carry: the route entity's, those
  /// named by their type, members, and the echo of a refused `resource`.
  void error_parameters(nlohmann::json & parameters, const ResourceRoute & route) {
    field(parameters, "entity_id", [this, &route](nlohmann::json & value) {
      return id(value, route.type);
    });
    static constexpr std::array<std::pair<const char *, SovdEntityType>, 4> kTyped = {{
        {"app_id", SovdEntityType::APP},
        {"component_id", SovdEntityType::COMPONENT},
        {"area_id", SovdEntityType::AREA},
        {"function_id", SovdEntityType::FUNCTION},
    }};
    for (const auto & [key, type] : kTyped) {
      field(parameters, key, [this, key_type = type](nlohmann::json & value) {
        return id(value, key_type);
      });
    }
    for (const char * key : {"member_id", "source_app"}) {
      field(parameters, key, [this](nlohmann::json & value) {
        return member(value);
      });
    }
    if (parameters.contains("member_ids")) {
      erase_from(parameters["member_ids"], [this](nlohmann::json & entry) {
        return !halted() && member(entry);
      });
    }
    if (parameters.contains("parameter") && parameters["parameter"] == "resource") {
      uri_fields(parameters, {"value"});
    }
  }

  /// An entry of a list that names the route entity itself or one of its
  /// members (`source_ids`, `aggregation_sources`); one of the route's ID is
  /// the route entity when `lists_route` is set. True when it is to be removed.
  bool route_or_member(nlohmann::json & value, const ResourceRoute & route, bool lists_route) {
    if (!value.is_string()) {
      return false;
    }
    return lists_route && value.get_ref<const std::string &>() == route.id ? id(value, route.type) : member(value);
  }

  /// A path below the API root, `/<collection>/<id>...`, as an entity URI is
  /// read (uri). True when it names an entity not served here.
  bool api_relative_uri(nlohmann::json & value) {
    if (!value.is_string()) {
      return false;
    }
    static constexpr std::string_view kRoot = "/api/v1";
    nlohmann::json full = std::string(kRoot) + value.get<std::string>();
    if (uri(full)) {
      return true;
    }
    const auto & served = full.get_ref<const std::string &>();
    if (served.size() - kRoot.size() != value.get_ref<const std::string &>().size() ||
        served.compare(kRoot.size(), std::string::npos, value.get_ref<const std::string &>()) != 0) {
      value = served.substr(kRoot.size());
    }
    return false;
  }

  /// True once the walk is over: the body nests too deep, or its rewrite grew
  /// past the budget.
  bool halted() const {
    return too_deep_ || too_large_;
  }

  /// True, and the walk over, when `depth` is past the bound.
  bool past_bound(size_t depth) {
    if (depth >= kMaxPeerJsonDepth) {
      too_deep_ = true;
    }
    return halted();
  }

  /// The length of `text` as a JSON string in the served body: quoted, with
  /// the escapes nlohmann's dump writes (two bytes for a quote, a backslash
  /// and \b \f \n \r \t, six for any other control character).
  static size_t json_text_size(const std::string & text) {
    size_t size = 2;
    for (const char c : text) {
      const auto byte = static_cast<unsigned char>(c);
      if (c == '"' || c == '\\' || c == '\b' || c == '\f' || c == '\n' || c == '\r' || c == '\t') {
        size += 2;
      } else if (byte < 0x20) {
        size += 6;
      } else {
        size += 1;
      }
    }
    return size;
  }

  /// Charge replacing the string `current` by `replacement` against the growth
  /// budget, before the replacement is copied in. False, and the walk over,
  /// when it would take the body past kMaxServedIdRewriteGrowth.
  bool charge(const std::string & current, const std::string & replacement) {
    return charge_size(json_text_size(current), json_text_size(replacement));
  }

  /// Charge replacing `before` bytes of the body's JSON text by `after` bytes,
  /// as charge() does for one string.
  bool charge_size(size_t before, size_t after) {
    if (too_large_) {
      return false;
    }
    if (after <= before) {
      return true;
    }
    if (after - before > growth_left_) {
      too_large_ = true;
      return false;
    }
    growth_left_ -= after - before;
    return true;
  }

  /// Apply `fate` to the ID `value` holds. True when the value is to be removed.
  bool apply(nlohmann::json & value, const Fate & fate) {
    switch (fate.kind) {
      case Fate::kRenamed:
        if (!charge(value.get_ref<const std::string &>(), fate.renamed->id)) {
          return false;
        }
        value = fate.renamed->id;
        changed_ = true;
        return false;
      case Fate::kDropped:
      case Fate::kUnknown:
        changed_ = true;
        return true;
      case Fate::kKept:
        break;
    }
    return false;
  }

  bool id(nlohmann::json & value, SovdEntityType type) {
    return value.is_string() && apply(value, fate_of(ids_of(ids_, type), value.get<std::string>()));
  }

  bool member(nlohmann::json & value) {
    return value.is_string() && apply(value, member_fate_of(ids_, value.get<std::string>()));
  }

  /// The type of the member a peer names `member_id`, as member_fate_of reads it.
  SovdEntityType member_type(const std::string & member_id) const {
    return fate_of(ids_of(ids_, SovdEntityType::APP), member_id).kind != Fate::kUnknown ? SovdEntityType::APP
                                                                                        : SovdEntityType::COMPONENT;
  }

  /// The length of `values` as a JSON array of strings in the served body.
  static size_t json_array_size(const std::vector<std::string> & values) {
    size_t size = 2 + (values.empty() ? 0 : values.size() - 1);
    for (const auto & value : values) {
      size += json_text_size(value);
    }
    return size;
  }

  /// The length of `value` in the served body, for the provenance fields: a
  /// string or an array of strings; anything else counts as nothing.
  static size_t provenance_size(const nlohmann::json & value) {
    if (value.is_string()) {
      return json_text_size(value.get_ref<const std::string &>());
    }
    if (!value.is_array()) {
      return 0;
    }
    size_t size = 2 + (value.empty() ? 0 : value.size() - 1);
    for (const auto & entry : value) {
      size += entry.is_string() ? json_text_size(entry.get_ref<const std::string &>()) : 0;
    }
    return size;
  }

  /// Set the provenance field `key` of the `x-medkit` block `xm` to `served`,
  /// or remove it when `served` is empty. False, and the walk over, when the
  /// write would take the body past the growth budget.
  template <class Served>
  bool set_provenance(nlohmann::json & xm, const char * key, const Served & served, size_t served_size) {
    const bool present = xm.contains(key);
    if (served.empty()) {
      if (present) {
        xm.erase(key);
        changed_ = true;
      }
      return true;
    }
    nlohmann::json wanted = served;
    if (present && xm[key] == wanted) {
      return true;
    }
    // A new key also adds its quoted name, a colon and a separator.
    const size_t before = present ? provenance_size(xm[key]) : 0;
    const size_t after = served_size + (present ? 0 : json_text_size(key) + 2);
    if (!charge_size(before, after)) {
      return false;
    }
    xm[key] = std::move(wanted);
    changed_ = true;
    return true;
  }

  /// Give the object `value`, which describes the entity of `type` served here
  /// as `served_id`, this gateway's provenance for it: the `x-medkit.source`
  /// and `x-medkit.contributors` its own answers give the entity. The peer
  /// writes its own - "local" for an entity it declares - which here names
  /// this gateway. The detail itself (`detail`) takes both, as this gateway's
  /// own detail serves them; any other object takes the ones it carries, so
  /// an item keeps the shape of the route that lists it. Without an index, or
  /// for an entity no peer contributes, the object is left as sent.
  void attribute(nlohmann::json & value, SovdEntityType type, const std::string & served_id, bool detail) {
    const PeerIdIndex::Provenance * provenance = index_ != nullptr ? index_->provenance_of(type, served_id) : nullptr;
    if (provenance == nullptr) {
      return;
    }
    if (!value.contains("x-medkit")) {
      if (!detail) {
        return;
      }
      // `"x-medkit":{}` and a separator.
      if (!charge_size(0, json_text_size("x-medkit") + 4)) {
        return;
      }
      value["x-medkit"] = nlohmann::json::object();
      changed_ = true;
    }
    nlohmann::json & xm = value["x-medkit"];
    if (!xm.is_object()) {
      return;
    }
    if (detail || xm.contains("source")) {
      if (!set_provenance(xm, "source", provenance->source, json_text_size(provenance->source))) {
        return;
      }
    }
    if (detail || xm.contains("contributors")) {
      (void)set_provenance(xm, "contributors", provenance->contributors, json_array_size(provenance->contributors));
    }
  }

  /// An entity URI - `/api/v1/<collection>/<id>...`, or the same behind the
  /// peer's origin - named by the served ID; any other string is left alone.
  /// True when the URI names a dropped entity, or no valid entity ID.
  bool uri(nlohmann::json & value) {
    const auto & text = value.get_ref<const std::string &>();
    const auto segment = entity_uri_segment(text, origin_);
    if (!segment) {
      return false;
    }
    const auto decoded = segment_entity_id(text, *segment);
    if (!decoded) {
      changed_ = true;
      return true;
    }
    const std::string & peer_id = *decoded;
    const auto fate = fate_of(ids_of(ids_, segment->type), peer_id);
    switch (fate.kind) {
      case Fate::kRenamed: {
        // The ID is the only part of the URI that grows, and it is an entity
        // ID on both sides, which JSON never escapes; an absolute URI also
        // loses its scheme and authority.
        const size_t served_size = text.size() - api_offset(*segment) - segment->id_len + fate.renamed->id.size();
        const size_t grown = served_size > text.size() ? served_size - text.size() : 0;
        if (too_large_ || grown > growth_left_) {
          too_large_ = true;
          return false;
        }
        growth_left_ -= grown;
        value = served_path(text, *segment, fate.renamed->id);
        changed_ = true;
        return false;
      }
      case Fate::kDropped:
      case Fate::kUnknown:
        changed_ = true;
        return true;
      case Fate::kKept:
        // The ID names the same entity here, so the link is kept - as a path
        // on this gateway when the peer wrote it absolute (served_path), and
        // with its ID decoded when the peer escaped it.
        if (api_offset(*segment) != 0 || peer_id.size() != segment->id_len) {
          value = served_path(text, *segment, peer_id);
          changed_ = true;
        }
        break;
    }
    return false;
  }

  /// Remove the entries of the array `value` that `drop` says to, in one pass:
  /// each kept entry moves down once. Erasing each dropped entry where it
  /// stands shifts everything after it, so an array the peer filled with
  /// dropped references cost the square of its length. `drop` may rewrite the
  /// entry it is given, and is called once per entry, in order. With
  /// keep_shape, a dropped entry is set to null and nothing moves.
  template <class Drop>
  void erase_from(nlohmann::json & value, Drop drop) {
    if (!value.is_array()) {
      return;
    }
    auto & entries = value.get_ref<nlohmann::json::array_t &>();
    size_t kept = 0;
    for (size_t i = 0; i < entries.size(); ++i) {
      if (drop(entries[i])) {
        if (!keep_shape_) {
          continue;
        }
        entries[i] = nullptr;
      }
      if (kept != i) {
        entries[kept] = std::move(entries[i]);
      }
      ++kept;
    }
    entries.resize(kept);
  }

  /// The relationship IDs an `x-medkit` block carries, then anything else in it.
  void x_medkit(nlohmann::json & xm, size_t depth) {
    if (past_bound(depth)) {
      return;
    }
    std::vector<std::string> removed;
    for (auto it = xm.begin(); it != xm.end() && !halted(); ++it) {
      const auto & key = it.key();
      bool remove = false;
      if (key == "parent_area_id" || key == "area") {
        remove = id(it.value(), SovdEntityType::AREA);
      } else if (key == "parentComponentId" || key == "component_id") {
        remove = id(it.value(), SovdEntityType::COMPONENT);
      } else if (key == "dependsOn") {
        erase_from(it.value(), [this](nlohmann::json & entry) {
          return id(entry, SovdEntityType::COMPONENT);
        });
      } else if (key == "hosts") {
        erase_from(it.value(), [this](nlohmann::json & entry) {
          return member(entry);
        });
      } else {
        remove = node(it.value(), depth + 1);
      }
      if (remove) {
        removed.push_back(key);
      }
    }
    for (const auto & key : removed) {
      xm.erase(key);
    }
  }

  /// Rewrite `value`. True when it names a dropped entity and is to be removed
  /// from the array or object holding it. `listed`, for an item of the
  /// relationship collection the body is, is what the relationship lists: the
  /// type the item is of when it names none the walk recognizes.
  bool node(nlohmann::json & value, size_t depth, const RelationshipItems * listed = nullptr) {
    if (value.is_string()) {
      return uri(value);
    }
    if (!value.is_array() && !value.is_object()) {
      return false;
    }
    if (past_bound(depth)) {
      return false;
    }
    if (value.is_array()) {
      erase_from(value, [this, depth](nlohmann::json & item) {
        return !halted() && node(item, depth + 1);
      });
      return false;
    }
    // The entity an object describes names its type: a detail, or an item of a
    // relationship collection. A renamed one takes its served ID and the name
    // the listings serve it under; a dropped one is removed whole. Each one
    // kept takes this gateway's provenance (attribute). A detail that names no
    // type is of the type its route asked for.
    //
    // Read through contains() and operator[], not find(): with the type
    // branches below, GCC 13 inlines the find() iterator's dereference into
    // -Wnull-dereference false positives (see document_checks.cpp). value is an
    // object, so operator[] only reads keys contains() has found.
    auto entity_type = SovdEntityType::UNKNOWN;
    bool member = false;
    if (value.contains("type")) {
      if (const nlohmann::json & type = value["type"]; type.is_string()) {
        entity_type = entity_type_named(type.get<std::string>());
      }
    } else if (depth == 0 && root_type_) {
      entity_type = *root_type_;
    }
    // An item of a relationship collection that names no type the walk
    // recognizes is of the type the relationship lists. Left untyped, its `id`
    // kept the peer's ID - the local namesake's here - while its links were
    // rewritten or removed. One whose type the relationship does not establish
    // either is removed whole: nothing here says what its ID names.
    if (entity_type == SovdEntityType::UNKNOWN && listed != nullptr) {
      entity_type = listed->type;
      member = listed->member;
      if (entity_type == SovdEntityType::UNKNOWN && !member) {
        changed_ = true;
        return true;
      }
    }
    if ((entity_type != SovdEntityType::UNKNOWN || member) && value.contains("id") && value["id"].is_string()) {
      nlohmann::json & entity_id = value["id"];
      const auto fate = member ? member_fate_of(ids_, entity_id.get<std::string>())
                               : fate_of(ids_of(ids_, entity_type), entity_id.get<std::string>());
      // A member is the peer's App when it declared one by the ID, else its Component.
      const SovdEntityType described = member ? member_type(entity_id.get<std::string>()) : entity_type;
      if (fate.kind == Fate::kDropped || fate.kind == Fate::kUnknown) {
        changed_ = true;
        return true;
      }
      if (fate.kind == Fate::kRenamed) {
        if (!charge(entity_id.get_ref<const std::string &>(), fate.renamed->id)) {
          return false;
        }
        entity_id = fate.renamed->id;
        if (value.contains("name") && value["name"].is_string()) {
          if (!charge(value["name"].get_ref<const std::string &>(), fate.renamed->name)) {
            return false;
          }
          value["name"] = fate.renamed->name;
        }
        changed_ = true;
      }
      const std::string served_id = value["id"].get<std::string>();
      attribute(value, described, served_id, depth == 0);
      if (halted()) {
        return false;
      }
    }
    std::vector<std::string> removed;
    for (auto it = value.begin(); it != value.end() && !halted(); ++it) {
      if (it.key() == "id" || it.key() == "name") {
        continue;
      }
      bool remove = false;
      if (it.key() == "x-medkit" && it.value().is_object()) {
        x_medkit(it.value(), depth + 1);
      } else if (depth == 0 && items_ && it.key() == "items" && it.value().is_array()) {
        // The items of the relationship collection the body is.
        if (!past_bound(depth + 1)) {
          erase_from(it.value(), [this, depth](nlohmann::json & entry) {
            return !halted() && node(entry, depth + 2, entry.is_object() ? &*items_ : nullptr);
          });
        }
      } else {
        remove = node(it.value(), depth + 1);
      }
      if (remove) {
        removed.push_back(it.key());
      }
    }
    for (const auto & key : removed) {
      value.erase(key);
    }
    return false;
  }

  const PeerIdIndex * index_;
  const PeerIdIndex::Peer * ids_;
  std::optional<std::string> origin_;
  std::optional<SovdEntityType> root_type_;
  std::optional<RelationshipItems> items_;
  bool changed_{false};
  bool too_deep_{false};
  bool too_large_{false};
  bool keep_shape_{false};
  size_t growth_left_{kMaxServedIdRewriteGrowth};
};

}  // namespace

std::optional<std::string> served_entity_id(const std::shared_ptr<const PeerIdIndex> & peer_ids, SovdEntityType type,
                                            const std::string & peer, const std::string & peer_id) {
  if (peer.empty() || peer_id.empty()) {
    return peer_id;
  }
  return served(fate_of(ids_of(peer_ids_of(peer_ids, peer), type), peer_id), peer_id);
}

std::optional<std::string> served_member_id(const std::shared_ptr<const PeerIdIndex> & peer_ids,
                                            const std::string & peer, const std::string & member_id) {
  if (peer.empty() || member_id.empty()) {
    return member_id;
  }
  return served(member_fate_of(peer_ids_of(peer_ids, peer), member_id), member_id);
}

std::optional<std::string> served_member_qualified_id(const std::shared_ptr<const PeerIdIndex> & peer_ids,
                                                      const std::string & peer, const std::string & item_id) {
  const auto colon = item_id.find(':');
  if (peer.empty() || colon == std::string::npos) {
    return item_id;
  }
  const std::string member = item_id.substr(0, colon);
  if (!validate_entity_id(member)) {
    return item_id;
  }
  const auto served = served_member_id(peer_ids, peer, member);
  if (!served) {
    return std::nullopt;
  }
  if (*served == member) {
    return item_id;
  }
  return *served + item_id.substr(colon);
}

std::optional<std::string> served_entity_uri(const std::shared_ptr<const PeerIdIndex> & peer_ids,
                                             const std::string & peer, const std::string & peer_url,
                                             const std::string & uri) {
  if (peer.empty()) {
    return uri;
  }
  const auto segment = entity_uri_segment(uri, peer_origin_of(peer_url));
  if (!segment) {
    return uri;
  }
  const auto peer_id = segment_entity_id(uri, *segment);
  if (!peer_id) {
    return std::nullopt;
  }
  const auto fate = fate_of(ids_of(peer_ids_of(peer_ids, peer), segment->type), *peer_id);
  switch (fate.kind) {
    case Fate::kRenamed:
      return served_path(uri, *segment, fate.renamed->id);
    case Fate::kDropped:
    case Fate::kUnknown:
      return std::nullopt;
    case Fate::kKept:
      break;
  }
  if (api_offset(*segment) == 0 && peer_id->size() == segment->id_len) {
    return uri;
  }
  return served_path(uri, *segment, *peer_id);
}

namespace {
/// The relationship discovery serves under the entity of `segment` that `path`
/// names after it, or empty when what follows the entity is none of them.
std::string_view relation_of(const std::string & path, const EntitySegment & segment) {
  static const std::array<std::string_view, 8> kRelations = {"subareas", "components", "contains",      "subcomponents",
                                                             "hosts",    "depends-on", "is-located-on", "belongs-to"};
  std::string_view relation = std::string_view(path).substr(segment.id_pos + segment.id_len + 1);
  relation = relation.substr(0, relation.find_first_of("?#"));
  return std::find(kRelations.begin(), kRelations.end(), relation) != kRelations.end() ? relation : std::string_view{};
}
}  // namespace

std::string without_route_trailing_slash(const std::string & path) {
  const size_t path_end = std::min(path.find('?'), path.find('#'));
  const size_t path_len = path_end == std::string::npos ? path.size() : path_end;
  if (path_len < 2 || path[path_len - 1] != '/') {
    return path;
  }
  std::string route = path;
  route.erase(path_len - 1, 1);
  return route;
}

bool is_discovery_route(const std::string & path) {
  // Classified as the router matched it: `/apps/x/` is the detail of x. Read
  // as sent, a resource after the id, it skipped the rewrite and reached the
  // client in the peer's IDs.
  const std::string route = without_route_trailing_slash(path);
  auto segment = locate_entity_segment(route);
  if (!segment) {
    return false;
  }
  return !segment->has_subpath || !relation_of(route, *segment).empty();
}

std::optional<RelationshipItems> relationship_items(const std::string & path) {
  const std::string route = without_route_trailing_slash(path);
  const auto segment = locate_entity_segment(route);
  if (!segment || !segment->has_subpath) {
    return std::nullopt;
  }
  const auto relation = relation_of(route, *segment);
  if (relation.empty()) {
    return std::nullopt;
  }
  RelationshipItems items;
  switch (segment->type) {
    case SovdEntityType::AREA:
      if (relation == "subareas") {
        items.type = SovdEntityType::AREA;
      } else if (relation == "components" || relation == "contains") {
        items.type = SovdEntityType::COMPONENT;
      }
      break;
    case SovdEntityType::COMPONENT:
      if (relation == "subcomponents" || relation == "depends-on") {
        items.type = SovdEntityType::COMPONENT;
      } else if (relation == "hosts") {
        items.type = SovdEntityType::APP;
      }
      break;
    case SovdEntityType::APP:
      if (relation == "is-located-on") {
        items.type = SovdEntityType::COMPONENT;
      } else if (relation == "belongs-to") {
        items.type = SovdEntityType::AREA;
      } else if (relation == "depends-on") {
        items.type = SovdEntityType::APP;
      }
      break;
    case SovdEntityType::FUNCTION:
      items.member = relation == "hosts";
      break;
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
      break;
  }
  return items;
}

ServedIdRewrite rewrite_to_served_ids(nlohmann::json & body, const std::string & peer, const std::string & peer_url,
                                      const std::shared_ptr<const PeerIdIndex> & peer_ids,
                                      std::optional<SovdEntityType> root_type, std::optional<RelationshipItems> items) {
  if (peer.empty()) {
    return ServedIdRewrite::kUnchanged;
  }
  // One snapshot for the whole body: every rename and drop it applies is of
  // the same generation.
  return ServedIdWalk(peer_ids.get(), peer_ids_of(peer_ids, peer), peer_origin_of(peer_url), root_type, items)
      .run(body);
}

namespace {

/// The route a resource answer with HTTP `status` is read against, from
/// `peer_path`, the path the request was sent to on the peer; empty when the
/// path names no entity.
std::optional<ServedIdWalk::ResourceRoute> resource_route(const std::string & peer_path, int status) {
  auto segment = locate_entity_segment(peer_path);
  if (!segment) {
    return std::nullopt;
  }
  // A nested route (`/components/<parent>/subcomponents/<child>/...`) is a route of the child.
  if (auto nested = locate_nested_entity_segment(peer_path, *segment)) {
    segment = nested;
  }
  ServedIdWalk::ResourceRoute route;
  route.type = segment->type;
  route.id = peer_path.substr(segment->id_pos, segment->id_len);
  route.error = status >= 400;
  if (segment->has_subpath) {
    const size_t path_end = std::min(peer_path.find_first_of("?#"), peer_path.size());
    const size_t start = segment->id_pos + segment->id_len + 1;
    const size_t slash = std::min(peer_path.find('/', start), path_end);
    route.collection = peer_path.substr(start, slash - start);
    if (slash < path_end) {
      route.item = peer_path.substr(slash + 1, path_end - slash - 1);
    }
  }
  return route;
}

/// Where the fields ServedIdWalk::run_resource reads are in an answer, as
/// outline_peer_json takes paths: the envelope, by route, and the
/// `parameters` of an error. A field added there is added here.
const std::vector<std::string_view> & resource_field_paths() {
  static const std::vector<std::string_view> paths = {
      "x-medkit/entity_id",
      "x-medkit/aggregation_sources/[]",
      "x-medkit/source_ids/[]",
      "x-medkit/parameters/[]/x-medkit/source",
      "x-medkit/source_app",
      "items/[]/id",
      "items/[]/x-medkit/entity_id",
      "items/[]/x-medkit/member_ids/[]",
      "items/[]/x-medkit/source",
      "items/[]/observed_resource",
      "items/[]/event_source",
      "items/[]/href",
      "items/[]/_links/*",
      "item/x-medkit/entity_id",
      "item/x-medkit/member_ids/[]",
      "id",
      "entity_id",
      "results/[]/app_id",
      "environment_data/snapshots/[]/bulk_data_uri",
      "observed_resource",
      "event_source",
      "href",
      "_links/*",
      "parameters/entity_id",
      "parameters/app_id",
      "parameters/component_id",
      "parameters/area_id",
      "parameters/function_id",
      "parameters/member_id",
      "parameters/source_app",
      "parameters/member_ids/[]",
      "parameters/parameter",
      "parameters/value",
  };
  return paths;
}

/// `text` with the strings of `outline` the walk changed in `outline.values`
/// written in, and each one it set to null removed with its key and one
/// separator. Everything else is copied as it is.
std::string with_served_strings(const std::string & text, const PeerJsonOutline & outline) {
  struct Edit {
    size_t begin;
    size_t end;
    std::string replacement;
  };
  std::vector<Edit> edits;
  // The removed entries of each container, ascending: the strings are in the
  // order of the text.
  std::map<size_t, std::vector<size_t>> removed;
  for (const auto & string : outline.strings) {
    const auto & value = outline.values.at(string.at);
    if (value.is_null()) {
      removed[string.container].push_back(string.entry);
    } else if (value.is_string() && value.get_ref<const std::string &>() != string.value) {
      edits.push_back(Edit{string.literal.begin, string.literal.end, value.dump()});
    }
  }
  for (const auto & [container, entries] : removed) {
    const auto & spans = outline.containers[container];
    // The removed entries that end the container, from `tail` on, go with the
    // separator before them; any other with the one after it.
    size_t tail = spans.size();
    for (auto it = entries.rbegin(); it != entries.rend() && *it + 1 == tail; ++it) {
      --tail;
    }
    for (const size_t entry : entries) {
      if (entry < tail) {
        edits.push_back(Edit{spans[entry].begin, spans[entry + 1].begin, {}});
      }
    }
    if (tail < spans.size()) {
      edits.push_back(Edit{tail == 0 ? spans.front().begin : spans[tail - 1].end, spans.back().end, {}});
    }
  }
  std::sort(edits.begin(), edits.end(), [](const Edit & a, const Edit & b) {
    return a.begin < b.begin;
  });
  std::string served;
  served.reserve(text.size());
  size_t from = 0;
  for (const auto & edit : edits) {
    served.append(text, from, edit.begin - from);
    served += edit.replacement;
    from = edit.end;
  }
  served.append(text, from, std::string::npos);
  return served;
}

}  // namespace

ServedIdRewrite rewrite_resource_to_served_ids(nlohmann::json & body, const std::string & peer_path, int status,
                                               const std::string & peer, const std::string & peer_url,
                                               const std::shared_ptr<const PeerIdIndex> & peer_ids) {
  const auto route = resource_route(peer_path, status);
  if (peer.empty() || !route) {
    return ServedIdRewrite::kUnchanged;
  }
  // A resource answer keeps the peer's provenance: it carries no entity of its own.
  return ServedIdWalk(nullptr, peer_ids_of(peer_ids, peer), peer_origin_of(peer_url)).run_resource(body, *route);
}

ServedIdRewrite rewrite_resource_text_to_served_ids(std::string & text, const std::string & peer_path, int status,
                                                    const std::string & peer, const std::string & peer_url,
                                                    const std::shared_ptr<const PeerIdIndex> & peer_ids) {
  const auto route = resource_route(peer_path, status);
  if (peer.empty() || !route) {
    return ServedIdRewrite::kUnchanged;
  }
  auto outline = outline_peer_json(text, resource_field_paths());
  if (!outline) {
    return ServedIdRewrite::kUnchanged;
  }
  ServedIdWalk walk(nullptr, peer_ids_of(peer_ids, peer), peer_origin_of(peer_url));
  walk.keep_shape();
  const auto rewrite = walk.run_resource(outline->values, *route);
  if (rewrite == ServedIdRewrite::kRewritten) {
    text = with_served_strings(text, *outline);
  }
  return rewrite;
}

}  // namespace ros2_medkit_gateway
