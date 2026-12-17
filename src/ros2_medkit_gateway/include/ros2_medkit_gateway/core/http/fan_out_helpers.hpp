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
#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include <httplib.h>
#include <nlohmann/json.hpp>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_ids.hpp"
#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/dto/aggregation.hpp"
#include "ros2_medkit_gateway/dto/contract.hpp"
#include "ros2_medkit_gateway/dto/json_reader.hpp"

namespace ros2_medkit_gateway {

/// Log a "peer item failed to parse" warning. Defined in src/http/ so the
/// core/ header layer stays free of rclcpp includes (gateway_core_purity
/// invariant). Templates in this header forward through this function rather
/// than calling RCLCPP_WARN directly.
void log_peer_drop_warning(const char * dto_name, const char * reason);

inline std::string url_encode_param(const std::string & value) {
  std::string result;
  result.reserve(value.size());
  static constexpr char kHex[] = "0123456789ABCDEF";
  for (const auto ch : value) {
    auto c = static_cast<unsigned char>(ch);
    // Locale-independent RFC 3986 unreserved character check (ASCII-only).
    // std::isalnum is locale-dependent and could pass bytes >= 0x80.
    bool unreserved = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' ||
                      c == '_' || c == '.' || c == '~';
    if (unreserved) {
      result += static_cast<char>(c);
    } else {
      result += '%';
      result += kHex[static_cast<size_t>(c >> 4u)];
      result += kHex[static_cast<size_t>(c & 0x0Fu)];
    }
  }
  return result;
}

/// The entity a per-entity collection path names: its type and its id.
struct FanOutEntity {
  SovdEntityType type{SovdEntityType::UNKNOWN};
  std::string id;
};

// Extract the entity from a per-entity collection path like
// `/api/v1/components/<id>/logs` or `/api/v1/apps/<id>/data/<sub>`.
// Matching is intentionally permissive: any path containing
// `/components|apps|areas|functions/<id>/<anything>` is treated as
// per-entity, regardless of what the segment after `<id>` is. This keeps
// future per-entity sub-endpoints eligible for target-filtered fan-out
// without requiring a whitelist bump every time. The collection gives the
// type, which the contributor lookup needs: ids are not unique across types.
//
// Returns std::nullopt for:
//   - global endpoints (`/api/v1/faults`, `/api/v1/health`, ...),
//   - entity-detail endpoints (`/api/v1/components/<id>` with no trailing
//     `/...` - these go through the forwarding path, not fan-out),
//   - malformed paths with an empty entity segment (`/components//logs`).
inline std::optional<FanOutEntity> extract_entity_for_fan_out(const std::string & path) {
  auto segment = locate_entity_segment(path);
  // An entity detail endpoint like `/components/<id>` (no trailing collection)
  // is routed to peers via a different mechanism; not a fan-out case.
  if (!segment || !segment->has_subpath) {
    return std::nullopt;
  }
  return FanOutEntity{segment->type, path.substr(segment->id_pos, segment->id_len)};
}

/// The id part of extract_entity_for_fan_out.
inline std::optional<std::string> extract_entity_id_for_fan_out(const std::string & path) {
  auto entity = extract_entity_for_fan_out(path);
  if (!entity) {
    return std::nullopt;
  }
  return std::move(entity->id);
}

/// `path` with the query parameters of `req` appended.
inline std::string build_fan_out_path(const httplib::Request & req, std::string path) {
  if (req.params.empty()) {
    return path;
  }
  char sep = '?';
  for (const auto & [key, value] : req.params) {
    path += sep;
    path += url_encode_param(key);
    path += '=';
    path += url_encode_param(value);
    sep = '&';
  }
  return path;
}

/// The path and query of `req`, as sent to a peer.
inline std::string build_fan_out_path(const httplib::Request & req) {
  return build_fan_out_path(req, req.path);
}

/// How a gateway answers the global `GET /faults`.
///
/// That list has no routing table behind it: the only way to list the faults
/// of a gateway two hops away is for the hop in between to fan out again. So
/// the route does not stop at `X-Medkit-No-Fan-Out` the way the per-entity
/// collections do. Each gateway adds its instance id to
/// `X-Medkit-Fan-Out-Visited` instead. A peer whose id is on the path is not
/// asked, and one asked anyway (its id not yet learned from its health check)
/// answers an empty list. A chain A -> B -> C still reaches C, and two gateways
/// that aggregate each other do not ask each other twice.
struct GlobalFaultFanOut {
  enum class Mode {
    kFanOut,          ///< Answer locally and ask the peers, sending `visited`.
    kLocalOnly,       ///< Answer from this gateway's fault manager only.
    kAlreadyCounted,  ///< This gateway is on the path: answer an empty list.
    kTooDeep,         ///< The path cannot be extended: answer locally, report the peers not asked.
  };
  Mode mode{Mode::kLocalOnly};
  std::string visited;
};

/// Longest `X-Medkit-Fan-Out-Visited` path that is still extended.
inline constexpr size_t kMaxFanOutVisited = 16;
/// Longest instance id accepted on that path. Ours are 32 hex digits.
inline constexpr size_t kMaxFanOutVisitedIdLength = 64;

/// `self_id` is `AggregationManager::instance_id()`, empty when aggregation is off.
///
/// `X-Medkit-No-Fan-Out` alone keeps its meaning: answer from this gateway
/// alone. That is what a client opting out sends, and what a gateway that
/// predates the visited path sends. Next to the visited path it is ignored,
/// because `fan_out_get` puts it on every peer request.
inline GlobalFaultFanOut plan_global_fault_fan_out(const httplib::Request & req, const std::string & self_id) {
  using Mode = GlobalFaultFanOut::Mode;
  if (self_id.empty()) {
    return {Mode::kLocalOnly, {}};
  }
  if (!req.has_header(kFanOutVisitedHeader)) {
    if (req.has_header("X-Medkit-No-Fan-Out")) {
      return {Mode::kLocalOnly, {}};
    }
    return {Mode::kFanOut, self_id};
  }
  const auto ids = split_fan_out_visited(req.get_header_value(kFanOutVisitedHeader));
  if (std::find(ids.begin(), ids.end(), self_id) != ids.end()) {
    return {Mode::kAlreadyCounted, {}};
  }
  // A path this gateway cannot extend still gets its own faults: answering
  // for itself is right, asking further is not.
  bool readable = ids.size() < kMaxFanOutVisited;
  std::string visited;
  for (const auto & id : ids) {
    readable = readable && id.size() <= kMaxFanOutVisitedIdLength;
    visited += id;
    visited += ',';
  }
  if (!readable) {
    return {Mode::kTooDeep, {}};
  }
  visited += self_id;
  return {Mode::kFanOut, std::move(visited)};
}

/// One request of a fan-out: the path and query to send, and the peers to
/// send it to (std::nullopt: every healthy peer).
struct FanOutRequest {
  std::string path;
  std::optional<std::vector<std::string>> peers;
};

/// The requests a fan-out of `req` sends.
///
/// A global path (no entity in it) is one request, to every healthy peer. A
/// per-entity path is asked of `entity_targets` - the peers the entity the
/// request was validated against names among its contributors - and of no
/// other; none given, or none listed, sends nothing. Read off that entity, the
/// peers come from the same cache generation the request was validated
/// against, never from a merge that replaced it since. Each peer is asked
/// about the entity by the id it knows it by: an entity this gateway renamed
/// on collision is served as `<peer>__<id>`, an id the peer has nothing under,
/// and its 404 would read as an empty answer. Peers that share the id share
/// one request.
inline std::vector<FanOutRequest> plan_fan_out(const httplib::Request & req,
                                               const std::vector<PeerTarget> * entity_targets) {
  auto segment = locate_entity_segment(req.path);
  if (!segment || !segment->has_subpath) {
    return {FanOutRequest{build_fan_out_path(req), std::nullopt}};
  }
  std::vector<FanOutRequest> requests;
  if (entity_targets == nullptr) {
    return requests;
  }
  for (const auto & target : *entity_targets) {
    auto path = build_fan_out_path(req, with_entity_id(req.path, *segment, target.id));
    auto it = std::find_if(requests.begin(), requests.end(), [&path](const FanOutRequest & request) {
      return request.path == path;
    });
    if (it == requests.end()) {
      requests.push_back(FanOutRequest{std::move(path), std::vector<std::string>{target.peer}});
    } else {
      it->peers->push_back(target.peer);
    }
  }
  return requests;
}

/// The requests a per-entity fan-out of `req` sends to `member_routes`, the
/// members of its entity that peers serve: each member is asked on its own
/// route on its peer, for the resource `req` names after the entity, with the
/// same query. None given, or a path that names no entity resource, sends
/// nothing. Members asked at the same path share one request.
inline std::vector<FanOutRequest> plan_member_fan_out(const httplib::Request & req,
                                                      const std::vector<PeerMemberRoute> * member_routes) {
  std::vector<FanOutRequest> requests;
  auto segment = locate_entity_segment(req.path);
  if (member_routes == nullptr || !segment || !segment->has_subpath) {
    return requests;
  }
  const std::string prefix = req.path.substr(0, segment->collection_pos);
  const std::string resource = req.path.substr(segment->id_pos + segment->id_len);
  for (const auto & route : *member_routes) {
    std::string member_path = prefix;
    member_path.append("/").append(route.collection).append("/").append(route.member_id).append(resource);
    auto path = build_fan_out_path(req, member_path);
    auto it = std::find_if(requests.begin(), requests.end(), [&path](const FanOutRequest & request) {
      return request.path == path;
    });
    if (it == requests.end()) {
      requests.push_back(FanOutRequest{std::move(path), std::vector<std::string>{route.peer}});
    } else {
      it->peers->push_back(route.peer);
    }
  }
  return requests;
}

/// Send `requests` and merge the answers, in order, into one result.
inline AggregationManager::FanOutResult
run_fan_out(AggregationManager & agg, const std::vector<FanOutRequest> & requests, const std::string & auth_header) {
  AggregationManager::FanOutResult merged;
  merged.merged_items = nlohmann::json::array();
  for (const auto & request : requests) {
    auto result = agg.fan_out_get(request.path, auth_header, request.peers ? &request.peers.value() : nullptr);
    if (result.merged_items.is_array()) {
      for (size_t index = 0; index < result.merged_items.size(); ++index) {
        merged.merged_items.push_back(std::move(result.merged_items[index]));
        merged.item_peers.push_back(index < result.item_peers.size() ? result.item_peers[index] : std::string{});
        merged.item_x_medkit.push_back(index < result.item_x_medkit.size() ? result.item_x_medkit[index] : nullptr);
      }
    }
    merged.is_partial = merged.is_partial || result.is_partial;
    merged.complete_collections.insert(result.complete_collections.begin(), result.complete_collections.end());
    merged.failed_peers.insert(merged.failed_peers.end(), result.failed_peers.begin(), result.failed_peers.end());
    merged.peer_failures.insert(merged.peer_failures.end(), result.peer_failures.begin(), result.peer_failures.end());
  }
  return merged;
}

/// Fan-out GET to peer gateways and merge their items into `result["items"]`.
/// Aggregation metadata (partial, failed_peers) is written into `ext_json`
/// (a plain JSON object that callers fold into the response x-medkit block).
/// `entity_targets` are the validated entity's peers; see plan_fan_out.
/// `member_routes` are members of it that peers serve; see plan_member_fan_out.
inline void merge_peer_items(AggregationManager * agg, const httplib::Request & req, nlohmann::json & result,
                             nlohmann::json & ext_json, const std::vector<PeerTarget> * entity_targets = nullptr,
                             const std::vector<PeerMemberRoute> * member_routes = nullptr) {
  if (agg == nullptr) {
    return;
  }
  if (req.has_header("X-Medkit-No-Fan-Out")) {
    return;
  }
  auto requests = plan_fan_out(req, entity_targets);
  for (auto & request : plan_member_fan_out(req, member_routes)) {
    requests.push_back(std::move(request));
  }
  if (requests.empty()) {
    return;
  }
  auto fan_result = run_fan_out(*agg, requests, req.get_header_value("Authorization"));
  if (fan_result.merged_items.is_array() && !fan_result.merged_items.empty()) {
    if (!result.contains("items") || !result["items"].is_array()) {
      result["items"] = nlohmann::json::array();
    }
    for (const auto & item : fan_result.merged_items) {
      if (item.is_object()) {
        result["items"].push_back(item);
      }
    }
  }
  if (fan_result.is_partial) {
    ext_json["partial"] = true;
    ext_json["failed_peers"] = fan_result.failed_peers;
    nlohmann::json failures = nlohmann::json::array();
    for (const auto & failure : fan_result.peer_failures) {
      failures.push_back({{"peer", failure.peer}, {"reason", failure.reason}});
    }
    ext_json["peer_failures"] = std::move(failures);
  }
}

/// Typed fan-out result for collection endpoints. Mirrors merge_peer_items
/// but returns parsed `T` items (via dto::JsonReader<T>) plus typed observability
/// records for items that failed validation, instead of mutating raw JSON in
/// place.
template <class T>
struct FanOutResult {
  /// Typed peer items that successfully parsed as `T`.
  std::vector<T> items;
  /// Name of the peer that sent `items[i]`, same order and length as `items`.
  ///
  /// A peer names its own members, and a member this gateway renamed on
  /// collision (`<peer>__<id>`) is called something else here, so an item can
  /// only be re-addressed to the leaf that owns it once the sending peer is
  /// known. Kept parallel rather than folded into `T` because `T` is the wire
  /// DTO and provenance is not part of the wire shape.
  std::vector<std::string> item_peers;
  /// The `x-medkit` object of the answer `items[i]` came in, same order and
  /// length as `items`; null when that answer had none.
  std::vector<std::shared_ptr<const nlohmann::json>> item_x_medkit;
  /// True if at least one targeted peer failed.
  bool partial{false};
  /// Names of peers that failed (matches AggregationManager::FanOutResult.failed_peers).
  std::vector<std::string> failed_peers;
  /// Why each of those peers failed, one entry per name in `failed_peers`.
  std::vector<dto::PeerFailure> peer_failures;
  /// Per-item drop records for peer items that failed JsonReader<T> validation.
  /// Surfaces "invisible drift" - malformed peer items used to disappear silently;
  /// now callers can fold these into x-medkit.peer_dropped_items for observability.
  std::vector<dto::DroppedItem> dropped_items;
  /// Complete responses to the grouping request, excluding individual
  /// member reads made on behalf of an unavailable grouping.
  std::unordered_set<std::string> complete_collections;
};

/// Typed fan-out for collection endpoints. Replacement for merge_peer_items
/// that returns parsed `T` items instead of mutating a raw JSON document.
///
/// Behavior parity with merge_peer_items:
///   - null `agg` or an `X-Medkit-No-Fan-Out` header short-circuits to an
///     empty result (no fan-out attempted).
///   - per-entity paths ask only `entity_targets`, the peers of the entity
///     the request was validated against, each by the id it knows the entity
///     by (see plan_fan_out), and `member_routes`, each member on its own
///     route (see plan_member_fan_out); global paths fan out to all healthy
///     peers.
///   - peer failures are surfaced via `partial` + `failed_peers`, and the
///     reason for each via `peer_failures`. A peer marked unhealthy is not
///     asked and is a failed peer, reason `unreachable`.
///
/// New behavior:
///   - peer items are parsed via `dto::JsonReader<T>` rather than copied as
///     raw JSON. Items that fail validation are dropped from `items` and
///     recorded in `dropped_items` with the JsonReader error message plus a
///     best-effort `source_id`. A WARN is logged for each drop.
///   - every item that parsed carries the peer it came from, in `item_peers`.
template <class T>
inline FanOutResult<T> fan_out_collection(AggregationManager * agg, const httplib::Request & req,
                                          const std::vector<PeerTarget> * entity_targets = nullptr,
                                          const std::vector<PeerMemberRoute> * member_routes = nullptr) {
  FanOutResult<T> result;
  if (agg == nullptr) {
    return result;
  }
  if (req.has_header("X-Medkit-No-Fan-Out")) {
    return result;
  }

  auto requests = plan_fan_out(req, entity_targets);
  for (auto & request : plan_member_fan_out(req, member_routes)) {
    requests.push_back(std::move(request));
  }
  if (requests.empty()) {
    return result;
  }
  auto fan_result = run_fan_out(*agg, requests, req.get_header_value("Authorization"));
  if (!member_routes || member_routes->empty()) {
    result.complete_collections = std::move(fan_result.complete_collections);
  }

  if (fan_result.merged_items.is_array()) {
    for (size_t index = 0; index < fan_result.merged_items.size(); ++index) {
      const auto & item = fan_result.merged_items[index];
      // `item_peers` is built alongside `merged_items` and is the same length;
      // the bound is checked so a shorter list degrades to an unattributed item
      // rather than reading past the end.
      const std::string peer_name = index < fan_result.item_peers.size() ? fan_result.item_peers[index] : std::string{};
      if (!item.is_object()) {
        result.complete_collections.erase(peer_name);
        continue;
      }
      auto parsed = dto::JsonReader<T>::read(item);
      if (parsed.has_value()) {
        result.items.push_back(std::move(parsed.value()));
        result.item_peers.push_back(peer_name);
        result.item_x_medkit.push_back(index < fan_result.item_x_medkit.size() ? fan_result.item_x_medkit[index]
                                                                               : nullptr);
        continue;
      }
      result.complete_collections.erase(peer_name);
      dto::DroppedItem dropped;
      // The wire key is a peer URL and what the fan-out carries is a peer name,
      // so the two are not interchangeable. Left empty rather than filled with
      // the wrong kind of identifier.
      dropped.peer = "";
      // Best-effort source_id: scan a small set of common id keys.
      static constexpr std::array<std::string_view, 5> kIdKeys = {"id", "name", "fault_id", "data_id", "operation_id"};
      for (const auto & key : kIdKeys) {
        const std::string key_str(key);
        auto it = item.find(key_str);
        if (it != item.end() && it->is_string()) {
          dropped.source_id = it->get<std::string>();
          break;
        }
      }
      std::string reason;
      for (const auto & err : parsed.error()) {
        if (!reason.empty()) {
          reason += "; ";
        }
        reason += err.field;
        reason += ": ";
        reason += err.message;
      }
      log_peer_drop_warning(std::string(dto::dto_name<T>).c_str(), reason.c_str());
      dropped.reason = std::move(reason);
      result.dropped_items.push_back(std::move(dropped));
    }
  }
  result.partial = fan_result.is_partial;
  result.failed_peers = fan_result.failed_peers;
  result.peer_failures = fan_result.peer_failures;
  return result;
}

}  // namespace ros2_medkit_gateway
