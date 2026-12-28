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

#include "ros2_medkit_gateway/http/handlers/fault_handlers.hpp"
#include "ros2_medkit_gateway/core/logging.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <ctime>
#include <map>
#include <set>
#include <sstream>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_client.hpp"
#include "ros2_medkit_gateway/core/faults/fault_scope.hpp"
#include "ros2_medkit_gateway/core/faults/freeze_frame_source.hpp"
#include "ros2_medkit_gateway/core/http/entity_path_utils.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/fan_out_helpers.hpp"
#include "ros2_medkit_gateway/core/http/http_utils.hpp"
#include "ros2_medkit_gateway/core/managers/fault_manager.hpp"
#include "ros2_medkit_gateway/core/managers/lock_manager.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/fault_provider.hpp"
#include "ros2_medkit_gateway/dto/faults.hpp"
#include "ros2_medkit_gateway/dto/json_writer.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"
#include "ros2_medkit_gateway/http/handlers/list_filter.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

using json = nlohmann::json;

// =============================================================================
// Typed-handler helpers
// =============================================================================

/// Sanitize a plugin-supplied error into the standard `x-medkit-plugin-error`
/// shape: clamp HTTP status to [400, 599] and truncate message at 512 chars.
ErrorInfo make_plugin_error(int http_status, const std::string & message, json extra_params = {}) {
  static constexpr size_t kMaxMessageLength = 512;
  int status = http_status < 400 ? 400 : (http_status > 599 ? 599 : http_status);
  std::string msg = message.size() > kMaxMessageLength ? message.substr(0, kMaxMessageLength) + "..." : message;
  return make_error(status, ERR_PLUGIN_ERROR, std::move(msg), std::move(extra_params));
}

/// Read the first positional capture group (entity_id). cpp-httplib only invokes
/// the route when the regex matches, so the `nullopt` branch is effectively
/// unreachable; we surface it as 400 invalid-request to match the legacy
/// handlers' explicit `req.matches.size() < N` guard.
tl::expected<std::string, ErrorInfo> read_entity_id(const http::TypedRequest & req) {
  auto raw = req.path_param("1");
  if (raw) {
    return *raw;
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid request"));
}

/// Read the second positional capture group (fault_code).
tl::expected<std::string, ErrorInfo> read_fault_code(const http::TypedRequest & req) {
  auto raw = req.path_param("2");
  if (raw) {
    return *raw;
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid request"));
}

/// Whether a record with the fault manager's @p status passes @p filter, with the statuses
/// `list_faults` maps each flag to. A status that is none of them passes only when
/// @p unknown_passes: the filter cannot place it.
bool status_passes(const FaultStatusFilter & filter, const std::string & status, bool unknown_passes) {
  if (status == "PREFAILED") {
    return filter.include_pending;
  }
  if (status == "CONFIRMED") {
    return filter.include_confirmed;
  }
  if (status == "CLEARED") {
    return filter.include_cleared;
  }
  if (status == "HEALED" || status == "PREPASSED") {
    return filter.include_healed;
  }
  return unknown_passes;
}

/// Build a populated FaultStatusFilter from query params, surfacing an
/// ErrorInfo when the `status` value is unknown.
tl::expected<FaultStatusFilter, ErrorInfo> read_fault_status_filter(const std::optional<std::string> & status,
                                                                    const json & extra_params = {}) {
  auto filter = parse_fault_status_param(status);
  if (filter.is_valid) {
    return filter;
  }
  json params{{"allowed_values", "pending, confirmed, cleared, healed, all"},
              {"parameter", "status"},
              {"value", status.value_or("")}};
  if (extra_params.is_object()) {
    for (auto it = extra_params.begin(); it != extra_params.end(); ++it) {
      params[it.key()] = it.value();
    }
  }
  return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid status parameter value", params));
}

// =============================================================================
// SOVD-compliant response helpers (legacy free functions kept verbatim)
// =============================================================================

/// Build SOVD status object from fault status string
/// Maps ROS 2 medkit status (PREFAILED, PREPASSED, CONFIRMED, HEALED, CLEARED)
/// to SOVD aggregated status (active, passive, cleared)
json build_status_object(const std::string & status) {
  json status_obj;

  // SOVD aggregatedStatus mapping:
  // - "active": fault is confirmed and currently active
  // - "passive": fault detected but not yet confirmed (pending)
  // - "cleared": fault resolved or manually cleared
  std::string aggregated = "cleared";
  bool test_failed = false;
  bool confirmed_dtc = false;
  bool pending_dtc = false;

  if (status == "CONFIRMED") {
    aggregated = "active";
    test_failed = true;
    confirmed_dtc = true;
  } else if (status == "PREFAILED") {
    aggregated = "passive";
    test_failed = true;
    pending_dtc = true;
  } else if (status == "PREPASSED") {
    aggregated = "passive";
    pending_dtc = true;
  } else if (status == "HEALED" || status == "CLEARED") {
    aggregated = "cleared";
  }

  status_obj["aggregatedStatus"] = aggregated;
  status_obj["testFailed"] = test_failed ? "1" : "0";
  status_obj["confirmedDTC"] = confirmed_dtc ? "1" : "0";
  status_obj["pendingDTC"] = pending_dtc ? "1" : "0";

  return status_obj;
}

/// Convert nanoseconds since epoch to ISO 8601 string with milliseconds
/// Delegates to shared utility in http_utils.hpp
std::string to_iso8601_ns(int64_t ns) {
  return ros2_medkit_gateway::format_timestamp_ns(ns);
}

/// Map fault severity level to human-readable label.
/// Values mirror ros2_medkit_msgs/msg/Fault.msg SEVERITY_* constants:
///   SEVERITY_INFO = 0
///   SEVERITY_WARN = 1
///   SEVERITY_ERROR = 2
///   SEVERITY_CRITICAL = 3
std::string severity_to_label(uint8_t severity) {
  switch (severity) {
    case 0:
      return "INFO";
    case 1:
      return "WARN";
    case 2:
      return "ERROR";
    case 3:
      return "CRITICAL";
    default:
      return "UNKNOWN";
  }
}

/// Extract primary value from JSON data based on message type
/// For common ROS message types, extracts the main value field
json extract_primary_value(const std::string & message_type, const json & full_data) {
  // Map of message type to primary field
  static const std::unordered_map<std::string, std::string> primary_fields = {
      {"std_msgs/msg/Float64", "data"},
      {"std_msgs/msg/Float32", "data"},
      {"std_msgs/msg/Int32", "data"},
      {"std_msgs/msg/Int64", "data"},
      {"std_msgs/msg/Bool", "data"},
      {"std_msgs/msg/String", "data"},
      {"sensor_msgs/msg/Temperature", "temperature"},
      {"sensor_msgs/msg/BatteryState", "percentage"},
      {"sensor_msgs/msg/FluidPressure", "fluid_pressure"},
      {"sensor_msgs/msg/Range", "range"},
      {"geometry_msgs/msg/Twist", "linear"},  // Returns nested object
      {"nav_msgs/msg/Odometry", "pose"},      // Returns nested object
  };

  auto it = primary_fields.find(message_type);
  if (it != primary_fields.end() && full_data.contains(it->second)) {
    return full_data[it->second];
  }

  // Fallback: return full data
  return full_data;
}

/// Cuts a scoped fault list down to the faults the caller may `GET` and brings the member
/// fields of its `x-medkit` along: only reporting sources that own a shown fault stay named.
/// False when a fault has no code and the caller does not hold the whole collection.
bool filter_scoped_faults(const ListFilter & filter, json & response, json & xm_json) {
  if (!filter.active()) {
    return true;
  }
  if (!filter.keep_in_json(response["items"], "fault_code")) {
    return false;
  }
  std::set<std::string> shown;
  const auto collect = [&shown](const json & sources) {
    if (sources.is_array()) {
      for (const auto & source : sources) {
        if (source.is_string()) {
          shown.insert(source.get<std::string>());
        }
      }
    }
  };
  for (const auto & fault : response["items"]) {
    if (fault.contains("reporting_sources")) {
      collect(fault["reporting_sources"]);
    }
    if (fault.contains("x-medkit") && fault["x-medkit"].is_object() &&
        fault["x-medkit"].contains("reporting_sources")) {
      collect(fault["x-medkit"]["reporting_sources"]);
    }
  }
  if (xm_json.contains("aggregation_sources") && xm_json["aggregation_sources"].is_array()) {
    json kept = json::array();
    for (const auto & source : xm_json["aggregation_sources"]) {
      if (source.is_string() && shown.count(source.get<std::string>()) != 0) {
        kept.push_back(source);
      }
    }
    for (const char * key : {"app_count", "host_count"}) {
      if (xm_json.contains(key)) {
        xm_json[key] = static_cast<int64_t>(kept.size());
      }
    }
    if (kept.empty()) {
      xm_json.erase("aggregation_sources");
    } else {
      xm_json["aggregation_sources"] = std::move(kept);
    }
  }
  if (xm_json.contains("peer_dropped_items") && xm_json["peer_dropped_items"].is_array()) {
    json kept = json::array();
    for (const auto & dropped : xm_json["peer_dropped_items"]) {
      const std::string source = dropped.value("source_id", std::string());
      if (source.empty() || filter.keeps(source)) {
        kept.push_back(dropped);
      }
    }
    xm_json["peer_dropped_items"] = std::move(kept);
  }
  return true;
}

/// Wrap a built JSON list payload in a typed FaultListResult envelope.
dto::FaultListResult wrap_list_result(json payload) {
  dto::FaultListResult out;
  out.content = std::move(payload);
  return out;
}

/// One item per fault code of `faults`, the records already scoped to the entity.
json entity_entries(const json & faults, const faults::AppOfSource & app_of) {
  json items = json::array();
  for (const auto & records : faults::group_by_code(faults)) {
    items.push_back(faults::entry_item(records, app_of));
  }
  return items;
}

/// The 404 of a per-code route when no record of the code is in the entity's scope.
ErrorInfo fault_not_in_scope(const std::string & id_field, const std::string & entity_id,
                             const std::string & fault_code) {
  return make_error(404, ERR_RESOURCE_NOT_FOUND, "Fault not found",
                    json{{"details",
                          "Fault is not in scope for this entity: none of its reporting sources is one of the "
                          "entity's owned sources"},
                         {id_field, entity_id},
                         {"fault_code", fault_code}});
}

/// Wrap a built JSON detail payload in a typed FaultDetailResult envelope.
dto::FaultDetailResult wrap_detail_result(json payload) {
  dto::FaultDetailResult out;
  out.content = std::move(payload);
  return out;
}

}  // namespace

// Rationale and parameter contract are documented on the declaration in
// fault_handlers.hpp. In short: 503 is reserved for a call that never got an
// answer; anything the fault manager answered is a client error.
ErrorInfo FaultHandlers::classify_fault_failure(FaultFailure failure, const std::string & error_message,
                                                const std::string & unavailable_summary, const std::string & id_field,
                                                const std::string & entity_id, const std::string & fault_code) {
  const json params{{"details", error_message}, {id_field, entity_id}, {"fault_code", fault_code}};
  switch (failure) {
    case FaultFailure::Declined:
      return make_error(404, ERR_RESOURCE_NOT_FOUND, "Fault not found", params);
    case FaultFailure::Unavailable:
    case FaultFailure::TimedOut:
      break;
  }
  return make_error(503, ERR_SERVICE_UNAVAILABLE, unavailable_summary, params);
}

std::unordered_map<std::string, std::set<std::string>>
FaultHandlers::build_source_entity_map(const ThreadSafeEntityCache & cache) {
  std::unordered_map<std::string, std::set<std::string>> source_to_entities;
  for (const auto & app : cache.get_apps()) {
    // The same resolution the fault scope uses: an external app's bare id, any
    // other app's effective FQN, and nothing for an unbound non-external app.
    auto source = faults::resolve_app_source_fqn(cache, app.id);
    if (!source.empty()) {
      source_to_entities[source].insert(app.id);
    }
  }
  for (const auto & component : cache.get_components()) {
    // Only an external component claims its bare id as a reporting source.
    if (component.external.value_or(false) && !component.id.empty()) {
      source_to_entities[component.id].insert(component.id);
    }
  }
  return source_to_entities;
}

std::optional<ErrorInfo>
FaultHandlers::record_lock_refusal(const http::TypedRequest & req, const json & fault,
                                   const std::unordered_map<std::string, std::set<std::string>> & source_to_entities) {
  const auto sources = fault.value("reporting_sources", json::array());
  if (!sources.is_array()) {
    return std::nullopt;
  }
  std::set<std::string> holders;
  for (const auto & source : sources) {
    if (!source.is_string()) {
      continue;
    }
    for (const auto & [owned, entities] : source_to_entities) {
      if (faults::source_in_scope(source.get<std::string>(), owned)) {
        holders.insert(entities.begin(), entities.end());
      }
    }
  }
  for (const auto & entity_id : holders) {
    if (auto access = ctx_.validate_lock_access(req, entity_id, "faults"); !access) {
      auto view = ctx_.view(req);
      if (!view) {
        return view.error();
      }
      const auto types = ctx_.services().entity_cache().entity_types_of(entity_id);
      const bool named = !view->filtering() || std::any_of(types.begin(), types.end(), [&](SovdEntityType type) {
        return (type == SovdEntityType::APP && view->sees_entity("apps", entity_id)) ||
               (type == SovdEntityType::COMPONENT && view->sees_entity("components", entity_id));
      });
      if (named) {
        return access.error();
      }
      // The refusal must not name an entity the role does not see, nor its lock.
      return make_error(access.error().http_status, access.error().code,
                        "A record of this fault is protected by a lock on another entity",
                        json{{"collection", "faults"}});
    }
  }
  return std::nullopt;
}

tl::expected<json, ErrorInfo> FaultHandlers::held_records_for_plugin_clear(const EntityInfo & entity_info) {
  auto * fault_mgr = ctx_.services().fault_manager();
  if (fault_mgr == nullptr) {
    return tl::expected<json, ErrorInfo>{tl::in_place, json::array()};
  }
  auto held = fault_mgr->list_faults("", /*include_prefailed=*/true, /*include_confirmed=*/true,
                                     /*include_cleared=*/true, /*include_healed=*/true,
                                     /*include_muted=*/true, /*include_clusters=*/false);
  if (!held.success && held.failure == FaultFailure::TimedOut) {
    // The fault manager runs but did not answer: it may hold the code, with records locked through
    // another entity, so the clear cannot go ahead as the plugin's own.
    return tl::make_unexpected(
        make_error(503, ERR_SERVICE_UNAVAILABLE, "Fault manager did not answer in time",
                   json{{"details", held.error_message}, {entity_info.id_field, entity_info.id}}));
  }
  if (!held.success) {
    // No fault manager on the graph: there is no store the route can read, so the code is the
    // plugin's own, as on the base of this route.
    MEDKIT_LOG_WARN(HandlerContext::logger(), "Plugin fault clear: no fault manager (%s); clearing as the plugin's own",
                    held.error_message.c_str());
    return tl::expected<json, ErrorInfo>{tl::in_place, json::array()};
  }
  return tl::expected<json, ErrorInfo>{tl::in_place, held.data.value("faults", json::array())};
}

tl::expected<std::vector<std::string>, ErrorInfo>
FaultHandlers::plugin_clear_owners(const http::TypedRequest & req, const EntityInfo & entity_info,
                                   const std::string & fault_code, const json & held_faults, bool skip_locked,
                                   const FaultStatusFilter * status_filter) {
  std::vector<std::string> owners;
  const bool store_holds_code = std::any_of(held_faults.begin(), held_faults.end(), [&](const json & fault) {
    return fault.is_object() && fault.value("fault_code", std::string{}) == fault_code;
  });
  if (!store_holds_code) {
    owners.emplace_back();
    return owners;
  }
  const auto & cache = ctx_.services().entity_cache();
  const auto source_fqns = HandlerContext::resolve_entity_source_fqns(cache, entity_info);
  const auto source_to_entities = ctx_.services().lock_manager() != nullptr
                                      ? build_source_entity_map(cache)
                                      : std::unordered_map<std::string, std::set<std::string>>{};
  for (const auto & fault : held_faults) {
    if (!fault.is_object() || fault.value("fault_code", std::string{}) != fault_code ||
        !faults::fault_in_source_scope(fault, source_fqns)) {
      continue;
    }
    if (status_filter != nullptr &&
        !status_passes(*status_filter, fault.value("status", std::string{}), /*unknown_passes=*/false)) {
      continue;
    }
    if (auto refusal = record_lock_refusal(req, fault, source_to_entities)) {
      if (skip_locked) {
        continue;
      }
      return tl::make_unexpected(std::move(*refusal));
    }
    owners.push_back(faults::stored_owner(fault));
  }
  std::sort(owners.begin(), owners.end());
  return owners;
}

tl::expected<std::vector<json>, ErrorInfo> FaultHandlers::records_of_code(const EntityInfo & entity_info,
                                                                          const std::string & fault_code,
                                                                          const std::string & failure_summary) {
  auto * fault_mgr = ctx_.services().fault_manager();
  if (fault_mgr == nullptr) {
    return tl::make_unexpected(make_error(503, ERR_SERVICE_UNAVAILABLE, failure_summary,
                                          json{{entity_info.id_field, entity_info.id}, {"fault_code", fault_code}}));
  }
  auto result = fault_mgr->list_faults("", /*include_prefailed=*/true, /*include_confirmed=*/true,
                                       /*include_cleared=*/true, /*include_healed=*/true, /*include_muted=*/true,
                                       /*include_clusters=*/false);
  if (!result.success) {
    return tl::make_unexpected(classify_fault_failure(result.failure, result.error_message, failure_summary,
                                                      entity_info.id_field, entity_info.id, fault_code));
  }
  const auto & cache = ctx_.services().entity_cache();
  const auto source_fqns = HandlerContext::resolve_entity_source_fqns(cache, entity_info);
  std::vector<json> records;
  for (const auto & fault : result.data.value("faults", json::array())) {
    if (fault.is_object() && fault.value("fault_code", std::string{}) == fault_code &&
        faults::fault_in_source_scope(fault, source_fqns)) {
      records.push_back(fault);
    }
  }
  std::stable_sort(records.begin(), records.end(), [](const json & a, const json & b) {
    return faults::stored_owner(a) < faults::stored_owner(b);
  });
  return records;
}

faults::AppOfSource FaultHandlers::app_of_source() {
  return [this](const std::string & source) {
    return app_index_.find_owner(ctx_.services().entity_cache(), source);
  };
}

tl::expected<dto::FaultDetailResult, FaultResult> FaultHandlers::fault_detail(const std::vector<json> & records,
                                                                              const std::string & fault_code,
                                                                              const std::string & entity_path) {
  auto * fault_mgr = ctx_.services().fault_manager();
  if (fault_mgr == nullptr) {
    return tl::make_unexpected(FaultResult{false, json{}, "Fault manager unavailable", FaultFailure::Unavailable});
  }
  const auto & representative = records.size() == 1 ? records.front() : faults::representative_record(records);
  const auto owner = faults::stored_owner(representative);
  auto result = fault_mgr->get_fault_with_env(fault_code, owner);
  if (!result.success) {
    return tl::make_unexpected(FaultResult{false, json{}, result.error_message, result.failure});
  }
  const auto app_of = app_of_source();
  // One record is served as the fault manager reads it now, several as their merge.
  const json item = records.size() == 1 ? faults::record_item(result.data.value("fault", json::object()), app_of)
                                        : faults::entry_item(records, app_of);
  json env_data_json = result.data.value("environment_data", json::object());
  if (auto * capture = ctx_.services().freeze_frames()) {
    // The frames of the record this detail presents, named by its owner.
    env_data_json = merge_entity_freeze_frames(std::move(env_data_json), capture->frames_for(fault_code, owner));
  }
  return wrap_detail_result(dto::JsonWriter<dto::FaultDetail>::write(
      build_sovd_fault_response(item, env_data_json, entity_path, ctx_.resource_switches().on("bulk-data"))));
}

bool FaultHandlers::fault_in_source_scope(const json & fault, const std::set<std::string> & source_fqns) {
  // Thin wrapper preserving the public static API; the scope logic now lives in
  // the neutral core helper shared with the ROS 2 plugin-context fault path.
  return faults::fault_in_source_scope(fault, source_fqns);
}

// Static method: merge zero-config entity freeze-frames into the intermediate
// environment-data JSON (transport shape), before build_sovd_fault_response.
json FaultHandlers::merge_entity_freeze_frames(json env_data, const std::vector<FreezeFrameSource::Frame> & frames) {
  if (frames.empty()) {
    return env_data;
  }
  if (!env_data.contains("snapshots") || !env_data["snapshots"].is_array()) {
    env_data["snapshots"] = json::array();
  }
  // Explicit snapshot config wins: if the fault_manager captured any
  // freeze-frame for this fault, the zero-config entity frames stay out.
  for (const auto & s : env_data["snapshots"]) {
    if (s.value("snapshot_type", s.value("type", "")) == "freeze_frame") {
      return env_data;
    }
  }
  for (const auto & frame : frames) {
    // Intermediate transport shape (fault_msg_conversions): the freeze_frame
    // branch of build_sovd_fault_response turns this into the standard wire
    // entry (type/name/data + x-medkit.full_data/captured_at).
    json snap;
    snap["type"] = "freeze_frame";
    snap["snapshot_type"] = "freeze_frame";
    snap["name"] = frame.entity_id;
    snap["data"] = frame.values.dump();
    snap["topic"] = "";  // entity data values, not a ROS topic
    snap["message_type"] = "";
    snap["captured_at_ns"] = frame.captured_at_ns;
    // Capture provenance. topic/message_type stay empty because these values
    // are not a ROS message, which leaves "source" as the only field naming
    // where the numbers came from - so carry it whenever the capture named a
    // path.
    if (!frame.source.empty()) {
      snap["source"] = frame.source;
    }
    if (frame.startup_catchup) {
      // Values were read at gateway start, not when the fault confirmed;
      // absent marker = captured on the confirm edge.
      snap["capture_origin"] = "startup";
    }
    // Value provenance, only when the plugin's payload reported it: a
    // disconnected entity serves last-known values whose age captured_at_ns
    // cannot convey.
    if (frame.connected.has_value()) {
      snap["connected"] = *frame.connected;
    }
    if (!frame.source_timestamp.is_null()) {
      snap["source_timestamp"] = frame.source_timestamp;
    }
    env_data["snapshots"].push_back(std::move(snap));
  }
  return env_data;
}

// Static method: Build SOVD-compliant fault response from transport-supplied JSON.
//
// The transport adapter performs ros2_medkit_msgs -> JSON translation; the
// handler post-processes the intermediate snapshot shape (freeze_frame parse,
// rosbag bulk_data_uri) using the entity_path it has at request time.
dto::FaultDetail FaultHandlers::build_sovd_fault_response(const json & fault_json, const json & env_data_json,
                                                          const std::string & entity_path, bool rosbag_links) {
  const std::string fault_code = fault_json.value("fault_code", "");
  const std::string status = fault_json.value("status", "");
  const uint8_t severity = fault_json.value("severity", static_cast<uint8_t>(0));

  // === Build dto::FaultItem ===
  dto::FaultDetail detail;

  detail.item.code = fault_code;
  const std::string description = fault_json.value("description", "");
  if (!description.empty()) {
    detail.item.fault_name = description;
  }
  detail.item.severity = static_cast<int64_t>(severity);

  // Build FaultStatus from raw status string
  auto status_obj = build_status_object(status);
  detail.item.status.aggregated_status = status_obj.value("aggregatedStatus", "cleared");
  detail.item.status.test_failed = status_obj.value("testFailed", std::string{});
  detail.item.status.confirmed_dtc = status_obj.value("confirmedDTC", std::string{});
  detail.item.status.pending_dtc = status_obj.value("pendingDTC", std::string{});

  // === SOVD "environment_data" ===
  json snapshots = json::array();
  if (env_data_json.contains("snapshots") && env_data_json["snapshots"].is_array()) {
    for (const auto & s : env_data_json["snapshots"]) {
      json snap;
      const std::string type = s.value("type", "");
      // Prefer the explicit "snapshot_type" discriminator emitted by the
      // conversion layer; fall back to "type" for backward compatibility with
      // older transports that did not yet emit it.
      const std::string snapshot_type = s.value("snapshot_type", type);
      snap["type"] = type;
      snap["name"] = s.value("name", "");

      if (snapshot_type == "freeze_frame") {
        // Parse JSON data string and extract primary value.
        const std::string raw_data = s.value("data", "");
        const std::string topic = s.value("topic", "");
        const std::string message_type = s.value("message_type", "");
        const int64_t captured_at_ns = s.value("captured_at_ns", static_cast<int64_t>(0));
        try {
          json full_data = json::parse(raw_data);
          snap["data"] = extract_primary_value(message_type, full_data);
          snap["x-medkit"] = {{"topic", topic},
                              {"message_type", message_type},
                              {"full_data", full_data},
                              {"captured_at", to_iso8601_ns(captured_at_ns)}};
        } catch (const json::exception & e) {
          snap["data"] = raw_data;
          snap["x-medkit"] = {{"topic", topic}, {"message_type", message_type}, {"parse_error", e.what()}};
        }
        if (s.contains("capture_origin") && s["capture_origin"].is_string()) {
          snap["x-medkit"]["capture_origin"] = s["capture_origin"];
        }
        // Entity-frame provenance (merge_entity_freeze_frames), only when known.
        // "source" names the capture path (a plugin DataProvider or the
        // plugin's x-plc-data route). It is where a consumer reads the
        // provenance from: an entity frame necessarily carries an empty
        // topic/message_type.
        if (s.contains("source") && s["source"].is_string()) {
          snap["x-medkit"]["source"] = s["source"];
        }
        if (s.contains("connected") && s["connected"].is_boolean()) {
          snap["x-medkit"]["connected"] = s["connected"];
        }
        if (s.contains("source_timestamp")) {
          snap["x-medkit"]["source_timestamp"] = s["source_timestamp"];
        }
      } else if (snapshot_type == "rosbag") {
        // The recording is reached only through bulk-data. When this gateway
        // does not serve it, the link would answer 404, and the same rule as
        // below applies: a pointer that points nowhere is dropped.
        if (!rosbag_links) {
          continue;
        }
        // Build the absolute URI from the RECORDING id the transport supplied. It
        // must match list_descriptors, which uses the same value as the descriptor
        // id, and the download handler, which resolves it back to a recording.
        //
        // No fallback to the parent fault code any more. A fault can hold several
        // recordings, so substituting its code would advertise one URL for all of
        // them and serve whichever the compatibility path happened to pick.
        //
        // With no addressable id there is no snapshot to report: a rosbag entry
        // is a pointer to bytes, and one that points nowhere is not degraded
        // information, it is a download button that cannot work. Every rosbag
        // snapshot this endpoint has ever emitted carried a bulk_data_uri, and
        // consumers dereference it unguarded; dropping the entry keeps that
        // invariant rather than inventing a new shape for them to crash on.
        // Same rule as the bulk-data listing, which also drops an unaddressable
        // row instead of advertising it.
        if (!s.contains("bulk_data_id") || !s["bulk_data_id"].is_string() ||
            s["bulk_data_id"].get<std::string>().empty()) {
          MEDKIT_LOG_WARN(HandlerContext::logger(),
                          "Rosbag snapshot for fault '%s' on entity '%s' carries no 'bulk_data_id'; omitting it, as "
                          "nothing could address the recording. This is a transport-side bug.",
                          fault_code.c_str(), entity_path.c_str());
          continue;
        }
        std::string bulk_data_uri = entity_path;
        bulk_data_uri += "/bulk-data/rosbags/";
        bulk_data_uri += s["bulk_data_id"].get<std::string>();
        snap["bulk_data_uri"] = std::move(bulk_data_uri);
        if (s.contains("size_bytes")) {
          snap["size_bytes"] = s["size_bytes"];
        }
        if (s.contains("duration_sec")) {
          snap["duration_sec"] = s["duration_sec"];
        }
        if (s.contains("format")) {
          snap["format"] = s["format"];
        }
        // Same x-medkit.captured_at shape the freeze frame emits, because that
        // is the field the UIs already render. Zero means the recording predates
        // the timestamp being carried, and an epoch date on screen would be a
        // worse answer than none, so the key is left out.
        const int64_t captured_at_ns = s.value("captured_at_ns", static_cast<int64_t>(0));
        if (captured_at_ns > 0) {
          snap["x-medkit"] = {{"captured_at", to_iso8601_ns(captured_at_ns)}};
        }
      }

      snapshots.push_back(snap);
    }
  }

  if (env_data_json.contains("extended_data_records")) {
    detail.environment_data.extended_data_records = env_data_json["extended_data_records"];
  } else {
    detail.environment_data.extended_data_records = json{{"first_occurrence", ""}, {"last_occurrence", ""}};
  }
  detail.environment_data.snapshots = snapshots;

  // === x-medkit extensions ===
  std::vector<std::string> reporting_sources;
  if (fault_json.contains("reporting_sources") && fault_json["reporting_sources"].is_array()) {
    for (const auto & src : fault_json["reporting_sources"]) {
      reporting_sources.push_back(src.get<std::string>());
    }
  }

  dto::FaultXMedkit xm;
  xm.occurrence_count = static_cast<int64_t>(fault_json.value("occurrence_count", static_cast<uint64_t>(0)));
  if (!reporting_sources.empty()) {
    xm.reporting_sources = std::move(reporting_sources);
  }
  if (const auto it = fault_json.find("x-medkit"); it != fault_json.end() && it->is_object()) {
    std::vector<dto::FaultRecordRef> records;
    for (const auto & ref : it->value("records", json::array())) {
      if (auto parsed = dto::JsonReader<dto::FaultRecordRef>::read(ref)) {
        records.push_back(std::move(*parsed));
      }
    }
    // A detail of one per_source record names its owner. Named `owner`, not
    // `source_id`: a fault LIST's x-medkit uses `source_id` for the entity's namespace.
    if (records.size() == 1 && records.front().source_id) {
      xm.owner = records.front().source_id;
    }
    if (!records.empty()) {
      xm.records = std::move(records);
    }
  }
  xm.severity_label = severity_to_label(severity);
  xm.status_raw = status;
  detail.x_medkit = std::move(xm);

  return detail;
}

// =============================================================================
// GET /faults - list all faults globally
// =============================================================================

http::Result<dto::FaultListResult> FaultHandlers::list_all_faults(const http::TypedRequest & req) {
  try {
    const auto q = req.query<dto::FaultListQuery>();
    auto filter_result = read_fault_status_filter(q.status);
    if (!filter_result) {
      return tl::make_unexpected(filter_result.error());
    }
    const auto filter = *filter_result;

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
    auto * agg = ctx_.aggregation_manager();
    const auto fan_out = plan_global_fault_fan_out(raw_req, agg ? agg->instance_id() : std::string{});
    if (fan_out.mode == GlobalFaultFanOut::Mode::kAlreadyCounted) {
      // The request came back round a loop of peers. The first time it passed
      // here this gateway's faults went into the answer being built.
      json response = {{"items", json::array()}};
      response["x-medkit"] = dto::JsonWriter<dto::FaultListXMedkit>::write(dto::FaultListXMedkit{});
      return wrap_list_result(std::move(response));
    }

    auto fault_mgr = ctx_.services().fault_manager();
    // Empty source_id = no filtering, return all faults
    auto result = fault_mgr->list_faults("", filter.include_pending, filter.include_confirmed, filter.include_cleared,
                                         filter.include_healed, q.include_muted, q.include_clusters);
    if (!result.success) {
      return tl::make_unexpected(
          make_error(503, ERR_SERVICE_UNAVAILABLE, "Failed to get faults", json{{"details", result.error_message}}));
    }

    // One item per record, each in the view the per-entity routes give a record.
    json response = {{"items", json::array()}};
    const auto app_of = app_of_source();
    for (const auto & record : result.data.value("faults", json::array())) {
      response["items"].push_back(faults::record_item(record, app_of));
    }

    // x-medkit extension for ros2_medkit-specific fields (typed DTO)
    dto::FaultListXMedkit xm;
    xm.muted_count = result.data.value("muted_count", static_cast<int64_t>(0));
    xm.cluster_count = result.data.value("cluster_count", static_cast<int64_t>(0));

    // Include detailed correlation data if requested and present
    if (result.data.contains("muted_faults")) {
      xm.muted_faults = result.data["muted_faults"];
    }
    if (result.data.contains("clusters")) {
      xm.clusters = result.data["clusters"];
    }

    // Fan-out to peers: faults are managed by FaultManager, not cached, so we
    // need to query each peer's /faults endpoint and merge results. The legacy
    // path used the raw `fan_out_get` here (not the typed `fan_out_collection`)
    // because the per-item shape on the global list includes vendor extensions
    // that JsonReader<FaultListItem> would drop; preserve that behaviour.
    if (agg && fan_out.mode == GlobalFaultFanOut::Mode::kFanOut) {
      auto fan_result = agg->fan_out_get(build_fan_out_path(raw_req), raw_req.get_header_value("Authorization"),
                                         nullptr, {{kFanOutVisitedHeader, fan_out.visited}});
      if (fan_result.merged_items.is_array()) {
        for (const auto & item : fan_result.merged_items) {
          response["items"].push_back(item);
        }
      }
      if (fan_result.is_partial) {
        xm.partial = true;
        xm.failed_peers = fan_result.failed_peers;
        xm.peer_failures = fan_result.peer_failures;
      }
    }
    if (agg && fan_out.mode == GlobalFaultFanOut::Mode::kTooDeep) {
      // The path is at its limit, so the peers behind this gateway were not
      // asked. Saying nothing would report a truncated list as complete. A peer
      // marked unhealthy is unreachable, as on every fan-out.
      for (const auto & peer : agg->get_peer_status()) {
        const auto name = peer.value("name", std::string{});
        const bool online = peer.value("status", std::string{}) == "online";
        xm.partial = true;
        if (!xm.failed_peers) {
          xm.failed_peers.emplace();
          xm.peer_failures.emplace();
        }
        xm.failed_peers->push_back(name);
        xm.peer_failures->push_back(
            dto::PeerFailure{name, online ? "too-deep" : peer_failure_reason(PeerFailureKind::kUnreachable)});
      }
    }
    xm.count = static_cast<int64_t>(response["items"].size());

    response["x-medkit"] = dto::JsonWriter<dto::FaultListXMedkit>::write(xm);
    return wrap_list_result(std::move(response));
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in list_all_faults: %s", e.what());
    return tl::make_unexpected(
        make_error(500, ERR_INTERNAL_ERROR, "Failed to list faults", json{{"details", e.what()}}));
  }
}

// =============================================================================
// GET /{entity-path}/faults - list faults for entity
// =============================================================================

http::Result<dto::FaultListResult> FaultHandlers::list_faults(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  try {
    auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
    if (!entity_result) {
      return tl::make_unexpected(flatten_validator_error(entity_result.error()));
    }
    const auto entity_info = *entity_result;

    auto view = ctx_.view(req);
    if (!view) {
      return tl::make_unexpected(view.error());
    }
    const ListFilter role_filter(*view, entity_info.type, entity_id, "faults");
    const auto unfilterable = []() {
      return tl::make_unexpected(HandlerContext::rbac_refusal(403, "The list of this collection cannot be filtered"));
    };

    // Delegate to plugin FaultProvider if entity is plugin-owned. Plugins
    // without a FaultProvider report via ReportFault only (the native path):
    // their faults live in the fault_manager, so fall through to the shared
    // scoped listing below like any other entity.
    if (entity_info.is_plugin) {
      auto * pmgr = ctx_.services().plugin_manager();
      auto * fault_prov = pmgr ? pmgr->get_fault_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
      if (fault_prov != nullptr) {
        try {
          auto result = fault_prov->list_faults(entity_id);
          if (!result) {
            return tl::make_unexpected(scrubbed(
                make_plugin_error(result.error().http_status, result.error().message, json{{"entity_id", entity_id}}),
                role_filter));
          }
          if (!filter_list_body(role_filter, result->content, "fault_code")) {
            return unfilterable();
          }
          return std::move(*result);
        } catch (const std::exception & e) {
          MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw for entity '%s': %s",
                           entity_id.c_str(), e.what());
          return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
        } catch (...) {
          MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw unknown exception for entity '%s'",
                           entity_id.c_str());
          return tl::make_unexpected(
              make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
        }
      }
    }

    // Validate entity type supports faults collection (SOVD Table 8)
    if (auto access = HandlerContext::validate_collection_access_typed(entity_info, ResourceCollection::FAULTS);
        !access) {
      ErrorInfo err = access.error();
      err.code = ERR_COLLECTION_NOT_SUPPORTED;
      return tl::make_unexpected(err);
    }

    const auto q = req.query<dto::FaultEntityListQuery>();
    auto filter_result = read_fault_status_filter(q.status, json{{entity_info.id_field, entity_id}});
    if (!filter_result) {
      return tl::make_unexpected(filter_result.error());
    }
    const auto filter = *filter_result;

    // Note: the per-entity query DTO (FaultEntityListQuery) deliberately omits
    // include_muted / include_clusters - the underlying service returns
    // correlation metadata computed across the entire fault manager, so emitting
    // it on a scoped response would leak cross-entity data. The global
    // `GET /faults` route is the only place these flags are declared and honored.

    auto fault_mgr = ctx_.services().fault_manager();

    // For Functions, aggregate faults from all host apps.
    // Functions don't have a single namespace_path (it is always empty in EntityInfo)
    // because they host apps from potentially different namespaces.
    // Instead, we collect the FQNs of all host apps and filter by reporting_source.
    if (entity_info.type == EntityType::FUNCTION || entity_info.type == EntityType::COMPONENT) {
      // Get all faults (no namespace filter)
      auto result = fault_mgr->list_faults("", filter.include_pending, filter.include_confirmed, filter.include_cleared,
                                           filter.include_healed, /*include_muted=*/false, /*include_clusters=*/false);

      if (!result.success) {
        return tl::make_unexpected(
            make_error(503, ERR_SERVICE_UNAVAILABLE, "Failed to get faults",
                       json{{"details", result.error_message}, {entity_info.id_field, entity_id}}));
      }

      // Resolve FQN set via the shared helper so subareas (Areas) and
      // component-hosted Functions are handled the same way as the per-fault
      // routes.
      const auto & cache = ctx_.services().entity_cache();
      auto source_fqns = HandlerContext::resolve_entity_source_fqns(cache, entity_info);

      json response = {{"items", entity_entries(faults::filter_faults_by_sources(result.data["faults"], source_fqns),
                                                app_of_source())}};

      // x-medkit extension (typed DTO)
      dto::FaultListAggXMedkit xm;
      xm.entity_id = entity_id;
      const bool is_function = entity_info.type == EntityType::FUNCTION;
      xm.aggregation_level = is_function ? "function" : "component";
      xm.aggregated = true;
      if (is_function) {
        xm.host_count = static_cast<int64_t>(source_fqns.size());
      } else {
        xm.app_count = static_cast<int64_t>(source_fqns.size());
      }
      {
        std::vector<std::string> sources(source_fqns.begin(), source_fqns.end());
        if (!sources.empty()) {
          xm.aggregation_sources = std::move(sources);
        }
      }

      auto xm_json = dto::JsonWriter<dto::FaultListAggXMedkit>::write(xm);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
      merge_peer_items(ctx_.aggregation_manager(), raw_req, response, xm_json, &entity_info.peer_targets,
                       &entity_info.member_routes);
      if (!filter_scoped_faults(role_filter, response, xm_json)) {
        return unfilterable();
      }
      xm_json["count"] = static_cast<int64_t>(response["items"].size());
      response["x-medkit"] = std::move(xm_json);
      return wrap_list_result(std::move(response));
    }

    // For Areas, aggregate faults from all apps in all components within the area
    // This is an x-medkit extension - SOVD spec does not define fault collections for Areas
    if (entity_info.type == EntityType::AREA) {
      auto result = fault_mgr->list_faults("", filter.include_pending, filter.include_confirmed, filter.include_cleared,
                                           filter.include_healed, /*include_muted=*/false, /*include_clusters=*/false);

      if (!result.success) {
        return tl::make_unexpected(
            make_error(503, ERR_SERVICE_UNAVAILABLE, "Failed to get faults",
                       json{{"details", result.error_message}, {entity_info.id_field, entity_id}}));
      }

      const auto & cache = ctx_.services().entity_cache();
      auto app_fqns = HandlerContext::resolve_entity_source_fqns(cache, entity_info);

      json response = {{"items", entity_entries(faults::filter_faults_by_sources(result.data["faults"], app_fqns),
                                                app_of_source())}};

      dto::FaultListAggXMedkit xm;
      xm.entity_id = entity_id;
      xm.aggregation_level = "area";
      xm.aggregated = true;
      xm.component_count = static_cast<int64_t>(cache.get_components_for_area(entity_id).size());
      xm.app_count = static_cast<int64_t>(app_fqns.size());
      {
        std::vector<std::string> sources(app_fqns.begin(), app_fqns.end());
        if (!sources.empty()) {
          xm.aggregation_sources = std::move(sources);
        }
      }

      auto xm_json = dto::JsonWriter<dto::FaultListAggXMedkit>::write(xm);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
      const size_t local_items = response["items"].size();
      merge_peer_items(ctx_.aggregation_manager(), raw_req, response, xm_json, &entity_info.peer_targets,
                       &entity_info.member_routes);
      // Faults a peer sent: its sources are peer nodes, whatever local app shares their name.
      static const char * const kFromPeer = "x-from-peer";
      for (size_t i = local_items; i < response["items"].size(); ++i) {
        response["items"][i][kFromPeer] = true;
      }
      if (!filter_scoped_faults(role_filter, response, xm_json)) {
        return unfilterable();
      }
      bool peer_sourced = false;
      for (auto & fault : response["items"]) {
        peer_sourced = peer_sourced || fault.contains(kFromPeer);
        fault.erase(kFromPeer);
      }
      if (view->filtering() && xm_json.contains("component_count") && peer_sourced) {
        // The component of a peer fault is not known here; a smaller number would be wrong.
        xm_json.erase("component_count");
      }
      if (view->filtering() && xm_json.contains("component_count")) {
        // Components that own a fault the caller is shown, whether or not it may see the component.
        std::set<std::string> shown;
        for (const auto & fault : response["items"]) {
          if (fault.contains("reporting_sources") && fault["reporting_sources"].is_array()) {
            for (const auto & source : fault["reporting_sources"]) {
              if (source.is_string()) {
                shown.insert(source.get<std::string>());
              }
            }
          }
        }
        std::set<std::string> owners;
        std::set<std::string> mapped;
        for (const auto & app : cache.get_apps()) {
          const std::string fqn = app.external.value_or(false) ? app.id : app.effective_fqn();
          if (shown.count(fqn) != 0 && !app.component_id.empty()) {
            owners.insert(app.component_id);
            mapped.insert(fqn);
          }
        }
        for (const auto & source : shown) {
          const auto component = cache.get_component(source);
          if (component && component->external.value_or(false)) {
            owners.insert(source);
            mapped.insert(source);
          }
        }
        // A shown source that belongs to no known component cannot be counted: say nothing.
        if (mapped.size() != shown.size()) {
          xm_json.erase("component_count");
        } else {
          xm_json["component_count"] = static_cast<int64_t>(owners.size());
        }
      }
      xm_json["count"] = static_cast<int64_t>(response["items"].size());
      response["x-medkit"] = std::move(xm_json);
      return wrap_list_result(std::move(response));
    }

    // For Apps, scope by the app's effective FQN set.
    const auto & cache = ctx_.services().entity_cache();
    auto app_fqns = HandlerContext::resolve_entity_source_fqns(cache, entity_info);
    auto result = fault_mgr->list_faults("", filter.include_pending, filter.include_confirmed, filter.include_cleared,
                                         filter.include_healed,
                                         /*include_muted=*/false, /*include_clusters=*/false);
    if (!result.success) {
      return tl::make_unexpected(
          make_error(503, ERR_SERVICE_UNAVAILABLE, "Failed to get faults",
                     json{{"details", result.error_message}, {entity_info.id_field, entity_id}}));
    }

    json response = {
        {"items", entity_entries(faults::filter_faults_by_sources(result.data["faults"], app_fqns), app_of_source())}};

    // x-medkit extension for ros2_medkit-specific fields (typed DTO)
    dto::FaultListXMedkit xm;
    xm.entity_id = entity_id;
    xm.source_id = entity_info.namespace_path;

    if (result.data.contains("muted_faults")) {
      xm.muted_faults = result.data["muted_faults"];
    }
    if (result.data.contains("clusters")) {
      xm.clusters = result.data["clusters"];
    }

    auto xm_json = dto::JsonWriter<dto::FaultListXMedkit>::write(xm);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    const auto & raw_req = req.raw_for_framework();
#pragma GCC diagnostic pop
    merge_peer_items(ctx_.aggregation_manager(), raw_req, response, xm_json, &entity_info.peer_targets);
    if (!filter_scoped_faults(role_filter, response, xm_json)) {
      return unfilterable();
    }
    xm_json["count"] = static_cast<int64_t>(response["items"].size());
    xm_json["muted_count"] = result.data.value("muted_count", static_cast<int64_t>(0));
    xm_json["cluster_count"] = result.data.value("cluster_count", static_cast<int64_t>(0));
    if (role_filter.active()) {
      // Muted and clustered faults are counted across the whole fault manager.
      for (const char * key : {"muted_faults", "clusters"}) {
        if (xm_json.contains(key) && xm_json[key].is_array()) {
          json kept = json::array();
          for (const auto & entry : xm_json[key]) {
            if (!entry.is_object() || !entry.contains("fault_code") || !entry["fault_code"].is_string() ||
                role_filter.keeps(entry["fault_code"].get<std::string>())) {
              kept.push_back(entry);
            }
          }
          xm_json[key] = std::move(kept);
        }
      }
      xm_json["muted_count"] = xm_json.contains("muted_faults") ? static_cast<int64_t>(xm_json["muted_faults"].size())
                                                                : static_cast<int64_t>(0);
      xm_json["cluster_count"] =
          xm_json.contains("clusters") ? static_cast<int64_t>(xm_json["clusters"].size()) : static_cast<int64_t>(0);
    }
    response["x-medkit"] = std::move(xm_json);
    return wrap_list_result(std::move(response));
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in list_faults for entity '%s': %s", entity_id.c_str(), e.what());
    return tl::make_unexpected(make_error(500, ERR_INTERNAL_ERROR, "Failed to list faults",
                                          json{{"details", e.what()}, {"entity_id", entity_id}}));
  }
}

// =============================================================================
// GET /{entity-path}/faults/{fault_code} - get specific fault
// =============================================================================

http::Result<dto::FaultDetailResult> FaultHandlers::get_fault(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto code_result = read_fault_code(req);
  if (!code_result) {
    return tl::make_unexpected(code_result.error());
  }
  const std::string fault_code = *code_result;

  try {
    // Parse entity path from URL to get entity_path for bulk_data_uri
    auto entity_path_info = parse_entity_path(req.path());
    if (!entity_path_info) {
      return tl::make_unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid entity path"));
    }

    auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
    if (!entity_result) {
      return tl::make_unexpected(flatten_validator_error(entity_result.error()));
    }
    const auto entity_info = *entity_result;

    // Fault codes may contain dots and underscores; validate basic constraints
    // before any plugin or fault_manager delegation so the plugin path rejects
    // empty/oversized codes the same as the non-plugin path.
    if (fault_code.empty() || fault_code.length() > 256) {
      return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid fault code",
                                            json{{"details", "Fault code must be between 1 and 256 characters"}}));
    }

    // Delegate to plugin FaultProvider if entity is plugin-owned
    if (entity_info.is_plugin) {
      auto * pmgr = ctx_.services().plugin_manager();
      auto * fault_prov = pmgr ? pmgr->get_fault_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
      // Plugins without a FaultProvider report via ReportFault only (the
      // native path): skip the plugin delegation entirely and serve the
      // fault_manager's enriched record through the shared path below.
      if (fault_prov != nullptr) {
        // Records of the code the fault_manager holds in this entity's scope are
        // served from it, environment data included, as on the native path. A
        // code it does not hold there (e.g. an on-demand UDS DTC) goes to the
        // plugin's own provider.
        if (auto records = records_of_code(entity_info, fault_code, "Failed to get fault");
            records && !records->empty()) {
          if (auto detail = fault_detail(*records, fault_code, entity_path_info->entity_path)) {
            return std::move(*detail);
          }
        }

        try {
          auto result = fault_prov->get_fault(entity_id, fault_code);
          if (!result) {
            return tl::make_unexpected(
                make_plugin_error(result.error().http_status, result.error().message, json{{"entity_id", entity_id}}));
          }
          return std::move(*result);
        } catch (const std::exception & e) {
          MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw for entity '%s': %s",
                           entity_id.c_str(), e.what());
          return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
        } catch (...) {
          MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw unknown exception for entity '%s'",
                           entity_id.c_str());
          return tl::make_unexpected(
              make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
        }
      }
    }

    auto records = records_of_code(entity_info, fault_code, "Failed to get fault");
    if (!records) {
      return tl::make_unexpected(records.error());
    }
    if (records->empty()) {
      return tl::make_unexpected(fault_not_in_scope(entity_info.id_field, entity_id, fault_code));
    }
    auto detail = fault_detail(*records, fault_code, entity_path_info->entity_path);
    if (!detail) {
      return tl::make_unexpected(classify_fault_failure(detail.error().failure, detail.error().error_message,
                                                        "Failed to get fault", entity_info.id_field, entity_id,
                                                        fault_code));
    }
    return std::move(*detail);
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in get_fault for entity '%s', fault '%s': %s", entity_id.c_str(),
                     fault_code.c_str(), e.what());
    return tl::make_unexpected(
        make_error(500, ERR_INTERNAL_ERROR, "Failed to get fault",
                   json{{"details", e.what()}, {"entity_id", entity_id}, {"fault_code", fault_code}}));
  }
}

// =============================================================================
// DELETE /{entity-path}/faults/{fault_code} - clear specific fault
// =============================================================================

http::Result<std::variant<http::NoContent, dto::FaultClearResult>>
FaultHandlers::clear_fault(const http::TypedRequest & req) {
  using Outcome = std::variant<http::NoContent, dto::FaultClearResult>;
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  auto code_result = read_fault_code(req);
  if (!code_result) {
    return tl::make_unexpected(code_result.error());
  }
  const std::string fault_code = *code_result;

  try {
    auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
    if (!entity_result) {
      if (std::holds_alternative<http::Forwarded>(entity_result.error())) {
        if (const auto * answer = ctx_.forwarded_answer()) {
          req.record_forwarded_fault_clear(*answer);
        }
      }
      return tl::make_unexpected(flatten_validator_error(entity_result.error()));
    }
    const auto entity_info = *entity_result;

    // Check lock access for faults (before plugin delegation - locks apply to all entities)
    if (auto lock_err = ctx_.validate_lock_access(req, entity_info, "faults"); !lock_err) {
      return tl::make_unexpected(lock_err.error());
    }

    // Fault codes may contain dots and underscores; validate basic constraints
    // before any plugin or fault_manager delegation so the plugin path rejects
    // empty/oversized codes the same as the non-plugin path.
    if (fault_code.empty() || fault_code.length() > 256) {
      return tl::make_unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid fault code",
                                            json{{"details", "Fault code must be between 1 and 256 characters"}}));
    }

    // Delegate to plugin FaultProvider if entity is plugin-owned. Plugin clear
    // succeeds with the plugin's acknowledgement payload at HTTP 200 (legacy
    // wire shape via `send_dto`); the typed alternates variant maps
    // `FaultClearResult` -> 200 via the default `dto_alternate_status<T>`.
    if (entity_info.is_plugin) {
      auto * pmgr = ctx_.services().plugin_manager();
      auto * fault_prov = pmgr ? pmgr->get_fault_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
      // Plugins without a FaultProvider report via ReportFault only (the
      // native path): fall through to the scope-checked fault_manager clear
      // below like any other entity.
      if (fault_prov != nullptr) {
        // Cross-entity clear guard: the plugin clear names its own entity, but the
        // record it reaches is addressed by code. See plugin_clear_owners().
        auto held = held_records_for_plugin_clear(entity_info);
        if (!held) {
          return tl::make_unexpected(std::move(held.error()));
        }
        auto owners_result = plugin_clear_owners(req, entity_info, fault_code, *held, /*skip_locked=*/false);
        if (!owners_result) {
          return tl::make_unexpected(std::move(owners_result.error()));
        }
        std::vector<std::string> owners = std::move(*owners_result);
        if (owners.empty()) {
          return tl::make_unexpected(fault_not_in_scope(entity_info.id_field, entity_id, fault_code));
        }

        std::optional<dto::FaultClearResult> cleared;
        size_t failed = 0;
        for (const auto & owner : owners) {
          try {
            auto result = fault_prov->clear_fault_record(entity_id, fault_code, owner);
            if (!result) {
              if (owners.size() == 1) {
                return tl::make_unexpected(make_plugin_error(result.error().http_status, result.error().message,
                                                             json{{"entity_id", entity_id}}));
              }
              ++failed;
            } else {
              req.record_fault_clear(std::nullopt, result->content);
              if (!cleared) {
                cleared = std::move(*result);
              }
            }
          } catch (const std::exception & e) {
            MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw for entity '%s': %s",
                             entity_id.c_str(), e.what());
            return tl::make_unexpected(
                make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
          } catch (...) {
            MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw unknown exception for entity '%s'",
                             entity_id.c_str());
            return tl::make_unexpected(
                make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
          }
        }
        if (failed > 0) {
          return tl::make_unexpected(make_plugin_error(
              500, "Failed to clear " + std::to_string(failed) + " of " + std::to_string(owners.size()) + " records",
              json{{"entity_id", entity_id}, {"failed_codes", json::array({fault_code})}}));
        }
        return Outcome{std::move(*cleared)};
      }
    }

    auto * fault_mgr = ctx_.services().fault_manager();
    auto records = records_of_code(entity_info, fault_code, "Failed to clear fault");
    if (!records) {
      return tl::make_unexpected(records.error());
    }
    if (records->empty()) {
      return tl::make_unexpected(fault_not_in_scope(entity_info.id_field, entity_id, fault_code));
    }
    // A record is the record of every entity holding it, so a lock any of them
    // holds for another client refuses the clear before any record is cleared.
    if (ctx_.services().lock_manager() != nullptr) {
      const auto source_to_entities = build_source_entity_map(ctx_.services().entity_cache());
      for (const auto & record : *records) {
        if (auto refusal = record_lock_refusal(req, record, source_to_entities)) {
          return tl::make_unexpected(std::move(*refusal));
        }
      }
    }
    // Every record of the code under this entity, each with its own owner. The
    // correlation cascade stays off so this clear cannot reach other entities.
    std::vector<FaultResult> failures;
    for (const auto & record : *records) {
      auto result = fault_mgr->clear_fault(fault_code, faults::stored_owner(record),
                                           /*skip_correlation_auto_clear=*/true);
      if (!result.success) {
        failures.push_back(std::move(result));
      } else {
        req.record_fault_clear(fault_code, result.data);
      }
    }
    if (failures.empty()) {
      return Outcome{http::NoContent{}};
    }
    if (records->size() == 1) {
      return tl::make_unexpected(classify_fault_failure(failures.front().failure, failures.front().error_message,
                                                        "Failed to clear fault", entity_info.id_field, entity_id,
                                                        fault_code));
    }
    return tl::make_unexpected(make_error(500, ERR_INTERNAL_ERROR,
                                          "Failed to clear " + std::to_string(failures.size()) + " of " +
                                              std::to_string(records->size()) + " records",
                                          json{{"details", failures.front().error_message},
                                               {entity_info.id_field, entity_id},
                                               {"fault_code", fault_code},
                                               {"failed_codes", json::array({fault_code})}}));
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in clear_fault for entity '%s', fault '%s': %s",
                     entity_id.c_str(), fault_code.c_str(), e.what());
    return tl::make_unexpected(
        make_error(500, ERR_INTERNAL_ERROR, "Failed to clear fault",
                   json{{"details", e.what()}, {"entity_id", entity_id}, {"fault_code", fault_code}}));
  }
}

// =============================================================================
// DELETE /{entity-path}/faults - clear all faults for entity
// =============================================================================

http::Result<http::NoContent> FaultHandlers::clear_all_faults(const http::TypedRequest & req) {
  auto id_result = read_entity_id(req);
  if (!id_result) {
    return tl::make_unexpected(id_result.error());
  }
  const std::string entity_id = *id_result;

  try {
    auto entity_result = ctx_.validate_entity_for_route(req, entity_id);
    if (!entity_result) {
      return tl::make_unexpected(flatten_validator_error(entity_result.error()));
    }
    const auto entity_info = *entity_result;

    // Check lock access for faults (before plugin delegation - locks apply to all entities)
    if (auto lock_err = ctx_.validate_lock_access(req, entity_info, "faults"); !lock_err) {
      return tl::make_unexpected(lock_err.error());
    }

    // The status filter, as on the global DELETE: an unknown value is a 400 before anything is cleared.
    const auto q = req.query<dto::FaultClearQuery>();
    auto filter_result = read_fault_status_filter(q.status, json{{entity_info.id_field, entity_id}});
    if (!filter_result) {
      return tl::make_unexpected(filter_result.error());
    }
    const auto filter = *filter_result;

    // Delegate to plugin FaultProvider if entity is plugin-owned. Plugins
    // without a FaultProvider report via ReportFault only (the native path):
    // fall through to the scope-checked fault_manager clear below.
    if (entity_info.is_plugin) {
      auto * pmgr = ctx_.services().plugin_manager();
      auto * fault_prov = pmgr ? pmgr->get_fault_provider_for_entity(entity_info.sovd_type(), entity_id) : nullptr;
      if (fault_prov != nullptr) {
        try {
          auto list_result = fault_prov->list_faults(entity_id);
          if (!list_result) {
            return tl::make_unexpected(make_plugin_error(list_result.error().http_status, list_result.error().message,
                                                         json{{"entity_id", entity_id}}));
          }
          if (list_result->content.contains("items") && list_result->content["items"].is_array()) {
            // The records are resolved as the per-code DELETE resolves them, so this clear
            // reaches no record the per-code DELETE would refuse: a record the fault manager
            // holds goes with its stored owner, and one locked through another entity is
            // skipped. The provider's own items (a code the fault manager does not hold) go
            // with the owner each item names. `?status=` picks the records and the items as
            // the fault manager path picks records; an item whose status the filter cannot
            // place is cleared unless the request names a status other than `all`.
            auto held = held_records_for_plugin_clear(entity_info);
            if (!held) {
              return tl::make_unexpected(std::move(held.error()));
            }
            const bool unknown_passes = !q.status || *q.status == "all";
            std::map<std::string, std::set<std::string>> owners_of_code;
            for (const auto & fault : list_result->content["items"]) {
              auto code = fault.value("code", "");
              if (code.empty() || owners_of_code.count(code) > 0) {
                continue;
              }
              auto owners = plugin_clear_owners(req, entity_info, code, *held, /*skip_locked=*/true, &filter);
              if (!owners) {
                return tl::make_unexpected(std::move(owners.error()));
              }
              owners_of_code[code].insert(owners->begin(), owners->end());
            }
            std::set<std::string> own_codes_picked;
            for (const auto & fault : list_result->content["items"]) {
              auto code = fault.value("code", "");
              auto entry = owners_of_code.find(code);
              if (entry == owners_of_code.end() || entry->second.count("") == 0 ||
                  !status_passes(filter, fault.value("status", std::string{}), unknown_passes)) {
                continue;
              }
              // The provider's own code: each listed item names its own record.
              own_codes_picked.insert(code);
              auto owner = fault.value("source_id", std::string{});
              if (owner.empty()) {
                owner = faults::record_owner(fault);
              }
              entry->second.insert(owner);
            }
            // A provider's own code none of whose items passes the filter is not cleared.
            for (auto it = owners_of_code.begin(); it != owners_of_code.end();) {
              if (it->second.count("") > 0 && own_codes_picked.count(it->first) == 0) {
                it = owners_of_code.erase(it);
              } else {
                ++it;
              }
            }
            std::vector<std::string> failed_codes;
            for (auto & [code, owners] : owners_of_code) {
              if (owners.size() > 1) {
                owners.erase("");
              }
              bool failed = false;
              for (const auto & owner : owners) {
                auto clear_result = fault_prov->clear_fault_record(entity_id, code, owner);
                if (!clear_result) {
                  failed = true;
                } else {
                  req.record_fault_clear(std::nullopt, clear_result->content);
                }
              }
              if (failed) {
                failed_codes.push_back(code);
              }
            }
            if (!failed_codes.empty()) {
              return tl::make_unexpected(
                  make_plugin_error(500, "Failed to clear " + std::to_string(failed_codes.size()) + " fault(s)",
                                    json{{"entity_id", entity_id}, {"failed_codes", failed_codes}}));
            }
          }
          return http::NoContent{};
        } catch (const std::exception & e) {
          MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw for entity '%s': %s",
                           entity_id.c_str(), e.what());
          return tl::make_unexpected(make_plugin_error(500, "Plugin threw exception", json{{"entity_id", entity_id}}));
        } catch (...) {
          MEDKIT_LOG_ERROR(HandlerContext::logger(), "Plugin FaultProvider threw unknown exception for entity '%s'",
                           entity_id.c_str());
          return tl::make_unexpected(
              make_plugin_error(500, "Plugin threw unknown exception", json{{"entity_id", entity_id}}));
        }
      }
    }

    auto fault_mgr = ctx_.services().fault_manager();

    // Same scope rules as `list_faults` and `get_fault`: every entity type
    // resolves through `HandlerContext::resolve_entity_source_fqns` so the
    // area BFS, function-hosting-component expansion, and wildcard-app
    // empty-set behavior stay consistent across all four fault routes.
    // The status filter picks the records as on GET; muted records stay out, as
    // the entity's fault list leaves them out. That is deliberate: this route
    // clears what the list shows, and a muted record is cleared by its own
    // per-code DELETE, which resolves it.
    auto result = fault_mgr->list_faults("", filter.include_pending, filter.include_confirmed, filter.include_cleared,
                                         filter.include_healed, /*include_muted=*/false);
    if (!result.success) {
      return tl::make_unexpected(
          make_error(503, ERR_SERVICE_UNAVAILABLE, "Failed to retrieve faults",
                     json{{"details", result.error_message}, {entity_info.id_field, entity_id}}));
    }
    const auto & cache = ctx_.services().entity_cache();
    auto entity_fqns = HandlerContext::resolve_entity_source_fqns(cache, entity_info);
    json faults_to_clear = faults::filter_faults_by_sources(result.data["faults"], entity_fqns);

    // Each in-scope record with its own owner. The correlation cascade stays off,
    // as on the per-code DELETE, so this clear cannot reach other entities. A
    // record that another entity holding it has locked for another client is
    // skipped, as the global clear skips it.
    const auto source_to_entities = ctx_.services().lock_manager() != nullptr
                                        ? build_source_entity_map(cache)
                                        : std::unordered_map<std::string, std::set<std::string>>{};
    std::set<std::string> failed_codes;
    for (const auto & fault : faults_to_clear) {
      if (!fault.contains("fault_code") || record_lock_refusal(req, fault, source_to_entities)) {
        continue;
      }
      const std::string code = fault["fault_code"].get<std::string>();
      const std::string owner = faults::stored_owner(fault);
      auto clear_result = fault_mgr->clear_fault(code, owner, /*skip_correlation_auto_clear=*/true);
      if (!clear_result.success) {
        MEDKIT_LOG_WARN(HandlerContext::logger(), "Failed to clear fault '%s' of source '%s' for entity '%s': %s",
                        code.c_str(), owner.c_str(), entity_id.c_str(), clear_result.error_message.c_str());
        failed_codes.insert(code);
      } else {
        req.record_fault_clear(code, clear_result.data);
      }
    }
    if (!failed_codes.empty()) {
      return tl::make_unexpected(
          make_error(500, ERR_INTERNAL_ERROR, "Failed to clear " + std::to_string(failed_codes.size()) + " fault(s)",
                     json{{entity_info.id_field, entity_id},
                          {"failed_codes", std::vector<std::string>(failed_codes.begin(), failed_codes.end())}}));
    }
    return http::NoContent{};
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in clear_all_faults for entity '%s': %s", entity_id.c_str(),
                     e.what());
    return tl::make_unexpected(make_error(500, ERR_INTERNAL_ERROR, "Failed to clear faults",
                                          json{{"details", e.what()}, {"entity_id", entity_id}}));
  }
}

// =============================================================================
// DELETE /faults - clear all faults globally (extension, not SOVD)
// =============================================================================

http::Result<std::pair<http::NoContent, http::ResponseAttachments>>
FaultHandlers::clear_all_faults_global(const http::TypedRequest & req) {
  try {
    const auto q = req.query<dto::FaultClearQuery>();
    auto filter_result = read_fault_status_filter(q.status);
    if (!filter_result) {
      return tl::make_unexpected(filter_result.error());
    }
    const auto filter = *filter_result;

    auto fault_mgr = ctx_.services().fault_manager();
    // Global clear is the "nuclear option" - always include muted (correlated)
    // faults, unlike per-entity clear which respects the default
    // include_muted=false.
    auto faults_result = fault_mgr->list_faults("", filter.include_pending, filter.include_confirmed,
                                                filter.include_cleared, filter.include_healed, true);
    if (!faults_result.success) {
      return tl::make_unexpected(make_error(503, ERR_SERVICE_UNAVAILABLE, "Failed to retrieve faults",
                                            json{{"details", faults_result.error_message}}));
    }

    // Owned source -> owning entities, for lock checking: every app's source
    // and every external component's bare id. A record belongs to an entity
    // when one of its reporting sources is that source or a path child of it,
    // the rule the per-entity routes scope records by.
    auto * lock_mgr = ctx_.services().lock_manager();
    std::unordered_map<std::string, std::set<std::string>> source_to_entities;
    if (lock_mgr) {
      source_to_entities = build_source_entity_map(ctx_.services().entity_cache());
    }

    // Clear each RECORD, each with its owner, skipping records whose owning
    // entity is locked by another client.
    if (faults_result.data.contains("faults") && faults_result.data["faults"].is_array()) {
      for (const auto & fault : faults_result.data["faults"]) {
        if (!fault.contains("fault_code")) {
          continue;
        }

        const std::string owner = faults::stored_owner(fault);
        // Skipped when an entity whose scope holds one of the record's reporting
        // sources is locked by another client: the record is that entity's too.
        if (lock_mgr && record_lock_refusal(req, fault, source_to_entities)) {
          continue;
        }

        std::string code = fault["fault_code"].get<std::string>();
        auto clear_result = fault_mgr->clear_fault(code, owner);
        if (!clear_result.success) {
          MEDKIT_LOG_WARN(HandlerContext::logger(), "Failed to clear fault '%s' of source '%s': %s", code.c_str(),
                          owner.c_str(), clear_result.error_message.c_str());
        } else {
          req.record_fault_clear(code, clear_result.data);
        }
      }
    }

    // Design limitation: this only clears faults on the local FaultManager.
    // Peer faults visible via fan_out_get in `list_all_faults` are NOT cleared
    // because that would require fan-out DELETE requests to each peer, which
    // introduces distributed transaction semantics (partial failures, rollback)
    // that are out of scope. Clients should clear peer faults by calling each
    // peer's clear endpoint directly.
    //
    // The X-Medkit-Local-Only header signals this to clients. A 204 response
    // cannot carry a JSON body per HTTP spec, so we use a header instead.
    http::ResponseAttachments att;
    att.with_header("X-Medkit-Local-Only", "true");
    return std::pair{http::NoContent{}, std::move(att)};
  } catch (const std::exception & e) {
    MEDKIT_LOG_ERROR(HandlerContext::logger(), "Error in clear_all_faults_global: %s", e.what());
    return tl::make_unexpected(
        make_error(500, ERR_INTERNAL_ERROR, "Failed to clear faults", json{{"details", e.what()}}));
  }
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
