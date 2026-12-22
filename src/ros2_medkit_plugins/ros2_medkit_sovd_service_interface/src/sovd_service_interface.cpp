// Copyright 2026 mfaferek93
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

#include "sovd_service_interface.hpp"

#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

#include <nlohmann/json.hpp>

#include "ros2_medkit_gateway/core/discovery/models/app.hpp"
#include "ros2_medkit_gateway/core/discovery/models/area.hpp"
#include "ros2_medkit_gateway/core/discovery/models/component.hpp"
#include "ros2_medkit_gateway/core/discovery/models/function.hpp"

namespace ros2_medkit_gateway {

namespace {

SovdEntityType entity_type_from_string(const std::string & type) {
  if (type == "app") {
    return SovdEntityType::APP;
  }
  if (type == "component") {
    return SovdEntityType::COMPONENT;
  }
  if (type == "area") {
    return SovdEntityType::AREA;
  }
  if (type == "function") {
    return SovdEntityType::FUNCTION;
  }
  return SovdEntityType::UNKNOWN;
}

/// The name entity_type_from_string reads back ("app", "component", "area", "function").
std::string entity_type_name(SovdEntityType type) {
  switch (type) {
    case SovdEntityType::APP:
      return "app";
    case SovdEntityType::COMPONENT:
      return "component";
    case SovdEntityType::AREA:
      return "area";
    case SovdEntityType::FUNCTION:
      return "function";
    case SovdEntityType::SERVER:
    case SovdEntityType::UNKNOWN:
    default:
      return "unknown";
  }
}

/// The entity a service request names. The request carries an id and no type, so the id names the one entity that
/// holds it; an id more than one entity holds is refused with an error naming the types, as an id-only plugin call
/// is. On refusal `error` says why.
std::optional<PluginEntityInfo> resolve_request_entity(const PluginContext & context, const std::string & id,
                                                       std::string & error) {
  // The holders are read in one call: read type by type, a refresh between two
  // reads can show one holder of an id two entities hold.
  const auto holders = context.entity_types_of(id);
  if (holders.size() == 1u) {
    if (auto entity = context.get_entity(holders.front(), id)) {
      return entity;
    }
  }
  if (holders.size() <= 1u) {
    error = "Entity not found: " + id;
    return std::nullopt;
  }
  std::string types;
  for (auto holder : holders) {
    types += types.empty() ? entity_type_name(holder) : ", " + entity_type_name(holder);
  }
  error = "Entity id '" + id + "' is held by " + types + "; the request names no entity type";
  return std::nullopt;
}

}  // namespace

std::string SovdServiceInterface::name() const {
  return "sovd_service_interface";
}

void SovdServiceInterface::configure(const nlohmann::json & config) {
  if (config.contains("service_prefix") && config["service_prefix"].is_string()) {
    service_prefix_ = config["service_prefix"].get<std::string>();
  }
  log_info("Configured with service prefix: " + service_prefix_);
}

void SovdServiceInterface::set_context(PluginContext & context) {
  context_ = as_ros_plugin_context(context);

  auto * node = context_->node();
  if (!node) {
    log_error("No ROS 2 node available - cannot create service servers");
    return;
  }

  list_entities_srv_ = node->create_service<ros2_medkit_msgs::srv::ListEntities>(
      service_prefix_ + "/list_entities",
      [this](const std::shared_ptr<ros2_medkit_msgs::srv::ListEntities::Request> & req,
             const std::shared_ptr<ros2_medkit_msgs::srv::ListEntities::Response> & res) {
        handle_list_entities(req, res);
      });

  list_faults_srv_ = node->create_service<ros2_medkit_msgs::srv::ListFaultsForEntity>(
      service_prefix_ + "/list_entity_faults",
      [this](const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Request> & req,
             const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Response> & res) {
        handle_list_entity_faults(req, res);
      });

  get_data_srv_ = node->create_service<ros2_medkit_msgs::srv::GetEntityData>(
      service_prefix_ + "/get_entity_data",
      [this](const std::shared_ptr<ros2_medkit_msgs::srv::GetEntityData::Request> & req,
             const std::shared_ptr<ros2_medkit_msgs::srv::GetEntityData::Response> & res) {
        handle_get_entity_data(req, res);
      });

  get_capabilities_srv_ = node->create_service<ros2_medkit_msgs::srv::GetCapabilities>(
      service_prefix_ + "/get_capabilities",
      [this](const std::shared_ptr<ros2_medkit_msgs::srv::GetCapabilities::Request> & req,
             const std::shared_ptr<ros2_medkit_msgs::srv::GetCapabilities::Response> & res) {
        handle_get_capabilities(req, res);
      });

  log_info("Service servers created: list_entities, list_entity_faults, get_entity_data, get_capabilities");
}

SovdServiceInterface::~SovdServiceInterface() {
  shutdown();
}

void SovdServiceInterface::shutdown() {
  if (shutdown_requested_.exchange(true)) {
    return;
  }
  list_entities_srv_.reset();
  list_faults_srv_.reset();
  get_data_srv_.reset();
  get_capabilities_srv_.reset();
  log_info("Service servers shut down");
}

void SovdServiceInterface::handle_list_entities(
    const std::shared_ptr<ros2_medkit_msgs::srv::ListEntities::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ListEntities::Response> & response) {
  if (shutdown_requested_.load()) {
    response->success = false;
    response->error_message = "Plugin shutting down";
    return;
  }
  try {
    auto snapshot = context_->get_entity_snapshot();
    const auto & type_filter = request->entity_type;
    const auto & parent_filter = request->parent_id;

    auto add_entity = [&](const std::string & id, const std::string & entity_name, const std::string & entity_type,
                          const std::string & parent_id, const std::string & fqn) {
      if (!type_filter.empty() && entity_type != type_filter) {
        return;
      }
      if (!parent_filter.empty() && parent_id != parent_filter) {
        return;
      }

      ros2_medkit_msgs::msg::EntityInfo info;
      info.id = id;
      info.name = entity_name;
      info.entity_type = entity_type;
      info.parent_id = parent_id;
      info.fqn = fqn;
      info.capabilities = context_->get_entity_capabilities(entity_type_from_string(entity_type), id);
      if (info.capabilities.empty()) {
        info.capabilities = context_->get_type_capabilities(entity_type_from_string(entity_type));
      }
      response->entities.push_back(std::move(info));
    };

    for (const auto & area : snapshot.areas) {
      add_entity(area.id, area.name, "area", area.parent_area_id, area.namespace_path);
    }
    for (const auto & comp : snapshot.components) {
      add_entity(comp.id, comp.name, "component", comp.area, comp.fqn);
    }
    for (const auto & app : snapshot.apps) {
      add_entity(app.id, app.name, "app", app.component_id, app.effective_fqn());
    }
    for (const auto & func : snapshot.functions) {
      // Functions are namespace groupings - they don't have a ROS 2 FQN
      add_entity(func.id, func.name, "function", "", "");
    }

    response->success = true;
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = std::string("Internal error: ") + e.what();
    log_error("handle_list_entities failed: " + std::string(e.what()));
  }
}

void SovdServiceInterface::handle_list_entity_faults(
    const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::ListFaultsForEntity::Response> & response) {
  if (shutdown_requested_.load()) {
    response->success = false;
    response->error_message = "Plugin shutting down";
    return;
  }
  try {
    std::string error;
    auto entity = resolve_request_entity(*context_, request->entity_id, error);
    if (!entity) {
      response->success = false;
      response->error_message = error;
      return;
    }

    auto faults_json = context_->list_entity_faults(entity->type, request->entity_id);

    // Convert JSON faults to Fault messages using value() for type safety
    if (faults_json.is_array()) {
      for (const auto & fault_json : faults_json) {
        if (!fault_json.is_object()) {
          continue;
        }
        ros2_medkit_msgs::msg::Fault fault;
        fault.fault_code = fault_json.value("fault_code", std::string{});
        fault.severity = fault_json.value("severity", static_cast<uint8_t>(0));
        fault.description = fault_json.value("description", std::string{});
        if (fault_json.contains("status") && fault_json["status"].is_string()) {
          fault.status = fault_json["status"].get<std::string>();
        } else if (fault_json.contains("status") && fault_json["status"].is_object()) {
          // Aggregated faults may carry status as a SOVD DTC object; use aggregatedStatus if present
          fault.status = fault_json["status"].value("aggregatedStatus", std::string{});
        }
        fault.occurrence_count = fault_json.value("occurrence_count", static_cast<uint32_t>(0));
        if (fault_json.contains("first_occurred") && fault_json["first_occurred"].is_number()) {
          double ts = fault_json["first_occurred"].get<double>();
          fault.first_occurred.sec = static_cast<int32_t>(ts);
          fault.first_occurred.nanosec = static_cast<uint32_t>((ts - static_cast<int32_t>(ts)) * 1e9);
        }
        if (fault_json.contains("last_occurred") && fault_json["last_occurred"].is_number()) {
          double ts = fault_json["last_occurred"].get<double>();
          fault.last_occurred.sec = static_cast<int32_t>(ts);
          fault.last_occurred.nanosec = static_cast<uint32_t>((ts - static_cast<int32_t>(ts)) * 1e9);
        }
        if (fault_json.contains("reporting_sources") && fault_json["reporting_sources"].is_array()) {
          for (const auto & src : fault_json["reporting_sources"]) {
            if (src.is_string()) {
              fault.reporting_sources.push_back(src.get<std::string>());
            }
          }
        }
        // The fault manager's owner of the record. A peer gateway's HTTP item names its records
        // in x-medkit.records instead: one Fault per record, with the owner (source_id) of a
        // per_source record, and `*` for a shared one. An item without either is one shared record.
        if (fault_json.contains("owner") && fault_json["owner"].is_string()) {
          fault.owner = fault_json["owner"].get<std::string>();
          response->faults.push_back(std::move(fault));
          continue;
        }
        nlohmann::json records = nlohmann::json::array();
        if (const auto xm = fault_json.find("x-medkit"); xm != fault_json.end() && xm->is_object()) {
          const auto found = xm->find("records");
          if (found != xm->end() && found->is_array()) {
            records = *found;
          }
        }
        bool pushed = false;
        for (const auto & record : records) {
          if (!record.is_object()) {
            continue;
          }
          ros2_medkit_msgs::msg::Fault one = fault;
          const auto source = record.find("source_id");
          if (source != record.end() && source->is_string()) {
            one.owner = source->get<std::string>();
            one.reporting_sources = {one.owner};
          } else {
            one.owner = "*";
            const auto sources = record.find("reporting_sources");
            if (sources != record.end() && sources->is_array()) {
              one.reporting_sources.clear();
              for (const auto & src : *sources) {
                if (src.is_string()) {
                  one.reporting_sources.push_back(src.get<std::string>());
                }
              }
            }
          }
          if (record.contains("status") && record["status"].is_string()) {
            one.status = record["status"].get<std::string>();
          }
          response->faults.push_back(std::move(one));
          pushed = true;
        }
        if (!pushed) {
          fault.owner = "*";
          response->faults.push_back(std::move(fault));
        }
      }
    }

    response->success = true;
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = std::string("Internal error: ") + e.what();
    log_error("handle_list_entity_faults failed: " + std::string(e.what()));
  }
}

void SovdServiceInterface::handle_get_entity_data(
    const std::shared_ptr<ros2_medkit_msgs::srv::GetEntityData::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::GetEntityData::Response> & response) {
  response->success = false;
  response->data_json = "{}";
  if (shutdown_requested_.load()) {
    response->success = false;
    response->error_message = "Plugin shutting down";
    return;
  }
  try {
    std::string error;
    auto entity = resolve_request_entity(*context_, request->entity_id, error);
    if (!entity) {
      response->success = false;
      response->error_message = error;
      return;
    }

    auto available = context_->get_entity_data(entity->type, request->entity_id);
    if (!available) {
      response->error_message = available.error().message;
      return;
    }

    // Only sample topics belonging to the addressed entity, even when keys
    // are supplied explicitly. Deduplicate keys before touching the provider.
    std::vector<std::string> topics;
    const std::unordered_set<std::string> allowed(available->begin(), available->end());
    std::unordered_set<std::string> seen;
    const auto & requested = request->data_keys.empty() ? *available : request->data_keys;
    for (const auto & topic : requested) {
      if (allowed.count(topic) == 0u) {
        response->error_message = "Topic not found for entity: " + topic;
        return;
      }
      if (seen.insert(topic).second) {
        topics.push_back(topic);
      }
    }
    if (topics.empty()) {
      response->success = true;
      return;
    }

    auto samples = context_->sample_topics(topics);
    if (shutdown_requested_.load()) {
      response->error_message = "Plugin shutting down";
      return;
    }
    if (!samples) {
      response->error_message = samples.error().message;
      return;
    }

    auto data = nlohmann::json::object();
    for (size_t idx = 0; idx < topics.size(); ++idx) {
      if (idx >= samples->size() || (*samples)[idx].topic_name != topics[idx] || (*samples)[idx].error_code ||
          !(*samples)[idx].has_data || !(*samples)[idx].data) {
        if (!response->error_message.empty()) {
          response->error_message += "; ";
        }
        response->error_message += "No data for topic: " + topics[idx];
        if (idx < samples->size() && (*samples)[idx].error_message) {
          response->error_message += " (" + *(*samples)[idx].error_message + ")";
        }
        continue;
      }
      data[topics[idx]] = *(*samples)[idx].data;
    }
    response->data_json = data.dump();
    response->success = response->error_message.empty();
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = std::string("Internal error: ") + e.what();
    log_error("handle_get_entity_data failed: " + std::string(e.what()));
  }
}

void SovdServiceInterface::handle_get_capabilities(
    const std::shared_ptr<ros2_medkit_msgs::srv::GetCapabilities::Request> & request,
    const std::shared_ptr<ros2_medkit_msgs::srv::GetCapabilities::Response> & response) {
  if (shutdown_requested_.load()) {
    response->success = false;
    response->error_message = "Plugin shutting down";
    return;
  }
  try {
    if (request->entity_id.empty()) {
      // Server-level capabilities
      response->capabilities = {"apps", "components", "areas", "functions", "faults", "health"};
      response->resource_types = {"apps", "components", "areas", "functions"};
      response->success = true;
      return;
    }

    std::string error;
    auto entity = resolve_request_entity(*context_, request->entity_id, error);
    if (!entity) {
      response->success = false;
      response->error_message = error;
      return;
    }

    // Get entity-specific capabilities first, fall back to type-level
    auto caps = context_->get_entity_capabilities(entity->type, request->entity_id);
    if (caps.empty()) {
      caps = context_->get_type_capabilities(entity->type);
    }
    response->capabilities = std::move(caps);
    response->success = true;
  } catch (const std::exception & e) {
    response->success = false;
    response->error_message = std::string("Internal error: ") + e.what();
    log_error("handle_get_capabilities failed: " + std::string(e.what()));
  }
}

}  // namespace ros2_medkit_gateway
