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

#include "ros2_medkit_gateway/core/faults/trigger_fault_feed.hpp"

#include <utility>

#include "ros2_medkit_gateway/core/faults/fault_json.hpp"

namespace ros2_medkit_gateway {

namespace fd = ros2_medkit::fault_detection;

TriggerFaultFeed::TriggerFaultFeed(FaultEventSource & source, ResourceChangeNotifier & notifier,
                                   NodeToEntityFn resolver, EntityTypesFn entity_types)
  : notifier_(notifier)
  , resolver_(std::move(resolver))
  , entity_types_(std::move(entity_types))
  , subscription_(source.subscribe([this](const fd::FaultEventRecord & event) {
    on_event(event);
  })) {
}

TriggerFaultFeed::~TriggerFaultFeed() {
  subscription_.reset();
}

void TriggerFaultFeed::set_node_to_entity_resolver(NodeToEntityFn resolver) {
  resolver_ = std::move(resolver);
}

void TriggerFaultFeed::set_entity_types_resolver(EntityTypesFn entity_types) {
  entity_types_ = std::move(entity_types);
}

void TriggerFaultFeed::on_event(const fd::FaultEventRecord & event) {
  nlohmann::json fault_json = fault_record_to_json(event.fault);
  fault_json["event_type"] = event.event_type;

  // The resolver maps a reporting node to its App. Without a mapping the last path segment is the entity id.
  std::string entity_id;
  bool node_app = false;
  if (!event.fault.reporting_sources.empty()) {
    const auto & source = event.fault.reporting_sources[0];
    if (resolver_) {
      entity_id = resolver_(source);
    }
    node_app = !entity_id.empty();
    if (entity_id.empty()) {
      const auto last_slash = source.rfind('/');
      entity_id = (last_slash != std::string::npos) ? source.substr(last_slash + 1) : source;
    }
  }
  // No entity: a catch-all match would be unintended.
  if (entity_id.empty()) {
    return;
  }

  // Both fault_cleared and a heal remove the fault from the active set. The payload "status" tells them apart.
  ChangeType change_type = ChangeType::UPDATED;
  if (event.event_type == fd::fault_event_type::kConfirmed) {
    change_type = ChangeType::CREATED;
  } else if (event.event_type == fd::fault_event_type::kCleared) {
    change_type = ChangeType::DELETED;
  }

  // The leading slash matches the resource_path that parse_resource_uri() gives a trigger.
  const std::string resource_path = "/" + event.fault.fault_code;
  if (node_app) {
    notifier_.notify("faults", SovdEntityType::APP, entity_id, resource_path, fault_json, change_type);
    return;
  }
  // A bare id names no type: the fault is of each entity that holds the id.
  if (!entity_types_) {
    notifier_.notify("faults", SovdEntityType::UNKNOWN, entity_id, resource_path, fault_json, change_type);
    return;
  }
  auto types = entity_types_(entity_id);
  // An id no entity holds is taken as an App's, one discovery has not listed
  // yet, so a trigger on that App restored before discovery fires.
  if (types.empty()) {
    types.push_back(SovdEntityType::APP);
  }
  for (auto type : types) {
    notifier_.notify("faults", type, entity_id, resource_path, fault_json, change_type);
  }
}

}  // namespace ros2_medkit_gateway
