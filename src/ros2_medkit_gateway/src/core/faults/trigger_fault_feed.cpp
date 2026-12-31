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
#include <vector>

#include "ros2_medkit_gateway/core/faults/fault_json.hpp"

namespace ros2_medkit_gateway {

namespace fd = ros2_medkit::fault_detection;

TriggerFaultFeed::TriggerFaultFeed(FaultEventSource & source, ResourceChangeNotifier & notifier, FaultOwnerFn resolver,
                                   EntityTypesFn entity_types)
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

void TriggerFaultFeed::set_fault_owner_resolver(FaultOwnerFn resolver) {
  resolver_ = std::move(resolver);
}

void TriggerFaultFeed::set_entity_types_resolver(EntityTypesFn entity_types) {
  entity_types_ = std::move(entity_types);
}

void TriggerFaultFeed::on_event(const fd::FaultEventRecord & event) {
  // A record without an owner is in no entity's scope.
  if (event.fault.reporting_sources.empty() || event.fault.reporting_sources.front().empty()) {
    return;
  }
  const auto & owner = event.fault.reporting_sources.front();

  nlohmann::json fault_json = fault_record_to_json(event.fault);
  fault_json["event_type"] = event.event_type;

  std::string entity_id;
  if (resolver_) {
    entity_id = resolver_(owner);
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
  // The entity is informational for triggers, which match by the "faults" scope function. Plugin filters match by it.
  // An owner that is itself an entity id (a fault reported under it) is one change of every entity type that holds
  // the id. It is checked first: an external app's source is its bare id, so the resolver names the app for an id
  // that a component shares too, and that component's filters must get the change as well.
  std::vector<SovdEntityType> types;
  if (entity_types_) {
    types = entity_types_(owner);
  }
  if (!types.empty()) {
    notifier_.notify_shared_id("faults", std::move(types), owner, resource_path, fault_json, change_type);
    return;
  }
  if (!entity_id.empty()) {
    notifier_.notify("faults", SovdEntityType::APP, entity_id, resource_path, fault_json, change_type);
    return;
  }
  notifier_.notify("faults", SovdEntityType::UNKNOWN, "", resource_path, fault_json, change_type);
}

}  // namespace ros2_medkit_gateway
