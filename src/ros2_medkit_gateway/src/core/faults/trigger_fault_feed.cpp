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

#include <string>
#include <utility>

#include "ros2_medkit_gateway/core/faults/fault_json.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"

namespace ros2_medkit_gateway {

namespace fd = ros2_medkit::fault_detection;

TriggerFaultFeed::TriggerFaultFeed(FaultEventSource & source, ResourceChangeNotifier & notifier,
                                   const ThreadSafeEntityCache & cache)
  : notifier_(notifier), cache_(cache), subscription_(source.subscribe([this](const fd::FaultEventRecord & event) {
    on_event(event);
  })) {
}

TriggerFaultFeed::~TriggerFaultFeed() {
  subscription_.reset();
}

void TriggerFaultFeed::on_event(const fd::FaultEventRecord & event) {
  if (event.fault.reporting_sources.empty()) {
    return;
  }
  auto source = cache_.resolve_fault_source(event.fault.reporting_sources.front());
  if (source.id.empty()) {
    return;
  }

  nlohmann::json fault_json = fault_record_to_json(event.fault);
  fault_json["event_type"] = event.event_type;

  // Both fault_cleared and a heal remove the fault from the active set. The payload "status" tells them apart.
  ChangeType change_type = ChangeType::UPDATED;
  if (event.event_type == fd::fault_event_type::kConfirmed) {
    change_type = ChangeType::CREATED;
  } else if (event.event_type == fd::fault_event_type::kCleared) {
    change_type = ChangeType::DELETED;
  }

  // The leading slash matches the resource_path that parse_resource_uri() gives a trigger.
  const std::string resource_path = "/" + event.fault.fault_code;
  notifier_.notify_shared_id("faults", std::move(source.types), source.id, resource_path, fault_json, change_type);
}

}  // namespace ros2_medkit_gateway
