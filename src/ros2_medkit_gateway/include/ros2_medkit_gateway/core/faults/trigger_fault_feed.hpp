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

#include <functional>
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/faults/fault_event_source.hpp"
#include "ros2_medkit_gateway/core/models/entity_types.hpp"
#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"

namespace ros2_medkit_gateway {

/// Turns the events of a `FaultEventSource` into "faults" notifications for the trigger manager.
///
/// The entity of an event is named by the first reporting source. A source the resolver maps is a node, and the
/// change is of its App. Any other source names an id by its last path segment, and the feed sends one change of
/// the types the entity-types lookup names for that id (ResourceChangeNotifier::notify_shared_id()). When it names
/// none, or no lookup is set, the change names no type, and triggers match it by id alone. The resource path is "/"
/// plus the fault code; the value is the fault JSON plus `event_type`. The feed holds one subscription on the source,
/// so other consumers can subscribe to the same source.
class TriggerFaultFeed {
 public:
  /// Maps a reporting node to the id of its App. Returns an empty string for a source it does not know.
  using NodeToEntityFn = std::function<std::string(const std::string &)>;
  /// The types of the entities that hold a bare id (ThreadSafeEntityCache::entity_types_of() in the gateway).
  using EntityTypesFn = std::function<std::vector<SovdEntityType>(const std::string &)>;

  /// Subscribes to `source` at once. `source` and `notifier` must outlive the feed.
  /// Destroying the feed ends its subscription and waits for a running callback.
  TriggerFaultFeed(FaultEventSource & source, ResourceChangeNotifier & notifier, NodeToEntityFn resolver = {},
                   EntityTypesFn entity_types = {});
  ~TriggerFaultFeed();
  TriggerFaultFeed(const TriggerFaultFeed &) = delete;
  TriggerFaultFeed & operator=(const TriggerFaultFeed &) = delete;
  TriggerFaultFeed(TriggerFaultFeed &&) = delete;
  TriggerFaultFeed & operator=(TriggerFaultFeed &&) = delete;

  /// Replaces the resolver. Call it before events can arrive: it is not synchronised with delivery.
  void set_node_to_entity_resolver(NodeToEntityFn resolver);

  /// Replaces the entity-types lookup. Call it before events can arrive: it is not synchronised with delivery.
  void set_entity_types_resolver(EntityTypesFn entity_types);

 private:
  void on_event(const ros2_medkit::fault_detection::FaultEventRecord & event);

  ResourceChangeNotifier & notifier_;
  NodeToEntityFn resolver_;
  EntityTypesFn entity_types_;
  FaultEventSubscription subscription_;
};

}  // namespace ros2_medkit_gateway
