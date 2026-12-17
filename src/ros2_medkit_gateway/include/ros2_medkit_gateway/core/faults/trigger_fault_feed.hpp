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

#include "ros2_medkit_gateway/core/faults/fault_event_source.hpp"
#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"

namespace ros2_medkit_gateway {

class ThreadSafeEntityCache;

/// Turns fault events into "faults" notifications using the same first
/// reporting source as the fault stream. A shared id is one change for all
/// its holders. The resource path is "/" plus the fault code and the value
/// is the fault JSON plus `event_type`.
class TriggerFaultFeed {
 public:
  /// Subscribes immediately. The source, notifier and cache must outlive the feed.
  TriggerFaultFeed(FaultEventSource & source, ResourceChangeNotifier & notifier, const ThreadSafeEntityCache & cache);
  ~TriggerFaultFeed();
  TriggerFaultFeed(const TriggerFaultFeed &) = delete;
  TriggerFaultFeed & operator=(const TriggerFaultFeed &) = delete;
  TriggerFaultFeed(TriggerFaultFeed &&) = delete;
  TriggerFaultFeed & operator=(TriggerFaultFeed &&) = delete;

 private:
  void on_event(const ros2_medkit::fault_detection::FaultEventRecord & event);

  ResourceChangeNotifier & notifier_;
  const ThreadSafeEntityCache & cache_;
  FaultEventSubscription subscription_;
};

}  // namespace ros2_medkit_gateway
