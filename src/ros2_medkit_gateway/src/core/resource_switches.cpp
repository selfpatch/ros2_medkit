// Copyright 2026 selfpatch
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

#include "ros2_medkit_gateway/core/resource_switches.hpp"

#include "ros2_medkit_gateway/core/gateway_services.hpp"
#include "ros2_medkit_gateway/core/managers/script_manager.hpp"
#include "ros2_medkit_gateway/core/managers/update_manager.hpp"

namespace ros2_medkit_gateway {

void turn_off_features_not_running(ResourceSwitches & switches, GatewayServices & services) {
  if (services.lock_manager() == nullptr) {
    switches.turn_off("locks");
  }
  if (services.trigger_manager() == nullptr) {
    switches.turn_off("triggers");
  }
  if (services.update_manager() == nullptr || !services.update_manager()->has_backend()) {
    switches.turn_off("updates");
  }
  if (services.script_manager() == nullptr || !services.script_manager()->has_backend()) {
    switches.turn_off("scripts");
  }
}

}  // namespace ros2_medkit_gateway
