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

#include "ros2_medkit_husarion_ugv/catalogue.hpp"

#include <stdexcept>

namespace ros2_medkit_husarion_ugv {

const char * const kFaultFlags[8] = {"overheat",       "overvoltage",
                                     "undervoltage",   "short_circuit",
                                     "emergency_stop", "motor_or_sensor_setup_fault",
                                     "mosfet_failure", "default_config_loaded_at_startup"};
const char * const kScriptFlags[3] = {"loop_error", "encoder_disconnected", "amp_limiter"};
const char * const kRuntimeErrors[7] = {
    "amps_limit_active",       "motor_stall",           "loop_error", "safety_stop_active", "forward_limit_triggered",
    "reverse_limit_triggered", "amps_trigger_activated"};
const char * const kDriverFlags[4] = {"motor_states_data_timed_out", "driver_state_data_timed_out", "can_error",
                                      "heartbeat_timeout"};
const char * const kPlatformFlags[3] = {"write_pdo_cmds_error", "read_pdo_motor_states_error",
                                        "read_pdo_driver_state_error"};

namespace {

// Battery health states a fault can be raised for. GOOD and UNKNOWN never are.
const char * const kBatteryHealth[7] = {
    "overheat", "dead", "overvoltage", "unspec_failure", "cold", "watchdog_timer_expire", "safety_timer_expire"};

}  // namespace

Severity parse_severity(const std::string & key, const nlohmann::json & value) {
  if (!value.is_string()) {
    throw std::invalid_argument("Invalid severity for " + key + ": expected one of critical, error, warn, info, none");
  }
  const std::string s = value.get<std::string>();
  if (s == "critical") {
    return Severity::kCritical;
  }
  if (s == "error") {
    return Severity::kError;
  }
  if (s == "warn") {
    return Severity::kWarn;
  }
  if (s == "info") {
    return Severity::kInfo;
  }
  if (s == "none") {
    return Severity::kNone;
  }
  throw std::invalid_argument("Invalid severity '" + s + "' for " + key +
                              ": expected one of critical, error, warn, info, none");
}

Catalogue::Catalogue() {
  auto set = [this](const char * group, const char * flag, Severity sev) {
    severities_[std::string(group) + "." + flag] = sev;
  };
  set("fault_flag", "overheat", Severity::kError);
  set("fault_flag", "overvoltage", Severity::kError);
  set("fault_flag", "undervoltage", Severity::kError);
  set("fault_flag", "short_circuit", Severity::kCritical);
  set("fault_flag", "mosfet_failure", Severity::kCritical);
  set("fault_flag", "motor_or_sensor_setup_fault", Severity::kError);
  set("fault_flag", "default_config_loaded_at_startup", Severity::kWarn);
  set("fault_flag", "emergency_stop", Severity::kNone);
  set("script_flag", "loop_error", Severity::kError);
  set("script_flag", "encoder_disconnected", Severity::kError);
  set("script_flag", "amp_limiter", Severity::kWarn);
  set("runtime_error", "motor_stall", Severity::kError);
  set("runtime_error", "loop_error", Severity::kError);
  set("runtime_error", "amps_limit_active", Severity::kWarn);
  set("runtime_error", "amps_trigger_activated", Severity::kWarn);
  set("runtime_error", "safety_stop_active", Severity::kNone);
  set("runtime_error", "forward_limit_triggered", Severity::kNone);
  set("runtime_error", "reverse_limit_triggered", Severity::kNone);
  for (const char * flag : kDriverFlags) {
    set("driver", flag, Severity::kError);
  }
  for (const char * flag : kPlatformFlags) {
    set("platform", flag, Severity::kError);
  }
  set("platform", "driver_state_stale", Severity::kError);
  set("driver", "state_missing", Severity::kError);
  set("battery", "state_stale", Severity::kError);
  set("computer", "status_stale", Severity::kError);
  for (const char * health : kBatteryHealth) {
    set("battery", health, std::string(health) == "dead" ? Severity::kCritical : Severity::kError);
  }
}

void Catalogue::apply(const nlohmann::json & catalogue_config) {
  if (!catalogue_config.is_object()) {
    throw std::invalid_argument("Invalid catalogue: expected groups holding flag severities");
  }
  for (const auto & group : catalogue_config.items()) {
    const std::string group_key = "catalogue." + group.key();
    // A group is known when a default exists under its name.
    const std::string prefix = group.key() + ".";
    bool known_group = false;
    for (const auto & entry : severities_) {
      if (entry.first.compare(0, prefix.size(), prefix) == 0) {
        known_group = true;
        break;
      }
    }
    if (!known_group) {
      throw std::invalid_argument("Unknown catalogue group: " + group_key);
    }
    if (!group.value().is_object()) {
      throw std::invalid_argument("Invalid catalogue group " + group_key + ": expected flag severities");
    }
    for (const auto & flag : group.value().items()) {
      const std::string key = group.key() + "." + flag.key();
      auto it = severities_.find(key);
      if (it == severities_.end()) {
        throw std::invalid_argument("Unknown catalogue flag: catalogue." + key);
      }
      it->second = parse_severity("catalogue." + key, flag.value());
    }
  }
}

Severity Catalogue::severity(const std::string & key) const {
  auto it = severities_.find(key);
  return it == severities_.end() ? Severity::kNone : it->second;
}

}  // namespace ros2_medkit_husarion_ugv
