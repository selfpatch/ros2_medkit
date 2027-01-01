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

#include <chrono>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/faults/fault_types.hpp"

namespace ros2_medkit_gateway {

/// Port for the services provided by the ros2_medkit_fault_manager
/// package. The transport wraps `rclcpp::Client<ros2_medkit_msgs::srv::*>`,
/// converts message types to JSON internally, and returns the neutral
/// FaultResult / FaultWithEnvJsonResult structs already filled.
class FaultServiceTransport {
 public:
  FaultServiceTransport() = default;
  FaultServiceTransport(const FaultServiceTransport &) = delete;
  FaultServiceTransport & operator=(const FaultServiceTransport &) = delete;
  FaultServiceTransport(FaultServiceTransport &&) = delete;
  FaultServiceTransport & operator=(FaultServiceTransport &&) = delete;
  virtual ~FaultServiceTransport() = default;

  virtual FaultResult report_fault(const std::string & fault_code, uint8_t severity, const std::string & description,
                                   const std::string & source_id) = 0;

  virtual FaultResult list_faults(const std::string & source_id, bool include_prefailed, bool include_confirmed,
                                  bool include_cleared, bool include_healed, bool include_muted,
                                  bool include_clusters) = 0;

  /// One fault record with its environment data. `source_id` names the source
  /// that owns the record and is sent in the request, so the fault manager
  /// resolves the record rather than the gateway filtering an arbitrary one.
  virtual FaultWithEnvJsonResult get_fault_with_env(const std::string & fault_code, const std::string & source_id) = 0;

  virtual FaultResult get_fault(const std::string & fault_code, const std::string & source_id) = 0;

  /// Clear one fault record, addressed by `fault_code` and the `source_id` of
  /// the source that owns it. An empty `source_id` is unscoped and the fault
  /// manager refuses it when several records carry the code.
  /// `skip_correlation_auto_clear`, when true, asks the fault manager to NOT
  /// cascade-clear correlated symptom fault codes. Per-entity DELETE routes
  /// set this to true so the clear cannot reach faults reported by apps
  /// outside the addressed entity via the correlation graph.
  virtual FaultResult clear_fault(const std::string & fault_code, const std::string & source_id,
                                  bool skip_correlation_auto_clear = false) = 0;

  virtual FaultResult get_snapshots(const std::string & fault_code, const std::string & source_id,
                                    const std::string & topic) = 0;

  /// Rosbag info for one recording, or for one fault record when `id` is a
  /// fault code. `source_id` names the record's owner and scopes the fault-code
  /// lookup only. The recording-id path ignores it.
  virtual FaultResult get_rosbag(const std::string & id, const std::string & source_id) = 0;

  /// The rosbag rows of faults that @p entity_fqn reported, each with its recording's `priority`.
  /// With @p all_recordings, every stored row; @p entity_fqn is then ignored.
  virtual FaultResult list_rosbags(const std::string & entity_fqn, bool all_recordings) = 0;

  /// Delete one recording once every linked fault is CLEARED or HEALED. @p scope_fault_codes are the
  /// recording's linked codes that put it in the caller's scope; none of them still linked answers kNotFound.
  /// The default answers kUnavailable, so a transport without the service builds and its DELETE answers 503.
  virtual RosbagDeleteResult delete_rosbag(const std::string & /*recording_id*/,
                                           const std::vector<std::string> & /*scope_fault_codes*/) {
    RosbagDeleteResult result;
    result.error_message = "This fault manager transport does not delete recordings";
    return result;
  }

  /// FQN of the fault manager node these services belong to, for example `/fault_manager`.
  virtual std::string fault_manager_fqn() const = 0;

  virtual bool wait_for_services(std::chrono::duration<double> timeout) = 0;

  virtual bool is_available() const = 0;

  /// Optional health extension. Transports without a status service omit it.
  virtual std::optional<json> storage_status() {
    return std::nullopt;
  }

  /// Whether this transport serves rosbag files (`get_rosbag`, `list_rosbags`). The bulk-data
  /// `rosbags` category is listed only when it does. A host whose fault manager records no
  /// rosbags overrides it to return false.
  virtual bool serves_rosbags() const {
    return true;
  }
};

}  // namespace ros2_medkit_gateway
