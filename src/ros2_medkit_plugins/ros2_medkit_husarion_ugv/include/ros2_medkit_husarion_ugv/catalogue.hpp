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

#include <map>
#include <string>

#include <nlohmann/json.hpp>

namespace ros2_medkit_husarion_ugv {

/// How a flag is reported. kNone keeps the flag as data only.
enum class Severity { kNone, kInfo, kWarn, kError, kCritical };

/// Parses "critical|error|warn|info|none". Throws std::invalid_argument naming
/// `key` when the value is anything else.
Severity parse_severity(const std::string & key, const nlohmann::json & value);

/// The flag groups of a driver message, and the battery health states.
/// A flag is addressed as "<group>.<name>", for example "fault_flag.overheat".
class Catalogue {
 public:
  /// The defaults of the plugin.
  Catalogue();

  /// Applies the "catalogue" object of the plugin configuration: groups holding
  /// flag names holding severities. Throws std::invalid_argument naming the full
  /// key ("catalogue.fault_flag.overheating") on an unknown group, flag or severity.
  void apply(const nlohmann::json & catalogue_config);

  /// Severity of "<group>.<name>". Unknown keys are a programming error and
  /// answer kNone.
  Severity severity(const std::string & key) const;

 private:
  std::map<std::string, Severity> severities_;
};

/// Flag names per group, in the order of the message definitions.
extern const char * const kFaultFlags[8];
extern const char * const kScriptFlags[3];
extern const char * const kRuntimeErrors[7];
extern const char * const kDriverFlags[4];
extern const char * const kPlatformFlags[3];

}  // namespace ros2_medkit_husarion_ugv
