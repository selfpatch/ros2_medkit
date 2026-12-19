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

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "ros2_medkit_gateway/core/faults/fault_types.hpp"

#include <nlohmann/json.hpp>

namespace ros2_medkit_gateway {

class FaultManager;

namespace faults {

/// File the fault manager writes into a closed recording directory.
inline constexpr const char * kRecordingManifestFile = "manifest.json";

/// Whether the recording directory at @p recording_path carries a manifest.
bool recording_has_manifest(const std::string & recording_path);

/// The bytes of the recording's `manifest.json`, or std::nullopt when it is absent,
/// unreadable or larger than a manifest can be.
std::optional<std::string> read_recording_manifest(const std::string & recording_path);

/// A decimal index into the manifest's `files`: digits only.
std::optional<std::size_t> parse_recording_file_index(const std::string & text);

/// Path of storage file `files[index]` of @p manifest_text inside @p recording_path.
///
/// The name comes from the manifest and must be a plain file name that exists in the
/// directory. std::nullopt for a manifest that cannot be read that way, an index past
/// the list, or a file missing on disk.
std::optional<std::string> recording_file_path(const std::string & recording_path, const std::string & manifest_text,
                                               std::size_t index);

/// Whether @p scope holds the fault manager's own FQN. That entity lists and downloads every recording.
bool scope_holds_fault_manager(const FaultManager & fault_manager, const std::set<std::string> & scope);

enum class RecordingScope {
  kInScope,
  kNotInScope,
  /// No attached fault matched, and at least one fault read got no answer.
  kUnavailable,
};

/// Whether a recording attached to @p fault_codes downloads under an entity whose fault sources are
/// @p scope. In scope when the scope holds the fault manager's FQN, or when an attached fault passes the
/// list's rule (fault_reported_by_any()) or the fault route's rule (fault_in_source_scope()): every URL
/// the list or a fault route shows downloads, and nothing else. Every rosbag route uses it.
/// With @p in_scope_codes, every code is checked and each one that puts the recording in scope is appended
/// there: every code when the scope holds the fault manager's FQN.
RecordingScope recording_scope(FaultManager & fault_manager, const std::vector<std::string> & fault_codes,
                               const std::set<std::string> & scope,
                               std::vector<std::string> * in_scope_codes = nullptr);

/// Key of the ids of the recordings a listing left out although their rows are stored.
inline constexpr const char * kUnavailableRecordingIds = "unavailable_recording_ids";

/// The rosbag rows of an entity whose fault sources are @p source_filters, as
/// `{"rosbags": [...], "unavailable_recording_ids": [...]}`. The second array names the recordings the fault
/// manager left out because their directory cannot be looked up now. One list call with all_recordings when the
/// filters hold the fault manager's FQN, else one call per filter. The first failed call is returned as it is.
FaultResult list_entity_rosbags(FaultManager & fault_manager, const std::vector<std::string> & source_filters);

/// The ids of a list_entity_rosbags() result's `unavailable_recording_ids`, each once, in list order.
std::vector<std::string> unavailable_recordings(const FaultResult & listed);

enum class RecordingLookupStatus {
  /// The recording exists and recording_scope() puts it in the entity's scope.
  kFound,
  /// The fault manager answered and holds no recording with this id.
  kNotFound,
  /// The recording exists, but not for this entity.
  kNotInEntity,
  /// The fault manager did not give an answer that settles the question.
  kUnavailable,
};

struct RecordingLookup {
  RecordingLookupStatus status{RecordingLookupStatus::kUnavailable};
  /// Recording directory. Set when status is kFound.
  std::string path;
  /// With kFound and all_scope_codes: the attached fault codes that put the recording in the entity's scope.
  std::vector<std::string> scope_fault_codes;
};

/// One fault record a recording is attached to.
struct AttachedRecord {
  std::string fault_code;
  /// The record's owner. Empty when the answer names no owners.
  std::string owner;
};

/// The records a GetRosbag answer says its recording is attached to: `fault_codes`,
/// each with the owner `owners` gives beside it.
std::vector<AttachedRecord> attached_records(const nlohmann::json & rosbag);

/// True when a record of @p faults (a ListFaults `faults` array) in @p scope is one of
/// @p records: same code and same owner (`stored_owner`). An attached record with no
/// owner matches every record of its code. With @p in_scope_codes, every record is
/// checked and the code of each one in scope is appended there once.
bool attached_record_in_scope(const std::vector<AttachedRecord> & records, const nlohmann::json & faults,
                              const std::set<std::string> & scope,
                              std::vector<std::string> * in_scope_codes = nullptr);

/// Whether the recording a GetRosbag answer @p rosbag describes is in the scope of an entity whose
/// fault sources are @p scope: the scope holds the fault manager's FQN, or one of the records it is
/// attached to (attached_records()) is in scope (attached_record_in_scope() against every record,
/// every status, muted included). kUnavailable when the fault list cannot be read. With
/// @p in_scope_codes, the codes of the attached records in scope are appended there (every
/// attached code when the scope holds the fault manager's FQN).
RecordingScope attached_recording_scope(FaultManager & fault_manager, const nlohmann::json & rosbag,
                                        const std::set<std::string> & scope,
                                        std::vector<std::string> * in_scope_codes = nullptr);

/// Resolve @p recording_id for an entity whose fault sources are @p source_filters.
///
/// The id names a recording only, never a fault code. kNotFound is returned only on
/// positive evidence: the fault manager resolved the id to no recording, or it
/// declined the id and a complete listing of the entity's recordings neither carries it
/// nor names it as left out. Anything short of that is kUnavailable. With @p all_scope_codes, a found recording
/// carries every attached code that puts it in scope (attached_recording_scope() with in_scope_codes).
RecordingLookup find_recording(FaultManager & fault_manager, const std::string & recording_id,
                               const std::vector<std::string> & source_filters, bool all_scope_codes = false);

}  // namespace faults
}  // namespace ros2_medkit_gateway
