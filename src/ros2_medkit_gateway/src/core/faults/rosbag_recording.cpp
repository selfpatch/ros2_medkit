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

#include "ros2_medkit_gateway/core/faults/rosbag_recording.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <set>
#include <string_view>

#include <nlohmann/json.hpp>

#include "ros2_medkit_gateway/core/faults/fault_scope.hpp"
#include "ros2_medkit_gateway/core/managers/fault_manager.hpp"

namespace ros2_medkit_gateway {
namespace faults {

namespace {

constexpr std::uintmax_t kMaxManifestBytes = 8 * 1024 * 1024;

/// Digits only, no sign, no overflow.
std::optional<uint64_t> parse_decimal(std::string_view text) {
  if (text.empty() || text.size() > 19) {
    return std::nullopt;
  }
  uint64_t value = 0;
  for (const char c : text) {
    if (c < '0' || c > '9') {
      return std::nullopt;
    }
    value = value * 10 + static_cast<uint64_t>(c - '0');
  }
  return value;
}

/// A link is not a file of the recording: it is never followed.
bool is_plain_file(const std::filesystem::path & path) {
  std::error_code ec;
  return std::filesystem::is_regular_file(std::filesystem::symlink_status(path, ec));
}

}  // namespace

bool scope_holds_fault_manager(const FaultManager & fault_manager, const std::set<std::string> & scope) {
  const std::string fqn = fault_manager.fault_manager_fqn();
  return !fqn.empty() && scope.count(fqn) != 0;
}

RecordingScope recording_scope(FaultManager & fault_manager, const std::vector<std::string> & fault_codes,
                               const std::set<std::string> & scope, std::vector<std::string> * in_scope_codes) {
  if (scope_holds_fault_manager(fault_manager, scope)) {
    if (in_scope_codes != nullptr) {
      in_scope_codes->insert(in_scope_codes->end(), fault_codes.begin(), fault_codes.end());
    }
    return RecordingScope::kInScope;
  }
  bool unanswered = false;
  bool in_scope = false;
  for (const auto & code : fault_codes) {
    const auto fault = fault_manager.get_fault(code, "");
    // The list's rule, or the rule by which GET {entity}/faults/{code} advertises the download.
    if (fault.success && (fault_reported_by_any(fault.data, scope) || fault_in_source_scope(fault.data, scope))) {
      if (in_scope_codes == nullptr) {
        return RecordingScope::kInScope;
      }
      in_scope_codes->push_back(code);
      in_scope = true;
      continue;
    }
    if (!fault.success && fault.failure == FaultFailure::Unavailable) {
      unanswered = true;  // a later fault can still put the recording in scope
    }
  }
  if (in_scope) {
    return RecordingScope::kInScope;
  }
  return unanswered ? RecordingScope::kUnavailable : RecordingScope::kNotInScope;
}

FaultResult list_entity_rosbags(FaultManager & fault_manager, const std::vector<std::string> & source_filters) {
  const std::set<std::string> scope(source_filters.begin(), source_filters.end());
  if (scope_holds_fault_manager(fault_manager, scope)) {
    return fault_manager.list_rosbags("", true);
  }
  nlohmann::json rows = nlohmann::json::array();
  nlohmann::json unavailable = nlohmann::json::array();
  for (const auto & source_filter : source_filters) {
    auto listed = fault_manager.list_rosbags(source_filter, false);
    if (!listed.success) {
      return listed;
    }
    if (listed.data.contains("rosbags") && listed.data["rosbags"].is_array()) {
      for (auto & row : listed.data["rosbags"]) {
        rows.push_back(std::move(row));
      }
    }
    if (listed.data.contains(kUnavailableRecordingIds) && listed.data[kUnavailableRecordingIds].is_array()) {
      for (auto & id : listed.data[kUnavailableRecordingIds]) {
        unavailable.push_back(std::move(id));
      }
    }
  }
  FaultResult merged;
  merged.success = true;
  merged.data = {{"rosbags", std::move(rows)}, {kUnavailableRecordingIds, std::move(unavailable)}};
  return merged;
}

std::vector<std::string> unavailable_recordings(const FaultResult & listed) {
  std::vector<std::string> ids;
  if (listed.data.contains(kUnavailableRecordingIds) && listed.data[kUnavailableRecordingIds].is_array()) {
    std::set<std::string> seen;
    for (const auto & id : listed.data[kUnavailableRecordingIds]) {
      if (id.is_string() && seen.insert(id.get<std::string>()).second) {
        ids.push_back(id.get<std::string>());
      }
    }
  }
  return ids;
}

bool recording_has_manifest(const std::string & recording_path) {
  return is_plain_file(std::filesystem::path(recording_path) / kRecordingManifestFile);
}

std::optional<std::string> read_recording_manifest(const std::string & recording_path) {
  const auto manifest_path = std::filesystem::path(recording_path) / kRecordingManifestFile;
  if (!is_plain_file(manifest_path)) {
    return std::nullopt;
  }
  std::error_code ec;
  const auto size = std::filesystem::file_size(manifest_path, ec);
  if (ec || size > kMaxManifestBytes) {
    return std::nullopt;
  }
  std::ifstream file(manifest_path, std::ios::binary);
  if (!file.is_open()) {
    return std::nullopt;
  }
  std::string text(static_cast<std::size_t>(size), '\0');
  file.read(text.data(), static_cast<std::streamsize>(text.size()));
  if (static_cast<std::size_t>(file.gcount()) != text.size()) {
    return std::nullopt;
  }
  return text;
}

std::optional<std::size_t> parse_recording_file_index(const std::string & text) {
  if (text.size() > 9) {
    return std::nullopt;
  }
  const auto value = parse_decimal(text);
  if (!value) {
    return std::nullopt;
  }
  return static_cast<std::size_t>(*value);
}

std::optional<std::string> recording_file_path(const std::string & recording_path, const std::string & manifest_text,
                                               std::size_t index) {
  const auto manifest = nlohmann::json::parse(manifest_text, nullptr, false);
  if (manifest.is_discarded() || !manifest.is_object()) {
    return std::nullopt;
  }
  if (!manifest.contains("files") || !manifest["files"].is_array() || index >= manifest["files"].size()) {
    return std::nullopt;
  }
  const auto & entry = manifest["files"][index];
  if (!entry.is_object() || !entry.contains("name") || !entry["name"].is_string()) {
    return std::nullopt;
  }
  const std::string name = entry["name"].get<std::string>();
  // A plain file name only: the manifest must not be able to point outside its directory.
  const std::filesystem::path as_path(name);
  if (name.empty() || name == "." || name == ".." || as_path.filename().string() != name ||
      name.find('\\') != std::string::npos) {
    return std::nullopt;
  }
  const auto file_path = std::filesystem::path(recording_path) / name;
  if (!is_plain_file(file_path)) {
    return std::nullopt;
  }
  return file_path.string();
}

std::vector<AttachedRecord> attached_records(const nlohmann::json & rosbag) {
  std::vector<AttachedRecord> records;
  const auto codes = rosbag.find("fault_codes");
  if (codes == rosbag.end() || !codes->is_array()) {
    return records;
  }
  // `owners` runs parallel to `fault_codes`. A fault manager that predates owners
  // sends none, and every record it holds is shared, so the code alone names it.
  const auto owners = rosbag.find("owners");
  const bool has_owners = owners != rosbag.end() && owners->is_array() && owners->size() == codes->size();
  records.reserve(codes->size());
  for (std::size_t i = 0; i < codes->size(); ++i) {
    const auto & code = (*codes)[i];
    if (!code.is_string()) {
      continue;
    }
    std::string owner;
    if (has_owners && (*owners)[i].is_string()) {
      owner = (*owners)[i].get<std::string>();
    }
    records.push_back(AttachedRecord{code.get<std::string>(), std::move(owner)});
  }
  return records;
}

bool attached_record_in_scope(const std::vector<AttachedRecord> & records, const nlohmann::json & faults,
                              const std::set<std::string> & scope, std::vector<std::string> * in_scope_codes) {
  if (!faults.is_array()) {
    return false;
  }
  bool found = false;
  for (const auto & fault : faults) {
    if (!fault.is_object() || !fault_in_source_scope(fault, scope)) {
      continue;
    }
    const std::string code = fault.value("fault_code", std::string{});
    const std::string owner = stored_owner(fault);
    if (std::any_of(records.begin(), records.end(), [&](const AttachedRecord & record) {
          return record.fault_code == code && (record.owner.empty() || record.owner == owner);
        })) {
      if (in_scope_codes == nullptr) {
        return true;
      }
      found = true;
      if (std::find(in_scope_codes->begin(), in_scope_codes->end(), code) == in_scope_codes->end()) {
        in_scope_codes->push_back(code);
      }
    }
  }
  return found;
}

RecordingScope attached_recording_scope(FaultManager & fault_manager, const nlohmann::json & rosbag,
                                        const std::set<std::string> & scope,
                                        std::vector<std::string> * in_scope_codes) {
  const auto records = attached_records(rosbag);
  if (scope_holds_fault_manager(fault_manager, scope)) {
    if (in_scope_codes != nullptr) {
      for (const auto & record : records) {
        if (std::find(in_scope_codes->begin(), in_scope_codes->end(), record.fault_code) == in_scope_codes->end()) {
          in_scope_codes->push_back(record.fault_code);
        }
      }
    }
    return RecordingScope::kInScope;
  }
  // Every status and muted records: a recording outlives its record's active state.
  const auto held = fault_manager.list_faults("", /*include_prefailed=*/true, /*include_confirmed=*/true,
                                              /*include_cleared=*/true, /*include_healed=*/true,
                                              /*include_muted=*/true);
  if (!held.success) {
    return RecordingScope::kUnavailable;
  }
  return attached_record_in_scope(records, held.data.value("faults", nlohmann::json::array()), scope, in_scope_codes)
             ? RecordingScope::kInScope
             : RecordingScope::kNotInScope;
}

RecordingLookup find_recording(FaultManager & fault_manager, const std::string & recording_id,
                               const std::vector<std::string> & source_filters, bool all_scope_codes) {
  RecordingLookup lookup;

  const auto rosbag = fault_manager.get_rosbag(recording_id);
  if (!rosbag.success && rosbag.failure == FaultFailure::Unavailable) {
    return lookup;
  }

  if (rosbag.success) {
    const std::string resolved = rosbag.data.value("recording_id", std::string{});
    if (resolved.empty() || !rosbag.data.contains("file_path") || !rosbag.data["file_path"].is_string()) {
      lookup.status = RecordingLookupStatus::kNotInEntity;
      return lookup;
    }
    if (resolved != recording_id) {
      // The fault manager found no recording under this id and fell back to reading it
      // as a fault code. These routes take a recording id only.
      lookup.status = RecordingLookupStatus::kNotFound;
      return lookup;
    }

    // The recording is the entity's when one of the records it is attached to is in scope.
    // Every status and muted records: a recording outlives its record's active state.
    const std::set<std::string> scope(source_filters.begin(), source_filters.end());
    switch (attached_recording_scope(fault_manager, rosbag.data, scope,
                                     all_scope_codes ? &lookup.scope_fault_codes : nullptr)) {
      case RecordingScope::kInScope:
        break;
      case RecordingScope::kNotInScope:
        lookup.status = RecordingLookupStatus::kNotInEntity;
        return lookup;
      case RecordingScope::kUnavailable:
      default:
        return lookup;
    }
    lookup.status = RecordingLookupStatus::kFound;
    lookup.path = rosbag.data["file_path"].get<std::string>();
    return lookup;
  }

  // Declined. That covers "no such recording" and also a store that could not be read,
  // and the answer does not say which. A complete listing settles it.
  if (source_filters.empty()) {
    // Nothing to list, so nothing proves the recording absent. An entity with no source
    // owns no recording either way.
    lookup.status = RecordingLookupStatus::kNotInEntity;
    return lookup;
  }
  const auto listed = list_entity_rosbags(fault_manager, source_filters);
  if (!listed.success) {
    return lookup;
  }
  // Stored, but its directory cannot be looked up now: the listing does not settle it.
  const auto unavailable = unavailable_recordings(listed);
  if (std::find(unavailable.begin(), unavailable.end(), recording_id) != unavailable.end()) {
    return lookup;
  }
  if (listed.data.contains("rosbags") && listed.data["rosbags"].is_array()) {
    for (const auto & row : listed.data["rosbags"]) {
      if (row.is_object() && row.value("recording_id", std::string{}) == recording_id) {
        return lookup;
      }
    }
  }
  lookup.status = RecordingLookupStatus::kNotFound;
  return lookup;
}

}  // namespace faults
}  // namespace ros2_medkit_gateway
