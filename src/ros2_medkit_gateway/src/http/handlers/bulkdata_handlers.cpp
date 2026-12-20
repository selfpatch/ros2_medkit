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

#include "ros2_medkit_gateway/core/http/handlers/bulkdata_handlers.hpp"

#include "ros2_medkit_gateway/core/faults/rosbag_recording.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include "ros2_medkit_gateway/core/http/entity_path_utils.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/http_utils.hpp"
#include "ros2_medkit_gateway/core/managers/bulk_data_store.hpp"
#include "ros2_medkit_gateway/core/managers/fault_manager.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/dto/bulkdata.hpp"
#include "ros2_medkit_gateway/dto/entities.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"

using json = nlohmann::json;

namespace ros2_medkit_gateway {
namespace handlers {

namespace {

/// Resolve the entity_id from the typed request. Bulk-data routes embed the
/// entity reference in the URL path; the registered route patterns capture
/// the entity id as group 1 (single-entity) or group 2 (nested subarea /
/// subcomponent). `parse_entity_path` walks the registered regex catalogue
/// and yields a normalised `EntityPathInfo` so both shapes resolve through
/// one helper. Returning an `ErrorInfo` keeps the failure surface aligned
/// with the legacy handler's "Invalid entity path" 400.
tl::expected<EntityPathInfo, ErrorInfo> parse_path(const http::TypedRequest & req) {
  auto info = parse_entity_path(req.path());
  if (!info) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Invalid entity path"));
  }
  return *info;
}

/// A regular file that is not a symlink. A link inside a bag could point at any file on the host.
bool is_plain_file(const std::filesystem::path & path) {
  std::error_code ec;
  return std::filesystem::symlink_status(path, ec).type() == std::filesystem::file_type::regular && !ec;
}

/// @p bag_path normalised, without a trailing slash. The fault manager normalises the same way.
std::filesystem::path normalized_bag_dir(const std::string & bag_path) {
  std::filesystem::path bag = std::filesystem::path(bag_path).lexically_normal();
  if (!bag.has_filename()) {
    bag = bag.parent_path();
  }
  return bag;
}

/// rosbag2_bagfile_information.relative_file_paths from <bag>/metadata.yaml. nullopt when the
/// file is missing, a symlink, unreadable, or not that shape. The fault manager reads the field
/// the same way (core/rosbag_served_size.cpp).
std::optional<std::vector<std::string>> rosbag_relative_file_paths(const std::string & bag_path) {
  const std::filesystem::path metadata_path = normalized_bag_dir(bag_path) / "metadata.yaml";
  if (!is_plain_file(metadata_path)) {
    return std::nullopt;
  }
  try {
    const YAML::Node root = YAML::LoadFile(metadata_path.string());
    if (!root.IsMap()) {
      return std::nullopt;
    }
    const YAML::Node info = root["rosbag2_bagfile_information"];
    if (!info || !info.IsMap()) {
      return std::nullopt;
    }
    const YAML::Node paths = info["relative_file_paths"];
    if (!paths || !paths.IsSequence()) {
      return std::nullopt;
    }
    std::vector<std::string> names;
    names.reserve(paths.size());
    for (const auto & entry : paths) {
      if (!entry.IsScalar()) {
        return std::nullopt;
      }
      names.push_back(entry.as<std::string>());
    }
    return names;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

/// @p relative_name inside @p bag_path when it is a direct child with a .db3 or .mcap extension.
/// An absolute or `..` name would otherwise pick any file on the host. Lexical only; callers
/// check the file with is_plain_file().
std::optional<std::filesystem::path> rosbag_named_storage_file(const std::string & bag_path,
                                                               const std::string & relative_name) {
  const std::filesystem::path bag = normalized_bag_dir(bag_path);
  std::filesystem::path named = (bag / relative_name).lexically_normal();
  if (named.parent_path() != bag) {
    return std::nullopt;
  }
  const std::string ext = named.extension().string();
  if (ext != ".db3" && ext != ".mcap") {
    return std::nullopt;
  }
  return named;
}

/// The first regular ``.db3`` or ``.mcap`` @p dir yields, in directory order.
/// Empty when there is none or the directory cannot be walked.
std::string first_storage_file_in(const std::string & dir) {
  std::error_code ec;
  std::filesystem::directory_iterator it(dir, ec);
  if (ec) {
    return "";
  }
  for (const std::filesystem::directory_iterator end; it != end; it.increment(ec)) {
    if (ec) {
      return "";
    }
    if (!is_plain_file(it->path())) {
      continue;
    }
    const auto ext = it->path().extension().string();
    if (ext == ".db3" || ext == ".mcap") {
      return it->path().string();
    }
  }
  return "";
}

}  // namespace

BulkDataHandlers::BulkDataHandlers(HandlerContext & ctx) : ctx_(ctx) {
}

std::string BulkDataHandlers::get_rosbag_mimetype(const std::string & format) {
  if (format == "mcap") {
    return "application/x-mcap";
  } else if (format == "sqlite3" || format == "db3") {
    return "application/x-sqlite3";
  }
  return "application/octet-stream";
}

std::vector<std::string> BulkDataHandlers::download_media_types() {
  // The first three are the complete range of get_rosbag_mimetype() directly
  // above - add a branch there and this list needs the type it returns. The
  // catch-all covers the store-backed categories, whose type is client-supplied
  // at upload and therefore not enumerable here; see the header for why the
  // route declares both halves rather than picking one.
  return {"application/x-mcap", "application/x-sqlite3", "application/octet-stream", "*/*"};
}

std::string BulkDataHandlers::resolve_rosbag_file_path(const std::string & path) {
  return detail::rosbag_storage(path).served_file;
}

std::vector<std::string> BulkDataHandlers::get_source_filters(const EntityInfo & entity) const {
  return detail::compute_bulkdata_source_filters(ctx_.services().entity_cache(), entity);
}

namespace detail {

std::string rosbag_recording_id(const std::string & file_path) {
  std::filesystem::path p(file_path);
  if (!p.has_filename()) {
    p = p.parent_path();  // tolerate a trailing slash
  }
  return p.filename().string();
}

RosbagStorage rosbag_storage(const std::string & bag_path) {
  // Only the std::error_code overloads: this runs once per listing row, and a
  // throw fails the whole listing for one unreadable bag.
  RosbagStorage storage;
  std::error_code ec;

  // A bare storage file is one storage file and has no metadata.yaml to ask.
  if (std::filesystem::is_regular_file(bag_path, ec) && !ec) {
    storage.served_file = bag_path;
    storage.file_count = 1;
    return storage;
  }
  if (!std::filesystem::is_directory(bag_path, ec) || ec) {
    return storage;
  }

  // Metadata that names files decides alone. The served file is the first name,
  // where the recording starts. When that file is missing or the name is not
  // followable, nothing is served: a later segment or a stray beside it is not
  // the start of the recording, and the response could not say which file it is.
  if (const auto names = rosbag_relative_file_paths(bag_path); names && !names->empty()) {
    storage.file_count = names->size();
    if (const auto named = rosbag_named_storage_file(bag_path, names->front()); named && is_plain_file(*named)) {
      storage.served_file = named->string();
    }
    return storage;
  }

  // No metadata, unreadable metadata or an empty list: the bag does not say what
  // it holds, so directory order picks the file and the count stays unknown.
  storage.served_file = first_storage_file_in(bag_path);
  return storage;
}

std::optional<uint64_t> rosbag_served_bytes(const RosbagStorage & storage) {
  // Measured here only for a recording held in one storage file. A split keeps
  // the row's figure, the fault manager's sum of the same named files.
  if (storage.file_count != std::size_t{1} || storage.served_file.empty()) {
    return std::nullopt;
  }
  std::error_code ec;
  const auto size = std::filesystem::file_size(storage.served_file, ec);
  if (ec) {
    return std::nullopt;
  }
  return static_cast<uint64_t>(size);
}

std::optional<uint64_t> rosbag_served_bytes(const std::string & bag_path) {
  return rosbag_served_bytes(rosbag_storage(bag_path));
}

std::vector<std::string> rosbag_attached_fault_codes(const nlohmann::json & rosbag_data,
                                                     const std::string & requested_id) {
  if (rosbag_data.contains("fault_codes") && rosbag_data["fault_codes"].is_array()) {
    // Element by element rather than get<vector<string>>(): the array is built
    // from a ROS string vector today and cannot hold anything else, but this
    // function exists to tolerate a peer that predates the field, and a
    // whole-array conversion throws on the first non-string it meets.
    std::vector<std::string> codes;
    for (const auto & code : rosbag_data["fault_codes"]) {
      if (code.is_string()) {
        codes.push_back(code.get<std::string>());
      }
    }
    if (!codes.empty()) {
      return codes;
    }
  }
  // No list on the wire: a peer that predates the field, where the addressed id
  // was the fault code itself. Authorizing against it reproduces the old check.
  return {requested_id};
}

bool rosbag_resolved_by_fault_code(const nlohmann::json & rosbag_data, const std::string & requested_id) {
  const std::string resolved = rosbag_data.value("recording_id", "");
  // An absent id means a peer that predates the field; it answers by fault code
  // only, and the attached-codes fallback already reduces to the old check there.
  return !resolved.empty() && resolved != requested_id;
}

std::string row_recording_id(const nlohmann::json & row) {
  const auto id = row.value("recording_id", "");
  return id.empty() ? rosbag_recording_id(row.value("file_path", "")) : id;
}

std::set<std::string> ambiguous_rosbag_ids(const std::vector<nlohmann::json> & rows) {
  std::unordered_map<std::string, std::string> path_by_id;
  std::set<std::string> ambiguous;
  for (const auto & row : rows) {
    const auto id = row_recording_id(row);
    if (id.empty()) {
      continue;
    }
    const auto path = row.value("file_path", "");
    const auto [first, inserted] = path_by_id.emplace(id, path);
    if (!inserted && first->second != path) {
      ambiguous.insert(id);
    }
  }
  return ambiguous;
}

std::vector<dto::BulkDataDescriptor>
fold_rosbag_rows_into_descriptors(const std::vector<nlohmann::json> & rows,
                                  const std::unordered_map<std::string, nlohmann::json> & faults_by_code,
                                  const std::set<std::string> * ambiguous_ids) {
  const auto computed_ambiguous = ambiguous_ids ? std::set<std::string>{} : ambiguous_rosbag_ids(rows);
  const auto & ambiguous = ambiguous_ids ? *ambiguous_ids : computed_ambiguous;
  struct RecordingEntry {
    std::string recording_id;
    std::string format;
    uint64_t size_bytes{0};
    std::optional<std::size_t> storage_files;
    double duration_sec{0.0};
    int64_t created_at_ns{0};
    int64_t priority{0};
    bool deletable{false};
    bool manifest{false};
    std::vector<std::string> fault_codes;
  };
  std::vector<RecordingEntry> recordings;
  std::unordered_map<std::string, size_t> index_by_recording;

  for (const auto & row : rows) {
    // The fault manager supplies the recording id; falling back to the path
    // basename covers a peer or a replay predating that field.
    const auto recording_id = row_recording_id(row);
    if (recording_id.empty() || ambiguous.count(recording_id) != 0) {
      continue;  // nothing addressable - a row with neither id nor path
    }

    const std::string fault_code = row.value("fault_code", "");
    // The recording's own timestamp. Taking it from the fault gave every recording
    // of one fault the same date - and this change is what lets a fault hold more
    // than one, so the date is exactly what tells the occurrences apart. An
    // acknowledged fault is missing from the default fault listing entirely, which
    // dated its recordings 1970 while the rows were still served. Fall back to the
    // fault only for a row that predates the field.
    int64_t created_at_ns = row.value("created_at_ns", int64_t{0});
    if (created_at_ns == 0) {
      if (auto it = faults_by_code.find(fault_code); it != faults_by_code.end()) {
        const double first_occurred = it->second.value("first_occurred", 0.0);
        created_at_ns = static_cast<int64_t>(first_occurred * 1'000'000'000);
      }
    }

    if (auto found = index_by_recording.find(recording_id); found != index_by_recording.end()) {
      auto & entry = recordings[found->second];
      entry.fault_codes.push_back(fault_code);
      // Rows of one burst carry the same recording timestamp, so this only decides
      // anything on the fallback path, where each row is dated by its own fault.
      if (created_at_ns != 0 && (entry.created_at_ns == 0 || created_at_ns < entry.created_at_ns)) {
        entry.created_at_ns = created_at_ns;
      }
      continue;
    }

    RecordingEntry entry;
    entry.recording_id = recording_id;
    // Default to sqlite3 (the historical FaultManager default) when a bag predates
    // the persisted format field; the per-bag metadata normally carries the real one.
    entry.format = row.value("format", "sqlite3");
    // One metadata read per row gives the served size and the file count. Without a
    // single served file the row's own figure stands.
    const auto storage = rosbag_storage(row.value("file_path", ""));
    entry.size_bytes = rosbag_served_bytes(storage).value_or(row.value("size_bytes", uint64_t{0}));
    entry.storage_files = storage.file_count;
    entry.duration_sec = row.value("duration_sec", 0.0);
    entry.created_at_ns = created_at_ns;
    // The fault manager repeats the recording's priority and delete eligibility on each of its rows.
    entry.priority = row.value("priority", int64_t{0});
    entry.deletable = row.value("deletable", false);
    entry.manifest = row.value("manifest", false);
    entry.fault_codes.push_back(fault_code);
    index_by_recording.emplace(recording_id, recordings.size());
    recordings.push_back(std::move(entry));
  }

  std::vector<dto::BulkDataDescriptor> descriptors;
  descriptors.reserve(recordings.size());
  for (auto & entry : recordings) {
    std::sort(entry.fault_codes.begin(), entry.fault_codes.end());
    entry.fault_codes.erase(std::unique(entry.fault_codes.begin(), entry.fault_codes.end()), entry.fault_codes.end());

    dto::BulkDataDescriptor descriptor;
    descriptor.id = entry.recording_id;
    descriptor.name = entry.recording_id + " recording " + format_timestamp_ns(entry.created_at_ns);
    descriptor.mimetype = BulkDataHandlers::get_rosbag_mimetype(entry.format);
    descriptor.size = entry.size_bytes;
    descriptor.creation_date = format_timestamp_ns(entry.created_at_ns);
    descriptor.x_medkit = nlohmann::json{{"fault_codes", entry.fault_codes},
                                         {"duration_sec", entry.duration_sec},
                                         {"format", entry.format},
                                         {"priority", entry.priority},
                                         {"deletable", entry.deletable},
                                         // Redundant with the descriptor id, kept because
                                         // clients already group on it.
                                         {"recording_id", entry.recording_id}};
    if (entry.manifest) {
      // Present only when true: its absence is what a recording without a manifest looks like.
      (*descriptor.x_medkit)["manifest"] = true;
    }
    // Omitted when the bag does not say. A default of one would claim the
    // recording is whole, which is the one thing this field exists to establish.
    if (entry.storage_files) {
      (*descriptor.x_medkit)["storage_files"] = *entry.storage_files;
    }
    descriptors.push_back(std::move(descriptor));
  }
  return descriptors;
}

std::vector<std::string> compute_bulkdata_source_filters(const ThreadSafeEntityCache & cache,
                                                         const EntityInfo & entity) {
  // One rule for every entity type: the same fault-scope resolution that drives
  // GET /{entity}/faults (external app -> bare id, external component also owns
  // its own id, AREA recurses subareas, FUNCTION follows component hosts).
  // Rosbags are keyed by exact reporting source, so any private variant here
  // makes a fault the entity lists advertise a bag that 404s - e.g. an
  // area-scoped bulk_data_uri resolved through the area namespace never
  // matched a bag stored under a hosted app's bare id.
  auto sources = HandlerContext::resolve_entity_source_fqns(cache, entity);
  if (!sources.empty()) {
    return {sources.begin(), sources.end()};
  }

  if (entity.type == EntityType::FUNCTION) {
    // Functions are pure aggregated views over hosted apps - if no apps host
    // the function, there is nothing to query. No fall-through.
    return {};
  }

  // No resolvable hosted sources (manifest-only entities grouping topics rather
  // than nodes, or apps missing from the cache): fall back to FQN or namespace_path.
  std::string filter = entity.fqn.empty() ? entity.namespace_path : entity.fqn;
  if (filter.empty()) {
    return {};
  }
  return {filter};
}

}  // namespace detail

namespace {
/// Whether the fault manager serves the `rosbags` category. When it does not, the category is unknown.
bool rosbags_served(const HandlerContext & ctx) {
  auto * fault_mgr = ctx.services().fault_manager();
  return fault_mgr != nullptr && fault_mgr->serves_rosbags();
}
}  // namespace

// ---------------------------------------------------------------------------
// GET /{entity}/bulk-data - list categories
// ---------------------------------------------------------------------------

http::Result<dto::BulkDataCategoryList> BulkDataHandlers::list_categories(const http::TypedRequest & req) {
  auto path_info = parse_path(req);
  if (!path_info) {
    return tl::unexpected(path_info.error());
  }

  auto entity_result = ctx_.validate_entity_for_route(req, path_info->entity_id);
  if (!entity_result) {
    return tl::unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto & entity = *entity_result;

  if (auto access = HandlerContext::validate_collection_access_typed(entity, ResourceCollection::BULK_DATA); !access) {
    return tl::unexpected(make_error(400, ERR_COLLECTION_NOT_SUPPORTED, access.error().message));
  }

  // Build categories list: "rosbags" when the fault manager serves them + BulkDataStore categories.
  dto::BulkDataCategoryList response;
  if (rosbags_served(ctx_)) {
    response.items.push_back("rosbags");
  }

  auto * store = ctx_.bulk_data_store();
  if (store) {
    for (const auto & cat : store->list_categories()) {
      response.items.push_back(cat);
    }
  }
  return response;
}

// ---------------------------------------------------------------------------
// GET /{entity}/bulk-data/{category_id} - list descriptors
// ---------------------------------------------------------------------------

http::Result<dto::BulkDataDescriptorList> BulkDataHandlers::list_descriptors(const http::TypedRequest & req) {
  auto path_info = parse_path(req);
  if (!path_info) {
    return tl::unexpected(path_info.error());
  }

  auto entity_result = ctx_.validate_entity_for_route(req, path_info->entity_id);
  if (!entity_result) {
    return tl::unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto & entity = *entity_result;

  if (auto access = HandlerContext::validate_collection_access_typed(entity, ResourceCollection::BULK_DATA); !access) {
    return tl::unexpected(make_error(400, ERR_COLLECTION_NOT_SUPPORTED, access.error().message));
  }

  auto category = extract_bulk_data_category(req.path());
  if (category.empty()) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Missing category"));
  }

  if (category == "rosbags" && rosbags_served(ctx_)) {
    // === Rosbags: served via FaultManager ===
    auto fault_mgr = ctx_.services().fault_manager();

    // Get source filters for this entity (single for most, multiple for functions).
    // Functions aggregate rosbags from all hosting apps.
    auto source_filters = get_source_filters(entity);

    // Collect faults across all source filters for timestamp enrichment
    std::unordered_map<std::string, json> fault_map;
    for (const auto & source_filter : source_filters) {
      auto faults_result = fault_mgr->list_faults(source_filter);
      if (faults_result.success && faults_result.data.contains("faults")) {
        for (const auto & fault_json : faults_result.data["faults"]) {
          if (fault_json.contains("fault_code")) {
            std::string fc = fault_json["fault_code"].get<std::string>();
            fault_map[fc] = fault_json;
          }
        }
      }
    }

    // Collect rosbags across all source filters, or every recording for the fault manager's own
    // entity. A listing that could not read every source is refused rather than served short: a
    // 200 here names every recording, in items or in x-medkit.errors.
    std::vector<json> all_rosbags;
    auto rosbags_result = faults::list_entity_rosbags(*fault_mgr, source_filters);
    if (!rosbags_result.success) {
      return tl::unexpected(make_error(503, ERR_SERVICE_UNAVAILABLE, "Recordings could not be listed",
                                       json{{"details", rosbags_result.error_message}}));
    }
    if (rosbags_result.data.contains("rosbags")) {
      for (auto rosbag : rosbags_result.data["rosbags"]) {
        rosbag["manifest"] = faults::recording_has_manifest(rosbag.value("file_path", std::string{}));
        all_rosbags.push_back(std::move(rosbag));
      }
    }

    dto::BulkDataDescriptorList rosbag_response;
    const auto ambiguous = detail::ambiguous_rosbag_ids(all_rosbags);
    // Stored, but not servable now: a SOVD DataError, not an item.
    const auto unavailable_rows = faults::unavailable_recordings(rosbags_result);
    const std::set<std::string> unavailable(unavailable_rows.begin(), unavailable_rows.end());
    auto unaddressable = ambiguous;
    unaddressable.insert(unavailable.begin(), unavailable.end());
    rosbag_response.items = detail::fold_rosbag_rows_into_descriptors(all_rosbags, fault_map, &unaddressable);
    if (!unavailable.empty() || !ambiguous.empty()) {
      dto::BulkDataListXMedkit x_medkit;
      x_medkit.errors.emplace();
      for (const auto & recording_id : ambiguous) {
        dto::GenericError error;
        error.error_code = ERR_VENDOR_ERROR;
        error.vendor_code = ERR_X_MEDKIT_RECORDING_UNAVAILABLE;
        error.message = "Recording " + recording_id + " names multiple directories";
        error.parameters = json{{"recording_id", recording_id}};
        x_medkit.errors->push_back(dto::DataError{"/items", std::move(error)});
      }
      for (const auto & recording_id : unavailable) {
        if (ambiguous.count(recording_id) != 0) {
          continue;
        }
        dto::GenericError error;
        error.error_code = ERR_VENDOR_ERROR;
        error.vendor_code = ERR_X_MEDKIT_RECORDING_UNAVAILABLE;
        error.message = "Recording " + recording_id + " is stored but currently unavailable";
        error.parameters = json{{"recording_id", recording_id}};
        x_medkit.errors->push_back(dto::DataError{"/items", std::move(error)});
      }
      rosbag_response.x_medkit = std::move(x_medkit);
    }
    return rosbag_response;
  }

  // === Non-rosbag categories: served via BulkDataStore ===
  auto * store = ctx_.bulk_data_store();
  if (!store || !store->is_known_category(category)) {
    return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Unknown category: " + category));
  }

  auto items_list = store->list_items(path_info->entity_id, category);
  dto::BulkDataDescriptorList response;
  for (const auto & item : items_list) {
    dto::BulkDataDescriptor desc;
    desc.id = item.id;
    desc.name = item.name;
    desc.mimetype = item.mime_type;
    desc.size = item.size;
    desc.creation_date = item.created;
    if (!item.description.empty()) {
      desc.description = item.description;
    }
    if (!item.metadata.empty()) {
      desc.x_medkit = item.metadata;
    }
    response.items.push_back(std::move(desc));
  }
  return response;
}

// ---------------------------------------------------------------------------
// GET /{entity}/bulk-data/{category_id}/{file_id} - binary download
//
// Uses `reg.binary_download`: the framework wires the provider callback into
// cpp-httplib's range-aware content provider, sets `Content-Disposition`
// from `filename`, and propagates the typed `ErrorInfo` for failures. The
// handler stays free of `httplib::Response`.
// ---------------------------------------------------------------------------

http::Result<http::BinaryResponse> BulkDataHandlers::download(const http::TypedRequest & req) {
  auto path_info = parse_path(req);
  if (!path_info) {
    return tl::unexpected(path_info.error());
  }

  auto entity_result = ctx_.validate_entity_for_route(req, path_info->entity_id);
  if (!entity_result) {
    return tl::unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto & entity = *entity_result;

  if (auto access = HandlerContext::validate_collection_access_typed(entity, ResourceCollection::BULK_DATA); !access) {
    return tl::unexpected(make_error(400, ERR_COLLECTION_NOT_SUPPORTED, access.error().message));
  }

  auto category = extract_bulk_data_category(req.path());
  auto bulk_data_id = extract_bulk_data_id(req.path());

  if (bulk_data_id.empty()) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Missing bulk-data ID"));
  }

  // Resolve the actual on-disk file path and the wire metadata (mimetype +
  // filename) once, branching on rosbag vs user-uploaded categories. The
  // downstream BinaryResponse assembly is identical for both branches.
  std::string actual_path;
  std::string mimetype;
  std::string filename;

  if (category == "rosbags" && rosbags_served(ctx_)) {
    // === Rosbags: served via FaultManager ===
    //
    // The id is a recording id. A pre-#620 URL carrying a fault code still resolves:
    // the fault manager tries the recording first and falls back to "the newest
    // recording of this fault", which is what a fault-code URL has always returned.
    // Both routes end up holding a recording before anything is authorized, so there
    // is exactly one authorization semantic, not two.
    auto fault_mgr = ctx_.services().fault_manager();

    auto rosbag_result = fault_mgr->get_rosbag(bulk_data_id);
    if (!rosbag_result.success || !rosbag_result.data.contains("file_path")) {
      return tl::unexpected(
          make_error(404, ERR_RESOURCE_NOT_FOUND, "Bulk-data not found", json{{"bulk_data_id", bulk_data_id}}));
    }

    // Security check: faults::recording_scope(), the rule of every rosbag download route. What
    // the list or a fault route shows downloads, and nothing else. Not the transport's
    // get_fault(code, source) check: a raw prefix match lets app id "plc" claim "plc_line1".
    auto source_filters = get_source_filters(entity);
    std::set<std::string> scope(source_filters.begin(), source_filters.end());

    // The compatibility path needs the REQUESTED code in scope, not just some code
    // the recording is attached to. A burst shares one bag, so authorizing on the
    // union alone answers 200 for a fault code this entity does not own - the bytes
    // are ones it could already fetch under its own code, but the 200 itself tells
    // the caller that another fault shares its recording. build_sovd_fault_response
    // refuses to mix sources for the same reason. When the id really was a recording
    // id there is no requested code and the union is the whole answer.
    if (detail::rosbag_resolved_by_fault_code(rosbag_result.data, bulk_data_id) &&
        faults::recording_scope(*fault_mgr, {bulk_data_id}, scope) != faults::RecordingScope::kInScope) {
      return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Bulk-data not found for this entity",
                                       json{{"entity_id", path_info->entity_id}}));
    }

    const auto attached_codes = detail::rosbag_attached_fault_codes(rosbag_result.data, bulk_data_id);
    if (faults::recording_scope(*fault_mgr, attached_codes, scope) != faults::RecordingScope::kInScope) {
      return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Bulk-data not found for this entity",
                                       json{{"entity_id", path_info->entity_id}}));
    }

    std::string file_path = rosbag_result.data["file_path"].get<std::string>();
    // Default to sqlite3 (the historical FaultManager default) for bags predating the
    // format field; metadata normally carries the real one persisted at capture time.
    std::string format = rosbag_result.data.value("format", "sqlite3");
    mimetype = get_rosbag_mimetype(format);
    // Named after the recording that was actually served, which for a compatibility
    // URL is not the segment the client sent.
    filename = rosbag_result.data.value("recording_id", bulk_data_id) + "." + format;

    // Only the storage file is served, not metadata.yaml. When the listing size differs from
    // Content-Length, see "One recording, one size" in docs/api/rest.rst.
    actual_path = resolve_rosbag_file_path(file_path);
  } else {
    // === Non-rosbag categories: served via BulkDataStore ===
    auto * store = ctx_.bulk_data_store();
    if (!store || !store->is_known_category(category)) {
      return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Unknown category: " + category));
    }

    auto stored_path = store->get_file_path(path_info->entity_id, category, bulk_data_id);
    if (!stored_path) {
      return tl::unexpected(
          make_error(404, ERR_RESOURCE_NOT_FOUND, "Bulk-data not found", json{{"bulk_data_id", bulk_data_id}}));
    }
    actual_path = *stored_path;

    auto item = store->get_item(path_info->entity_id, category, bulk_data_id);
    filename = item ? item->name : bulk_data_id;
    mimetype = item ? item->mime_type : "application/octet-stream";
  }

  if (actual_path.empty()) {
    return tl::unexpected(make_error(500, ERR_INTERNAL_ERROR, "Failed to read bulk-data file"));
  }

  // One descriptor serves every range, so the bytes cannot change between the check and the read.
  // O_NOFOLLOW refuses a file swapped for a symlink after resolving; O_NONBLOCK keeps a FIFO from
  // blocking the open, and fstat then rejects it.
  const int fd = ::open(actual_path.c_str(), O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    return tl::unexpected(make_error(500, ERR_INTERNAL_ERROR, "Failed to read bulk-data file"));
  }
  const std::shared_ptr<int> file(new int(fd), [](const int * owned) {
    ::close(*owned);
    delete owned;
  });
  struct stat file_stat {};
  if (::fstat(*file, &file_stat) != 0 || !S_ISREG(file_stat.st_mode)) {
    return tl::unexpected(make_error(500, ERR_INTERNAL_ERROR, "Failed to read bulk-data file"));
  }
  const auto file_size = static_cast<uint64_t>(file_stat.st_size);

  // Sanitise the filename for the Content-Disposition header. The framework
  // emits `attachment; filename="<sanitised>"`; embedded quotes are mapped to
  // underscores to preserve the legacy header-safety contract.
  std::string safe_name = filename;
  std::replace(safe_name.begin(), safe_name.end(), '"', '_');

  http::BinaryResponse resp;
  resp.content_type = mimetype;
  resp.filename = safe_name;
  resp.supports_ranges = true;
  resp.total_size = file_size;
  // 64 KB chunks, matching the legacy `stream_file_to_response` block size.
  static constexpr std::size_t kChunkSize = 64 * 1024;
  // cpp-httplib calls the provider on worker threads, once per range. pread keeps no file offset,
  // so concurrent calls on the shared descriptor are safe.
  resp.provider = [file](uint64_t offset, uint64_t length, httplib::DataSink & sink) -> bool {
    uint64_t remaining = length;
    uint64_t position = offset;
    std::vector<char> buf(std::min<uint64_t>(remaining, kChunkSize));
    while (remaining > 0) {
      const auto to_read = static_cast<std::size_t>(std::min<uint64_t>(remaining, kChunkSize));
      const ssize_t bytes_read = ::pread(*file, buf.data(), to_read, static_cast<off_t>(position));
      if (bytes_read < 0 && errno == EINTR) {
        continue;
      }
      if (bytes_read <= 0) {
        break;
      }
      // A refused write (client gone, token revoked or expired) ends the transfer.
      if (!sink.write(buf.data(), static_cast<std::size_t>(bytes_read))) {
        return false;
      }
      remaining -= static_cast<uint64_t>(bytes_read);
      position += static_cast<uint64_t>(bytes_read);
    }
    return remaining == 0;
  };
  return resp;
}

// ---------------------------------------------------------------------------
// POST /{entity}/bulk-data/{category_id} - multipart upload (201 + Location)
// ---------------------------------------------------------------------------

http::Result<std::pair<http::Created<dto::BulkDataDescriptor>, http::ResponseAttachments>>
BulkDataHandlers::upload(const http::TypedRequest & req, const http::MultipartBody & body) {
  auto path_info = parse_path(req);
  if (!path_info) {
    return tl::unexpected(path_info.error());
  }

  auto entity_result = ctx_.validate_entity_for_route(req, path_info->entity_id);
  if (!entity_result) {
    return tl::unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto & entity = *entity_result;

  if (auto access = HandlerContext::validate_collection_access_typed(entity, ResourceCollection::BULK_DATA); !access) {
    return tl::unexpected(make_error(400, ERR_COLLECTION_NOT_SUPPORTED, access.error().message));
  }

  // Check lock access for bulk-data (typed validator returns ErrorInfo directly).
  if (auto lock_err = ctx_.validate_lock_access(req, entity, "bulk-data"); !lock_err) {
    return tl::unexpected(lock_err.error());
  }

  auto category = extract_bulk_data_category(req.path());
  if (category.empty()) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Missing category"));
  }

  // Rosbags are managed by the fault system, not user-uploadable.
  if (category == "rosbags") {
    return tl::unexpected(make_error(400, ERR_INVALID_PARAMETER,
                                     "Category 'rosbags' does not support upload. "
                                     "Rosbags are managed by the fault system."));
  }

  auto * store = ctx_.bulk_data_store();
  if (store == nullptr) {
    return tl::unexpected(make_error(500, ERR_INTERNAL_ERROR, "Bulk data storage not configured"));
  }

  if (!store->is_known_category(category)) {
    return tl::unexpected(make_error(400, ERR_INVALID_PARAMETER, "Unknown bulk-data category: " + category));
  }

  // Locate the `file`, `description`, and `metadata` parts. cpp-httplib parses
  // every named part into MultipartBody.parts; walk the vector instead of
  // relying on `req.files` map ordering so the typed surface does not leak
  // through to the cpp-httplib shape.
  // FIXME(#409): httplib::MultipartFormData is unavailable in cpp-httplib
  // >= 0.20; migrate to the req.form API (tracked with the vendored-header pin).
  const httplib::MultipartFormData * file_part = nullptr;
  const httplib::MultipartFormData * description_part = nullptr;
  const httplib::MultipartFormData * metadata_part = nullptr;
  for (const auto & part : body.parts) {
    if (part.name == "file" && !file_part) {
      file_part = &part;
    } else if (part.name == "description" && !description_part) {
      description_part = &part;
    } else if (part.name == "metadata" && !metadata_part) {
      metadata_part = &part;
    }
  }

  if (!file_part) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Missing 'file' field in multipart/form-data request"));
  }

  std::string filename = file_part->filename.empty() ? "upload" : file_part->filename;
  std::string content_type = file_part->content_type.empty() ? "application/octet-stream" : file_part->content_type;

  // Enforce the configured maximum upload size (0 = unbounded).
  if (store->max_upload_bytes() > 0 && file_part->content.size() > store->max_upload_bytes()) {
    return tl::unexpected(make_error(413, ERR_PAYLOAD_TOO_LARGE, "File size exceeds maximum upload limit"));
  }

  std::string description;
  if (description_part) {
    description = description_part->content;
  }

  json metadata = json::object();
  if (metadata_part && !metadata_part->content.empty()) {
    auto parsed = json::parse(metadata_part->content, nullptr, false);
    if (parsed.is_discarded()) {
      return tl::unexpected(make_error(400, ERR_INVALID_PARAMETER, "Invalid JSON in 'metadata' field"));
    }
    if (!parsed.is_object()) {
      return tl::unexpected(make_error(400, ERR_INVALID_PARAMETER, "metadata must be a JSON object"));
    }
    metadata = std::move(parsed);
  }

  auto result =
      store->store(path_info->entity_id, category, filename, content_type, file_part->content, description, metadata);
  if (!result) {
    return tl::unexpected(make_error(500, ERR_INTERNAL_ERROR, result.error()));
  }

  const auto & stored = *result;
  dto::BulkDataDescriptor descriptor;
  descriptor.id = stored.id;
  descriptor.name = stored.name;
  descriptor.mimetype = stored.mime_type;
  descriptor.size = stored.size;
  descriptor.creation_date = stored.created;
  if (!stored.description.empty()) {
    descriptor.description = stored.description;
  }
  if (!stored.metadata.empty()) {
    descriptor.x_medkit = stored.metadata;
  }

  http::ResponseAttachments att;
  att.with_location(child_resource_path(req.path(), stored.id));
  return std::make_pair(http::Created<dto::BulkDataDescriptor>{std::move(descriptor)}, std::move(att));
}

// ---------------------------------------------------------------------------
// DELETE /{entity}/bulk-data/rosbags/{recording_id} - one recording, through the fault manager
// ---------------------------------------------------------------------------

http::Result<http::NoContent> BulkDataHandlers::remove_recording(const EntityInfo & entity,
                                                                 const std::string & entity_id,
                                                                 const std::string & recording_id) {
  auto * fault_mgr = ctx_.services().fault_manager();
  // The download's scope rule; the fault manager deletes only while one of these codes is still linked.
  const auto lookup = faults::find_recording(*fault_mgr, recording_id, get_source_filters(entity), true);
  switch (lookup.status) {
    case faults::RecordingLookupStatus::kFound:
      break;
    case faults::RecordingLookupStatus::kNotFound:
      return tl::unexpected(make_error(404, ERR_X_MEDKIT_RECORDING_NOT_FOUND, "No recording with this id",
                                       json{{"recording_id", recording_id}}));
    case faults::RecordingLookupStatus::kNotInEntity:
      return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Recording not found for this entity",
                                       json{{"entity_id", entity_id}}));
    case faults::RecordingLookupStatus::kUnavailable:
    default:
      return tl::unexpected(make_error(503, ERR_SERVICE_UNAVAILABLE, "Fault manager did not answer",
                                       json{{"recording_id", recording_id}}));
  }

  const auto deleted = fault_mgr->delete_rosbag(recording_id, lookup.scope_fault_codes);
  switch (deleted.status) {
    case RosbagDeleteResult::Status::kDeleted:
      return http::NoContent{};
    case RosbagDeleteResult::Status::kNotFound:
      return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Recording not found for this entity",
                                       json{{"entity_id", entity_id}}));
    case RosbagDeleteResult::Status::kFaultActive:
      return tl::unexpected(
          make_error(409, ERR_PRECONDITION_NOT_FULFILLED, "A fault linked to the recording is active; clear it first",
                     json{{"recording_id", recording_id}, {"fault_codes", deleted.active_fault_codes}}));
    case RosbagDeleteResult::Status::kUnavailable:
    default:
      return tl::unexpected(make_error(503, ERR_SERVICE_UNAVAILABLE, "The recording could not be deleted",
                                       json{{"recording_id", recording_id}, {"details", deleted.error_message}}));
  }
}

// ---------------------------------------------------------------------------
// DELETE /{entity}/bulk-data/{category_id}/{file_id} - 204 No Content
// ---------------------------------------------------------------------------

http::Result<http::NoContent> BulkDataHandlers::remove(const http::TypedRequest & req) {
  auto path_info = parse_path(req);
  if (!path_info) {
    return tl::unexpected(path_info.error());
  }

  auto entity_result = ctx_.validate_entity_for_route(req, path_info->entity_id);
  if (!entity_result) {
    return tl::unexpected(flatten_validator_error(entity_result.error()));
  }
  const auto & entity = *entity_result;

  if (auto access = HandlerContext::validate_collection_access_typed(entity, ResourceCollection::BULK_DATA); !access) {
    return tl::unexpected(make_error(400, ERR_COLLECTION_NOT_SUPPORTED, access.error().message));
  }

  if (auto lock_err = ctx_.validate_lock_access(req, entity, "bulk-data"); !lock_err) {
    return tl::unexpected(lock_err.error());
  }

  auto category = extract_bulk_data_category(req.path());
  if (category.empty()) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Missing category"));
  }

  auto item_id = extract_bulk_data_id(req.path());
  if (item_id.empty()) {
    return tl::unexpected(make_error(400, ERR_INVALID_REQUEST, "Missing bulk-data ID"));
  }

  if (category == "rosbags") {
    if (!rosbags_served(ctx_)) {
      return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Unknown category: rosbags"));
    }
    return remove_recording(entity, path_info->entity_id, item_id);
  }

  auto * store = ctx_.bulk_data_store();
  if (store == nullptr) {
    return tl::unexpected(make_error(500, ERR_INTERNAL_ERROR, "Bulk data storage not configured"));
  }

  if (!store->is_known_category(category)) {
    return tl::unexpected(make_error(400, ERR_INVALID_PARAMETER, "Unknown bulk-data category: " + category));
  }

  auto result = store->remove(path_info->entity_id, category, item_id);
  if (!result) {
    return tl::unexpected(make_error(404, ERR_RESOURCE_NOT_FOUND, "Bulk-data item not found"));
  }

  return http::NoContent{};
}

}  // namespace handlers
}  // namespace ros2_medkit_gateway
