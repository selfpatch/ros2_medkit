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

#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/managers/fault_manager.hpp"
#include "ros2_medkit_gateway/dto/bulkdata.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/http/response_types.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

namespace ros2_medkit_gateway {
namespace handlers {

/**
 * @brief HTTP handlers for SOVD bulk-data endpoints.
 *
 * PR-403 commit 25: 11 bulk-data routes migrated to the typed RouteRegistry
 * API. Every handler returns `http::Result<T>` (or a `pair<T,
 * ResponseAttachments>` for the upload route that needs to emit 201 +
 * Location). The download route uses `reg.binary_download` so it can emit
 * `Content-Disposition`, set `supports_ranges`, and supply a chunked content
 * provider without touching `httplib::Response`. The upload route uses
 * `reg.multipart_upload<BulkDataDescriptor>` so multipart parsing remains
 * inside the framework while the handler stays typed. Wire format is
 * unchanged byte-for-byte, including the rosbag MIME-type-by-format mapping
 * and the Content-Disposition filename sanitisation.
 *
 * Supports SOVD entity paths:
 * - /apps/{id}/bulk-data[/{category}[/{id}]]
 * - /components/{id}/bulk-data[/{category}[/{id}]]
 * - /areas/{id}/bulk-data[/{category}[/{id}]]
 * - /functions/{id}/bulk-data[/{category}[/{id}]]
 * - Nested entities (subareas, subcomponents)
 */
class BulkDataHandlers {
 public:
  /**
   * @brief Construct BulkDataHandlers.
   * @param ctx Handler context for sending responses and accessing FaultManager
   */
  explicit BulkDataHandlers(HandlerContext & ctx);

  /// GET /{entity}/bulk-data - list bulk-data categories.
  http::Result<dto::BulkDataCategoryList> list_categories(const http::TypedRequest & req);

  /// GET /{entity}/bulk-data/{category_id} - list bulk-data descriptors.
  http::Result<dto::BulkDataDescriptorList> list_descriptors(const http::TypedRequest & req);

  /// GET /{entity}/bulk-data/{category_id}/{file_id} - binary download.
  http::Result<http::BinaryResponse> download(const http::TypedRequest & req);

  /// POST /{entity}/bulk-data/{category_id} - multipart upload, 201 + Location.
  http::Result<std::pair<http::Created<dto::BulkDataDescriptor>, http::ResponseAttachments>>
  upload(const http::TypedRequest & req, const http::MultipartBody & body);

  /// DELETE /{entity}/bulk-data/{category_id}/{file_id} - 204 No Content. For `rosbags`, one recording
  /// through the fault manager: 409 while a linked fault is active, 503 when the fault manager cannot answer.
  http::Result<http::NoContent> remove(const http::TypedRequest & req);

  /// GET /{entity}/bulk-data/rosbags/{recording_id}/manifest - the recording's
  /// manifest.json, byte for byte.
  http::Result<std::string> recording_manifest(const http::TypedRequest & req);

  /// JSON Schema of the manifest, for the OpenAPI document.
  static nlohmann::json recording_manifest_schema();

  /// GET /{entity}/bulk-data/rosbags/{recording_id}/files/{index} - one storage
  /// file of the recording, addressed by its position in the manifest.
  http::Result<http::BinaryResponse> recording_file(const http::TypedRequest & req);

  /**
   * @brief Get MIME type for rosbag format.
   * @param format Storage format ("mcap", "sqlite3", "db3")
   * @return MIME type string
   */
  static std::string get_rosbag_mimetype(const std::string & format);

  /**
   * @brief Media types `download()` can put on the wire, for the OpenAPI
   *        document to declare on the six binary-download routes.
   *
   * Lives here rather than at the registration because this is the file that
   * decides the value: the concrete types are exactly the range of
   * get_rosbag_mimetype(), and a registration cannot see through the handler
   * to find them.
   *
   * The list ends with `*&#47;*` and that entry is load-bearing, not filler. A
   * non-rosbag category serves BulkDataStore::ItemDescriptor::mime_type, which
   * is whatever the uploading client put on its multipart part
   * (bulk_data_store.cpp, `mime_type = content_type.empty() ? ... :
   * content_type`). Uploading a `text/csv` makes the download serve
   * `text/csv`, so the served set is open and no finite list is truthful.
   * Declaring only the three concrete types would under-declare the route -
   * the defect this document's derivation exists to remove - and declaring
   * only the catch-all would throw away the part that IS derivable.
   *
   * @return Concrete rosbag media types followed by the `*&#47;*` catch-all.
   */
  static std::vector<std::string> download_media_types();

  /**
   * @brief The storage file `download()` serves for a rosbag path.
   *
   * The listing sizes the same file. The rule is ``detail::rosbag_storage``.
   * Never throws.
   *
   * @param path Rosbag path as stored by the fault manager (file or directory)
   * @return Resolved file path, or empty string if there is none
   */
  static std::string resolve_rosbag_file_path(const std::string & path);

 private:
  HandlerContext & ctx_;

  /**
   * @brief Get source filters for rosbag queries based on entity type.
   *
   * Thin instance wrapper that fetches the cache from ctx_ and delegates to
   * detail::compute_bulkdata_source_filters. The pure logic (entity-type
   * branching) is unit-tested via the free function instead of the member
   * to keep the handler's public surface unchanged.
   */
  std::vector<std::string> get_source_filters(const EntityInfo & entity) const;

  /// The rosbags branch of remove(): resolve @p recording_id in the entity's scope, then delete it.
  http::Result<http::NoContent> remove_recording(const EntityInfo & entity, const std::string & entity_id,
                                                 const std::string & recording_id);
};

namespace detail {

/**
 * @brief Compute rosbag source filters for an entity based on its type.
 *
 * Pure helper that drives ``BulkDataHandlers::get_source_filters``. Lives in
 * a ``detail`` namespace to signal "not part of the public API" while still
 * being directly unit-testable without spinning up a ``GatewayNode``.
 *
 * Every entity type resolves through ``faults::resolve_entity_source_fqns``,
 * the same rule that scopes ``GET /{entity}/faults``: an external app owns
 * its bare entity id, every other app its ``effective_fqn()``; an external
 * component also owns its own id; AREA recurses subareas; FUNCTION follows
 * app and component hosts. When resolution yields nothing, APP / AREA /
 * COMPONENT fall back to the entity's FQN or namespace path (manifest-only
 * deployments grouping topics rather than nodes); FUNCTION never falls back
 * (pure aggregated view).
 *
 * @param cache Entity cache the entity's owned sources resolve in
 * @param entity Entity information
 * @return Vector of source filter strings (empty if no valid filters)
 */
std::vector<std::string> compute_bulkdata_source_filters(const ThreadSafeEntityCache & cache,
                                                         const EntityInfo & entity);

/**
 * @brief Identity of a rosbag recording, derived from its path.
 *
 * The bag directory basename (e.g. ``fault_MOTOR_OVERHEAT_1738662600000``) is
 * the recording's public name: it addresses the bag under
 * ``/bulk-data/rosbags/{id}`` and groups the link rows that serve the same
 * bytes. The fault manager stores the same value; this derivation is the
 * fallback for a peer or a replay that predates the stored field. Empty when
 * the path is empty or has no usable basename.
 *
 * @param file_path Bag path as stored by the fault manager (directory)
 * @return Basename of the bag directory, or empty string
 */
std::string rosbag_recording_id(const std::string & file_path);

/**
 * @brief Did the fault manager read the URL segment as a FAULT CODE rather than a
 *        recording id?
 *
 * True when the served recording id is not the segment that was asked for. A
 * segment that is a fault code addresses the newest recording among the entity's
 * records of that code, which ``resolve_scoped_rosbag`` picks from the entity's
 * own listing instead.
 *
 * @param rosbag_data Rosbag response from the fault manager
 * @param requested_id The ``{file_id}`` path segment the client asked for
 * @return True when the resolved recording is not the id that was asked for
 */
bool rosbag_resolved_by_fault_code(const nlohmann::json & rosbag_data, const std::string & requested_id);

/// One recording's storage, read from its ``metadata.yaml`` once.
struct RosbagStorage {
  /// The file the download serves. Empty when there is none.
  std::string served_file;
  /// How many storage files ``relative_file_paths`` names. nullopt when the bag
  /// does not say: no metadata, unreadable metadata, or an empty list.
  std::optional<std::size_t> file_count;
};

/**
 * @brief Which file a recording's download serves, and how many it has.
 *
 * When the metadata names files, the served file is the first name, where the
 * recording starts. If that file is missing or a symlink, or the name is not a
 * ``.db3`` or ``.mcap`` directly inside the bag, nothing is served: no later
 * segment, no stray beside it. Only a bag that does not say what it holds is
 * served by directory order, skipping symlinks, and then the count is unknown.
 * A bare storage file is one file and is served as is.
 *
 * ``file_count`` reaches the client as ``x-medkit.storage_files``. Never throws,
 * because it runs once per listing row.
 *
 * @param bag_path Bag directory or bare storage file, as the fault manager stores it
 */
RosbagStorage rosbag_storage(const std::string & bag_path);

/**
 * @brief Size of the file a rosbag download serves, for a single-file recording.
 *
 * Answers only for a recording held in one storage file: the size of
 * ``storage.served_file``. nullopt for a split recording, a bag that does not
 * say how many files it holds, or a file this process cannot read; the caller
 * then keeps the fault manager's figure. See "One recording, one size" in
 * ``docs/api/rest.rst``. Never throws.
 */
std::optional<uint64_t> rosbag_served_bytes(const RosbagStorage & storage);

/// rosbag_served_bytes() for the recording at @p bag_path.
std::optional<uint64_t> rosbag_served_bytes(const std::string & bag_path);

/**
 * @brief Fold rosbag link rows into one descriptor per recording.
 *
 * The fault manager returns one row per ``(fault, recording)`` link, so a burst
 * of correlated faults arrives as several rows naming one bag, and one fault
 * can name several bags. Emitting one descriptor per row would repeat an id and
 * report the full bag size once per attached fault, which reads as several bags
 * worth of storage. Rows are therefore grouped by recording, the attached codes
 * collected into ``x-medkit.fault_codes`` (sorted, so the output is stable), and
 * the recording dated by the earliest fault of its burst. Rows with neither a
 * recording id nor a usable path are dropped - nothing could address them.
 *
 * Order follows first appearance, which is the order the fault manager listed
 * the rows in.
 *
 * The descriptor size is ``rosbag_served_bytes``, or the row's own figure when
 * that is nullopt.
 *
 * ``x-medkit.storage_files`` is ``rosbag_storage().file_count``, omitted when
 * that is nullopt. Each row's metadata is read once.
 *
 * @param rows Rosbag rows as returned by the fault manager, each stamped with
 *        the scope source it was listed under as ``owner``
 * @param faults_by_record Fault records keyed by ``record_map_key``, which date
 *        a row that carries no ``created_at_ns``
 * @return One descriptor per distinct recording
 */
std::vector<dto::BulkDataDescriptor>
fold_rosbag_rows_into_descriptors(const std::vector<nlohmann::json> & rows,
                                  const std::unordered_map<std::string, nlohmann::json> & faults_by_record);

/**
 * @brief Key the record that dates a rosbag row: the scope source the row was
 *        listed under and the fault code.
 *
 * The two owners of one per_source code have their own ``first_occurred``.
 */
std::string record_map_key(const std::string & owner, const std::string & fault_code);

/**
 * @brief The ListRosbags rows of every record in ``scope``.
 *
 * ListRosbags answers the rows of the records with a reporting source equal to
 * the source asked for or below it on path segments, the rule of
 * ``faults::fault_in_source_scope``, whatever the record's status and muted or
 * not. Each source of ``scope`` is asked once, and a row reached twice is kept
 * once, stamped with the first source that reached it as ``owner``. When
 * ``scope`` holds the fault manager's FQN (faults::scope_holds_fault_manager),
 * one call lists every stored recording, and its rows carry no ``owner``.
 *
 * @param unavailable When set, the ids of the recordings that are stored but
 *        whose directory cannot be looked up now are appended there, once each
 * @return The rows, or a 503 when a ListRosbags call fails
 */
tl::expected<std::vector<nlohmann::json>, ErrorInfo>
list_scoped_rosbag_rows(FaultManager & fault_mgr, const std::set<std::string> & scope,
                        std::vector<std::string> * unavailable = nullptr);

/**
 * @brief Rosbag descriptors for ``GET /{entity}/bulk-data/rosbags``.
 *
 * A recording is listed when one of the records it was captured for is in
 * ``scope``: the rows of ``list_scoped_rosbag_rows``, one descriptor per
 * recording.
 *
 * @param fault_mgr Fault manager to list faults and rosbags from
 * @param scope The entity's rosbag scope (``compute_bulkdata_source_filters``)
 * @param unavailable As for ``list_scoped_rosbag_rows``
 * @return Descriptors, or a 503 when any fault manager call fails: an empty or
 *         partial list would misreport the recordings that exist
 */
tl::expected<std::vector<dto::BulkDataDescriptor>, ErrorInfo>
list_scoped_rosbag_descriptors(FaultManager & fault_mgr, const std::set<std::string> & scope,
                               std::vector<std::string> * unavailable = nullptr);

/**
 * @brief The recording ``GET /{entity}/bulk-data/rosbags/{id}`` serves.
 *
 * ``bulk_data_id`` is a recording id, served when one of the records it is
 * attached to (GetRosbag's ``fault_codes`` and ``owners``) is in ``scope``. Or
 * it is a fault code, which serves the newest recording among the rows of
 * ``list_scoped_rosbag_rows`` for that code: the same recordings the entity
 * lists.
 *
 * @param fault_mgr Fault manager to read records and recordings from
 * @param scope The entity's rosbag scope (``compute_bulkdata_source_filters``)
 * @param bulk_data_id The ``{id}`` path segment
 * @param entity_id Entity id for the error parameters
 * @return GetRosbag's answer for the served recording, or the error: 404 when
 *         no record in scope holds it, 503 when GetRosbag, the record list or a
 *         rosbag list gets no answer
 */
tl::expected<nlohmann::json, ErrorInfo> resolve_scoped_rosbag(FaultManager & fault_mgr,
                                                              const std::set<std::string> & scope,
                                                              const std::string & bulk_data_id,
                                                              const std::string & entity_id);

}  // namespace detail

}  // namespace handlers
}  // namespace ros2_medkit_gateway
