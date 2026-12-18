// Copyright 2025 mfaferek93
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

#include <sqlite3.h>

#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "ros2_medkit_fault_manager/core/log_sink.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"

namespace ros2_medkit_fault_manager {

/// SQLite-based fault storage implementation with persistence
/// Thread-safe implementation using mutex protection
class SqliteFaultStorage : public FaultStorage {
 public:
  /// Create SQLite fault storage
  /// @param db_path Path to SQLite database file. Use ":memory:" for in-memory database.
  /// @throws std::runtime_error if database cannot be opened or initialized
  /// @param log_sink Receives storage log lines; must outlive the storage
  SqliteFaultStorage(const std::string & db_path, core::LogSink & log_sink);

  /// Destructor - closes database connection
  ~SqliteFaultStorage() override;

  // Non-copyable, non-movable (owns SQLite connection)
  SqliteFaultStorage(const SqliteFaultStorage &) = delete;
  SqliteFaultStorage & operator=(const SqliteFaultStorage &) = delete;
  SqliteFaultStorage(SqliteFaultStorage &&) = delete;
  SqliteFaultStorage & operator=(SqliteFaultStorage &&) = delete;

  void set_debounce_config(const DebounceConfig & config) override;
  DebounceConfig get_debounce_config() const override;

  bool report_fault_event(const std::string & fault_code, fd::ReportKind kind, uint8_t severity,
                          const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                          const DebounceConfig & config) override;

  std::vector<fd::FaultRecord> list_faults(bool filter_by_severity, uint8_t severity,
                                           const std::vector<std::string> & statuses) const override;

  std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const override;

  bool clear_fault(const std::string & fault_code) override;

  size_t size() const override;

  bool contains(const std::string & fault_code) const override;

  std::vector<std::string> check_time_based_confirmation(int64_t now_ns) override;

  void set_max_snapshots_per_fault(size_t max_count) override;
  void set_retain_snapshots_on_clear(bool retain) override;
  bool retains_snapshots_on_clear() const override;

  void store_snapshot(const SnapshotData & snapshot) override;
  void store_snapshots(const std::vector<SnapshotData> & snapshots) override;
  std::vector<SnapshotData> get_snapshots(const std::string & fault_code,
                                          const std::string & topic_filter = "") const override;
  int64_t get_max_capture_id() const override;

  void store_freeze_frame(const FreezeFrameData & frame) override;
  std::optional<FreezeFrameData> get_freeze_frame(const std::string & fault_code) const override;

  size_t set_max_near_misses_per_fault(size_t max_count) override;
  std::vector<NearMissRecord> get_near_misses(const std::string & fault_code) const override;

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override;
  bool verify_rosbag_publication(const std::string & path, const std::string & directory_identity) override;
  std::optional<RosbagFileInfo> get_rosbag_file(const std::string & fault_code) const override;
  std::vector<RosbagFileInfo> get_rosbag_files(const std::string & fault_code) const override;
  std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const override;
  std::set<std::string> ambiguous_rosbag_recording_ids() const override;
  size_t get_total_rosbag_storage_bytes() const override;
  RosbagInventory rosbag_inventory() const override;
  std::vector<RosbagFileInfo> get_pending_rosbag_removals() const override;
  std::optional<RosbagFileInfo> get_pending_rosbag_removal(const std::string & path) const override;
  void set_rosbag_removal_progress(const std::string & path, const std::string & id) override;
  void finish_rosbag_removal(const std::string & path, const std::string & expected_progress) override;
  std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const override;
  std::vector<fd::FaultRecord> get_all_faults() const override;
  std::optional<std::string> get_rosbag_store_id() const override;
  void set_rosbag_store_id(const std::string & store_id) override;
  std::string get_or_create_rosbag_journal_owner_id(const std::string & proposed) override;
  std::vector<std::string> reclassify_healed_as_cleared(const KeepHealedFn & keep_healed = {}) override;

  /// Get the database path
  const std::string & db_path() const {
    return db_path_;
  }

 private:
  /// Create or migrate the schema. Runs, with every migration below, in one transaction the
  /// constructor opens.
  void initialize_schema();

  /// Whether rosbag_files still carries the legacy column-level UNIQUE on
  /// fault_code. Detected from the schema itself (PRAGMA index_list, origin 'u')
  /// rather than from a version counter, so a fresh database, a migrated one and
  /// one migrated by a later release all answer correctly with no bookkeeping.
  bool rosbag_files_has_unique_constraint() const;

  /// Rebuild rosbag_files without the legacy UNIQUE(fault_code), so one fault can
  /// hold several recordings. SQLite cannot drop a column constraint in place and
  /// CREATE TABLE IF NOT EXISTS is a no-op on an existing database, so this is the
  /// documented table-rebuild procedure. Idempotent; no filesystem side effects.
  void migrate_rosbag_files_drop_unique();

  /// Add and backfill recording_id on databases that predate it. Backfill runs in
  /// C++ through rosbag_recording_id() so the basename rule has one implementation.
  void migrate_rosbag_files_add_recording_id();

  /// Whether any row at all still references @p file_path. Caller holds mutex_.
  /// @throws std::runtime_error when the check fails; a failed check is never "unreferenced"
  bool path_referenced(const std::string & file_path) const;

  /// report_fault_event body without taking mutex_ or opening a transaction. Caller holds mutex_
  /// and wraps the call, so the fault row and any near-miss row commit together.
  bool report_fault_event_locked(const std::string & fault_code, fd::ReportKind kind, uint8_t severity,
                                 const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                                 const DebounceConfig & config);

  /// Append one entry to the near-miss series and evict the oldest entries beyond
  /// max_near_misses_per_fault_. Caller holds mutex_ and has already written the fault row.
  /// @param fault_code The fault code that nearly confirmed
  /// @param occurred_at_ns Timestamp of the report
  /// @param debounce_counter Counter value after the report
  /// @param config Debounce config the report was evaluated against
  /// @param severity Severity carried by the report
  /// @param source_id Reporting source
  /// @param resulting_status Fault status after the report was applied
  void record_near_miss_locked(const std::string & fault_code, int64_t occurred_at_ns, int32_t debounce_counter,
                               const DebounceConfig & config, uint8_t severity, const std::string & source_id,
                               const std::string & resulting_status);

  /// Run a plain SQL statement or throw with the SQLite error. Caller holds mutex_.
  void exec_or_throw(const char * sql);

  /// Parse JSON array string to vector of strings
  std::vector<std::string> parse_json_array(const std::string & json_str) const;

  /// Serialize vector of strings to JSON array string
  static std::string serialize_json_array(const std::vector<std::string> & vec);

  std::string db_path_;
  core::LogSink & log_sink_;
  sqlite3 * db_{nullptr};
  mutable std::mutex mutex_;
  DebounceConfig config_;
  size_t max_snapshots_per_fault_{0};    ///< 0 = unlimited
  size_t max_near_misses_per_fault_{0};  ///< 0 = unlimited
  bool retain_snapshots_on_clear_{false};
};

}  // namespace ros2_medkit_fault_manager
