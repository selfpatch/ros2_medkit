// Copyright 2026 gstavrinos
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

#include <pqxx/pqxx>

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "ros2_medkit_fault_manager/core/log_sink.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/fifo_mutex.hpp"

namespace ros2_medkit_fault_manager {

/// PostgreSQL-based fault storage implementation with persistence
/// Thread-safe implementation using mutex protection on connection access
class PgFaultStorage : public FaultStorage {
 public:
  using FaultStorage::IgnorableConnectionException;
  /// Create PostgreSQL fault storage. An unreachable server is not an error: every call then throws
  /// IgnorableConnectionException until a connection succeeds, and the schema is created then.
  /// @param conn_info libpq connection string or URI; empty uses the libpq environment variables
  /// @throws std::invalid_argument if libpq rejects @p conn_info
  /// @throws std::runtime_error if the server accepts the connection but the schema cannot be created
  /// @param log_sink Receives storage log lines; must outlive the storage
  PgFaultStorage(const std::string & conn_info, core::LogSink & log_sink);

  /// Same as above, with the retry policy.
  /// @param conn_info libpq connection string or URI; empty uses the libpq environment variables
  /// @param max_retries Attempts after the first one, for a connect and for a transaction. Must be >= 0.
  /// @param reconnection_delay_ms Delay in milliseconds between two attempts
  /// @throws std::invalid_argument if libpq rejects @p conn_info
  /// @throws std::runtime_error if the server accepts the connection but the schema cannot be created
  PgFaultStorage(const std::string & conn_info, const int max_retries, const unsigned reconnection_delay_ms,
                 core::LogSink & log_sink);

  /// Destructor - closes database connection
  ~PgFaultStorage() override;

  // Non-copyable, non-movable (owns PostgreSQL connection)
  PgFaultStorage(const PgFaultStorage &) = delete;
  PgFaultStorage & operator=(const PgFaultStorage &) = delete;
  PgFaultStorage(PgFaultStorage &&) = delete;
  PgFaultStorage & operator=(PgFaultStorage &&) = delete;

  void set_debounce_config(const DebounceConfig & config) override;
  DebounceConfig get_debounce_config() const override;

  bool report_fault_event(const FaultId & id, fd::ReportKind kind, uint8_t severity, const std::string & description,
                          const std::string & source_id, int64_t timestamp_ns, const DebounceConfig & config) override;

  /// One transaction for the whole batch. A lost connection or a commit in doubt throws
  /// StorageUnavailableError; a commit in doubt may have been applied.
  std::vector<BatchReportResult> apply_report_batch(const std::vector<BatchReport> & batch) override;

  std::vector<FaultEntry> list_fault_entries(bool filter_by_severity, uint8_t severity,
                                             const std::vector<std::string> & statuses) const override;

  std::optional<fd::FaultRecord> get_fault(const FaultId & id) const override;

  std::vector<FaultId> get_ids_by_code(const std::string & fault_code) const override;

  bool clear_fault(const FaultId & id, std::optional<fd::FaultRecord> * before = nullptr) override;

  /// Asks the server for the status of the transaction (txid_status). NULL is kUnknown. "in progress" ends the
  /// session that runs it (pg_terminate_backend) and is kInProgress; kUnknown when no session can be ended.
  CommitStatus commit_status(int64_t transaction_id) const override;

  size_t size() const override;

  bool contains(const FaultId & id) const override;

  std::vector<FaultId>
  check_time_based_confirmation(int64_t now_ns, std::vector<fd::FaultRecord> * confirmed_faults = nullptr) override;

  void set_max_snapshots_per_fault(size_t max_count) override;
  void set_retain_snapshots_on_clear(bool retain) override;
  bool retains_snapshots_on_clear() const override;

  void store_snapshot(const SnapshotData & snapshot) override;
  void store_snapshots(const std::vector<SnapshotData> & snapshots) override;
  std::vector<SnapshotData> get_snapshots(const FaultId & id, const std::string & topic_filter = "") const override;
  int64_t get_max_capture_id() const override;

  void store_freeze_frame(const FreezeFrameData & frame) override;
  std::optional<FreezeFrameData> get_freeze_frame(const FaultId & id) const override;
  size_t set_max_near_misses_per_fault(size_t max_count) override;
  std::vector<NearMissRecord> get_near_misses(const FaultId & id) const override;

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override;
  std::optional<RosbagFileInfo> get_rosbag_file(const FaultId & id) const override;
  std::vector<RosbagFileInfo> get_rosbag_files(const FaultId & id) const override;
  std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const override;
  size_t get_total_rosbag_storage_bytes() const override;
  std::vector<RosbagFileInfo> get_all_rosbag_files() const override;
  std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const override;
  std::vector<fd::FaultRecord> get_all_faults() const override;
  std::optional<std::string> get_rosbag_store_id() const override;
  void set_rosbag_store_id(const std::string & store_id) override;
  std::vector<FaultId>
  reclassify_healed_as_cleared(const KeepHealedFn & keep_healed = {},
                               std::vector<fd::FaultRecord> * reclassified_faults = nullptr) override;

  /// Get the connection info string used to initialize the database
  const std::string & conn_info() const {
    return conn_info_;
  }

  /// "host=... port=... dbname=... user=..." from database_url and the libpq defaults. With a service,
  /// "service=..." and the keys database_url sets. Never the password.
  std::string target() const;

  /// Whether a connection to the server is open.
  bool connected() const;

 private:
  /// Runs @p query in @p tx. An INSERT, UPDATE or DELETE sets transaction_wrote_, read after the commit.
  template <typename... Args>
  pqxx::result execute(pqxx::work & tx, const std::string & query, Args &&... args) const;

  /// Open a new connection unless the current one is open. @p single_attempt tries once. Caller holds mutex_.
  void ensure_connection(bool single_attempt) const;

  /// How run_in_transaction() reports a commit whose outcome libpqxx does not know (pqxx::in_doubt_error).
  enum class InDoubt {
    kAsFailure,  ///< Like any other failure
    kReport,     ///< As FaultStorage::CommitInDoubtException, without a retry
    kRosbag,     ///< As RosbagCommitInDoubt, without a retry
  };

  /// Run @p fn in one transaction and commit. On a broken connection, reconnect and run it again. Caller holds mutex_.
  /// A lock wait or a statement past its bound throws StorageUnavailableError, with no second attempt. Under
  /// SingleAttemptWrites a broken connection is not retried either.
  template <typename Fn>
  auto run_in_transaction(const char * what, Fn && fn,
                          InDoubt in_doubt = InDoubt::kAsFailure) const -> decltype(fn(std::declval<pqxx::work &>()));

  /// Throw the failure of a transaction: IgnorableConnectionException after fail_round() when the
  /// connection is closed, std::runtime_error otherwise. Caller holds mutex_.
  [[noreturn]] void throw_transaction_failure(const char * what, const std::string & error) const;

  /// run_in_transaction with no lock or statement bound. Startup only. Caller holds mutex_.
  template <typename Fn>
  auto run_startup(const char * what, Fn && fn) const -> decltype(fn(std::declval<pqxx::work &>()));

  /// run_in_transaction for a write. Each attempt is bounded. After a lock wait or a statement past its bound,
  /// @p lock (on mutex_) is released for a backoff before the next attempt. After 5 s it throws
  /// StorageUnavailableError. Under SingleAttemptWrites it runs once. @p lock is held again on return and throw.
  /// A commit in doubt is never retried.
  template <typename Fn>
  auto run_write(const char * what, std::unique_lock<FifoMutex> & lock, Fn && fn,
                 InDoubt in_doubt = InDoubt::kAsFailure) const -> decltype(fn(std::declval<pqxx::work &>()));

  /// Body of run_in_transaction, run_write and run_startup. @p write_lock is null but for run_write.
  template <typename Fn>
  auto run_transaction(const char * what, std::unique_lock<FifoMutex> * write_lock, bool bounded, InDoubt in_doubt,
                       Fn && fn) const -> decltype(fn(std::declval<pqxx::work &>()));

  /// The id of @p tx, for commit_status().
  int64_t current_transaction_id(pqxx::work & tx) const;

  /// Create the tables and indexes that do not exist yet, in @p tx, and check the columns of existing ones.
  /// Runs no DDL when every table and index exists.
  void create_schema(pqxx::work & tx) const;

  /// Bring tables written before records were keyed by (fault_code, owner) to the current layout, in @p tx.
  /// Each legacy row becomes the shared record of its code, with every child row attached to it. Does nothing
  /// on a fresh database or one already migrated.
  void migrate_to_owner_identity(pqxx::work & tx) const;

  /// Whether @p table exists in the current schema.
  bool table_exists(pqxx::work & tx, const char * table) const;

  /// Whether @p table has @p column in the current schema.
  bool table_has_column(pqxx::work & tx, const char * table, const char * column) const;

  /// Drop the PRIMARY KEY of @p table, whatever it is named.
  void drop_primary_key(pqxx::work & tx, const char * table) const;

  /// The CREATE ... IF NOT EXISTS statements of every table and index, in @p tx.
  void create_schema_objects(pqxx::work & tx) const;

  /// @p text with every copy of the known password replaced by "***".
  std::string redact(std::string text) const;

  /// Drop the connection and start the backoff after a failed round. Caller holds mutex_.
  void fail_round(const std::string & error) const;

  /// get_fault body in @p tx. Caller holds mutex_.
  std::optional<fd::FaultRecord> get_fault_in(pqxx::work & tx, const FaultId & id) const;

  /// report_fault_event body without taking mutex_ or opening a transaction. Caller holds mutex_
  /// and supplies the transaction, so the fault row and any near-miss row commit together.
  bool report_fault_event_locked(const FaultId & id, fd::ReportKind kind, uint8_t severity,
                                 const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                                 const DebounceConfig & config, pqxx::work & tx);

  /// Append one entry to the near-miss series and evict the oldest entries beyond
  /// max_near_misses_per_fault_. Caller holds mutex_ and has already written the fault row.
  /// @param id The record that nearly confirmed; it scopes the series
  /// @param occurred_at_ns Timestamp of the report
  /// @param debounce_counter Counter value after the report
  /// @param config Debounce config the report was evaluated against
  /// @param severity Severity carried by the report
  /// @param source_id Source that sent the report
  /// @param resulting_status Fault status after the report was applied
  /// @param tx Transaction the fault row was written in
  void record_near_miss_locked(const FaultId & id, int64_t occurred_at_ns, int32_t debounce_counter,
                               const DebounceConfig & config, uint8_t severity, const std::string & source_id,
                               const std::string & resulting_status, pqxx::work & tx);

  /// One row selected with kFaultColumns, as a record.
  fd::FaultRecord read_fault_row(const pqxx::row & r) const;

  /// Deserialize JSON array string from PostgreSQL TEXT/JSONB field
  std::vector<std::string> parse_json_array(const std::string & json_str) const;

  /// Serialize vector of strings to JSON array string (for PostgreSQL JSONB)
  static std::string serialize_json_array(const std::vector<std::string> & vec);

  std::string conn_info_;
  core::LogSink & log_sink_;
  /// conn_info_ in libpq key='value' form, with the default timeouts. Holds the password.
  std::string connect_string_;
  /// Password from conn_info_ or PGPASSWORD, removed from error text. Empty when unknown.
  std::string password_;
  /// No connection attempt before this time; set after a failed round. Guarded by mutex_.
  mutable std::chrono::steady_clock::time_point next_connect_attempt_{};
  /// Reason of the last failed round, reported until the next one. Guarded by mutex_.
  mutable std::string last_connect_error_;
  /// The last connection round failed; the next one makes a single attempt. Guarded by mutex_.
  mutable bool connect_failed_{false};
  /// Mutable: a reconnect replaces the connection but does not change the stored data.
  mutable std::unique_ptr<pqxx::connection> db_conn_;
  /// Whether the schema was created on the current connection. Guarded by mutex_.
  mutable bool schema_ready_{false};
  /// The open transaction ran a write statement. Guarded by mutex_.
  mutable bool transaction_wrote_{false};
  /// Serializes every call on the one connection. FIFO: a clear that asks during a quota sweep gets the
  /// connection after the sweep's current call, not after the sweep.
  mutable FifoMutex mutex_;
  DebounceConfig config_;
  size_t max_snapshots_per_fault_{0};    ///< 0 = unlimited
  size_t max_near_misses_per_fault_{0};  ///< 0 = unlimited
  bool retain_snapshots_on_clear_{false};
  int max_retries_{1};  ///< Attempts after the first one. Must be >= 0.
  unsigned reconnection_delay_{500};
};

}  // namespace ros2_medkit_fault_manager
