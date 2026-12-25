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

#include "ros2_medkit_fault_manager/sqlite_fault_storage.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace ros2_medkit_fault_manager {

namespace {

constexpr int kBusyTimeoutMs = 5000;
constexpr auto kWriteRetryFirst = std::chrono::milliseconds(1);
constexpr auto kWriteRetryMax = std::chrono::milliseconds(100);

/// Result codes after which a later attempt may succeed: a lock, a full disk, an I/O error, a file
/// that cannot be opened now.
bool is_unavailable(int rc) {
  switch (rc & 0xff) {
    case SQLITE_BUSY:
    case SQLITE_LOCKED:
    case SQLITE_FULL:
    case SQLITE_IOERR:
    case SQLITE_CANTOPEN:
      return true;
    default:
      return false;
  }
}

/// Throws @p context with the error @p db reports now: StorageUnavailableError when a later attempt
/// may succeed, std::runtime_error otherwise. Call it right after the failed call.
[[noreturn]] void throw_sqlite_error(sqlite3 * db, const std::string & context) {
  std::string message = context + ": " + sqlite3_errmsg(db);
  if (is_unavailable(sqlite3_extended_errcode(db))) {
    throw StorageUnavailableError(message);
  }
  throw std::runtime_error(message);
}

/// RAII wrapper for SQLite statements
class SqliteStatement {
 public:
  SqliteStatement(sqlite3 * db, const char * sql) : db_(db) {
    if (sqlite3_prepare_v2(db, sql, -1, &stmt_, nullptr) != SQLITE_OK) {
      throw_sqlite_error(db, "Failed to prepare statement");
    }
  }

  ~SqliteStatement() {
    if (stmt_) {
      sqlite3_finalize(stmt_);
    }
  }

  // See the identical note on `Stmt` in fault_audit_log.cpp: the moves were
  // already suppressed by the user-declared destructor and copies, and every
  // use in this file is a direct-initialized local, so declaring them deleted
  // is a statement of intent rather than a change.
  SqliteStatement(const SqliteStatement &) = delete;
  SqliteStatement & operator=(const SqliteStatement &) = delete;
  SqliteStatement(SqliteStatement &&) = delete;
  SqliteStatement & operator=(SqliteStatement &&) = delete;

  sqlite3_stmt * get() const {
    return stmt_;
  }

  void bind_text(int index, const std::string & value) {
    const auto size = value.size();
    if (size > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
      throw std::runtime_error("Failed to bind text: value size exceeds SQLite int length limit");
    }
    const auto length = static_cast<int>(size);
    if (sqlite3_bind_text(stmt_, index, value.c_str(), length, SQLITE_TRANSIENT) != SQLITE_OK) {
      throw_sqlite_error(db_, "Failed to bind text");
    }
  }

  void bind_int(int index, int value) {
    if (sqlite3_bind_int(stmt_, index, value) != SQLITE_OK) {
      throw_sqlite_error(db_, "Failed to bind int");
    }
  }

  void bind_int64(int index, int64_t value) {
    if (sqlite3_bind_int64(stmt_, index, value) != SQLITE_OK) {
      throw_sqlite_error(db_, "Failed to bind int64");
    }
  }

  int step() {
    return sqlite3_step(stmt_);
  }

  /// One step of a read: true on a row, false when the rows are done. Any other result throws, so
  /// a failed read never looks like "no rows".
  bool step_row() {
    const int rc = sqlite3_step(stmt_);
    if (rc == SQLITE_ROW) {
      return true;
    }
    if (rc == SQLITE_DONE) {
      return false;
    }
    throw_sqlite_error(db_, "Failed to read from the fault database");
  }

  void reset() {
    sqlite3_reset(stmt_);
    sqlite3_clear_bindings(stmt_);
  }

  std::string column_text(int index) {
    const auto * text = reinterpret_cast<const char *>(sqlite3_column_text(stmt_, index));
    return text ? std::string(text) : std::string();
  }

  int column_int(int index) {
    return sqlite3_column_int(stmt_, index);
  }

  int64_t column_int64(int index) {
    return sqlite3_column_int64(stmt_, index);
  }

 private:
  sqlite3 * db_;
  sqlite3_stmt * stmt_{nullptr};
};

/// The strings of a JSON array written by serialize_json_array. A malformed value is logged and
/// yields what was read before the text went wrong.
std::vector<std::string> parse_json_array(const std::string & json_str, core::LogSink & sink) {
  std::vector<std::string> result;

  if (json_str.size() < 2 || json_str.front() != '[' || json_str.back() != ']') {
    if (!json_str.empty()) {
      core::logf(sink, core::LogLevel::kWarn, "sqlite_fault_storage", "Malformed JSON array in database: '%s'",
                 json_str.c_str());
    }
    return result;
  }

  const std::string content = json_str.substr(1, json_str.size() - 2);
  size_t pos = 0;
  while (pos < content.size()) {
    while (pos < content.size() && std::isspace(static_cast<unsigned char>(content[pos])) != 0) {
      ++pos;
    }
    if (pos >= content.size() || content[pos] != '"') {
      break;
    }
    ++pos;  // past the opening quote

    std::string value;
    while (pos < content.size() && content[pos] != '"') {
      if (content[pos] != '\\' || pos + 1 >= content.size()) {
        value.push_back(content[pos]);
        ++pos;
        continue;
      }
      const char escaped = content[pos + 1];
      pos += 2;
      switch (escaped) {
        case 'b':
          value.push_back('\b');
          break;
        case 'f':
          value.push_back('\f');
          break;
        case 'n':
          value.push_back('\n');
          break;
        case 'r':
          value.push_back('\r');
          break;
        case 't':
          value.push_back('\t');
          break;
        case 'u': {
          // serialize_json_array writes only \u00XX, for control bytes.
          if (pos + 4 <= content.size() && content.compare(pos, 2, "00") == 0) {
            char * end = nullptr;
            const std::string digits = content.substr(pos + 2, 2);
            const auto code = std::strtol(digits.c_str(), &end, 16);
            if (end != nullptr && *end == '\0') {
              value.push_back(static_cast<char>(code));
              pos += 4;
              break;
            }
          }
          value.push_back('u');
          break;
        }
        default:
          value.push_back(escaped);  // covers \" \\ and \/
          break;
      }
    }
    if (pos < content.size()) {
      ++pos;  // past the closing quote
    }
    result.push_back(std::move(value));

    while (pos < content.size() &&
           (std::isspace(static_cast<unsigned char>(content[pos])) != 0 || content[pos] == ',')) {
      ++pos;
    }
  }
  return result;
}

/// Columns every fault read selects, in the order read_fault_row and read_fault_owner decode them.
constexpr const char * kFaultColumns =
    "fault_code, severity, description, first_occurred_ns, last_occurred_ns, "
    "occurrence_count, status, reporting_sources, last_passed_ns, owner, confirmed_at_ns";

fd::FaultRecord read_fault_row(SqliteStatement & stmt, core::LogSink & sink) {
  fd::FaultRecord fault;
  fault.fault_code = stmt.column_text(0);
  fault.severity = static_cast<uint8_t>(stmt.column_int(1));
  fault.description = stmt.column_text(2);
  fault.first_occurred_ns = stmt.column_int64(3);
  fault.last_occurred_ns = stmt.column_int64(4);
  fault.occurrence_count = static_cast<uint32_t>(stmt.column_int64(5));
  fault.status = stmt.column_text(6);
  fault.reporting_sources = parse_json_array(stmt.column_text(7), sink);
  fault.last_passed_ns = stmt.column_int64(8);
  fault.owner = stmt.column_text(9);
  fault.confirmed_at_ns = stmt.column_int64(10);
  return fault;
}

std::string read_fault_owner(SqliteStatement & stmt) {
  return stmt.column_text(9);
}

}  // namespace

SqliteFaultStorage::SqliteFaultStorage(const std::string & db_path, core::LogSink & log_sink)
  : db_path_(db_path), log_sink_(log_sink) {
  int flags = SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX;
  if (sqlite3_open_v2(db_path.c_str(), &db_, flags, nullptr) != SQLITE_OK) {
    std::string error = db_ ? sqlite3_errmsg(db_) : "Unknown error";
    if (db_) {
      sqlite3_close(db_);
      db_ = nullptr;
    }
    throw std::runtime_error("Failed to open database '" + db_path + "': " + error);
  }

  // Enable WAL mode for better concurrent performance
  char * err_msg = nullptr;
  if (sqlite3_exec(db_, "PRAGMA journal_mode=WAL;", nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    sqlite3_close(db_);
    db_ = nullptr;
    throw std::runtime_error("Failed to enable WAL mode: " + error);
  }

  // A report answered as stored must survive a power cut: sync the WAL on every commit, whatever
  // the build's default.
  if (sqlite3_exec(db_, "PRAGMA synchronous=FULL;", nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    sqlite3_close(db_);
    db_ = nullptr;
    throw std::runtime_error("Failed to set synchronous=FULL: " + error);
  }

  // Reads and the schema setup wait this long for a busy database. Writes use begin_write().
  sqlite3_busy_timeout(db_, kBusyTimeoutMs);

  // The schema setup and every migration are one transaction: a failed step leaves the database as
  // it was.
  try {
    exec_or_throw("BEGIN IMMEDIATE");
    try {
      initialize_schema();
      exec_or_throw("COMMIT");
    } catch (...) {
      sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
      throw;
    }
  } catch (...) {
    sqlite3_close(db_);
    db_ = nullptr;
    throw;
  }
}

SqliteFaultStorage::~SqliteFaultStorage() {
  if (db_) {
    sqlite3_close(db_);
  }
}

void SqliteFaultStorage::set_debounce_config(const DebounceConfig & config) {
  std::lock_guard<std::mutex> lock(mutex_);
  config_ = config;
}

DebounceConfig SqliteFaultStorage::get_debounce_config() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return config_;
}

void SqliteFaultStorage::initialize_schema() {
  // A row is one fault RECORD, identified by (fault_code, owner). Uniqueness is the
  // index below, never a column constraint, per the house rule spelled out at the
  // rosbag_files table: a column constraint cannot be dropped with ALTER TABLE and
  // forces a full rebuild the day the identity changes again.
  //
  // owner is the shared owner for a code every source feeds, or the source_id for a
  // per_source code. reporting_sources lists every source that reported the record.
  const char * create_faults_table_sql = R"(
    CREATE TABLE IF NOT EXISTS faults (
      fault_code TEXT NOT NULL,
      severity INTEGER NOT NULL,
      description TEXT NOT NULL,
      first_occurred_ns INTEGER NOT NULL,
      last_occurred_ns INTEGER NOT NULL,
      occurrence_count INTEGER NOT NULL,
      status TEXT NOT NULL,
      reporting_sources TEXT NOT NULL,
      debounce_counter INTEGER NOT NULL DEFAULT 0,
      last_failed_ns INTEGER NOT NULL DEFAULT 0,
      last_passed_ns INTEGER NOT NULL DEFAULT 0,
      confirmed_at_ns INTEGER NOT NULL DEFAULT 0,
      owner TEXT NOT NULL
    );
  )";

  char * err_msg = nullptr;
  if (sqlite3_exec(db_, create_faults_table_sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create faults table: " + error);
  }

  // Migration: databases created before confirmed_at_ns existed keep their rows;
  // the column arrives as 0 (= confirmation time unknown). Consumers (the
  // compliance timeline) treat 0 as "not recorded".
  {
    bool has_confirmed_at = false;
    SqliteStatement info(db_, "PRAGMA table_info(faults)");
    while (info.step_row()) {
      if (info.column_text(1) == "confirmed_at_ns") {
        has_confirmed_at = true;
        break;
      }
    }
    if (!has_confirmed_at) {
      if (sqlite3_exec(db_, "ALTER TABLE faults ADD COLUMN confirmed_at_ns INTEGER NOT NULL DEFAULT 0", nullptr,
                       nullptr, &err_msg) != SQLITE_OK) {
        std::string error = err_msg ? err_msg : "Unknown error";
        sqlite3_free(err_msg);
        throw std::runtime_error("Failed to add confirmed_at_ns column: " + error);
      }
    }
  }

  // Migration: releases that advanced last_occurred_ns on PASSED events left
  // inflated rows behind, and a latched CONFIRMED fault that only ever heals
  // would keep the wrong timestamp forever. last_failed_ns holds the true
  // last occurrence; last_occurred_ns can only exceed it via that old bug.
  if (sqlite3_exec(db_,
                   "UPDATE faults SET last_occurred_ns = last_failed_ns "
                   "WHERE last_failed_ns > 0 AND last_occurred_ns > last_failed_ns",
                   nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to repair last_occurred_ns rows: " + error);
  }

  // Create snapshots table for storing topic data captured when faults are confirmed
  const char * create_snapshots_table_sql = R"(
    CREATE TABLE IF NOT EXISTS snapshots (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      fault_code TEXT NOT NULL,
      owner TEXT NOT NULL DEFAULT '',
      topic TEXT NOT NULL,
      message_type TEXT NOT NULL,
      data TEXT NOT NULL,
      captured_at_ns INTEGER NOT NULL
    );
    CREATE INDEX IF NOT EXISTS idx_snapshots_fault_code ON snapshots(fault_code);
    CREATE INDEX IF NOT EXISTS idx_snapshots_fault_topic ON snapshots(fault_code, topic);
  )";

  if (sqlite3_exec(db_, create_snapshots_table_sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create snapshots table: " + error);
  }

  // Create freeze_frames table: one compact JSON dict of captured topic values per fault
  // RECORD. Unlike snapshots, freeze frames are keyed by the record identity and are NOT
  // removed on clear_fault, so the confirmed-state record is retained after acknowledgement.
  // Uniqueness through the index, not a column constraint, per the house rule.
  const char * create_freeze_frames_table_sql = R"(
    CREATE TABLE IF NOT EXISTS freeze_frames (
      fault_code TEXT NOT NULL,
      owner TEXT NOT NULL,
      data TEXT NOT NULL,
      captured_at_ns INTEGER NOT NULL
    );
  )";

  if (sqlite3_exec(db_, create_freeze_frames_table_sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create freeze_frames table: " + error);
  }

  // Migration: snapshots gained capture_id, which groups the rows of one capture.
  // Without it the per-fault cap could not tell where a capture ended and trimmed
  // by row, storing a confirmation's values in part. Rows written before it read
  // as capture 0 - one legacy set, which is how they behaved anyway.
  {
    bool has_capture_id = false;
    SqliteStatement info(db_, "PRAGMA table_info(snapshots)");
    while (info.step_row()) {
      if (info.column_text(1) == "capture_id") {
        has_capture_id = true;
        break;
      }
    }
    if (!has_capture_id) {
      if (sqlite3_exec(db_, "ALTER TABLE snapshots ADD COLUMN capture_id INTEGER NOT NULL DEFAULT 0", nullptr, nullptr,
                       &err_msg) != SQLITE_OK) {
        std::string error = err_msg ? err_msg : "Unknown error";
        sqlite3_free(err_msg);
        throw std::runtime_error("Failed to add capture_id column: " + error);
      }
    }
  }

  // Create near_misses table: append-only series of FAILED reports that moved the debounce
  // counter without confirming the fault. One row per qualifying report, never updated in
  // place, and NOT removed on clear_fault - acknowledging a fault cycle must not erase how
  // often that record approached confirmation. A row belongs to the record named by
  // (fault_code, owner) and keeps the source_id that reported it. Bounded per record by the
  // caller-supplied limit, evicting the oldest rows first.
  const char * create_near_misses_table_sql = R"(
    CREATE TABLE IF NOT EXISTS near_misses (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      fault_code TEXT NOT NULL,
      owner TEXT NOT NULL DEFAULT '',
      occurred_at_ns INTEGER NOT NULL,
      debounce_counter INTEGER NOT NULL,
      confirmation_threshold INTEGER NOT NULL,
      severity INTEGER NOT NULL,
      source_id TEXT NOT NULL,
      resulting_status TEXT NOT NULL DEFAULT ''
    );
  )";

  if (sqlite3_exec(db_, create_near_misses_table_sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create near_misses table: " + error);
  }

  // Migration: rows written before resulting_status existed keep their data; the column arrives
  // empty, which consumers read as "latch state not recorded".
  {
    bool has_resulting_status = false;
    SqliteStatement info(db_, "PRAGMA table_info(near_misses)");
    while (info.step_row()) {
      if (info.column_text(1) == "resulting_status") {
        has_resulting_status = true;
        break;
      }
    }
    if (!has_resulting_status) {
      if (sqlite3_exec(db_, "ALTER TABLE near_misses ADD COLUMN resulting_status TEXT NOT NULL DEFAULT ''", nullptr,
                       nullptr, &err_msg) != SQLITE_OK) {
        std::string error = err_msg ? err_msg : "Unknown error";
        sqlite3_free(err_msg);
        throw std::runtime_error("Failed to add resulting_status column: " + error);
      }
    }
  }

  // Create rosbag_files table. One row = one LINK (a fault record claiming a recording):
  // several records of a burst link to one bag, and one record links to several bags
  // over time. Bytes belong to file_path, not to the row.
  //
  // House rule, learned the hard way here: uniqueness is expressed with
  // CREATE UNIQUE INDEX, never as a column constraint. The original
  // `fault_code TEXT NOT NULL UNIQUE` could not be dropped with ALTER TABLE and
  // forced the full table rebuild in migrate_rosbag_files_drop_unique() below.
  // A named index would have been one DROP INDEX.
  const char * create_rosbag_files_table_sql = R"(
    CREATE TABLE IF NOT EXISTS rosbag_files (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      fault_code TEXT NOT NULL,
      owner TEXT NOT NULL DEFAULT '',
      recording_id TEXT NOT NULL DEFAULT '',
      file_path TEXT NOT NULL,
      format TEXT NOT NULL,
      duration_sec REAL NOT NULL,
      size_bytes INTEGER NOT NULL,
      created_at_ns INTEGER NOT NULL
    );
  )";

  if (sqlite3_exec(db_, create_rosbag_files_table_sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create rosbag_files table: " + error);
  }

  // Order matters: drop the legacy constraint before adding the column, so the
  // rebuild only ever has to copy the old column set.
  migrate_rosbag_files_drop_unique();
  migrate_rosbag_files_add_recording_id();

  // After the rosbag rebuilds, so it sees a rosbag_files whose column set is settled:
  // the rebuild above copies a fixed column list and would drop an owner column added
  // before it.
  migrate_faults_add_owner();

  // After the migration, which adds owner to near_misses and snapshots on a database that predates it.
  // The per-record trims and reads of both tables go through these.
  if (sqlite3_exec(db_,
                   "DROP INDEX IF EXISTS idx_near_misses_fault_code;"
                   "CREATE INDEX IF NOT EXISTS idx_near_misses_record ON near_misses(fault_code, owner, id);"
                   "CREATE INDEX IF NOT EXISTS idx_snapshots_record ON snapshots(fault_code, owner, capture_id);",
                   nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create record indexes: " + error);
  }

  // The record identity, expressed as an index rather than a PRIMARY KEY so the next
  // identity change is a DROP INDEX instead of another table rebuild.
  if (sqlite3_exec(db_, "CREATE UNIQUE INDEX IF NOT EXISTS idx_faults_code_owner ON faults(fault_code, owner)", nullptr,
                   nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create faults unique index: " + error);
  }

  if (sqlite3_exec(db_,
                   "CREATE UNIQUE INDEX IF NOT EXISTS idx_freeze_frames_code_owner ON freeze_frames(fault_code, owner)",
                   nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create freeze_frames unique index: " + error);
  }

  // Indexes last, so they serve a fresh table and a rebuilt one alike.
  //
  // idx_rosbag_files_path is capability, not tuning: path_referenced() scans on
  // file_path on every delete, against a table that now holds N rows per fault
  // instead of one.
  const char * create_rosbag_files_indexes_sql = R"(
    CREATE INDEX IF NOT EXISTS idx_rosbag_files_fault_code ON rosbag_files(fault_code);
    CREATE INDEX IF NOT EXISTS idx_rosbag_files_created_at ON rosbag_files(created_at_ns);
    CREATE INDEX IF NOT EXISTS idx_rosbag_files_fault_created ON rosbag_files(fault_code, owner, created_at_ns, id);
    CREATE INDEX IF NOT EXISTS idx_rosbag_files_recording ON rosbag_files(recording_id);
    CREATE INDEX IF NOT EXISTS idx_rosbag_files_path ON rosbag_files(file_path);
  )";

  if (sqlite3_exec(db_, create_rosbag_files_indexes_sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create rosbag_files indexes: " + error);
  }

  // The grain the old UNIQUE was reaching for, expressed correctly. Keyed on
  // file_path rather than recording_id: file_path is the identity of the thing on
  // disk. Two bags in different directories sharing a basename would, under a
  // recording_id key, make the second store silently REPLACE the first - a lost
  // recording. Under a file_path key the same collision is only a mislabelled
  // download. Deduplicate first, because a legacy database rebuilt above may hold
  // rows this index would reject.
  if (sqlite3_exec(db_,
                   "DELETE FROM rosbag_files WHERE id NOT IN "
                   "(SELECT MAX(id) FROM rosbag_files GROUP BY fault_code, owner, file_path)",
                   nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to deduplicate rosbag_files rows: " + error);
  }

  if (sqlite3_exec(db_,
                   "CREATE UNIQUE INDEX IF NOT EXISTS idx_rosbag_files_fault_path "
                   "ON rosbag_files(fault_code, owner, file_path)",
                   nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create rosbag_files unique index: " + error);
  }

  // One row, id 1: the id the store marker in storage_path holds.
  if (sqlite3_exec(db_, "CREATE TABLE IF NOT EXISTS rosbag_store (id INTEGER PRIMARY KEY, store_id TEXT NOT NULL)",
                   nullptr, nullptr, &err_msg) != SQLITE_OK) {
    std::string error = err_msg ? err_msg : "Unknown error";
    sqlite3_free(err_msg);
    throw std::runtime_error("Failed to create rosbag_store table: " + error);
  }
}

bool SqliteFaultStorage::rosbag_files_has_unique_constraint() const {
  // origin 'u' == an index SQLite created for a UNIQUE table/column constraint,
  // which ALTER TABLE cannot drop. 'c' == CREATE [UNIQUE] INDEX, which it can.
  // The INTEGER PRIMARY KEY AUTOINCREMENT is a rowid alias and produces no
  // index_list row at all, so it cannot be mistaken for one, and our own
  // idx_rosbag_files_fault_path reports 'c'. That asymmetry is the whole reason
  // this probe works without a version counter to maintain.
  SqliteStatement info(db_, "PRAGMA index_list(rosbag_files)");
  while (info.step_row()) {
    if (info.column_text(3) == "u") {
      return true;
    }
  }
  return false;
}

void SqliteFaultStorage::migrate_rosbag_files_drop_unique() {
  if (!rosbag_files_has_unique_constraint()) {
    return;  // fresh table, or already migrated - safe to re-run on every open
  }

  // SQLite's documented table-rebuild procedure. No filesystem side effects: the
  // migration only moves rows, and it must NOT interpret a row whose bag is gone
  // as garbage - with the default storage_path the bags live in the system temp
  // directory and legitimately vanish across a reboot.
  char * err_msg = nullptr;
  const auto exec = [this, &err_msg](const char * sql, const char * what) {
    if (sqlite3_exec(db_, sql, nullptr, nullptr, &err_msg) != SQLITE_OK) {
      std::string error = err_msg ? err_msg : "Unknown error";
      sqlite3_free(err_msg);
      err_msg = nullptr;
      throw std::runtime_error(std::string("rosbag_files migration failed (") + what + "): " + error);
    }
  };

  exec(
      "CREATE TABLE rosbag_files_new ("
      " id INTEGER PRIMARY KEY AUTOINCREMENT,"
      " fault_code TEXT NOT NULL,"
      " recording_id TEXT NOT NULL DEFAULT '',"
      " file_path TEXT NOT NULL,"
      " format TEXT NOT NULL,"
      " duration_sec REAL NOT NULL,"
      " size_bytes INTEGER NOT NULL,"
      " created_at_ns INTEGER NOT NULL)",
      "create new table");

  // ORDER BY id so the fresh autoincrement ids preserve the old relative order.
  // Every read below breaks created_at_ns ties by id, and a burst writes one
  // created_at_ns for all its rows, so that tiebreak is load-bearing.
  // recording_id stays '' here and is filled by the next migration step, which
  // also has to serve a database that only lacks the column.
  exec(
      "INSERT INTO rosbag_files_new "
      "(fault_code, recording_id, file_path, format, duration_sec, size_bytes, created_at_ns) "
      "SELECT fault_code, '', file_path, format, duration_sec, size_bytes, created_at_ns "
      "FROM rosbag_files ORDER BY id",
      "copy rows");

  exec("DROP TABLE rosbag_files", "drop old table");
  exec("ALTER TABLE rosbag_files_new RENAME TO rosbag_files", "rename");
}

bool SqliteFaultStorage::table_has_owner(const char * table) const {
  SqliteStatement info(db_, (std::string("PRAGMA table_info(") + table + ")").c_str());
  while (info.step_row()) {
    if (info.column_text(1) == "owner") {
      return true;
    }
  }
  return false;
}

void SqliteFaultStorage::migrate_faults_add_owner() {
  // Probed PER TABLE, not once for the whole migration: the tables come from independent
  // CREATE TABLE IF NOT EXISTS statements, so a database can hold a legacy faults table next to
  // a child table this release just created with owner already on it.
  const bool faults_needs_owner = !table_has_owner("faults");
  const bool freeze_frames_needs_owner = !table_has_owner("freeze_frames");
  const bool snapshots_needs_owner = !table_has_owner("snapshots");
  const bool rosbag_files_needs_owner = !table_has_owner("rosbag_files");
  const bool near_misses_needs_owner = !table_has_owner("near_misses");
  if (!faults_needs_owner && !freeze_frames_needs_owner && !snapshots_needs_owner && !rosbag_files_needs_owner &&
      !near_misses_needs_owner) {
    return;  // fresh database, or already migrated - safe to re-run on every open
  }

  // Every row of a legacy database is a shared record: the old schema held one row per fault
  // code, fed by every source. The row keeps its reporting_sources as written, and every child
  // row (snapshot, freeze frame, rosbag link, near miss) attaches to that shared record.
  const std::string shared = std::string("'") + kSharedOwner + "'";

  char * err_msg = nullptr;
  const auto exec = [this, &err_msg](const std::string & sql, const char * what) {
    if (sqlite3_exec(db_, sql.c_str(), nullptr, nullptr, &err_msg) != SQLITE_OK) {
      std::string error = err_msg ? err_msg : "Unknown error";
      sqlite3_free(err_msg);
      err_msg = nullptr;
      throw std::runtime_error(std::string("fault owner migration failed (") + what + "): " + error);
    }
  };

  // Runs inside the constructor's schema-setup transaction: a failed step rolls the whole
  // open back, so no transaction of its own here (SQLite has no nested BEGIN).
  {
    if (faults_needs_owner) {
      // faults: SQLite cannot change a PRIMARY KEY in place and CREATE TABLE IF NOT
      // EXISTS is a no-op on an existing database, so the identity change is the
      // documented table-rebuild procedure.
      exec(
          "CREATE TABLE faults_new ("
          " fault_code TEXT NOT NULL,"
          " severity INTEGER NOT NULL,"
          " description TEXT NOT NULL,"
          " first_occurred_ns INTEGER NOT NULL,"
          " last_occurred_ns INTEGER NOT NULL,"
          " occurrence_count INTEGER NOT NULL,"
          " status TEXT NOT NULL,"
          " reporting_sources TEXT NOT NULL,"
          " debounce_counter INTEGER NOT NULL DEFAULT 0,"
          " last_failed_ns INTEGER NOT NULL DEFAULT 0,"
          " last_passed_ns INTEGER NOT NULL DEFAULT 0,"
          " confirmed_at_ns INTEGER NOT NULL DEFAULT 0,"
          " owner TEXT NOT NULL)",
          "create new faults table");

      exec(
          "INSERT INTO faults_new (fault_code, severity, description, first_occurred_ns, last_occurred_ns, "
          " occurrence_count, status, reporting_sources, debounce_counter, last_failed_ns, last_passed_ns, "
          " confirmed_at_ns, owner) "
          "SELECT fault_code, severity, description, first_occurred_ns, last_occurred_ns, occurrence_count, status, "
          " reporting_sources, debounce_counter, last_failed_ns, last_passed_ns, "
          " confirmed_at_ns, " +
              shared + " FROM faults",
          "copy fault rows");

      exec("DROP TABLE faults", "drop old faults table");
      exec("ALTER TABLE faults_new RENAME TO faults", "rename faults");
    }

    if (freeze_frames_needs_owner) {
      // freeze_frames: same problem, same procedure.
      exec(
          "CREATE TABLE freeze_frames_new ("
          " fault_code TEXT NOT NULL,"
          " owner TEXT NOT NULL,"
          " data TEXT NOT NULL,"
          " captured_at_ns INTEGER NOT NULL)",
          "create new freeze_frames table");
      exec("INSERT INTO freeze_frames_new (fault_code, owner, data, captured_at_ns) SELECT fault_code, " + shared +
               ", data, captured_at_ns FROM freeze_frames",
           "copy freeze frames");
      exec("DROP TABLE freeze_frames", "drop old freeze_frames table");
      exec("ALTER TABLE freeze_frames_new RENAME TO freeze_frames", "rename freeze_frames");
    }

    // snapshots, rosbag_files and near_misses only gain a column: their identity is a rowid,
    // not the fault code, so ALTER TABLE is enough.
    if (snapshots_needs_owner) {
      exec("ALTER TABLE snapshots ADD COLUMN owner TEXT NOT NULL DEFAULT ''", "add snapshots.owner");
      exec("UPDATE snapshots SET owner = " + shared, "assign snapshots to shared records");
    }

    if (rosbag_files_needs_owner) {
      exec("ALTER TABLE rosbag_files ADD COLUMN owner TEXT NOT NULL DEFAULT ''", "add rosbag_files.owner");
      exec("UPDATE rosbag_files SET owner = " + shared, "assign rosbag links to shared records");

      // The rosbag indexes that carry fault_code have to widen with it. CREATE INDEX IF
      // NOT EXISTS in initialize_schema() is a no-op on an index that already exists, so
      // without these drops the unique index would keep its two-column shape.
      exec("DROP INDEX IF EXISTS idx_rosbag_files_fault_path", "drop rosbag unique index");
      exec("DROP INDEX IF EXISTS idx_rosbag_files_fault_created", "drop rosbag fault_created index");
    }

    if (near_misses_needs_owner) {
      exec("ALTER TABLE near_misses ADD COLUMN owner TEXT NOT NULL DEFAULT ''", "add near_misses.owner");
      exec("UPDATE near_misses SET owner = " + shared, "assign near misses to shared records");
    }
  }
}

void SqliteFaultStorage::migrate_rosbag_files_add_recording_id() {
  bool has_recording_id = false;
  {
    SqliteStatement info(db_, "PRAGMA table_info(rosbag_files)");
    while (info.step_row()) {
      if (info.column_text(1) == "recording_id") {
        has_recording_id = true;
        break;
      }
    }
  }

  char * err_msg = nullptr;
  if (!has_recording_id) {
    if (sqlite3_exec(db_, "ALTER TABLE rosbag_files ADD COLUMN recording_id TEXT NOT NULL DEFAULT ''", nullptr, nullptr,
                     &err_msg) != SQLITE_OK) {
      std::string error = err_msg ? err_msg : "Unknown error";
      sqlite3_free(err_msg);
      throw std::runtime_error("Failed to add recording_id column: " + error);
    }
  }

  // Backfill in C++ rather than SQL. SQLite has no basename function, and the
  // pure-SQL substitute is an unreadable nest of rtrim/replace that is correct only
  // by a slash-counting argument. Going through rosbag_recording_id() means the
  // invariant recording_id == basename(file_path) holds by construction, because
  // new inserts call the same function.
  std::vector<std::pair<int64_t, std::string>> pending;
  {
    SqliteStatement select(db_, "SELECT id, file_path FROM rosbag_files WHERE recording_id = ''");
    while (select.step_row()) {
      pending.emplace_back(select.column_int64(0), select.column_text(1));
    }
  }
  if (pending.empty()) {
    return;
  }

  for (const auto & [row_id, file_path] : pending) {
    SqliteStatement update(db_, "UPDATE rosbag_files SET recording_id = ? WHERE id = ?");
    update.bind_text(1, rosbag_recording_id(file_path));
    update.bind_int64(2, row_id);
    // A dropped result here (SQLITE_BUSY, SQLITE_FULL) would leave the row with an
    // empty recording_id while COMMIT still reported success, and a removal by
    // recording id matches no row with an empty id.
    if (update.step() != SQLITE_DONE) {
      throw_sqlite_error(db_, "Failed to backfill recording_id");
    }
  }
}

std::string SqliteFaultStorage::serialize_json_array(const std::vector<std::string> & vec) {
  std::ostringstream oss;
  oss << '[';
  for (size_t i = 0; i < vec.size(); ++i) {
    if (i > 0) {
      oss << ',';
    }
    oss << '"';
    // Escape special characters per JSON specification
    for (char c : vec[i]) {
      switch (c) {
        case '"':
          oss << "\\\"";
          break;
        case '\\':
          oss << "\\\\";
          break;
        case '\b':
          oss << "\\b";
          break;
        case '\f':
          oss << "\\f";
          break;
        case '\n':
          oss << "\\n";
          break;
        case '\r':
          oss << "\\r";
          break;
        case '\t':
          oss << "\\t";
          break;
        default:
          // Every remaining byte below 0x20 is a control character JSON forbids raw
          // inside a string and gives no short escape, so it goes out as \u00XX. A
          // source_id is whatever the reporter put on the wire, and one stray control
          // byte used to make this column unparseable for every JSON reader, SQLite's
          // json_extract included. Bytes at or above 0x20 are passed through, UTF-8
          // sequences included, which JSON allows.
          if (static_cast<unsigned char>(c) < 0x20) {
            char escape[7];
            std::snprintf(escape, sizeof(escape), "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(c)));
            oss << escape;
          } else {
            oss << c;
          }
          break;
      }
    }
    oss << '"';
  }
  oss << ']';
  return oss.str();
}

bool SqliteFaultStorage::report_fault_event(const FaultId & id, fd::ReportKind kind, uint8_t severity,
                                            const std::string & description, const std::string & source_id,
                                            int64_t timestamp_ns, const DebounceConfig & config) {
  std::unique_lock<std::mutex> lock(mutex_);

  // A PASSED report writes nothing for a fault that is not stored or is CLEARED: such a heal
  // heartbeat takes no write lock.
  if (kind != fd::ReportKind::kFailed) {
    SqliteStatement check_stmt(db_, "SELECT status FROM faults WHERE fault_code = ? AND owner = ?");
    check_stmt.bind_text(1, id.fault_code);
    check_stmt.bind_text(2, id.owner);
    if (!check_stmt.step_row() || check_stmt.column_text(0) == fd::fault_status::kCleared) {
      return false;
    }
  }

  // The read of the fault and the writes it decides share one transaction. IMMEDIATE takes the write
  // lock up front.
  begin_write(lock);
  try {
    const bool is_new_occurrence =
        report_fault_event_locked(id, kind, severity, description, source_id, timestamp_ns, config);
    commit_write();
    return is_new_occurrence;
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
}

std::vector<BatchReportResult> SqliteFaultStorage::apply_report_batch(const std::vector<BatchReport> & batch) {
  std::unique_lock<std::mutex> lock(mutex_);
  std::vector<BatchReportResult> results;
  results.reserve(batch.size());

  // A batch of PASSED reports for records that are not stored or are CLEARED writes nothing and takes
  // no write lock.
  const bool writes_nothing = std::all_of(batch.begin(), batch.end(), [this](const BatchReport & report) {
    if (report.kind == fd::ReportKind::kFailed) {
      return false;
    }
    const auto before = get_fault_locked(report.id);
    return !before || before->status == fd::fault_status::kCleared;
  });
  if (writes_nothing) {
    for (const auto & report : batch) {
      BatchReportResult result;
      result.before = get_fault_locked(report.id);
      result.after = result.before;
      results.push_back(std::move(result));
    }
    return results;
  }

  begin_write(lock, true);
  try {
    for (const auto & report : batch) {
      BatchReportResult result;
      result.before = get_fault_locked(report.id);
      // A PASSED report writes nothing for a record that is not stored or is CLEARED.
      const bool writes = report.kind == fd::ReportKind::kFailed ||
                          (result.before && result.before->status != fd::fault_status::kCleared);
      if (writes) {
        result.is_new = report_fault_event_locked(report.id, report.kind, report.severity, report.description,
                                                  report.source_id, report.timestamp_ns, report.config);
        result.after = get_fault_locked(report.id);
      } else {
        result.after = result.before;
      }
      results.push_back(std::move(result));
    }
    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
  return results;
}

bool SqliteFaultStorage::report_fault_event_locked(const FaultId & id, fd::ReportKind kind, uint8_t severity,
                                                   const std::string & description, const std::string & source_id,
                                                   int64_t timestamp_ns, const DebounceConfig & config) {
  const bool is_failed = (kind == fd::ReportKind::kFailed);
  const std::string & fault_code = id.fault_code;

  // Check if the record exists. Another record of the same code is a different row and is not touched.
  SqliteStatement check_stmt(db_,
                             "SELECT severity, occurrence_count, reporting_sources, status, debounce_counter, "
                             "confirmed_at_ns, first_occurred_ns FROM faults WHERE fault_code = ? AND owner = ?");
  check_stmt.bind_text(1, fault_code);
  check_stmt.bind_text(2, id.owner);

  if (check_stmt.step_row()) {
    // Fault exists - update it
    int existing_severity = check_stmt.column_int(0);
    int64_t existing_count = check_stmt.column_int64(1);
    std::string sources_json = check_stmt.column_text(2);
    std::string current_status = check_stmt.column_text(3);
    int32_t debounce_counter = check_stmt.column_int(4);
    int64_t confirmed_at_ns = check_stmt.column_int64(5);
    int64_t first_occurred_ns = check_stmt.column_int64(6);

    // Bring a runaway counter persisted by an older build (the bug this fixes) back into range on
    // first touch; this also keeps the +1/-1 below overflow-safe. The counter is local to this call.
    debounce_counter = clamp_debounce_counter(debounce_counter, config);

    // CLEARED faults can be reactivated by FAILED events
    bool is_reactivation = false;
    if (current_status == fd::fault_status::kCleared) {
      if (!is_failed) {
        // PASSED events for CLEARED faults are ignored
        return false;
      }
      // FAILED event reactivates - reset debounce counter to 0 so FAILED branch
      // decrements it to -1, then reuse the existing FAILED logic below. Also
      // reset first_occurred: this is a new outage cycle, not a continuation
      // of the one that just cleared.
      debounce_counter = 0;
      first_occurred_ns = timestamp_ns;
      is_reactivation = true;
    }

    if (is_failed) {
      // FAILED event
      // Parse existing sources and add new one
      std::vector<std::string> sources = parse_json_array(sources_json, log_sink_);
      std::set<std::string> sources_set(sources.begin(), sources.end());
      sources_set.insert(source_id);
      sources.assign(sources_set.begin(), sources_set.end());

      // Escalate severity if new severity is higher
      int new_severity = std::max(existing_severity, static_cast<int>(severity));

      // Increment count with saturation - only on a genuine new occurrence (reactivation
      // after CLEARED). A still-active fault being re-reported (level-triggered poller,
      // or debounce building toward confirmation) is the same continuous occurrence.
      int64_t new_count = existing_count;
      if (is_reactivation && new_count < std::numeric_limits<uint32_t>::max()) {
        ++new_count;
      }

      // Decrement towards confirmation, clamped to the thresholds.
      debounce_counter = clamp_debounce_counter(debounce_counter - 1, config);

      // CRITICAL bypasses debounce and the HEALED latch. A per-source record decides on its stored severity,
      // a shared record on the report's. Otherwise the shared state machine decides (with hysteresis).
      std::string new_status;
      if (config.critical_immediate_confirm &&
          (id.owner == kSharedOwner ? severity : new_severity) == fd::severity::kCritical) {
        debounce_counter = std::min(debounce_counter, -1);
        new_status = fd::fault_status::kConfirmed;
      } else {
        new_status = compute_debounce_status(debounce_counter, current_status, config);
      }

      // Record the confirmation instant on the transition into CONFIRMED (also
      // on a reactivation that re-confirms); an already-confirmed fault keeps
      // its original timestamp.
      if (new_status == fd::fault_status::kConfirmed && current_status != fd::fault_status::kConfirmed) {
        confirmed_at_ns = timestamp_ns;
      }

      // Update with new values
      SqliteStatement update_stmt(
          db_, description.empty() ? "UPDATE faults SET severity = ?, last_occurred_ns = ?, last_failed_ns = ?, "
                                     "occurrence_count = ?, "
                                     "reporting_sources = ?, status = ?, debounce_counter = ?, confirmed_at_ns = ?, "
                                     "first_occurred_ns = ? WHERE fault_code = ? AND owner = ?"
                                   : "UPDATE faults SET severity = ?, description = ?, last_occurred_ns = ?, "
                                     "last_failed_ns = ?, "
                                     "occurrence_count = ?, reporting_sources = ?, status = ?, debounce_counter = ?, "
                                     "confirmed_at_ns = ?, first_occurred_ns = ? WHERE fault_code = ? AND owner = ?");

      if (description.empty()) {
        update_stmt.bind_int(1, new_severity);
        update_stmt.bind_int64(2, timestamp_ns);
        update_stmt.bind_int64(3, timestamp_ns);
        update_stmt.bind_int64(4, new_count);
        update_stmt.bind_text(5, serialize_json_array(sources));
        update_stmt.bind_text(6, new_status);
        update_stmt.bind_int(7, debounce_counter);
        update_stmt.bind_int64(8, confirmed_at_ns);
        update_stmt.bind_int64(9, first_occurred_ns);
        update_stmt.bind_text(10, fault_code);
        update_stmt.bind_text(11, id.owner);
      } else {
        update_stmt.bind_int(1, new_severity);
        update_stmt.bind_text(2, description);
        update_stmt.bind_int64(3, timestamp_ns);
        update_stmt.bind_int64(4, timestamp_ns);
        update_stmt.bind_int64(5, new_count);
        update_stmt.bind_text(6, serialize_json_array(sources));
        update_stmt.bind_text(7, new_status);
        update_stmt.bind_int(8, debounce_counter);
        update_stmt.bind_int64(9, confirmed_at_ns);
        update_stmt.bind_int64(10, first_occurred_ns);
        update_stmt.bind_text(11, fault_code);
        update_stmt.bind_text(12, id.owner);
      }

      if (update_stmt.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to update fault");
      }

      if (is_near_miss(true, new_status)) {
        record_near_miss_locked(id, timestamp_ns, debounce_counter, config, severity, source_id, new_status);
      }
    } else {
      // PASSED event - increment towards healing, clamped to the thresholds.
      debounce_counter = clamp_debounce_counter(debounce_counter + 1, config);

      std::string new_status = compute_debounce_status(debounce_counter, current_status, config);

      // last_occurred_ns is deliberately NOT touched: a PASSED event is the fault
      // ENDING, not occurring. Bumping it made a long-stale CONFIRMED fault look
      // freshly active. The PASSED instant is recorded in last_passed_ns.
      SqliteStatement update_stmt(
          db_,
          "UPDATE faults SET last_passed_ns = ?, status = ?, debounce_counter = ? WHERE fault_code = ? AND owner = ?");
      update_stmt.bind_int64(1, timestamp_ns);
      update_stmt.bind_text(2, new_status);
      update_stmt.bind_int(3, debounce_counter);
      update_stmt.bind_text(4, fault_code);
      update_stmt.bind_text(5, id.owner);

      if (update_stmt.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to update fault");
      }
    }

    return is_reactivation;  // Reactivation treated as new occurrence for event publishing
  }

  // New record - only create one for FAILED events. A PASSED event for a record that
  // does not exist has nothing to heal.
  if (!is_failed) {
    return false;  // PASSED event for non-existent record is ignored
  }

  // Determine initial status based on debounce logic (shared with the in-memory backend).
  std::string initial_status;
  constexpr int32_t initial_counter = -1;  // First FAILED event sets counter to -1
  if (config.critical_immediate_confirm && severity == fd::severity::kCritical) {
    initial_status = fd::fault_status::kConfirmed;
  } else {
    initial_status = compute_debounce_status(initial_counter, "", config);
  }

  // New record - insert with debounce_counter = -1
  SqliteStatement insert_stmt(db_,
                              "INSERT INTO faults (fault_code, severity, description, first_occurred_ns, "
                              "last_occurred_ns, occurrence_count, status, reporting_sources, "
                              "debounce_counter, last_failed_ns, last_passed_ns, confirmed_at_ns, owner) "
                              "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)");

  const bool confirmed_now = initial_status == fd::fault_status::kConfirmed;
  insert_stmt.bind_text(1, fault_code);
  insert_stmt.bind_int(2, static_cast<int>(severity));
  insert_stmt.bind_text(3, description);
  insert_stmt.bind_int64(4, timestamp_ns);
  insert_stmt.bind_int64(5, timestamp_ns);
  insert_stmt.bind_int(6, 1);  // occurrence_count = 1
  insert_stmt.bind_text(7, initial_status);
  insert_stmt.bind_text(8, serialize_json_array({source_id}));
  insert_stmt.bind_int(9, -1);               // debounce_counter = -1 for first FAILED
  insert_stmt.bind_int64(10, timestamp_ns);  // last_failed_ns
  insert_stmt.bind_int64(11, 0);             // last_passed_ns (never passed)
  insert_stmt.bind_int64(12, confirmed_now ? timestamp_ns : 0);
  insert_stmt.bind_text(13, id.owner);

  if (insert_stmt.step() != SQLITE_DONE) {
    throw_sqlite_error(db_, "Failed to insert fault");
  }

  if (is_near_miss(true, initial_status)) {
    record_near_miss_locked(id, timestamp_ns, initial_counter, config, severity, source_id, initial_status);
  }

  return true;  // New fault created
}

std::vector<FaultEntry> SqliteFaultStorage::list_fault_entries(bool filter_by_severity, uint8_t severity,
                                                               const std::vector<std::string> & statuses) const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Determine which statuses to include
  std::set<std::string> status_filter;
  if (statuses.empty()) {
    status_filter.insert(fd::fault_status::kConfirmed);
  } else {
    for (const auto & s : statuses) {
      if (s == fd::fault_status::kPrefailed || s == fd::fault_status::kPrepassed || s == fd::fault_status::kConfirmed ||
          s == fd::fault_status::kHealed || s == fd::fault_status::kCleared) {
        status_filter.insert(s);
      }
    }
    if (status_filter.empty()) {
      status_filter.insert(fd::fault_status::kConfirmed);
    }
  }

  // Build query
  std::string sql = std::string("SELECT ") + kFaultColumns + " FROM faults WHERE status IN (";
  for (size_t i = 0; i < status_filter.size(); ++i) {
    if (i > 0) {
      sql += ", ";
    }
    sql += "?";
  }
  sql += ")";

  if (filter_by_severity) {
    sql += " AND severity = ?";
  }

  SqliteStatement stmt(db_, sql.c_str());

  int param_index = 1;
  for (const auto & s : status_filter) {
    stmt.bind_text(param_index++, s);
  }
  if (filter_by_severity) {
    stmt.bind_int(param_index, static_cast<int>(severity));
  }

  std::vector<FaultEntry> result;
  while (stmt.step_row()) {
    FaultEntry entry;
    entry.record = read_fault_row(stmt, log_sink_);
    entry.id = FaultId{entry.record.fault_code, read_fault_owner(stmt)};
    result.push_back(std::move(entry));
  }

  return result;
}

std::optional<fd::FaultRecord> SqliteFaultStorage::get_fault(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return get_fault_locked(id);
}

std::optional<fd::FaultRecord> SqliteFaultStorage::get_fault_locked(const FaultId & id) const {
  SqliteStatement stmt(
      db_, (std::string("SELECT ") + kFaultColumns + " FROM faults WHERE fault_code = ? AND owner = ?").c_str());
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);

  if (!stmt.step_row()) {
    return std::nullopt;
  }

  return read_fault_row(stmt, log_sink_);
}

std::vector<FaultId> SqliteFaultStorage::get_ids_by_code(const std::string & fault_code) const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Ordered by owner so an ambiguity message lists the owners the same way every time,
  // and so the backends answer in the same order (bytewise, as PostgreSQL's COLLATE "C").
  SqliteStatement stmt(db_, "SELECT owner FROM faults WHERE fault_code = ? ORDER BY owner ASC");
  stmt.bind_text(1, fault_code);

  std::vector<FaultId> result;
  while (stmt.step_row()) {
    result.push_back(FaultId{fault_code, stmt.column_text(0)});
  }
  return result;
}

bool SqliteFaultStorage::clear_fault(const FaultId & id, std::optional<fd::FaultRecord> * before) {
  std::unique_lock<std::mutex> lock(mutex_);

  // The near_misses rows of this record are deliberately left alone. Clearing acknowledges one
  // fault cycle; the record of how often the code approached confirmation spans cycles and
  // cannot be reconstructed once deleted.

  // Delete the record's snapshots when it is cleared.
  // Acknowledging a record drops its value snapshots, unless a history was asked
  // for: with recordings retained past a clear, deleting the readings that go with
  // them leaves a record holding bags whose matching values are gone. Scoped to the
  // owner, so another owner's readings for the same code stay where they are.
  // One transaction: a refused status update keeps the snapshots.
  begin_write(lock);
  try {
    if (before) {
      *before = get_fault_locked(id);
    }
    if (!retain_snapshots_on_clear_) {
      SqliteStatement delete_snapshots(db_, "DELETE FROM snapshots WHERE fault_code = ? AND owner = ?");
      delete_snapshots.bind_text(1, id.fault_code);
      delete_snapshots.bind_text(2, id.owner);
      if (delete_snapshots.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to delete snapshots");
      }
    }

    SqliteStatement stmt(db_, "UPDATE faults SET status = ? WHERE fault_code = ? AND owner = ?");
    stmt.bind_text(1, fd::fault_status::kCleared);
    stmt.bind_text(2, id.fault_code);
    stmt.bind_text(3, id.owner);

    if (stmt.step() != SQLITE_DONE) {
      throw_sqlite_error(db_, "Failed to clear fault");
    }
    const bool cleared = sqlite3_changes(db_) > 0;
    commit_write();
    return cleared;
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
}

std::vector<FaultId>
SqliteFaultStorage::reclassify_healed_as_cleared(const KeepHealedFn & keep_healed,
                                                 std::vector<fd::FaultRecord> * reclassified_faults) {
  std::unique_lock<std::mutex> lock(mutex_);

  // One transaction with the read that picks the records, so the returned list matches the rows
  // reclassified and a failure part way flips none. Codes the caller keeps HEALED are left out.
  // Identities, not codes: one code can hold a HEALED record for one owner and an untouched
  // CONFIRMED one for another.
  std::vector<FaultId> reclassified;
  begin_write(lock);
  try {
    {
      SqliteStatement select_stmt(db_, "SELECT fault_code, owner FROM faults WHERE status = ?");
      select_stmt.bind_text(1, fd::fault_status::kHealed);
      while (select_stmt.step_row()) {
        FaultId id{select_stmt.column_text(0), select_stmt.column_text(1)};
        if (!(keep_healed && keep_healed(id.fault_code))) {
          reclassified.push_back(std::move(id));
        }
      }
    }
    if (reclassified_faults) {
      reclassified_faults->clear();
      for (const auto & id : reclassified) {
        if (auto fault = get_fault_locked(id)) {
          reclassified_faults->push_back(std::move(*fault));
        }
      }
    }
    for (const auto & id : reclassified) {
      // Drop snapshots for the affected faults so a reclassified row matches CLEARED semantics.
      // clear_fault is not the only place that takes a fault's readings, so retain_snapshots_on_clear_
      // has to reach here too: otherwise the setting holds until the next restart and then the
      // reclassification deletes exactly what it was set to keep.
      if (!retain_snapshots_on_clear_) {
        SqliteStatement del(db_, "DELETE FROM snapshots WHERE fault_code = ? AND owner = ?");
        del.bind_text(1, id.fault_code);
        del.bind_text(2, id.owner);
        if (del.step() != SQLITE_DONE) {
          throw_sqlite_error(db_, "Failed to delete snapshots");
        }
      }

      SqliteStatement stmt(db_, "UPDATE faults SET status = ? WHERE fault_code = ? AND owner = ? AND status = ?");
      stmt.bind_text(1, fd::fault_status::kCleared);
      stmt.bind_text(2, id.fault_code);
      stmt.bind_text(3, id.owner);
      stmt.bind_text(4, fd::fault_status::kHealed);
      if (stmt.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to reclassify HEALED faults");
      }
    }
    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
  return reclassified;
}

size_t SqliteFaultStorage::size() const {
  std::lock_guard<std::mutex> lock(mutex_);

  SqliteStatement stmt(db_, "SELECT COUNT(*) FROM faults");

  if (!stmt.step_row()) {
    return 0;
  }

  return static_cast<size_t>(stmt.column_int64(0));
}

bool SqliteFaultStorage::contains(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  SqliteStatement stmt(db_, "SELECT 1 FROM faults WHERE fault_code = ? AND owner = ? LIMIT 1");
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);

  return stmt.step_row();
}

std::vector<FaultId>
SqliteFaultStorage::check_time_based_confirmation(int64_t now_ns, std::vector<fd::FaultRecord> * confirmed_faults) {
  std::unique_lock<std::mutex> lock(mutex_);

  std::vector<FaultId> confirmed;
  if (config_.auto_confirm_after_sec <= 0.0) {
    return confirmed;  // Time-based confirmation disabled
  }

  int64_t threshold_ns = std::llround(config_.auto_confirm_after_sec * 1e9);
  int64_t cutoff_ns = now_ns - threshold_ns;

  // A pass with nothing to confirm takes no write lock.
  {
    SqliteStatement due_stmt(
        db_, "SELECT 1 FROM faults WHERE status = ? AND last_failed_ns <= ? AND last_failed_ns > 0 LIMIT 1");
    due_stmt.bind_text(1, fd::fault_status::kPrefailed);
    due_stmt.bind_int64(2, cutoff_ns);
    if (!due_stmt.step_row()) {
      return confirmed;
    }
  }

  // Collect the records that will flip first so the caller can audit each one. The SELECT predicate
  // mirrors the UPDATE, and both run in one transaction, so the returned list matches the rows
  // confirmed. IMMEDIATE takes the write lock up front.
  begin_write(lock);
  try {
    {
      SqliteStatement select_stmt(
          db_, "SELECT fault_code, owner FROM faults WHERE status = ? AND last_failed_ns <= ? AND last_failed_ns > 0");
      select_stmt.bind_text(1, fd::fault_status::kPrefailed);
      select_stmt.bind_int64(2, cutoff_ns);
      while (select_stmt.step_row()) {
        confirmed.push_back(FaultId{select_stmt.column_text(0), select_stmt.column_text(1)});
      }
    }

    if (!confirmed.empty()) {
      SqliteStatement update_stmt(db_,
                                  "UPDATE faults SET status = ?, confirmed_at_ns = ? "
                                  "WHERE status = ? AND last_failed_ns <= ? AND last_failed_ns > 0");
      update_stmt.bind_text(1, fd::fault_status::kConfirmed);
      update_stmt.bind_int64(2, now_ns);
      update_stmt.bind_text(3, fd::fault_status::kPrefailed);
      update_stmt.bind_int64(4, cutoff_ns);

      if (update_stmt.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to confirm faults");
      }
    }
    if (confirmed_faults) {
      confirmed_faults->clear();
      for (const auto & id : confirmed) {
        if (auto fault = get_fault_locked(id)) {
          confirmed_faults->push_back(std::move(*fault));
        }
      }
    }
    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
  return confirmed;
}

void SqliteFaultStorage::set_max_snapshots_per_fault(size_t max_count) {
  std::lock_guard<std::mutex> lock(mutex_);
  max_snapshots_per_fault_ = max_count;
}

void SqliteFaultStorage::set_retain_snapshots_on_clear(bool retain) {
  std::lock_guard<std::mutex> lock(mutex_);
  retain_snapshots_on_clear_ = retain;
}

bool SqliteFaultStorage::retains_snapshots_on_clear() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return retain_snapshots_on_clear_;
}

void SqliteFaultStorage::store_snapshot(const SnapshotData & snapshot) {
  store_snapshots({snapshot});
}

void SqliteFaultStorage::store_snapshots(const std::vector<SnapshotData> & snapshots) {
  if (snapshots.empty()) {
    return;
  }
  std::unique_lock<std::mutex> lock(mutex_);

  const FaultId id{snapshots.front().fault_code, snapshots.front().owner};

  // One transaction for the whole capture: a capture is all-or-nothing, and the
  // old row-at-a-time path could leave a confirmation's values half stored.
  begin_write(lock);
  try {
    {
      SqliteStatement stmt(
          db_,
          "INSERT INTO snapshots (fault_code, owner, topic, message_type, data, captured_at_ns, capture_id) "
          "VALUES (?, ?, ?, ?, ?, ?, ?)");
      for (const auto & snapshot : snapshots) {
        stmt.reset();
        stmt.bind_text(1, snapshot.fault_code);
        stmt.bind_text(2, snapshot.owner);
        stmt.bind_text(3, snapshot.topic);
        stmt.bind_text(4, snapshot.message_type);
        stmt.bind_text(5, snapshot.data);
        stmt.bind_int64(6, snapshot.captured_at_ns);
        stmt.bind_int64(7, snapshot.capture_id);
        if (stmt.step() != SQLITE_DONE) {
          throw_sqlite_error(db_, "Failed to store snapshot");
        }
      }
    }

    if (max_snapshots_per_fault_ > 0) {
      // Trim whole capture sets, oldest first, until the record fits. The old rule
      // counted rows and rejected the NEW row once full, so a capture straddling
      // the cap was stored in part - some topics present, the rest silently gone,
      // indistinguishable from "that topic was not publishing". Keep-newest also
      // stops this cap from opposing the rosbag one.
      //
      // The newest capture is never trimmed: if it alone exceeds the cap, the cap
      // is smaller than this record's topic count and tearing it would be the very
      // thing being fixed.
      SqliteStatement newest(db_, "SELECT MAX(capture_id) FROM snapshots WHERE fault_code = ? AND owner = ?");
      newest.bind_text(1, id.fault_code);
      newest.bind_text(2, id.owner);
      int64_t newest_capture = 0;
      if (newest.step_row()) {
        newest_capture = newest.column_int64(0);
      }

      SqliteStatement trim(db_,
                           "DELETE FROM snapshots WHERE fault_code = ?1 AND owner = ?2 AND capture_id = "
                           "(SELECT MIN(capture_id) FROM snapshots WHERE fault_code = ?1 AND owner = ?2) "
                           "AND capture_id <> ?3");
      SqliteStatement count(db_, "SELECT COUNT(*) FROM snapshots WHERE fault_code = ? AND owner = ?");
      while (true) {
        count.reset();
        count.bind_text(1, id.fault_code);
        count.bind_text(2, id.owner);
        if (!count.step_row() || static_cast<size_t>(count.column_int64(0)) <= max_snapshots_per_fault_) {
          break;
        }
        trim.reset();
        trim.bind_text(1, id.fault_code);
        trim.bind_text(2, id.owner);
        trim.bind_int64(3, newest_capture);
        if (trim.step() != SQLITE_DONE) {
          throw_sqlite_error(db_, "Failed to trim snapshots");
        }
        if (sqlite3_changes(db_) == 0) {
          break;  // only the newest capture is left and it is over on its own
        }
      }
    }

    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
}

std::vector<SnapshotData> SqliteFaultStorage::get_snapshots(const FaultId & id,
                                                            const std::string & topic_filter) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<SnapshotData> result;

  std::string sql =
      "SELECT fault_code, owner, topic, message_type, data, captured_at_ns, capture_id FROM snapshots "
      "WHERE fault_code = ? AND owner = ?";
  if (!topic_filter.empty()) {
    sql += " AND topic = ?";
  }
  // capture_id before the timestamp: the rows of one capture are written seconds
  // apart under load and their timestamps interleave with a neighbouring capture's,
  // so ordering by time alone splits a set the reader then cannot regroup.
  sql += " ORDER BY capture_id DESC, captured_at_ns DESC";

  SqliteStatement stmt(db_, sql.c_str());
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);
  if (!topic_filter.empty()) {
    stmt.bind_text(3, topic_filter);
  }

  while (stmt.step_row()) {
    SnapshotData snapshot;
    snapshot.fault_code = stmt.column_text(0);
    snapshot.owner = stmt.column_text(1);
    snapshot.topic = stmt.column_text(2);
    snapshot.message_type = stmt.column_text(3);
    snapshot.data = stmt.column_text(4);
    snapshot.captured_at_ns = stmt.column_int64(5);
    snapshot.capture_id = stmt.column_int64(6);
    result.push_back(snapshot);
  }

  return result;
}

int64_t SqliteFaultStorage::get_max_capture_id() const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Global, not per fault: the counter that mints these is global, and seeding it
  // below any id already on disk is what lets a restart evict the capture it just
  // wrote. NULL on an empty table reads back as 0.
  SqliteStatement stmt(db_, "SELECT IFNULL(MAX(capture_id), 0) FROM snapshots");
  if (!stmt.step_row()) {
    return 0;
  }
  return stmt.column_int64(0);
}

void SqliteFaultStorage::store_freeze_frame(const FreezeFrameData & frame) {
  std::unique_lock<std::mutex> lock(mutex_);

  begin_write(lock);
  try {
    // Keyed by (fault_code, owner) through idx_freeze_frames_code_owner: a re-confirm of
    // the same record replaces its frame, and another owner's frame for the same code is
    // a different row.
    SqliteStatement stmt(db_,
                         "INSERT OR REPLACE INTO freeze_frames (fault_code, owner, data, captured_at_ns) "
                         "VALUES (?, ?, ?, ?)");
    stmt.bind_text(1, frame.fault_code);
    stmt.bind_text(2, frame.owner);
    stmt.bind_text(3, frame.data);
    stmt.bind_int64(4, frame.captured_at_ns);

    if (stmt.step() != SQLITE_DONE) {
      throw_sqlite_error(db_, "Failed to store freeze frame");
    }
    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
}

std::optional<FreezeFrameData> SqliteFaultStorage::get_freeze_frame(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  SqliteStatement stmt(
      db_, "SELECT fault_code, owner, data, captured_at_ns FROM freeze_frames WHERE fault_code = ? AND owner = ?");
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);

  if (!stmt.step_row()) {
    return std::nullopt;
  }

  FreezeFrameData frame;
  frame.fault_code = stmt.column_text(0);
  frame.owner = stmt.column_text(1);
  frame.data = stmt.column_text(2);
  frame.captured_at_ns = stmt.column_int64(3);
  return frame;
}

size_t SqliteFaultStorage::set_max_near_misses_per_fault(size_t max_count) {
  std::lock_guard<std::mutex> lock(mutex_);
  max_near_misses_per_fault_ = max_count;

  // 0 and any bound past what SQLite can hold both mean "keep everything". Binding SIZE_MAX
  // straight into an int64 makes it -1, and every row then compares as beyond the bound, so the
  // idiomatic spelling of "no limit" would empty the table.
  if (max_count == 0 || max_count > static_cast<size_t>(std::numeric_limits<int64_t>::max())) {
    return 0;  // Unlimited
  }

  // Apply the bound to what is already in the database. Without this, a database that grew under
  // a larger bound (or none) stays over the new bound until each record happens to log
  // another near miss - and a record that never does keeps its rows for good.
  SqliteStatement trim_stmt(db_,
                            "DELETE FROM near_misses WHERE id IN ("
                            "SELECT id FROM (SELECT id, ROW_NUMBER() OVER "
                            "(PARTITION BY fault_code, owner ORDER BY id DESC) AS rn FROM near_misses) "
                            "WHERE rn > ?)");
  trim_stmt.bind_int64(1, static_cast<int64_t>(max_count));

  if (trim_stmt.step() != SQLITE_DONE) {
    throw_sqlite_error(db_, "Failed to apply near-miss bound");
  }

  // Returned rather than logged: the storage layer has no logger, and a bound applied by mistake
  // deletes history that cannot be recovered, so the caller has to be able to report it.
  const int changed = sqlite3_changes(db_);
  return changed > 0 ? static_cast<size_t>(changed) : 0;
}

void SqliteFaultStorage::record_near_miss_locked(const FaultId & id, int64_t occurred_at_ns, int32_t debounce_counter,
                                                 const DebounceConfig & config, uint8_t severity,
                                                 const std::string & source_id, const std::string & resulting_status) {
  SqliteStatement insert_stmt(db_,
                              "INSERT INTO near_misses (fault_code, owner, occurred_at_ns, debounce_counter, "
                              "confirmation_threshold, severity, source_id, resulting_status) "
                              "VALUES (?, ?, ?, ?, ?, ?, ?, ?)");
  insert_stmt.bind_text(1, id.fault_code);
  insert_stmt.bind_text(2, id.owner);
  insert_stmt.bind_int64(3, occurred_at_ns);
  insert_stmt.bind_int(4, debounce_counter);
  insert_stmt.bind_int(5, config.confirmation_threshold);
  insert_stmt.bind_int(6, static_cast<int>(severity));
  insert_stmt.bind_text(7, source_id);
  insert_stmt.bind_text(8, resulting_status);

  if (insert_stmt.step() != SQLITE_DONE) {
    throw_sqlite_error(db_, "Failed to store near miss");
  }

  if (max_near_misses_per_fault_ == 0 ||
      max_near_misses_per_fault_ > static_cast<size_t>(std::numeric_limits<int64_t>::max())) {
    return;  // Unlimited
  }

  // Evict oldest-first, keeping the newest max_near_misses_per_fault_ rows - the same direction as
  // the snapshot and rosbag caps. A series frozen at boot answers nothing about whether the rate
  // of near misses is changing.
  //
  // "Oldest" means earliest ARRIVAL (id), not earliest occurred_at_ns. Reporters carry their own
  // clocks, so a report can arrive with a timestamp behind one already stored; ordering eviction
  // by timestamp would then drop the row that was just appended and make the two backends, which
  // append in arrival order, disagree on the same input.
  SqliteStatement trim_stmt(db_,
                            "DELETE FROM near_misses WHERE fault_code = ?1 AND owner = ?2 AND id NOT IN "
                            "(SELECT id FROM near_misses WHERE fault_code = ?1 AND owner = ?2 "
                            "ORDER BY id DESC LIMIT ?3)");
  trim_stmt.bind_text(1, id.fault_code);
  trim_stmt.bind_text(2, id.owner);
  trim_stmt.bind_int64(3, static_cast<int64_t>(max_near_misses_per_fault_));

  if (trim_stmt.step() != SQLITE_DONE) {
    throw_sqlite_error(db_, "Failed to trim near-miss series");
  }
}

std::vector<NearMissRecord> SqliteFaultStorage::get_near_misses(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<NearMissRecord> result;

  SqliteStatement stmt(db_,
                       "SELECT fault_code, occurred_at_ns, debounce_counter, confirmation_threshold, "
                       "severity, source_id, resulting_status, owner FROM near_misses "
                       "WHERE fault_code = ? AND owner = ? ORDER BY id ASC");
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);

  while (stmt.step_row()) {
    NearMissRecord record;
    record.fault_code = stmt.column_text(0);
    record.occurred_at_ns = stmt.column_int64(1);
    record.debounce_counter = stmt.column_int(2);
    record.confirmation_threshold = stmt.column_int(3);
    record.severity = static_cast<uint8_t>(stmt.column_int(4));
    record.source_id = stmt.column_text(5);
    record.resulting_status = stmt.column_text(6);
    record.owner = stmt.column_text(7);
    result.push_back(std::move(record));
  }

  return result;
}

void SqliteFaultStorage::exec_or_throw(const char * sql) {
  char * err_msg = nullptr;
  const int rc = sqlite3_exec(db_, sql, nullptr, nullptr, &err_msg);
  if (rc != SQLITE_OK) {
    std::string msg = err_msg ? err_msg : "unknown error";
    sqlite3_free(err_msg);
    std::string message = std::string("Failed to run '") + sql + "': " + msg;
    if (is_unavailable(rc)) {
      throw StorageUnavailableError(message);
    }
    throw std::runtime_error(message);
  }
}

void SqliteFaultStorage::commit_write() {
  exec_or_throw("COMMIT");
  CommittedWrites::mark();
}

void SqliteFaultStorage::begin_write(std::unique_lock<std::mutex> & lock, bool single_attempt) {
  single_attempt = single_attempt || SingleAttemptWrites::active();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kBusyTimeoutMs);
  auto backoff = kWriteRetryFirst;
  for (;;) {
    // No busy wait while mutex_ is held: the reads need it.
    sqlite3_busy_timeout(db_, 0);
    char * err_msg = nullptr;
    const int rc = sqlite3_exec(db_, "BEGIN IMMEDIATE", nullptr, nullptr, &err_msg);
    std::string error = err_msg ? err_msg : sqlite3_errstr(rc);
    sqlite3_free(err_msg);
    sqlite3_busy_timeout(db_, kBusyTimeoutMs);
    if (rc == SQLITE_OK) {
      return;
    }
    std::string message = "Failed to run 'BEGIN IMMEDIATE': " + error;
    const int primary = rc & 0xff;
    const bool busy = primary == SQLITE_BUSY || primary == SQLITE_LOCKED;
    if (!busy || single_attempt || std::chrono::steady_clock::now() >= deadline) {
      if (is_unavailable(rc)) {
        throw StorageUnavailableError(message);
      }
      throw std::runtime_error(message);
    }
    lock.unlock();
    std::this_thread::sleep_for(backoff);
    lock.lock();
    backoff = std::min(backoff * 2, kWriteRetryMax);
  }
}

RosbagApplyResult SqliteFaultStorage::apply_rosbag_changes(const RosbagChangeSet & changes) {
  check_rosbag_change_set(changes);
  std::unique_lock<std::mutex> lock(mutex_);

  RosbagApplyResult result;
  begin_write(lock);
  try {
    std::set<std::string> candidates;
    for (const auto & link : changes.remove) {
      SqliteStatement del(db_, "DELETE FROM rosbag_files WHERE fault_code = ? AND owner = ? AND file_path = ?");
      del.bind_text(1, link.fault_code);
      del.bind_text(2, link.owner);
      del.bind_text(3, link.file_path);
      if (del.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to remove rosbag link");
      }
      if (sqlite3_changes(db_) > 0) {
        candidates.insert(link.file_path);
      }
    }
    for (const auto & recording_id : changes.remove_recordings) {
      if (recording_id.empty()) {
        continue;
      }
      {
        SqliteStatement select(db_, "SELECT DISTINCT file_path FROM rosbag_files WHERE recording_id = ?");
        select.bind_text(1, recording_id);
        while (select.step_row()) {
          candidates.insert(select.column_text(0));
        }
      }
      SqliteStatement del(db_, "DELETE FROM rosbag_files WHERE recording_id = ?");
      del.bind_text(1, recording_id);
      if (del.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to remove rosbag recording");
      }
    }
    for (const auto & in : changes.insert) {
      const std::string recording_id = in.recording_id.empty() ? rosbag_recording_id(in.file_path) : in.recording_id;
      SqliteStatement stmt(
          db_,
          "INSERT INTO rosbag_files "
          "(fault_code, owner, recording_id, file_path, format, duration_sec, size_bytes, created_at_ns) "
          "VALUES (?, ?, ?, ?, ?, ?, ?, ?) "
          "ON CONFLICT(fault_code, owner, file_path) DO UPDATE SET "
          "recording_id = excluded.recording_id, format = excluded.format, "
          "duration_sec = excluded.duration_sec, size_bytes = excluded.size_bytes, "
          "created_at_ns = excluded.created_at_ns");
      stmt.bind_text(1, in.fault_code);
      stmt.bind_text(2, in.owner);
      stmt.bind_text(3, recording_id);
      stmt.bind_text(4, in.file_path);
      stmt.bind_text(5, in.format);
      if (sqlite3_bind_double(stmt.get(), 6, in.duration_sec) != SQLITE_OK) {
        throw_sqlite_error(db_, "Failed to bind duration_sec");
      }
      stmt.bind_int64(7, static_cast<int64_t>(in.size_bytes));
      stmt.bind_int64(8, in.created_at_ns);
      if (stmt.step() != SQLITE_DONE) {
        throw_sqlite_error(db_, "Failed to store rosbag file");
      }
    }
    // A failed check throws: the change set rolls back and no path is reported orphaned.
    for (const auto & path : candidates) {
      if (!path_referenced(path)) {
        result.orphaned_paths.push_back(path);
      }
    }
    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
  return result;
}

namespace {

/// Shared projection so every rosbag read decodes the same column order.
RosbagFileInfo read_rosbag_row(SqliteStatement & stmt) {
  RosbagFileInfo info;
  info.fault_code = stmt.column_text(0);
  info.owner = stmt.column_text(1);
  info.recording_id = stmt.column_text(2);
  info.file_path = stmt.column_text(3);
  info.format = stmt.column_text(4);
  info.duration_sec = sqlite3_column_double(stmt.get(), 5);
  info.size_bytes = static_cast<size_t>(stmt.column_int64(6));
  info.created_at_ns = stmt.column_int64(7);
  return info;
}

constexpr const char * kRosbagColumns =
    "fault_code, owner, recording_id, file_path, format, duration_sec, size_bytes, created_at_ns";

}  // namespace

std::vector<RosbagFileInfo> SqliteFaultStorage::get_rosbag_files(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  SqliteStatement stmt(db_,
                       (std::string("SELECT ") + kRosbagColumns +
                        " FROM rosbag_files WHERE fault_code = ? AND owner = ? ORDER BY created_at_ns DESC, id DESC")
                           .c_str());
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);

  std::vector<RosbagFileInfo> result;
  while (stmt.step_row()) {
    result.push_back(read_rosbag_row(stmt));
  }
  return result;
}

std::vector<RosbagFileInfo> SqliteFaultStorage::get_rosbag_files_by_recording(const std::string & recording_id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  SqliteStatement stmt(db_, (std::string("SELECT ") + kRosbagColumns +
                             " FROM rosbag_files WHERE recording_id = ? ORDER BY fault_code ASC, owner ASC")
                                .c_str());
  stmt.bind_text(1, recording_id);

  std::vector<RosbagFileInfo> result;
  while (stmt.step_row()) {
    result.push_back(read_rosbag_row(stmt));
  }
  return result;
}

std::optional<RosbagFileInfo> SqliteFaultStorage::get_rosbag_file(const FaultId & id) const {
  std::lock_guard<std::mutex> lock(mutex_);

  // ORDER BY is load-bearing now that a record can hold several recordings. Without
  // it SQLite may return any matching row, so the fault detail and the download
  // would serve an arbitrary recording - non-deterministically, which no test
  // catches reliably. id breaks the tie because a burst stamps one created_at_ns
  // across all its rows.
  SqliteStatement stmt(db_, (std::string("SELECT ") + kRosbagColumns +
                             " FROM rosbag_files WHERE fault_code = ? AND owner = ? "
                             "ORDER BY created_at_ns DESC, id DESC LIMIT 1")
                                .c_str());
  stmt.bind_text(1, id.fault_code);
  stmt.bind_text(2, id.owner);

  if (!stmt.step_row()) {
    return std::nullopt;
  }

  return read_rosbag_row(stmt);
}

bool SqliteFaultStorage::path_referenced(const std::string & file_path) const {
  SqliteStatement stmt(db_, "SELECT COUNT(*) FROM rosbag_files WHERE file_path = ?");
  stmt.bind_text(1, file_path);
  // COUNT(*) yields a row on every success, and step_row() throws on a failed step.
  if (!stmt.step_row()) {
    throw std::runtime_error("Failed to check the rosbag rows of '" + file_path + "': no row");
  }
  return stmt.column_int64(0) > 0;
}

size_t SqliteFaultStorage::get_total_rosbag_storage_bytes() const {
  std::lock_guard<std::mutex> lock(mutex_);

  // Sum per bag, not per record: one recording can back a burst of correlated
  // faults, and double-counting it would evict bags that still fit the quota.
  SqliteStatement stmt(
      db_,
      "SELECT COALESCE(SUM(size_bytes), 0) FROM (SELECT MAX(size_bytes) AS size_bytes FROM rosbag_files "
      "GROUP BY file_path)");

  if (!stmt.step_row()) {
    return 0;
  }

  return static_cast<size_t>(stmt.column_int64(0));
}

std::vector<RosbagFileInfo> SqliteFaultStorage::get_all_rosbag_files() const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<RosbagFileInfo> result;

  SqliteStatement stmt(
      db_, (std::string("SELECT ") + kRosbagColumns + " FROM rosbag_files ORDER BY created_at_ns ASC, id ASC").c_str());

  while (stmt.step_row()) {
    result.push_back(read_rosbag_row(stmt));
  }

  return result;
}

std::vector<RosbagFileInfo> SqliteFaultStorage::list_rosbags_for_entity(const std::string & entity_fqn) const {
  std::lock_guard<std::mutex> lock(mutex_);

  std::vector<RosbagFileInfo> result;
  if (entity_fqn.empty()) {
    return result;
  }

  // The rows whose record has a reporting source equal to the entity or below it on path segments.
  // substr() rather than LIKE, which reads '_' and '%' in ROS names as wildcards. EXISTS keeps a row
  // once when several of its record's sources match.
  SqliteStatement stmt(db_,
                       "SELECT r.fault_code, r.owner, r.recording_id, r.file_path, r.format, r.duration_sec, "
                       "r.size_bytes, r.created_at_ns "
                       "FROM rosbag_files r "
                       "JOIN faults f ON r.fault_code = f.fault_code AND r.owner = f.owner "
                       "WHERE EXISTS (SELECT 1 FROM json_each(f.reporting_sources) j "
                       "WHERE j.value = ?1 OR substr(j.value, 1, length(?1) + 1) = ?1 || '/') "
                       "ORDER BY r.created_at_ns DESC, r.id DESC");

  stmt.bind_text(1, entity_fqn);

  while (stmt.step_row()) {
    result.push_back(read_rosbag_row(stmt));
  }

  return result;
}

std::vector<fd::FaultRecord> SqliteFaultStorage::get_all_faults() const {
  std::lock_guard<std::mutex> lock(mutex_);

  SqliteStatement stmt(db_, (std::string("SELECT ") + kFaultColumns + " FROM faults").c_str());

  std::vector<fd::FaultRecord> result;
  while (stmt.step_row()) {
    result.push_back(read_fault_row(stmt, log_sink_));
  }

  return result;
}

std::optional<std::string> SqliteFaultStorage::get_rosbag_store_id() const {
  std::lock_guard<std::mutex> lock(mutex_);
  SqliteStatement stmt(db_, "SELECT store_id FROM rosbag_store WHERE id = 1");
  if (!stmt.step_row()) {
    return std::nullopt;
  }
  return stmt.column_text(0);
}

void SqliteFaultStorage::set_rosbag_store_id(const std::string & store_id) {
  std::unique_lock<std::mutex> lock(mutex_);
  begin_write(lock);
  try {
    SqliteStatement stmt(db_,
                         "INSERT INTO rosbag_store (id, store_id) VALUES (1, ?) "
                         "ON CONFLICT(id) DO UPDATE SET store_id = excluded.store_id");
    stmt.bind_text(1, store_id);
    if (stmt.step() != SQLITE_DONE) {
      throw_sqlite_error(db_, "Failed to save the rosbag store id");
    }
    commit_write();
  } catch (...) {
    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    throw;
  }
}

}  // namespace ros2_medkit_fault_manager
