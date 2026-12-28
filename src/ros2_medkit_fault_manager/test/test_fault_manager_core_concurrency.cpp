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

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "ros2_medkit_fault_manager/core/fault_manager_core.hpp"
#include "ros2_medkit_fault_manager/core/fault_manager_startup.hpp"
#include "ros2_medkit_fault_manager/fault_audit_log.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"

namespace fd = ros2_medkit::fault_detection;
namespace core = ros2_medkit_fault_manager::core;

namespace {

constexpr int kThreads = 8;
constexpr int kReportsPerThread = 500;
constexpr int kCodes = 4;
constexpr int kClearEvery = 50;
const char * const kClearedCode = "CLEARED_CODE";
/// Every load thread reports as one source, so the threads contend on the same records.
const char * const kLoadSource = "/load";
const char * const kSeedSource = "/seed";

class NullLogSink : public core::LogSink {
 public:
  void log(core::LogLevel /*level*/, const std::string & /*logger*/, const std::string & /*message*/) override {
  }
};

class CountingEventSink : public core::EventSink {
 public:
  void publish(const fd::FaultEventRecord & event) override {
    std::lock_guard<std::mutex> lock(mutex_);
    ++counts_[{event.fault.fault_code, event.event_type}];
  }
  std::map<std::pair<std::string, std::string>, int> counts() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return counts_;
  }

 private:
  mutable std::mutex mutex_;
  std::map<std::pair<std::string, std::string>, int> counts_;
};

class NoCaptureHooks : public core::CaptureHooks {
 public:
  core::CaptureResult capture_now(const ros2_medkit_fault_manager::FaultId & /*id*/, uint8_t /*severity*/) override {
    return {};
  }
  void on_prefailed(const ros2_medkit_fault_manager::FaultId & /*id*/) override {
  }
  void on_cleared(const ros2_medkit_fault_manager::FaultId & /*id*/) override {
  }
};

class FixedClock : public core::WallClock {
 public:
  int64_t now_ns() const override {
    return 1000000000LL;
  }
};

/// In-memory storage that yields inside the calls the report sequence makes. The read hands back
/// a result that is stale by the time the caller acts on it, so a caller without mutual exclusion
/// overlaps with others on every first report of a code.
class YieldingStorage : public ros2_medkit_fault_manager::InMemoryFaultStorage {
 public:
  bool report_fault_event(const ros2_medkit_fault_manager::FaultId & id, fd::ReportKind kind, uint8_t severity,
                          const std::string & description, const std::string & source_id, int64_t timestamp_ns,
                          const ros2_medkit_fault_manager::DebounceConfig & config) override {
    pause();
    return InMemoryFaultStorage::report_fault_event(id, kind, severity, description, source_id, timestamp_ns, config);
  }
  std::optional<fd::FaultRecord> get_fault(const ros2_medkit_fault_manager::FaultId & id) const override {
    auto result = InMemoryFaultStorage::get_fault(id);
    pause();
    return result;
  }

 private:
  static void pause() {
    std::this_thread::sleep_for(std::chrono::microseconds(50));
  }
};

/// One core on in-memory storage with threshold -1, plus the recorders it reports to.
struct Fixture {
  NullLogSink log;
  CountingEventSink events;
  NoCaptureHooks hooks;
  FixedClock clock;
  core::FaultManagerCore core;

  static core::FaultManagerConfig make_config() {
    core::FaultManagerConfig config;
    config.storage_type = "memory";
    config.confirmation_threshold = -1;
    return config;
  }

  static core::CoreParts make_parts(const core::FaultManagerConfig & config, core::LogSink & log) {
    auto parts = core::build_core_parts(config, log);
    parts.storage = std::make_unique<YieldingStorage>();
    return parts;
  }

  explicit Fixture(const core::FaultManagerConfig & config = make_config())
    : core(config, make_parts(config, log), events, hooks, clock, log) {
    fd::FaultReport seed;
    seed.fault_code = kClearedCode;
    seed.severity = fd::severity::kError;
    seed.source_id = kSeedSource;
    EXPECT_TRUE(core.report(seed).accepted);
  }
};

std::string code_name(int index) {
  return "CODE_" + std::to_string(index);
}

/// The sequence one thread runs: FAILED reports spread over the codes, a clear every kClearEvery.
void run_thread_sequence(core::FaultManagerCore & core, int thread_index) {
  for (int i = 0; i < kReportsPerThread; ++i) {
    fd::FaultReport report;
    report.fault_code = code_name((thread_index + i) % kCodes);
    report.kind = fd::ReportKind::kFailed;
    report.severity = fd::severity::kError;
    report.description = "load";
    report.source_id = kLoadSource;
    EXPECT_TRUE(core.report(report).accepted);
    if (i % kClearEvery == 0) {
      EXPECT_TRUE(core.clear(kClearedCode, kSeedSource, true).success);
    }
  }
}

}  // namespace

TEST(FaultManagerCoreConcurrency, ParallelReportsKeepCounts) {
  // The replay: the same per-thread sequences, one thread at a time.
  Fixture replay;
  for (int t = 0; t < kThreads; ++t) {
    run_thread_sequence(replay.core, t);
  }

  Fixture parallel;
  std::atomic<bool> go{false};
  std::vector<std::thread> threads;
  threads.reserve(kThreads);
  for (int t = 0; t < kThreads; ++t) {
    threads.emplace_back([&parallel, &go, t]() {
      while (!go.load()) {
        std::this_thread::yield();
      }
      run_thread_sequence(parallel.core, t);
    });
  }
  go.store(true);
  for (auto & thread : threads) {
    thread.join();
  }

  // Event counts per (code, type): every event once, none lost or duplicated.
  EXPECT_EQ(parallel.events.counts(), replay.events.counts());
  for (int c = 0; c < kCodes; ++c) {
    const auto code = code_name(c);
    const auto key = std::make_pair(code, std::string(fd::fault_event_type::kConfirmed));
    const auto counts = parallel.events.counts();
    ASSERT_EQ(counts.count(key), 1u) << code;
    EXPECT_EQ(counts.at(key), 1) << code << " confirmed more than once";
    // Every FAILED report after the confirming one is an update.
    const auto updated = std::make_pair(code, std::string(fd::fault_event_type::kUpdated));
    const int reports_per_code = kThreads * kReportsPerThread / kCodes;
    ASSERT_EQ(counts.count(updated), 1u) << code;
    EXPECT_EQ(counts.at(updated), reports_per_code - 1) << code;
  }

  // Per code occurrence_count and status equal the replay's.
  for (int c = 0; c < kCodes; ++c) {
    const auto code = code_name(c);
    const auto got = parallel.core.get(code, kLoadSource);
    const auto want = replay.core.get(code, kLoadSource);
    ASSERT_TRUE(got.success) << code;
    ASSERT_TRUE(want.success) << code;
    EXPECT_EQ(got.fault.occurrence_count, want.fault.occurrence_count) << code;
    EXPECT_EQ(got.fault.status, want.fault.status) << code;
  }
  const int expected_clears = kThreads * ((kReportsPerThread + kClearEvery - 1) / kClearEvery);
  const auto counts = parallel.events.counts();
  EXPECT_EQ(counts.at({kClearedCode, fd::fault_event_type::kCleared}), expected_clears);
}

namespace {

/// Accepts every capture, except the capture of kEvictingCode: the full queue then evicts the
/// pending capture of kPrimaryCode, which kJoinedCode had joined.
class EvictingHooks : public core::CaptureHooks {
 public:
  static constexpr const char * kPrimaryCode = "PRIMARY";
  static constexpr const char * kJoinedCode = "JOINED";
  static constexpr const char * kEvictingCode = "EVICTING";

  core::CaptureResult capture_now(const ros2_medkit_fault_manager::FaultId & id, uint8_t /*severity*/) override {
    ++calls[id.fault_code];
    ids.emplace(id.fault_code, id);
    if (id.fault_code != kEvictingCode) {
      return {core::CaptureEnqueue::kAccepted, {}, {}};
    }
    core::CaptureResult result{core::CaptureEnqueue::kEvictedOldest, ids.at(kPrimaryCode), {}};
    result.evicted_joined.push_back(ids.at(kJoinedCode));
    return result;
  }
  void on_prefailed(const ros2_medkit_fault_manager::FaultId & /*id*/) override {
  }
  void on_cleared(const ros2_medkit_fault_manager::FaultId & /*id*/) override {
  }
  std::map<std::string, int> calls;
  /// The record each code was captured as, so the eviction names the core's own ids.
  std::map<std::string, ros2_medkit_fault_manager::FaultId> ids;
};

void report(core::FaultManagerCore & core, const std::string & code, fd::ReportKind kind,
            uint8_t severity = fd::severity::kError) {
  fd::FaultReport r;
  r.fault_code = code;
  r.kind = kind;
  r.severity = severity;
  r.source_id = "/src";
  EXPECT_TRUE(core.report(r).accepted);
}

}  // namespace

// A record that joined a capture the full queue evicted lost that capture too: its cooldown goes
// with the primary's, so its next confirmation inside the cooldown is captured, not skipped.
TEST(FaultManagerCoreCapture, AnEvictedCaptureFreesTheCooldownOfTheRecordsThatJoinedIt) {
  NullLogSink log;
  CountingEventSink events;
  EvictingHooks hooks;
  FixedClock clock;
  core::FaultManagerConfig config;
  config.storage_type = "memory";
  config.confirmation_threshold = -1;
  config.healing_enabled = true;
  config.healing_threshold = 1;
  config.snapshots_recapture_cooldown_sec = 600.0;
  core::FaultManagerCore core(config, core::build_core_parts(config, log), events, hooks, clock, log);

  report(core, EvictingHooks::kPrimaryCode, fd::ReportKind::kFailed);
  report(core, EvictingHooks::kJoinedCode, fd::ReportKind::kFailed);
  report(core, EvictingHooks::kEvictingCode, fd::ReportKind::kFailed);
  ASSERT_EQ(hooks.calls[EvictingHooks::kJoinedCode], 1);

  // The joined record heals (its recordings stay, so the heal keeps the cooldown) and fails again;
  // CRITICAL takes it past the HEALED latch, so it confirms again.
  report(core, EvictingHooks::kJoinedCode, fd::ReportKind::kPassed);
  report(core, EvictingHooks::kJoinedCode, fd::ReportKind::kPassed);
  report(core, EvictingHooks::kJoinedCode, fd::ReportKind::kFailed, fd::severity::kCritical);
  EXPECT_EQ(hooks.calls[EvictingHooks::kJoinedCode], 2) << "the joined record's capture was skipped by the cooldown";
  // The control: the evicting capture itself was accepted, so its record keeps its cooldown.
  report(core, EvictingHooks::kEvictingCode, fd::ReportKind::kPassed);
  report(core, EvictingHooks::kEvictingCode, fd::ReportKind::kPassed);
  report(core, EvictingHooks::kEvictingCode, fd::ReportKind::kFailed, fd::severity::kCritical);
  EXPECT_EQ(hooks.calls[EvictingHooks::kEvictingCode], 1);
}

namespace {

/// In-memory storage whose fault reads fail as scripted: true fails the next read. An empty script fails none.
class ScriptedReadStorage : public ros2_medkit_fault_manager::InMemoryFaultStorage {
 public:
  explicit ScriptedReadStorage(std::deque<bool> & script) : script_(script) {
  }
  std::optional<fd::FaultRecord> get_fault(const ros2_medkit_fault_manager::FaultId & id) const override {
    if (!script_.empty()) {
      const bool fail = script_.front();
      script_.pop_front();
      if (fail) {
        throw std::runtime_error("scripted read failure");
      }
    }
    return InMemoryFaultStorage::get_fault(id);
  }

 private:
  std::deque<bool> & script_;
};

class SteppingClock : public core::WallClock {
 public:
  int64_t now_ns() const override {
    return ++now_ns_;
  }

 private:
  mutable int64_t now_ns_{1000000000LL};
};

}  // namespace

// In-process: a real server cannot be made to fail exactly the reads that keep a stored report unread
// until the next occurrence is stored.
TEST(FaultManagerCoreAudit, AReportReadAfterTheNextOccurrenceIsAuditedWithItsOwnSeverity) {
  std::random_device rd;
  const auto audit_path = std::filesystem::temp_directory_path() / ("medkit_late_audit_" + std::to_string(rd()));
  NullLogSink log;
  CountingEventSink events;
  NoCaptureHooks hooks;
  SteppingClock clock;
  std::deque<bool> script;
  core::FaultManagerConfig config;
  config.storage_type = "memory";
  config.confirmation_threshold = -3;
  config.reset_severity_on_recurrence = true;
  config.audit_log_enabled = true;
  config.audit_log_database_path = audit_path.string();
  {
    auto parts = core::build_core_parts(config, log);
    parts.storage = std::make_unique<ScriptedReadStorage>(script);
    core::FaultManagerCore core(config, std::move(parts), events, hooks, clock, log);

    script = {false, true};  // the read after the commit fails: the report waits in the queue
    report(core, "LATE", fd::ReportKind::kFailed, fd::severity::kCritical);
    script = {true};  // the queue is read first, and that read fails
    EXPECT_TRUE(core.clear("LATE", "", true).success);
    script = {true};
    report(core, "LATE", fd::ReportKind::kFailed, fd::severity::kWarn);
    report(core, "OTHER", fd::ReportKind::kFailed);  // reads the queue
    EXPECT_EQ(core.get("LATE", "").fault.severity, fd::severity::kWarn);
  }

  std::vector<std::pair<std::string, int>> rows;
  for (const auto & record : ros2_medkit_fault_manager::FaultAuditLog(audit_path.string()).read()) {
    if (record.event.fault_code == "LATE") {
      rows.emplace_back(record.event.transition, record.event.severity);
    }
  }
  // The clear and the next occurrence are audited before the late rows, so the order is not the time order.
  std::sort(rows.begin(), rows.end());
  const int warn = fd::severity::kWarn;
  const int critical = fd::severity::kCritical;
  EXPECT_EQ(rows, (std::vector<std::pair<std::string, int>>{
                      {"cleared", critical}, {"confirmed", critical}, {"occurred", warn}, {"occurred", critical}}));
  std::error_code ec;
  std::filesystem::remove(audit_path, ec);
}
