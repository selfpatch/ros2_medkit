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

#include <fcntl.h>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <poll.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "retention_worker_test_access.hpp"
#include "ros2_medkit_fault_manager/core/retention_policy.hpp"
#include "ros2_medkit_fault_manager/core/rosbag_retention.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/retention_worker.hpp"
#include "ros2_medkit_fault_manager/sqlite_fault_storage.hpp"
#include "test_log_sink.hpp"
#include "test_rosbag_rows.hpp"

namespace {

using ros2_medkit_fault_manager::DebounceConfig;
using ros2_medkit_fault_manager::InMemoryFaultStorage;
using ros2_medkit_fault_manager::RetentionWorker;
using ros2_medkit_fault_manager::RetentionWorkerTestAccess;
using ros2_medkit_fault_manager::RosbagApplyResult;
using ros2_medkit_fault_manager::RosbagChangeSet;
using ros2_medkit_fault_manager::RosbagFileInfo;
using ros2_medkit_fault_manager::SqliteFaultStorage;
using ros2_medkit_fault_manager::core::age_exceeds;
using ros2_medkit_fault_manager::core::RemovalReason;
using ros2_medkit_fault_manager::core::RetentionMode;
using ros2_medkit_fault_manager::core::RetentionPolicy;
using ros2_medkit_fault_manager::core::RosbagRetention;
using ros2_medkit_fault_manager::core::RosbagRetentionLimits;
using ros2_medkit_fault_manager::core::SpaceScope;
using ros2_medkit_fault_manager::core::SpaceStep;
using ros2_medkit_fault_manager::core::StoreResult;

constexpr const char * kLogger = "test_rosbag_retention";
constexpr uint8_t kSeverityError = 2;

std::string read_file_text(const std::filesystem::path & path) {
  std::ifstream stream(path);
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::vector<std::filesystem::path> fallback_journals_for_path(const std::string & path) {
  std::vector<std::filesystem::path> found;
  const auto root = std::filesystem::path("/var/tmp") / (".ros2_medkit_unstored_" + std::to_string(::geteuid()));
  if (!std::filesystem::is_directory(root)) {
    return found;
  }
  for (const auto & entry : std::filesystem::directory_iterator(root)) {
    if (entry.path().extension() != RetentionWorker::kUnstoredJournalSuffix) {
      continue;
    }
    try {
      std::string contents = read_file_text(entry.path());
      if (!contents.empty() && contents.back() == 'E') {
        contents.pop_back();
      }
      if (nlohmann::json::parse(contents).at("file_path").get<std::string>() == path) {
        found.push_back(entry.path());
      }
    } catch (const std::exception &) {
      // Other recordings' journals must not affect this test.
    }
  }
  return found;
}

/// SQLite storage whose fault read holds at a gate after the real read has returned.
class GatedFaultReadStorage : public SqliteFaultStorage {
 public:
  using SqliteFaultStorage::SqliteFaultStorage;

  std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const override {
    auto fault = SqliteFaultStorage::get_fault(fault_code);
    std::unique_lock<std::mutex> lock(gate_mutex_);
    if (armed_) {
      entered_ = true;
      gate_cv_.notify_all();
      gate_cv_.wait_for(lock, std::chrono::seconds(30), [this]() {
        return released_;
      });
    }
    return fault;
  }

  void arm() {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    armed_ = true;
  }

  bool wait_entered(std::chrono::milliseconds timeout) const {
    std::unique_lock<std::mutex> lock(gate_mutex_);
    return gate_cv_.wait_for(lock, timeout, [this]() {
      return entered_;
    });
  }

  void release() {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    released_ = true;
    gate_cv_.notify_all();
  }

 private:
  mutable std::mutex gate_mutex_;
  mutable std::condition_variable gate_cv_;
  bool armed_{false};
  mutable bool entered_{false};
  bool released_{false};
};

/// Opens the gate when the test ends, so a failed assertion cannot leave a store waiting.
class GateRelease {
 public:
  explicit GateRelease(GatedFaultReadStorage & storage) : storage_(storage) {
  }
  ~GateRelease() {
    storage_.release();
  }
  GateRelease(const GateRelease &) = delete;
  GateRelease & operator=(const GateRelease &) = delete;
  GateRelease(GateRelease &&) = delete;
  GateRelease & operator=(GateRelease &&) = delete;

 private:
  GatedFaultReadStorage & storage_;
};

/// Storage whose per-fault rosbag read fails.
class FailingCapReadStorage : public InMemoryFaultStorage {
 public:
  std::vector<RosbagFileInfo> get_rosbag_files(const std::string & /*fault_code*/) const override {
    ++reads;
    throw std::runtime_error("cap read failed");
  }

  mutable size_t reads = 0;
};

class FailingListingStorage : public InMemoryFaultStorage {
 public:
  ros2_medkit_fault_manager::RosbagInventory rosbag_inventory() const override {
    if (fail_listing) {
      throw std::runtime_error("listing database unavailable");
    }
    return InMemoryFaultStorage::rosbag_inventory();
  }

  bool fail_listing{false};
};

/// Storage whose rosbag total fails.
class FailingQuotaReadStorage : public InMemoryFaultStorage {
 public:
  size_t get_total_rosbag_storage_bytes() const override {
    ++reads;
    throw std::runtime_error("quota read failed");
  }

  mutable size_t reads = 0;
};

/// Storage whose removal of one recording fails.
class FailingEvictionStorage : public InMemoryFaultStorage {
 public:
  explicit FailingEvictionStorage(std::string failing_path) : failing_path_(std::move(failing_path)) {
  }

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (std::any_of(changes.remove.begin(), changes.remove.end(), [this](const auto & link) {
          return link.file_path == failing_path_;
        })) {
      ++failures;
      throw std::runtime_error("eviction failed");
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }

  size_t failures = 0;

 private:
  std::string failing_path_;
};

class SwapOnJournalOwnerStorage : public InMemoryFaultStorage {
 public:
  std::string get_or_create_rosbag_journal_owner_id(const std::string & proposed) override {
    if (before_owner) {
      auto action = std::move(before_owner);
      action();
    }
    return InMemoryFaultStorage::get_or_create_rosbag_journal_owner_id(proposed);
  }

  std::function<void()> before_owner;
};

class GatedJournalOwnerStorage : public InMemoryFaultStorage {
 public:
  std::string get_or_create_rosbag_journal_owner_id(const std::string & proposed) override {
    std::unique_lock<std::mutex> lock(mutex_);
    ++calls_;
    entered_ = true;
    cv_.notify_all();
    cv_.wait_for(lock, std::chrono::seconds(30), [this]() {
      return released_;
    });
    lock.unlock();
    return InMemoryFaultStorage::get_or_create_rosbag_journal_owner_id(proposed);
  }

  bool wait_entered() {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, std::chrono::seconds(5), [this]() {
      return entered_;
    });
  }

  void release() {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    cv_.notify_all();
  }

  size_t calls() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return calls_;
  }

 private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  bool entered_{false};
  bool released_{false};
  size_t calls_{0};
};

class RecoveringUnstoredStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (fail_stage && !changes.pending_insert.empty()) {
      throw std::runtime_error("pending insert unavailable");
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }

  void set_rosbag_removal_progress(const std::string & path, const std::string & progress) override {
    if (fail_progress) {
      throw std::runtime_error("pending progress unavailable");
    }
    if (fail_empty_once && progress.rfind("empty:", 0) == 0) {
      fail_empty_once = false;
      throw std::runtime_error("empty-phase write interrupted");
    }
    if (fail_missing && progress.rfind("missing:", 0) == 0) {
      throw std::runtime_error("missing-phase write interrupted");
    }
    InMemoryFaultStorage::set_rosbag_removal_progress(path, progress);
  }

  bool fail_stage{true};
  bool fail_progress{false};
  bool fail_empty_once{false};
  bool fail_missing{false};
};

class SwapAtEmptyProgressStorage : public InMemoryFaultStorage {
 public:
  void set_rosbag_removal_progress(const std::string & path, const std::string & progress) override {
    InMemoryFaultStorage::set_rosbag_removal_progress(path, progress);
    if (!swapped && progress.rfind("empty:", 0) == 0) {
      swapped = true;
      std::filesystem::create_directory(path);
      std::ofstream(std::filesystem::path(path) / "foreign") << "keep";
    }
  }

  bool swapped{false};
};

class UncertainPendingStorage : public InMemoryFaultStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (armed && !changes.pending_insert.empty()) {
      armed = false;
      if (committed) {
        InMemoryFaultStorage::apply_rosbag_changes(changes);
      }
      throw ros2_medkit_fault_manager::RosbagCommitInDoubt("pending commit reply lost");
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }

  bool armed{true};
  bool committed{false};
};

class JournalOrderingStorage : public InMemoryFaultStorage {
 public:
  void finish_rosbag_removal(const std::string & path, const std::string & expected_progress) override {
    finalized_with_marker |= std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix);
    InMemoryFaultStorage::finish_rosbag_removal(path, expected_progress);
  }

  bool finalized_with_marker{false};
};

class CountingPendingStorage : public InMemoryFaultStorage {
 public:
  std::vector<RosbagFileInfo> get_pending_rosbag_removals() const override {
    ++pending_reads;
    if (fail_read) {
      throw std::runtime_error("pending inventory unavailable");
    }
    return InMemoryFaultStorage::get_pending_rosbag_removals();
  }

  mutable size_t pending_reads{0};
  bool fail_read{false};
};

class MarkerRemovalFailureStorage : public RecoveringUnstoredStorage {
 public:
  void set_rosbag_removal_progress(const std::string & path, const std::string & progress) override {
    if (!injected && progress.rfind("empty:", 0) == 0) {
      injected = true;
      std::filesystem::rename(marker, marker + ".saved");
      std::filesystem::create_directory(marker);
      std::ofstream(std::filesystem::path(marker) / "keep") << "block marker unlink";
      throw std::runtime_error("empty-phase write interrupted");
    }
    RecoveringUnstoredStorage::set_rosbag_removal_progress(path, progress);
  }

  std::string marker;
  bool injected{false};
};

class FailingOwnerStorage : public InMemoryFaultStorage {
 public:
  std::string get_or_create_rosbag_journal_owner_id(const std::string & proposed) override {
    if (owner_unavailable) {
      throw std::runtime_error("database unavailable during discard");
    }
    return InMemoryFaultStorage::get_or_create_rosbag_journal_owner_id(proposed);
  }

  bool owner_unavailable{false};
};

class FailingHandoffStorage : public FailingOwnerStorage {
 public:
  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (handoff_unavailable && !changes.pending_insert.empty()) {
      throw ros2_medkit_fault_manager::RosbagCommitInDoubt("pending commit reply lost");
    }
    return FailingOwnerStorage::apply_rosbag_changes(changes);
  }

  std::vector<RosbagFileInfo> get_pending_rosbag_removals() const override {
    if (handoff_unavailable) {
      throw std::runtime_error("pending readback unavailable");
    }
    return FailingOwnerStorage::get_pending_rosbag_removals();
  }

  std::optional<RosbagFileInfo> get_pending_rosbag_removal(const std::string & path) const override {
    if (handoff_unavailable) {
      throw std::runtime_error("pending readback unavailable");
    }
    return FailingOwnerStorage::get_pending_rosbag_removal(path);
  }

  bool handoff_unavailable{false};
};

class OneFailedPendingLookupStorage : public InMemoryFaultStorage {
 public:
  std::optional<RosbagFileInfo> get_pending_rosbag_removal(const std::string & path) const override {
    if (fail_next_pending_lookup) {
      fail_next_pending_lookup = false;
      throw std::runtime_error("pending lookup temporarily unavailable");
    }
    return InMemoryFaultStorage::get_pending_rosbag_removal(path);
  }

  mutable bool fail_next_pending_lookup{false};
};

class GatedEmptyPhaseStorage : public InMemoryFaultStorage {
 public:
  void set_rosbag_removal_progress(const std::string & path, const std::string & progress) override {
    if (progress.rfind("empty:", 0) == 0) {
      std::unique_lock<std::mutex> lock(gate_mutex_);
      if (!gated_) {
        gated_ = true;
        empty_entered_ = true;
        gate_cv_.notify_all();
        gate_cv_.wait(lock, [this]() {
          return released_;
        });
      }
    }
    InMemoryFaultStorage::set_rosbag_removal_progress(path, progress);
  }

  std::optional<RosbagFileInfo> get_pending_rosbag_removal(const std::string & path) const override {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      ++pending_lookups_;
      gate_cv_.notify_all();
    }
    return InMemoryFaultStorage::get_pending_rosbag_removal(path);
  }

  bool wait_for_empty() {
    std::unique_lock<std::mutex> lock(gate_mutex_);
    return gate_cv_.wait_for(lock, std::chrono::seconds(10), [this]() {
      return empty_entered_;
    });
  }

  size_t pending_lookups() const {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    return pending_lookups_;
  }

  bool wait_for_lookup_after(size_t previous) {
    std::unique_lock<std::mutex> lock(gate_mutex_);
    return gate_cv_.wait_for(lock, std::chrono::seconds(1), [this, previous]() {
      return pending_lookups_ > previous;
    });
  }

  void release() {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    released_ = true;
    gate_cv_.notify_all();
  }

 private:
  mutable std::mutex gate_mutex_;
  mutable std::condition_variable gate_cv_;
  mutable size_t pending_lookups_{0};
  bool gated_{false};
  bool empty_entered_{false};
  bool released_{false};
};

/// Storage whose reads the quota decision needs fail on demand.
class FailingPolicyReadStorage : public InMemoryFaultStorage {
 public:
  enum class Fail { kNone, kFault, kAllRows, kTotal };

  std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const override {
    if (fail == Fail::kFault) {
      throw std::runtime_error("fault read failed");
    }
    return InMemoryFaultStorage::get_fault(fault_code);
  }

  ros2_medkit_fault_manager::RosbagInventory rosbag_inventory() const override {
    if (fail == Fail::kAllRows) {
      throw std::runtime_error("all rows read failed");
    }
    return InMemoryFaultStorage::rosbag_inventory();
  }

  size_t get_total_rosbag_storage_bytes() const override {
    if (fail == Fail::kTotal) {
      throw std::runtime_error("total read failed");
    }
    return InMemoryFaultStorage::get_total_rosbag_storage_bytes();
  }

  RosbagApplyResult apply_rosbag_changes(const RosbagChangeSet & changes) override {
    if (fail_apply) {
      throw std::runtime_error("apply failed");
    }
    if (in_doubt_apply) {
      // The commit went through and its answer was lost.
      InMemoryFaultStorage::apply_rosbag_changes(changes);
      throw ros2_medkit_fault_manager::RosbagCommitInDoubt("connection lost");
    }
    return InMemoryFaultStorage::apply_rosbag_changes(changes);
  }

  Fail fail{Fail::kNone};
  bool fail_apply{false};
  bool in_doubt_apply{false};
};

/// Counts every fault and rosbag read the retention can make.
class CountingReadStorage : public InMemoryFaultStorage {
 public:
  std::optional<fd::FaultRecord> get_fault(const std::string & fault_code) const override {
    ++reads;
    return InMemoryFaultStorage::get_fault(fault_code);
  }
  bool contains(const std::string & fault_code) const override {
    ++reads;
    return InMemoryFaultStorage::contains(fault_code);
  }
  std::vector<fd::FaultRecord> list_faults(bool filter_by_severity, uint8_t severity,
                                           const std::vector<std::string> & statuses) const override {
    ++reads;
    return InMemoryFaultStorage::list_faults(filter_by_severity, severity, statuses);
  }
  std::vector<fd::FaultRecord> get_all_faults() const override {
    ++reads;
    return InMemoryFaultStorage::get_all_faults();
  }
  std::optional<RosbagFileInfo> get_rosbag_file(const std::string & fault_code) const override {
    ++reads;
    return InMemoryFaultStorage::get_rosbag_file(fault_code);
  }
  std::vector<RosbagFileInfo> get_rosbag_files(const std::string & fault_code) const override {
    ++reads;
    return InMemoryFaultStorage::get_rosbag_files(fault_code);
  }
  std::vector<RosbagFileInfo> get_rosbag_files_by_recording(const std::string & recording_id) const override {
    ++reads;
    return InMemoryFaultStorage::get_rosbag_files_by_recording(recording_id);
  }
  size_t get_total_rosbag_storage_bytes() const override {
    ++reads;
    return InMemoryFaultStorage::get_total_rosbag_storage_bytes();
  }
  ros2_medkit_fault_manager::RosbagInventory rosbag_inventory() const override {
    ++reads;
    return InMemoryFaultStorage::rosbag_inventory();
  }
  std::vector<RosbagFileInfo> list_rosbags_for_entity(const std::string & entity_fqn) const override {
    ++reads;
    return InMemoryFaultStorage::list_rosbags_for_entity(entity_fqn);
  }

  mutable size_t reads = 0;
};

/// Keeps every line it is given.
class CapturingLogSink : public ros2_medkit_fault_manager::core::LogSink {
 public:
  void log(ros2_medkit_fault_manager::core::LogLevel /*level*/, const std::string & /*logger*/,
           const std::string & message) override {
    std::lock_guard<std::mutex> lock(mutex_);
    lines.push_back(message);
  }

  bool has(const std::string & text) {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(lines.begin(), lines.end(), [&text](const std::string & line) {
      return line.find(text) != std::string::npos;
    });
  }

  std::vector<std::string> lines;

 private:
  std::mutex mutex_;
};

/// A configured policy that sets the priority of each fault code.
std::shared_ptr<const RetentionPolicy> policy_with_priorities(const std::map<std::string, int64_t> & priorities) {
  ros2_medkit_fault_manager::core::FlatParams params;
  for (const auto & [code, priority] : priorities) {
    params["fault_codes." + code + ".priority"] = priority;
  }
  auto parsed = RetentionPolicy::parse(params);
  EXPECT_TRUE(parsed.errors.empty());
  return std::make_shared<const RetentionPolicy>(std::move(*parsed.policy));
}

std::shared_ptr<const RetentionPolicy> policy_with_over_quota(const std::string & over_quota) {
  ros2_medkit_fault_manager::core::FlatParams params;
  params["defaults.priority"] = int64_t{10};
  params["defaults.over_quota"] = over_quota;
  auto parsed = RetentionPolicy::parse(params);
  EXPECT_TRUE(parsed.errors.empty());
  return std::make_shared<const RetentionPolicy>(std::move(*parsed.policy));
}

/// A policy that expires every recording of an active fault after one second.
std::shared_ptr<const RetentionPolicy> policy_with_max_age_active() {
  ros2_medkit_fault_manager::core::FlatParams params;
  params["defaults.max_age_sec.active"] = int64_t{1};
  auto parsed = RetentionPolicy::parse(params);
  EXPECT_TRUE(parsed.errors.empty());
  return std::make_shared<const RetentionPolicy>(std::move(*parsed.policy));
}

constexpr int64_t kSweepNowNs = 100'000'000'000;  // 100 s, far past the one second limit of a fault at 1000 ns

class RosbagRetentionStore : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = std::filesystem::temp_directory_path() /
           ("medkit_retention_" + std::to_string(reinterpret_cast<uintptr_t>(this)));
    std::filesystem::remove_all(dir_);
    std::filesystem::create_directories(dir_);
  }

  void TearDown() override {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }

  RosbagFileInfo row(const std::string & code, const std::string & bag_name, int64_t created_ns,
                     size_t size_bytes = 1024) {
    const auto path = dir_ / bag_name;
    std::filesystem::create_directories(path);
    std::ofstream(path / "metadata.yaml") << "version: 9\n";
    RosbagFileInfo info;
    info.fault_code = code;
    info.file_path = path.string();
    info.recording_id = bag_name;
    info.format = "mcap";
    info.duration_sec = 1.0;
    info.size_bytes = size_bytes;
    info.created_at_ns = created_ns;
    return info;
  }

  static RosbagRetentionLimits limits(size_t max_bags_per_fault, size_t max_total_bytes = 500ULL * 1024 * 1024) {
    RosbagRetentionLimits limits;
    limits.max_bags_per_fault = max_bags_per_fault;
    limits.max_total_bytes = max_total_bytes;
    return limits;
  }

  std::filesystem::path dir_;
};

TEST_F(RosbagRetentionStore, ClearBlocksWhileTheStoreChecks) {
  // A clear either shows as cleared in the store's check, or its removal runs after the insert
  // and takes the row. The gate holds the store between the check and the insert.
  GatedFaultReadStorage storage((dir_ / "faults.db").string(), test_log_sink());
  storage.report_fault_event("CLEAR_RACE", fd::ReportKind::kFailed, kSeverityError, "race", "/node", 1000,
                             DebounceConfig{});
  // auto_cleanup on and a cap of 1: the store reads the fault before it inserts.
  RosbagRetention retention(storage, limits(1), test_log_sink(), kLogger);
  const auto bag = row("CLEAR_RACE", "fault_CLEAR_RACE_1", 1000);

  storage.arm();
  auto stored = std::async(std::launch::async, [&retention, &bag]() {
    return retention.store({bag});
  });
  std::future<ros2_medkit_fault_manager::core::RemovalOutcome> cleared;
  GateRelease release(storage);
  ASSERT_TRUE(storage.wait_entered(std::chrono::seconds(10))) << "the store never read the fault";

  // The read returned "not cleared". The clear marks the fault first, as the core does.
  ASSERT_TRUE(storage.clear_fault("CLEAR_RACE"));
  cleared = std::async(std::launch::async, [&retention]() {
    return retention.on_fault_cleared("CLEAR_RACE");
  });
  // Bounded negative wait: a clear blocked on the retention mutex gives no sign of it, so the
  // test can only see that it has not returned within the window.
  EXPECT_EQ(cleared.wait_for(std::chrono::milliseconds(500)), std::future_status::timeout)
      << "the clear ran while the store was between its check and its insert";

  storage.release();
  const auto store_outcome = stored.get();
  const auto removal = cleared.get();
  EXPECT_EQ(store_outcome.result, StoreResult::kStored);
  EXPECT_TRUE(storage.get_rosbag_files("CLEAR_RACE").empty()) << "a cleared fault kept its row";
  EXPECT_EQ(removal.removed_rows, 1u);
  expect_unlinkable(removal.unlink_paths);
  EXPECT_TRUE(listed(removal.unlink_paths, bag.file_path)) << "the clear did not hand over the directory";
}

TEST_F(RosbagRetentionStore, NoCapReadWhenTheCapIsZero) {
  FailingCapReadStorage storage;
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  const auto bag = row("NO_CAP", "fault_NO_CAP_1", 1000);

  const auto outcome = retention.store({bag});

  EXPECT_EQ(outcome.result, StoreResult::kStored) << outcome.error;
  EXPECT_EQ(storage.reads, 0u) << "a cap of 0 read the fault's recordings";
  EXPECT_TRUE(storage.get_rosbag_file("NO_CAP").has_value());
  EXPECT_TRUE(outcome.unlink_paths.empty());
}

TEST_F(RosbagRetentionStore, FailingCapReadIsAStoreFailure) {
  FailingCapReadStorage storage;
  RosbagRetention retention(storage, limits(1), test_log_sink(), kLogger);
  const auto bag = row("CAP_READ", "fault_CAP_READ_1", 1000);

  const auto outcome = retention.store({bag});

  EXPECT_EQ(outcome.result, StoreResult::kStoreFailed);
  EXPECT_EQ(storage.reads, 1u) << "a failed cap read is not retried";
  EXPECT_NE(outcome.error.find("cap read failed"), std::string::npos) << outcome.error;
  EXPECT_FALSE(storage.get_rosbag_file("CAP_READ").has_value());
  EXPECT_TRUE(outcome.unlink_paths.empty()) << "the caller discards the bag, not the worker";
}

TEST_F(RosbagRetentionStore, FailingQuotaReadKeepsTheBag) {
  FailingQuotaReadStorage storage;
  RosbagRetention retention(storage, limits(1), test_log_sink(), kLogger);
  const auto bag = row("QUOTA_READ", "fault_QUOTA_READ_1", 1000);

  const auto outcome = retention.store({bag});

  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_TRUE(outcome.quota_failed);
  EXPECT_EQ(storage.reads, 1u);
  EXPECT_NE(outcome.error.find("quota read failed"), std::string::npos) << outcome.error;
  EXPECT_TRUE(storage.get_rosbag_file("QUOTA_READ").has_value()) << "a failed quota took the stored row";
  EXPECT_TRUE(outcome.unlink_paths.empty());
}

TEST_F(RosbagRetentionStore, EvictionStopsAtTheFirstFailure) {
  const auto o1 = row("O1", "fault_O1_1000", 1000, 500);
  const auto o2 = row("O2", "fault_O2_2000", 2000, 500);
  FailingEvictionStorage storage(o2.file_path);
  seed_rosbag_rows(storage, {o1, o2});
  RosbagRetention retention(storage, limits(0, 600), test_log_sink(), kLogger);
  const auto fresh = row("NEW", "fault_NEW_3000", 3000, 500);

  const auto outcome = retention.store({fresh});

  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_TRUE(outcome.quota_failed);
  EXPECT_NE(outcome.error.find("eviction failed"), std::string::npos) << outcome.error;
  EXPECT_EQ(storage.failures, 1u);
  expect_unlinkable(outcome.unlink_paths);
  EXPECT_TRUE(storage.get_rosbag_files("O1").empty()) << "the eviction before the failure was undone";
  EXPECT_TRUE(listed(outcome.unlink_paths, o1.file_path));
  EXPECT_EQ(storage.get_rosbag_files("O2").size(), 1u);
  EXPECT_FALSE(listed(outcome.unlink_paths, o2.file_path));
  EXPECT_EQ(storage.get_rosbag_files("NEW").size(), 1u);
  EXPECT_FALSE(listed(outcome.unlink_paths, fresh.file_path));
}

TEST_F(RosbagRetentionStore, CapLoserDoesNotEvictAnotherBagForQuota) {
  InMemoryFaultStorage storage;
  const auto other = row("OTHER", "fault_OTHER_1000", 1000, 500);
  const auto newer = row("CAPPED", "fault_CAPPED_9000", 9000, 500);
  seed_rosbag_rows(storage, {other, newer});
  RosbagRetention retention(storage, limits(1, 600), test_log_sink(), kLogger);
  // Older than the stored recording, so it loses the cap of 1.
  const auto loser = row("CAPPED", "fault_CAPPED_2000", 2000, 500);

  const auto outcome = retention.store({loser});

  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_FALSE(outcome.quota_failed) << outcome.error;
  const auto capped = storage.get_rosbag_files("CAPPED");
  ASSERT_EQ(capped.size(), 1u);
  EXPECT_EQ(capped[0].file_path, newer.file_path);
  expect_unlinkable(outcome.unlink_paths);
  ASSERT_EQ(outcome.unlink_paths.size(), 1u);
  EXPECT_TRUE(listed(outcome.unlink_paths, loser.file_path)) << "no row names the new recording";
  EXPECT_EQ(storage.get_rosbag_files("OTHER").size(), 1u) << "the cap loser evicted an unrelated recording";
  EXPECT_FALSE(listed(outcome.unlink_paths, other.file_path));
  EXPECT_FALSE(listed(outcome.unlink_paths, newer.file_path));
  // Each freed directory carries the reason its removal is logged with.
  for (const auto & recording : outcome.unlink_paths) {
    if (recording.path == loser.file_path) {
      EXPECT_EQ(recording.reason, RemovalReason::kCap);
      EXPECT_EQ(recording.recording_id, "fault_CAPPED_2000");
    }
  }
}

TEST_F(RosbagRetentionStore, QuotaStopsAtTheLimit) {
  InMemoryFaultStorage storage;
  const auto o1 = row("O1", "fault_O1_1000", 1000, 300);
  const auto o2 = row("O2", "fault_O2_2000", 2000, 300);
  seed_rosbag_rows(storage, {o1, o2});
  RosbagRetention retention(storage, limits(0, 1000), test_log_sink(), kLogger);

  // 300 + 300 + 400 is the limit exactly.
  const auto at_limit = retention.store({row("N1", "fault_N1_3000", 3000, 400)});
  EXPECT_EQ(at_limit.result, StoreResult::kStored);
  EXPECT_TRUE(at_limit.unlink_paths.empty()) << "a total equal to the limit evicted a recording";
  EXPECT_EQ(storage.get_rosbag_files("O1").size(), 1u);

  // 1300 is over: O1 goes, and the eviction stops at the limit with O2 still stored.
  const auto over = retention.store({row("N2", "fault_N2_4000", 4000, 300)});
  EXPECT_EQ(over.result, StoreResult::kStored);
  expect_unlinkable(over.unlink_paths);
  EXPECT_EQ(paths_of(over.unlink_paths), std::vector<std::string>{o1.file_path});
  EXPECT_TRUE(storage.get_rosbag_files("O1").empty());
  EXPECT_EQ(storage.get_rosbag_files("O2").size(), 1u) << "the eviction went past the limit";
}

TEST_F(RosbagRetentionStore, AutoCleanupCountsRemovedRows) {
  InMemoryFaultStorage storage;
  const auto own = row("CLEARED", "fault_CLEARED_1000", 1000);
  auto shared = row("CLEARED", "fault_SHARED_2000", 2000);
  seed_rosbag_rows(storage, {own, shared});
  shared.fault_code = "SIBLING";
  seed_rosbag_rows(storage, {shared});
  RosbagRetention retention(storage, limits(1), test_log_sink(), kLogger);

  const auto removal = retention.on_fault_cleared("CLEARED");
  EXPECT_EQ(removal.removed_rows, 2u);
  expect_unlinkable(removal.unlink_paths);
  EXPECT_EQ(paths_of(removal.unlink_paths), std::vector<std::string>{own.file_path})
      << "SIBLING still names the shared bag";
  EXPECT_TRUE(storage.get_rosbag_files("CLEARED").empty());
  EXPECT_EQ(storage.get_rosbag_files("SIBLING").size(), 1u);

  const auto none = retention.on_fault_cleared("NEVER_RECORDED");
  EXPECT_EQ(none.removed_rows, 0u);
  EXPECT_TRUE(none.unlink_paths.empty());
}

TEST_F(RosbagRetentionStore, PredictedTotalMatchesStoredTotal) {
  // The oldest recording Z is the only one the quota may evict. At a limit equal to the total the
  // store leaves it alone; one byte lower, the prediction is over and Z goes. Either way the
  // storage then holds exactly the total worked out by hand.
  struct Case {
    const char * name;
    size_t cap;
    std::vector<RosbagFileInfo> seeded;
    std::vector<RosbagFileInfo> incoming;
    size_t total;
  };
  const auto z = row("Z", "fault_Z_1000", 1000, 400);
  const std::vector<Case> cases{
      {"plain new recording", 0, {z}, {row("N", "fault_N_5000", 5000, 300)}, 700},
      {"upserted link that grows",
       0,
       {z, row("U", "fault_U_2000", 2000, 300)},
       {row("U", "fault_U_2000", 6000, 500)},
       900},
      {"upserted link that shrinks under a larger sibling row",
       0,
       {z, row("U", "fault_U_2000", 2000, 500), row("V", "fault_U_2000", 2500, 500)},
       {row("U", "fault_U_2000", 6000, 300)},
       900},
      {"upserted link that shrinks",
       0,
       {z, row("U", "fault_U_2000", 2000, 500)},
       {row("U", "fault_U_2000", 6000, 300)},
       700},
      {"the cap removes a path's last link",
       1,
       {z, row("O", "fault_O_2000", 2000, 300)},
       {row("O", "fault_O_6000", 6000, 200)},
       600},
      {"the cap removes the largest row of a path another fault links",
       1,
       {z, row("O", "fault_S_2000", 2000, 500), row("P", "fault_S_2000", 2500, 300)},
       {row("O", "fault_O_6000", 6000, 200)},
       900},
  };
  for (const auto & c : cases) {
    for (const bool at_limit : {true, false}) {
      SCOPED_TRACE(std::string(c.name) + (at_limit ? ": limit equals the total" : ": limit is one byte lower"));
      InMemoryFaultStorage storage;
      seed_rosbag_rows(storage, c.seeded);
      RosbagRetention retention(storage, limits(c.cap, at_limit ? c.total : c.total - 1), test_log_sink(), kLogger);
      retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));

      const auto outcome = retention.store(c.incoming);

      EXPECT_EQ(outcome.result, StoreResult::kStored);
      EXPECT_FALSE(outcome.quota_failed) << outcome.error;
      EXPECT_EQ(listed(outcome.unlink_paths, z.file_path), !at_limit);
      for (const auto & recording : outcome.unlink_paths) {
        storage.finish_rosbag_removal(recording.path, recording.removal_progress);
      }
      EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), at_limit ? c.total : c.total - z.size_bytes);
    }
  }

  // An upserted link is never dropped, also under drop and over the quota.
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {z, row("U", "fault_U_2000", 2000, 300)});
  RosbagRetention retention(storage, limits(0, 600), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));
  const auto outcome = retention.store({row("U", "fault_U_2000", 6000, 900)});
  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_TRUE(listed(outcome.unlink_paths, z.file_path));
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 900u + z.size_bytes);
  storage.finish_rosbag_removal(z.file_path, "");
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 900u);
}

TEST_F(RosbagRetentionStore, FailedListingRefreshKeepsPreviouslyKnownCollisions) {
  FailingListingStorage storage;
  const auto first = row("FIRST", "first", 1000);
  auto second = row("SECOND", "second", 2000);
  second.recording_id = first.recording_id;
  seed_rosbag_rows(storage, {first, second});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  std::set<std::string> ambiguous;
  const auto initial = retention.recording_list_facts({first.file_path}, nullptr, &ambiguous);
  ASSERT_EQ(initial.size(), 1u);
  ASSERT_EQ(ambiguous, (std::set<std::string>{first.recording_id}));

  storage.fail_listing = true;
  EXPECT_THROW(retention.recording_list_facts({first.file_path}, nullptr, &ambiguous), std::runtime_error);
  EXPECT_EQ(ambiguous, (std::set<std::string>{first.recording_id}));
}

TEST_F(RosbagRetentionStore, RevalidationUsesSurvivingLinksForListingFacts) {
  InMemoryFaultStorage storage;
  const auto high = row("HIGH", "shared", 1000);
  const auto low = row("LOW", "shared", 1000);
  for (const auto & code : {"HIGH", "LOW"}) {
    storage.report_fault_event(code, fd::ReportKind::kFailed, kSeverityError, "test", "/node", 1000, DebounceConfig{});
  }
  ASSERT_TRUE(storage.clear_fault("LOW"));
  seed_rosbag_rows(storage, {high, low});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  ros2_medkit_fault_manager::core::FlatParams params;
  params["fault_codes.HIGH.priority"] = int64_t{100};
  params["fault_codes.LOW.priority"] = int64_t{5};
  params["fault_codes.HIGH.on_cleared"] = std::string("delete");
  auto policy = RetentionPolicy::parse(params);
  ASSERT_TRUE(policy.errors.empty());
  retention.set_policy(RetentionMode::kConfigured, std::make_shared<const RetentionPolicy>(std::move(*policy.policy)));
  auto all = storage.get_all_rosbag_files();
  std::vector<RosbagFileInfo> scoped{low};
  const auto before = retention.recording_list_facts({high.file_path}).at(high.file_path);
  EXPECT_EQ(before.priority, 100);
  EXPECT_FALSE(before.deletable);

  ASSERT_TRUE(retention.on_fault_cleared("HIGH").deletes);
  for (auto * rows : {&all, &scoped}) {
    const auto after = retention.recording_list_facts({low.file_path}, rows).at(low.file_path);
    ASSERT_EQ(rows->size(), 1u);
    EXPECT_EQ(rows->front().fault_code, "LOW");
    EXPECT_EQ(after.priority, 5);
    EXPECT_TRUE(after.deletable);
  }
}

TEST_F(RosbagRetentionStore, ScopedDeleteRefusesAmbiguousSameNamedDirectories) {
  InMemoryFaultStorage storage;
  const auto first = row("FIRST", "shared", 1000);
  auto second = row("SECOND", "other", 2000);
  second.recording_id = first.recording_id;
  for (const auto & code : {"FIRST", "SECOND"}) {
    storage.report_fault_event(code, fd::ReportKind::kFailed, kSeverityError, "test", "/node", 1000, DebounceConfig{});
    ASSERT_TRUE(storage.clear_fault(code));
  }
  seed_rosbag_rows(storage, {first, second});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  const auto ambiguous = retention.decide_delete(first.recording_id, {"FIRST", "SECOND"});
  EXPECT_EQ(ambiguous.result, ros2_medkit_fault_manager::core::DeleteDecision::Result::kStorageUnavailable);
  EXPECT_TRUE(ambiguous.rows.empty());
  EXPECT_EQ(storage.get_all_rosbag_files().size(), 2u);
  const auto scoped = retention.decide_delete(first.recording_id, {"SECOND"});
  ASSERT_EQ(scoped.result, ros2_medkit_fault_manager::core::DeleteDecision::Result::kDelete);
  ASSERT_EQ(scoped.rows.size(), 1u);
  EXPECT_EQ(scoped.rows.front().file_path, second.file_path);
}

TEST_F(RosbagRetentionStore, ClientDeleteDoesNotRemoveAReplacementRowAtTheSamePath) {
  InMemoryFaultStorage storage;
  auto old = row("REPLACED", "client_replaced", 1000);
  old.directory_identity = "writer:old";
  storage.report_fault_event("REPLACED", fd::ReportKind::kFailed, kSeverityError, "test", "/node", 1000,
                             DebounceConfig{});
  ASSERT_TRUE(storage.clear_fault("REPLACED"));
  seed_rosbag_rows(storage, {old});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  const auto decision = retention.decide_delete(old.recording_id, {old.fault_code});
  ASSERT_EQ(decision.result, ros2_medkit_fault_manager::core::DeleteDecision::Result::kDelete);

  RosbagChangeSet remove_old;
  remove_old.remove.push_back({old.fault_code, old.file_path});
  storage.apply_rosbag_changes(remove_old);
  auto replacement = old;
  replacement.directory_identity = "writer:new";
  replacement.created_at_ns += 1000;
  seed_rosbag_rows(storage, {replacement});

  const auto outcome = retention.delete_recording(decision);
  EXPECT_EQ(outcome.result, ros2_medkit_fault_manager::core::DeleteOutcome::Result::kNotFound);
  const auto kept = storage.get_rosbag_file("REPLACED");
  ASSERT_TRUE(kept.has_value());
  EXPECT_EQ(kept->directory_identity, replacement.directory_identity);
}

TEST_F(RosbagRetentionStore, ClientDeleteDoesNotRemoveAReplacementDirectoryAtTheSamePath) {
  InMemoryFaultStorage storage;
  auto old = row("REPLACED", "client_directory", 1000);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(old.file_path));
  const auto identity = worker.remembered_directory_id(old.file_path);
  ASSERT_TRUE(identity.has_value());
  old.directory_identity = *identity;
  storage.report_fault_event("REPLACED", fd::ReportKind::kFailed, kSeverityError, "test", "/node", 1000,
                             DebounceConfig{});
  ASSERT_TRUE(storage.clear_fault("REPLACED"));
  seed_rosbag_rows(storage, {old});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  const auto decision = retention.decide_delete(old.recording_id, {old.fault_code});
  ASSERT_EQ(decision.result, ros2_medkit_fault_manager::core::DeleteDecision::Result::kDelete);
  const auto outcome = retention.delete_recording(decision);
  ASSERT_EQ(outcome.result, ros2_medkit_fault_manager::core::DeleteOutcome::Result::kDeleted);
  ASSERT_EQ(outcome.unlink_paths.size(), 1u);
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);

  std::filesystem::rename(old.file_path, dir_ / "retired_client_directory");
  std::filesystem::create_directory(old.file_path);
  const auto sentinel = std::filesystem::path(old.file_path) / "replacement_sentinel";
  std::ofstream(sentinel) << "new recording";
  worker.post_removals("delete", outcome.unlink_paths);
  worker.drain_and_stop();
  EXPECT_TRUE(std::filesystem::exists(sentinel)) << "the queued delete removed a new directory at the old name";
}

TEST_F(RosbagRetentionStore, StalePendingRetryCannotConsumeAFreshPendingDirectoryAtTheSamePath) {
  InMemoryFaultStorage storage;
  auto old = row("REUSED_PENDING", "reused_pending", 1000, 128);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(old.file_path));
  old.directory_identity = *worker.remembered_directory_id(old.file_path);
  seed_rosbag_rows(storage, {old});

  RosbagChangeSet first;
  first.defer_removal = true;
  first.remove.push_back({old.fault_code, old.file_path});
  first.bound_removals.emplace(old.file_path, old.directory_identity);
  storage.apply_rosbag_changes(first);
  const ros2_medkit_fault_manager::core::FreedRecording delayed{old.file_path, old.recording_id, RemovalReason::kRetry,
                                                                old.directory_identity};
  storage.finish_rosbag_removal(old.file_path, "");
  std::filesystem::rename(old.file_path, dir_ / "retired_pending");

  auto replacement = row("REUSED_PENDING", "reused_pending", 2000, 256);
  const auto sentinel = std::filesystem::path(replacement.file_path) / "replacement_sentinel";
  std::ofstream(sentinel) << "new recording";
  ASSERT_TRUE(worker.remember_directory(replacement.file_path, true));
  replacement.directory_identity = *worker.remembered_directory_id(replacement.file_path);
  ASSERT_NE(old.directory_identity, replacement.directory_identity);
  seed_rosbag_rows(storage, {replacement});
  RosbagChangeSet second;
  second.defer_removal = true;
  second.remove.push_back({replacement.fault_code, replacement.file_path});
  second.bound_removals.emplace(replacement.file_path, replacement.directory_identity);
  storage.apply_rosbag_changes(second);

  EXPECT_FALSE(worker.remove_recording(delayed));
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().directory_identity, replacement.directory_identity);
  EXPECT_EQ(pending.front().size_bytes, 256u);
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(read_file_text(sentinel), "new recording");
}

TEST_F(RosbagRetentionStore, EmptyPhaseWithoutIsolationCannotFinalizeAMissingDirectory) {
  InMemoryFaultStorage storage;
  auto bag = row("MISSING_EMPTY", "missing_empty_bag", 1000, 512);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(bag.file_path));
  bag.directory_identity = *worker.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  storage.apply_rosbag_changes(changes);
  const auto progress = "empty:" + bag.directory_identity;
  storage.set_rosbag_removal_progress(bag.file_path, progress);
  const auto moved = dir_ / "displaced_empty_bag";
  std::filesystem::rename(bag.file_path, moved);
  std::ofstream(moved / "unfreed") << "still charged";

  EXPECT_FALSE(worker.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kRetry, progress}));
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().size_bytes, 512u);
  EXPECT_EQ(read_file_text(moved / "unfreed"), "still charged");
}

TEST_F(RosbagRetentionStore, CompletedTraversalCannotRecurseThroughAnOlderIntentPhase) {
  InMemoryFaultStorage storage;
  auto bag = row("PHASE_GAP", "phase_gap_bag", 1000, 512);
  RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(first.remember_directory(bag.file_path));
  bag.directory_identity = *first.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  storage.apply_rosbag_changes(changes);
  const auto progress = "empty:" + bag.directory_identity;
  storage.set_rosbag_removal_progress(bag.file_path, progress);

  const auto root = std::filesystem::path(bag.file_path);
  const auto quarantine = root.parent_path() / (".ros2_medkit_removing_" + std::to_string(::geteuid()));
  std::filesystem::create_directory(quarantine);
  ASSERT_EQ(::chmod(quarantine.c_str(), 0700), 0);
  uint64_t hash = 14695981039346656037ULL;
  for (const unsigned char byte : root.filename().string() + "\n" + bag.directory_identity) {
    hash = (hash ^ byte) * 1099511628211ULL;
  }
  const auto isolated = quarantine / ("bag_" + std::to_string(hash));
  const auto owner = storage.get_or_create_rosbag_journal_owner_id("test_owner");
  std::ofstream(isolated.string() + ".intent") << nlohmann::json{
      {"version", 3},
      {"name", root.filename().string()},
      {"directory_id", bag.directory_identity},
      {"phase", 1},
      {"owner_id", owner},
      {"charged", true}}.dump();
  std::filesystem::rename(root, isolated);
  const auto later = isolated / "later";
  std::ofstream(later) << "new content";

  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_FALSE(restarted.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kRetry, progress}));
  EXPECT_EQ(read_file_text(later), "new content");
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().size_bytes, 512u);
}

TEST_F(RosbagRetentionStore, StartupClearsACommittedTerminalIntentWithoutAPendingRow) {
  InMemoryFaultStorage storage;
  auto bag = row("ORPHAN_INTENT", "orphan_intent_bag", 1000, 512);
  RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(first.prepare_journal_owner());
  ASSERT_TRUE(first.remember_directory(bag.file_path));
  bag.directory_identity = *first.remembered_directory_id(bag.file_path);
  const auto root = std::filesystem::path(bag.file_path);
  const auto quarantine = root.parent_path() / (".ros2_medkit_removing_" + std::to_string(::geteuid()));
  std::filesystem::create_directory(quarantine);
  ASSERT_EQ(::chmod(quarantine.c_str(), 0700), 0);
  uint64_t hash = 14695981039346656037ULL;
  for (const unsigned char byte : root.filename().string() + "\n" + bag.directory_identity) {
    hash = (hash ^ byte) * 1099511628211ULL;
  }
  const auto marker = quarantine / ("bag_" + std::to_string(hash) + ".intent");
  const auto owner = storage.get_or_create_rosbag_journal_owner_id("test_owner");
  std::ofstream(marker) << nlohmann::json{
      {"version", 3},
      {"name", root.filename().string()},
      {"directory_id", bag.directory_identity},
      {"phase", 2},
      {"owner_id", owner},
      {"charged", true}}.dump();
  std::filesystem::remove_all(root);
  auto foreign = row("FOREIGN_INTENT", "foreign_intent_bag", 1001, 128);
  ASSERT_TRUE(first.remember_directory(foreign.file_path));
  foreign.directory_identity = *first.remembered_directory_id(foreign.file_path);
  const auto foreign_root = std::filesystem::path(foreign.file_path);
  uint64_t foreign_hash = 14695981039346656037ULL;
  for (const unsigned char byte : foreign_root.filename().string() + "\n" + foreign.directory_identity) {
    foreign_hash = (foreign_hash ^ byte) * 1099511628211ULL;
  }
  const auto foreign_marker = quarantine / ("bag_" + std::to_string(foreign_hash) + ".intent");
  std::ofstream(foreign_marker) << nlohmann::json{{"version", 3},
                                                  {"name", foreign_root.filename().string()},
                                                  {"directory_id", foreign.directory_identity},
                                                  {"phase", 2},
                                                  {"owner_id", "another_database"},
                                                  {"charged", true}}
                                       .dump();
  std::filesystem::remove_all(foreign_root);

  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(root.parent_path().string()));
  EXPECT_FALSE(std::filesystem::exists(marker));
  EXPECT_TRUE(std::filesystem::exists(foreign_marker));
  std::filesystem::create_directory(root);
  std::ofstream(root / "new") << "keep";
  ASSERT_TRUE(restarted.remember_directory(bag.file_path, true));
  bag.directory_identity = *restarted.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  storage.apply_rosbag_changes(changes);
  EXPECT_TRUE(
      restarted.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kCleared, bag.directory_identity}));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, TerminalIntentCannotFinalizeAVisibleDirectoryWithTheSameIdentity) {
  InMemoryFaultStorage storage;
  auto bag = row("REUSED_INTENT", "reused_intent_bag", 1000, 512);
  const auto sentinel = std::filesystem::path(bag.file_path) / "new_recording";
  std::ofstream(sentinel) << "keep";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.prepare_journal_owner());
  ASSERT_TRUE(worker.remember_directory(bag.file_path));
  bag.directory_identity = *worker.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  storage.apply_rosbag_changes(changes);

  const auto root = std::filesystem::path(bag.file_path);
  const auto quarantine = root.parent_path() / (".ros2_medkit_removing_" + std::to_string(::geteuid()));
  std::filesystem::create_directory(quarantine);
  ASSERT_EQ(::chmod(quarantine.c_str(), 0700), 0);
  uint64_t hash = 14695981039346656037ULL;
  for (const unsigned char byte : root.filename().string() + "\n" + bag.directory_identity) {
    hash = (hash ^ byte) * 1099511628211ULL;
  }
  const auto marker = quarantine / ("bag_" + std::to_string(hash) + ".intent");
  const auto owner = storage.get_or_create_rosbag_journal_owner_id("test_owner");
  std::ofstream(marker) << nlohmann::json{
      {"version", 3},
      {"name", root.filename().string()},
      {"directory_id", bag.directory_identity},
      {"phase", 2},
      {"owner_id", owner},
      {"charged", true}}.dump();

  EXPECT_FALSE(
      worker.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kRetry, bag.directory_identity}));
  EXPECT_EQ(read_file_text(sentinel), "keep");
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_TRUE(std::filesystem::exists(marker));
}

TEST_F(RosbagRetentionStore, NoIntentSpaceLeavesOriginalDirectoryAndPendingCharge) {
  InMemoryFaultStorage storage;
  auto bag = row("INTENT_SPACE", "intent_space_bag", 1000, 512);
  const auto sentinel = std::filesystem::path(bag.file_path) / "old_sentinel";
  std::ofstream(sentinel) << "charged recording";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(bag.file_path));
  bag.directory_identity = *worker.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  storage.apply_rosbag_changes(changes);

  const bool removed =
      worker.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kCleared, bag.directory_identity});
  if (std::getenv("MEDKIT_QUARANTINE_ENOSPC")) {
    EXPECT_FALSE(removed);
    EXPECT_EQ(read_file_text(sentinel), "charged recording");
    const auto pending = storage.get_pending_rosbag_removals();
    ASSERT_EQ(pending.size(), 1u);
    EXPECT_EQ(pending.front().size_bytes, 512u);
  } else {
    EXPECT_TRUE(removed);
    EXPECT_FALSE(std::filesystem::exists(bag.file_path));
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  }
}

TEST_F(RosbagRetentionStore, NestedDirectorySwapKeepsForeignContentsAndPendingCharge) {
  InMemoryFaultStorage storage;
  auto bag = row("NESTED_SWAP", "nested_swap_bag", 1000, 512);
  const auto nested = std::filesystem::path(bag.file_path) / "nested";
  std::filesystem::create_directory(nested);
  std::ofstream(nested / "old") << "old recording";
  const auto foreign = dir_ / "foreign_nested";
  std::filesystem::create_directory(foreign);
  std::ofstream(foreign / "foreign_sentinel") << "foreign recording";
  ASSERT_EQ(::setenv("MEDKIT_NESTED_FOREIGN", foreign.c_str(), 1), 0);

  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(bag.file_path));
  bag.directory_identity = *worker.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  storage.apply_rosbag_changes(changes);

  const bool removed =
      worker.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kCleared, bag.directory_identity});
  const bool swapped = std::getenv("MEDKIT_NESTED_SWAP") != nullptr;
  if (swapped) {
    EXPECT_FALSE(removed);
    const auto pending = storage.get_pending_rosbag_removals();
    ASSERT_EQ(pending.size(), 1u);
    EXPECT_EQ(pending.front().directory_identity, bag.directory_identity);
    std::vector<std::filesystem::path> sentinels;
    for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_)) {
      if (entry.path().filename() == "foreign_sentinel") {
        sentinels.push_back(entry.path());
      }
    }
    ASSERT_EQ(sentinels.size(), 1u);
    EXPECT_EQ(read_file_text(sentinels.front()), "foreign recording");
  } else {
    EXPECT_TRUE(removed);
    EXPECT_TRUE(std::filesystem::exists(foreign / "foreign_sentinel"));
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  }
}

TEST_F(RosbagRetentionStore, ClientDeleteBindsALegacyRowBeforeRemovingItsDirectory) {
  InMemoryFaultStorage storage;
  auto legacy = row("LEGACY_DELETE", "legacy_client_directory", 1000);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(legacy.file_path));
  const auto identity = worker.remembered_directory_id(legacy.file_path);
  ASSERT_TRUE(identity.has_value());
  storage.report_fault_event(legacy.fault_code, fd::ReportKind::kFailed, kSeverityError, "test", "/node", 1000,
                             DebounceConfig{});
  ASSERT_TRUE(storage.clear_fault(legacy.fault_code));
  seed_rosbag_rows(storage, {legacy});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  retention.set_removal_binding([&worker](const std::string & path) {
    return worker.remembered_directory_id(path);
  });
  const auto decision = retention.decide_delete(legacy.recording_id, {legacy.fault_code});
  ASSERT_EQ(decision.result, ros2_medkit_fault_manager::core::DeleteDecision::Result::kDelete);
  const auto outcome = retention.delete_recording(decision);
  ASSERT_EQ(outcome.result, ros2_medkit_fault_manager::core::DeleteOutcome::Result::kDeleted);
  ASSERT_EQ(outcome.unlink_paths.size(), 1u);
  EXPECT_EQ(outcome.unlink_paths.front().removal_progress, *identity);
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  worker.post_removals("delete", outcome.unlink_paths);
  worker.drain_and_stop();
  EXPECT_FALSE(std::filesystem::exists(legacy.file_path));
  EXPECT_TRUE(storage.get_rosbag_files(legacy.fault_code).empty());
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, ClientDeleteKeepsAChargedRetryAcrossRestart) {
  class RejectFirstEmpty : public SqliteFaultStorage {
   public:
    RejectFirstEmpty(const std::string & path, ros2_medkit_fault_manager::core::LogSink & sink)
      : SqliteFaultStorage(path, sink) {
    }
    void set_rosbag_removal_progress(const std::string & path, const std::string & progress) override {
      if (reject_empty && progress.rfind("empty:", 0) == 0) {
        reject_empty = false;
        throw std::runtime_error("empty-phase write rejected");
      }
      SqliteFaultStorage::set_rosbag_removal_progress(path, progress);
    }
    bool reject_empty{true};
  };
  const auto db = (dir_ / "client_delete_retry.sqlite").string();
  auto bag = row("CLIENT_RETRY", "client_delete_retry", 1000, 512);
  const auto path = bag.file_path;
  {
    RejectFirstEmpty storage(db, test_log_sink());
    RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(worker.remember_directory(path));
    bag.directory_identity = *worker.remembered_directory_id(path);
    storage.report_fault_event(bag.fault_code, fd::ReportKind::kFailed, kSeverityError, "test", "/node", 1000,
                               DebounceConfig{});
    ASSERT_TRUE(storage.clear_fault(bag.fault_code));
    seed_rosbag_rows(storage, {bag});
    RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
    retention.set_removal_binding([&worker](const std::string & candidate) {
      return worker.remembered_directory_id(candidate);
    });
    const auto decision = retention.decide_delete(bag.recording_id, {bag.fault_code});
    ASSERT_EQ(decision.result, ros2_medkit_fault_manager::core::DeleteDecision::Result::kDelete);
    const auto deleted = retention.delete_recording(decision);
    ASSERT_EQ(deleted.result, ros2_medkit_fault_manager::core::DeleteOutcome::Result::kDeleted);
    ASSERT_EQ(deleted.unlink_paths.size(), 1u);
    ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
    EXPECT_FALSE(worker.remove_recording(deleted.unlink_paths.front()));
    EXPECT_EQ(storage.get_pending_rosbag_removals().front().size_bytes, 512u);
  }
  ASSERT_FALSE(std::filesystem::exists(path));
  std::filesystem::create_directory(path);
  const auto sentinel = std::filesystem::path(path) / "new_recording";
  std::ofstream(sentinel) << "keep";
  SqliteFaultStorage restarted_storage(db, test_log_sink());
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &restarted_storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  restarted.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(sentinel));
  EXPECT_EQ(read_file_text(sentinel), "keep");
  EXPECT_TRUE(restarted_storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, RevalidationDropsAReplacedDirectoryAtTheSamePath) {
  InMemoryFaultStorage storage;
  auto old = row("SAME", "same_recording", 1000);
  old.directory_identity = "old directory";
  seed_rosbag_rows(storage, {old});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  const auto before = retention.removal_revision();
  auto selected = std::vector<RosbagFileInfo>{old};

  retention.forget_path(old.file_path);
  auto replacement = old;
  replacement.directory_identity = "new directory";
  replacement.created_at_ns += 1000;
  seed_rosbag_rows(storage, {replacement});

  retention.discard_released(before, selected);
  EXPECT_TRUE(selected.empty());
  selected = {old};
  retention.recording_list_facts({old.file_path}, &selected);
  EXPECT_TRUE(selected.empty());
}

TEST_F(RosbagRetentionStore, FailedEvictionAppliesOverQuotaToActualCharge) {
  for (const bool drop : {false, true}) {
    for (const size_t cap : {0u, 1u}) {
      InMemoryFaultStorage storage;
      const auto old = row("A", "fault_A_1000", 1000, 600);
      const auto fresh = row("A", "fault_A_2000", 2000, 600);
      seed_rosbag_rows(storage, {old});
      RosbagRetention retention(storage, limits(cap, 1000), test_log_sink(), kLogger);
      retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota(drop ? "drop" : "keep"));
      retention.set_store_remover([&](const auto & recording) {
        if (recording.path == fresh.file_path) {
          storage.finish_rosbag_removal(recording.path, recording.removal_progress);
        }
        return false;
      });

      const auto outcome = retention.store({fresh});
      EXPECT_EQ(outcome.result, drop ? StoreResult::kDroppedOverQuota : StoreResult::kStored);
      EXPECT_EQ(outcome.new_rows_stored, !drop);
      EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), drop ? 600u : 1200u);
      const auto inventory = storage.rosbag_inventory();
      EXPECT_EQ(inventory.live.size(), drop ? 0u : 1u);
      ASSERT_EQ(inventory.pending.size(), 1u);
      EXPECT_EQ(inventory.pending.front().file_path, old.file_path);
    }
  }
}

TEST_F(RosbagRetentionStore, PolicyReadFailureFallsBackToInsertAndCap) {
  using Fail = FailingPolicyReadStorage::Fail;
  for (const auto fail : {Fail::kFault, Fail::kAllRows, Fail::kTotal}) {
    SCOPED_TRACE(static_cast<int>(fail));
    FailingPolicyReadStorage storage;
    const auto stored = row("Z", "fault_Z_1000", 1000, 500);
    seed_rosbag_rows(storage, {stored});
    RosbagRetention retention(storage, limits(0, 600), test_log_sink(), kLogger);
    retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));
    storage.fail = fail;
    const auto fresh = row("N", "fault_N_2000", 2000, 500);

    const auto outcome = retention.store({fresh});

    EXPECT_EQ(outcome.result, StoreResult::kStored);
    EXPECT_TRUE(outcome.quota_failed);
    EXPECT_NE(outcome.error.find("read failed"), std::string::npos) << outcome.error;
    EXPECT_TRUE(outcome.unlink_paths.empty());
    storage.fail = Fail::kNone;
    EXPECT_EQ(storage.get_rosbag_files("N").size(), 1u) << "the rows were not stored";
    EXPECT_EQ(storage.get_rosbag_files("Z").size(), 1u) << "a recording was evicted without a decision";
  }

  // The fallback applies the cap with the insert: the stored row of the same fault goes. The cap
  // leaves the total under the quota, so only the total and the all-rows read are needed.
  {
    for (const auto fail : {Fail::kAllRows, Fail::kTotal}) {
      SCOPED_TRACE(static_cast<int>(fail));
      FailingPolicyReadStorage storage;
      const auto old_row = row("Z", "fault_Z_1000", 1000, 500);
      seed_rosbag_rows(storage, {old_row});
      RosbagRetention retention(storage, limits(1, 600), test_log_sink(), kLogger);
      retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));
      storage.fail = fail;
      const auto fresh = row("Z", "fault_Z_2000", 2000, 500);

      const auto outcome = retention.store({fresh});

      EXPECT_EQ(outcome.result, StoreResult::kStored);
      EXPECT_TRUE(outcome.quota_failed);
      EXPECT_TRUE(listed(outcome.unlink_paths, old_row.file_path)) << "the cap did not free the old recording";
      storage.fail = Fail::kNone;
      const auto rows = storage.get_rosbag_files("Z");
      ASSERT_EQ(rows.size(), 1u);
      EXPECT_EQ(rows[0].file_path, fresh.file_path);
    }
  }

  // A failing apply is a store failure, and only that is logged.
  {
    FailingPolicyReadStorage storage;
    seed_rosbag_rows(storage, {row("Z", "fault_Z_1000", 1000, 500)});
    CapturingLogSink sink;
    RosbagRetention retention(storage, limits(0, 600), sink, kLogger);
    retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));
    storage.fail = FailingPolicyReadStorage::Fail::kTotal;
    storage.fail_apply = true;

    const auto outcome = retention.store({row("N", "fault_N_2000", 2000, 500)});

    EXPECT_EQ(outcome.result, StoreResult::kStoreFailed);
    EXPECT_FALSE(outcome.quota_failed);
    EXPECT_NE(outcome.error.find("apply failed"), std::string::npos) << outcome.error;
    EXPECT_FALSE(sink.has("Failed to enforce the rosbag storage limit")) << "a store that failed claimed a fallback";
  }
}

TEST_F(RosbagRetentionStore, SweepExpiredFailureGivesOneWarnAndRemovesNothing) {
  using Fail = FailingPolicyReadStorage::Fail;
  for (const bool apply : {false, true}) {
    SCOPED_TRACE(apply ? "apply fails" : "read fails");
    FailingPolicyReadStorage storage;
    storage.report_fault_event("OLD", fd::ReportKind::kFailed, kSeverityError, "old", "/node", 1000, DebounceConfig{});
    const auto old_row = row("OLD", "fault_OLD_1000", 1000);
    seed_rosbag_rows(storage, {old_row});
    CapturingLogSink sink;
    RosbagRetention retention(storage, limits(0), sink, kLogger);
    retention.set_policy(RetentionMode::kConfigured, policy_with_max_age_active());
    if (apply) {
      storage.fail_apply = true;
    } else {
      storage.fail = Fail::kAllRows;
    }

    const auto outcome = retention.sweep_expired(kSweepNowNs);

    EXPECT_EQ(outcome.removed_links, 0u);
    EXPECT_TRUE(outcome.unlink_paths.empty());
    EXPECT_EQ(sink.lines.size(), 1u) << "one WARN per failed pass";
    EXPECT_TRUE(sink.has("Rosbag age sweep"));
    storage.fail = Fail::kNone;
    EXPECT_EQ(storage.get_rosbag_files("OLD").size(), 1u);
  }
}

TEST_F(RosbagRetentionStore, SweepExpiredInDoubtReturnsNoUnlinkPaths) {
  FailingPolicyReadStorage storage;
  storage.report_fault_event("OLD", fd::ReportKind::kFailed, kSeverityError, "old", "/node", 1000, DebounceConfig{});
  const auto old_row = row("OLD", "fault_OLD_1000", 1000);
  seed_rosbag_rows(storage, {old_row});
  CapturingLogSink sink;
  RosbagRetention retention(storage, limits(0), sink, kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_max_age_active());
  storage.in_doubt_apply = true;

  const auto outcome = retention.sweep_expired(kSweepNowNs);

  EXPECT_EQ(outcome.removed_links, 0u);
  EXPECT_TRUE(outcome.unlink_paths.empty()) << "a directory was handed over while the commit may have failed";
  EXPECT_EQ(sink.lines.size(), 1u);
  EXPECT_TRUE(sink.has("outcome of removing 1 link(s) is unknown"));
  EXPECT_TRUE(std::filesystem::exists(old_row.file_path));
}

TEST_F(RosbagRetentionStore, AgeSweepReadsDoNotGrowWithExpiredRecordings) {
  const auto reads_for = [&](size_t recordings) {
    CountingReadStorage storage;
    storage.report_fault_event("OLD", fd::ReportKind::kFailed, kSeverityError, "old", "/node", 1000, DebounceConfig{});
    std::vector<RosbagFileInfo> rows;
    for (size_t i = 0; i < recordings; ++i) {
      auto current = row("OLD", "fault_OLD_" + std::to_string(i), 1000 + static_cast<int64_t>(i));
      current.directory_identity = "saved-identity-" + std::to_string(i);
      rows.push_back(std::move(current));
    }
    seed_rosbag_rows(storage, rows);
    RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
    retention.set_policy(RetentionMode::kConfigured, policy_with_max_age_active());
    retention.set_removal_binding([](const std::string &) -> std::optional<std::string> {
      return std::nullopt;
    });
    storage.reads = 0;
    const auto outcome = retention.sweep_expired(kSweepNowNs);
    EXPECT_EQ(outcome.removed_links, recordings);
    return storage.reads;
  };
  EXPECT_EQ(reads_for(1), 2u);
  EXPECT_EQ(reads_for(50), 2u);
}

TEST_F(RosbagRetentionStore, AgeSweepKeepsLegacyUnboundRemovalPending) {
  CountingReadStorage storage;
  storage.report_fault_event("OLD", fd::ReportKind::kFailed, kSeverityError, "old", "/node", 1000, DebounceConfig{});
  const auto old = row("OLD", "fault_OLD_legacy", 1000);
  seed_rosbag_rows(storage, {old});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_max_age_active());
  retention.set_removal_binding([](const std::string &) -> std::optional<std::string> {
    return std::nullopt;
  });
  storage.reads = 0;
  const auto outcome = retention.sweep_expired(kSweepNowNs);
  EXPECT_EQ(outcome.removed_links, 1u);
  EXPECT_EQ(storage.reads, 2u);
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().file_path, old.file_path);
  EXPECT_TRUE(pending.front().removal_progress.empty());
}

TEST_F(RosbagRetentionStore, BatchRetriesReuseIsolatedJournalInventory) {
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  RosbagChangeSet changes;
  changes.defer_removal = true;
  std::vector<RosbagFileInfo> bags;
  for (int i = 0; i < 64; ++i) {
    auto bag = row("BATCH_" + std::to_string(i), "batch_" + std::to_string(i), 1000 + i);
    ASSERT_TRUE(worker.remember_directory(bag.file_path));
    bag.directory_identity = *worker.remembered_directory_id(bag.file_path);
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
    bags.push_back(bag);
    changes.remove.push_back({bag.fault_code, bag.file_path});
    changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  }
  seed_rosbag_rows(storage, bags);
  const auto pending = storage.apply_rosbag_changes(changes).orphaned_paths;
  ASSERT_EQ(pending.size(), bags.size());
  std::vector<ros2_medkit_fault_manager::core::FreedRecording> jobs;
  for (const auto & bag : bags) {
    jobs.push_back({bag.file_path, bag.recording_id, RemovalReason::kRetry, bag.directory_identity});
  }
  worker.post_removals("batch", std::move(jobs));
  worker.drain_and_stop();
  for (const auto & bag : bags) {
    EXPECT_FALSE(std::filesystem::exists(bag.file_path));
  }
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, UncertainCommittedSweepQueuesBoundRetry) {
  FailingPolicyReadStorage storage;
  storage.report_fault_event("OLD", fd::ReportKind::kFailed, kSeverityError, "old", "/node", 1000, DebounceConfig{});
  auto old_row = row("OLD", "fault_OLD_1000", 1000);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(old_row.file_path));
  old_row.directory_identity = *worker.remembered_directory_id(old_row.file_path);
  seed_rosbag_rows(storage, {old_row});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_max_age_active());
  retention.set_removal_binding([&worker](const std::string & path) {
    return worker.remembered_directory_id(path);
  });
  retention.set_uncertain_removal_hook([&worker](std::vector<ros2_medkit_fault_manager::core::FreedRecording> jobs) {
    worker.post_removals("uncertain test", std::move(jobs));
  });
  storage.in_doubt_apply = true;

  retention.sweep_expired(kSweepNowNs);

  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  EXPECT_FALSE(std::filesystem::exists(old_row.file_path));
}

TEST_F(RosbagRetentionStore, SweepExpiredSkipsARowWithNoFault) {
  InMemoryFaultStorage storage;
  storage.report_fault_event("OLD", fd::ReportKind::kFailed, kSeverityError, "old", "/node", 1000, DebounceConfig{});
  const auto orphan = row("NO_FAULT", "fault_NO_FAULT_1000", 1000);
  const auto old_row = row("OLD", "fault_OLD_1000", 1000);
  seed_rosbag_rows(storage, {orphan, old_row});
  CapturingLogSink sink;
  RosbagRetention retention(storage, limits(0), sink, kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_max_age_active());

  const auto outcome = retention.sweep_expired(kSweepNowNs);

  EXPECT_EQ(outcome.removed_links, 1u);
  EXPECT_EQ(paths_of(outcome.unlink_paths), std::vector<std::string>{old_row.file_path});
  EXPECT_EQ(storage.get_rosbag_files("NO_FAULT").size(), 1u) << "a row with no fault was swept";
  EXPECT_TRUE(storage.get_rosbag_files("OLD").empty());
  EXPECT_TRUE(sink.lines.empty());
}

TEST_F(RosbagRetentionStore, KeepFirstSurvivesAnUpsertOfTheFirstLink) {
  // In-process: the real process never re-stores a stored link, so only a direct store can upsert one.
  InMemoryFaultStorage storage;
  storage.report_fault_event("KF", fd::ReportKind::kFailed, kSeverityError, "keep first", "/node", 1000,
                             DebounceConfig{});
  const auto first = row("KF", "fault_KF_1000", 1000);
  const auto middle = row("KF", "fault_KF_2000", 2000);
  const auto newest = row("KF", "fault_KF_3000", 3000);
  seed_rosbag_rows(storage, {first, middle, newest});
  ros2_medkit_fault_manager::core::FlatParams params;
  params["fault_codes.KF.max_bags"] = int64_t{2};
  params["fault_codes.KF.keep_first"] = true;
  auto parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty()) << parsed.errors.front();
  RosbagRetention retention(storage, limits(1), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, std::make_shared<const RetentionPolicy>(std::move(*parsed.policy)));

  // The upsert makes the first link the newest by time. It stays the first: the cap loser is the middle one.
  auto upsert = first;
  upsert.created_at_ns = 4000;
  const auto outcome = retention.store({upsert});

  EXPECT_EQ(outcome.result, StoreResult::kStored) << outcome.error;
  std::vector<std::string> kept;
  for (const auto & stored : storage.get_rosbag_files("KF")) {
    kept.push_back(stored.file_path);
  }
  std::sort(kept.begin(), kept.end());
  EXPECT_EQ(kept, (std::vector<std::string>{first.file_path, newest.file_path}));
  expect_unlinkable(outcome.unlink_paths);
  EXPECT_EQ(paths_of(outcome.unlink_paths), std::vector<std::string>{middle.file_path});
}

TEST_F(RosbagRetentionStore, FloorStepDecidesWithOnePolicy) {
  // In process: a rules change between the reads of one step cannot be forced in a real fault manager. The gate holds
  // the step at its first fault read while the test publishes new rules.
  GatedFaultReadStorage storage((dir_ / "faults.db").string(), test_log_sink());
  for (const std::string code : {"OLD_CODE", "NEW_CODE"}) {
    storage.report_fault_event(code, fd::ReportKind::kFailed, kSeverityError, "floor", "/node", 1000, DebounceConfig{});
  }
  const auto old_bag = row("OLD_CODE", "fault_OLD_CODE_1", 1000);
  const auto new_bag = row("NEW_CODE", "fault_NEW_CODE_2", 2000);
  seed_rosbag_rows(storage, {old_bag, new_bag});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  // First rules: only the new recording is at or below its own priority, so it goes as the last resort.
  retention.set_policy(RetentionMode::kConfigured, policy_with_priorities({{"NEW_CODE", 5}, {"OLD_CODE", 10}}));
  // Second rules: the old recording is below the new one and goes first.
  const auto second = policy_with_priorities({{"NEW_CODE", 20}, {"OLD_CODE", 10}});

  storage.arm();
  SpaceScope scope;
  scope.own_recording_id = new_bag.recording_id;
  scope.own_created_at_ns = new_bag.created_at_ns;
  auto stepped = std::async(std::launch::async, [&retention, &scope]() {
    return retention.evict_one_for_space(scope);
  });
  GateRelease release(storage);
  ASSERT_TRUE(storage.wait_entered(std::chrono::seconds(10))) << "the step never read a fault";
  retention.set_policy(RetentionMode::kConfigured, second);
  storage.release();
  const SpaceStep step = stepped.get();

  // The limit of the first rules with the order of the second removes nothing.
  ASSERT_EQ(step.result, SpaceStep::Result::kRemoved) << "the step mixed the limit and the order of two policies";
  ASSERT_TRUE(step.recording.has_value());
  const std::string removed = step.recording->recording_id;
  EXPECT_TRUE(removed == new_bag.recording_id || removed == old_bag.recording_id) << removed;
  const auto rows = storage.get_all_rosbag_files();
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_NE(rows.front().recording_id, removed);
}

TEST_F(RosbagRetentionStore, FloorStepUsesTheOwningPathWhenBasenamesCollide) {
  InMemoryFaultStorage storage;
  for (const auto * code : {"HIGH", "LOW", "MID"}) {
    storage.report_fault_event(code, fd::ReportKind::kFailed, kSeverityError, "floor", "/node", 1000, DebounceConfig{});
  }
  auto high = row("HIGH", "fault_SHARED_1", 1000);
  auto low = row("LOW", "fault_SHARED_1", 2000);
  auto mid = row("MID", "fault_MID_3", 1500);
  high.file_path = (dir_ / "old_root/fault_SHARED_1").string();
  low.file_path = (dir_ / "new_root/fault_SHARED_1").string();
  mid.file_path = (dir_ / "new_root/fault_MID_3").string();
  seed_rosbag_rows(storage, {high, low, mid});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_priorities({{"HIGH", 100}, {"LOW", 5}, {"MID", 50}}));

  SpaceScope scope;
  scope.own_recording_id = low.recording_id;
  scope.own_path = low.file_path;
  scope.own_created_at_ns = low.created_at_ns;
  const auto step = retention.evict_one_for_space(scope);
  ASSERT_EQ(step.result, SpaceStep::Result::kRemoved);
  ASSERT_TRUE(step.recording);
  EXPECT_EQ(step.recording->path, low.file_path);
  EXPECT_EQ(storage.get_rosbag_files("MID").size(), 1u) << "a priority-5 recovery cannot evict a priority-50 recording";
}

TEST_F(RosbagRetentionStore, FloorStepEndsWhenItsOwnRecordingIsGone) {
  // In process: a clear that removes the rows of a pass's own recording before its next step cannot be ordered in a
  // real fault manager.
  SqliteFaultStorage storage((dir_ / "faults.db").string(), test_log_sink());
  for (const std::string code : {"LOW_CODE", "OWN_CODE"}) {
    storage.report_fault_event(code, fd::ReportKind::kFailed, kSeverityError, "floor", "/node", 1000, DebounceConfig{});
  }
  const auto low = row("LOW_CODE", "fault_LOW_CODE_1", 1000);
  const auto own = row("OWN_CODE", "fault_OWN_CODE_2", 2000);
  seed_rosbag_rows(storage, {low, own});
  CapturingLogSink sink;
  RosbagRetention retention(storage, limits(0), sink, kLogger);
  ros2_medkit_fault_manager::core::FlatParams params;
  params["fault_codes.LOW_CODE.priority"] = int64_t{1};
  params["fault_codes.OWN_CODE.priority"] = int64_t{10};
  params["fault_codes.OWN_CODE.on_cleared"] = std::string("delete");
  auto parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  retention.set_policy(RetentionMode::kConfigured, std::make_shared<const RetentionPolicy>(std::move(*parsed.policy)));
  // The clear removes the rows on its own thread; the directory goes later, behind the pass.
  ASSERT_TRUE(retention.on_fault_cleared("OWN_CODE").deletes);
  sink.lines.clear();

  SpaceScope scope;
  scope.own_recording_id = own.recording_id;
  scope.own_created_at_ns = own.created_at_ns;
  const SpaceStep step = retention.evict_one_for_space(scope);

  EXPECT_EQ(step.result, SpaceStep::Result::kOwnGone);
  EXPECT_FALSE(step.recording.has_value());
  EXPECT_TRUE(sink.lines.empty()) << sink.lines.front();
  const auto rows = storage.get_all_rosbag_files();
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_EQ(rows.front().recording_id, low.recording_id);
}

TEST_F(RosbagRetentionStore, OpenTimeFloorCheckDecidesWithOnePolicy) {
  // In process, as FloorStepDecidesWithOnePolicy: the gate holds the check at the read of the new fault.
  GatedFaultReadStorage storage((dir_ / "faults.db").string(), test_log_sink());
  for (const std::string code : {"STORED_CODE", "OPENING_CODE"}) {
    storage.report_fault_event(code, fd::ReportKind::kFailed, kSeverityError, "floor", "/node", 1000, DebounceConfig{});
  }
  seed_rosbag_rows(storage, {row("STORED_CODE", "fault_STORED_CODE_1", 1000)});
  RosbagRetention retention(storage, limits(0), test_log_sink(), kLogger);
  // Under both rules the stored recording is below the opening fault: both answer true.
  retention.set_policy(RetentionMode::kConfigured, policy_with_priorities({{"OPENING_CODE", 5}, {"STORED_CODE", 3}}));
  const auto second = policy_with_priorities({{"OPENING_CODE", 20}, {"STORED_CODE", 10}});

  storage.arm();
  auto checked = std::async(std::launch::async, [&retention]() {
    return retention.has_space_candidate_for_fault("OPENING_CODE", {}, {}, {});
  });
  GateRelease release(storage);
  ASSERT_TRUE(storage.wait_entered(std::chrono::seconds(10))) << "the check never read the fault";
  retention.set_policy(RetentionMode::kConfigured, second);
  storage.release();

  // The priority of the first rules with the order of the second finds no candidate.
  EXPECT_TRUE(checked.get()) << "the check mixed the priority and the order of two policies";
}

TEST(RosbagRetention, EmptyStoreStillTracksItsCompletedRecording) {
  InMemoryFaultStorage storage;
  RosbagRetention retention(storage, RosbagRetentionLimits{}, test_log_sink(), kLogger);
  std::vector<RosbagFileInfo> tracked;
  retention.set_store_hook([&tracked](const std::vector<RosbagFileInfo> & rows) {
    tracked = rows;
  });
  RosbagFileInfo fallback;
  fallback.fault_code = "CLEARED";
  fallback.file_path = "/bags/fault_CLEARED_1000";
  fallback.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(fallback.file_path);
  retention.track_new_recording(fallback);
  const auto outcome = retention.store({}, {}, true);
  EXPECT_EQ(outcome.result, StoreResult::kAllFaultsCleared);
  ASSERT_EQ(tracked.size(), 1u);
  EXPECT_EQ(tracked.front().recording_id, fallback.recording_id);
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST(RosbagRetention, EarlyTrackedStoreDoesNotNotifyStartupTwice) {
  InMemoryFaultStorage storage;
  RosbagRetention retention(storage, RosbagRetentionLimits{}, test_log_sink(), kLogger);
  size_t calls = 0;
  retention.set_store_hook([&calls](const std::vector<RosbagFileInfo> &) {
    ++calls;
  });
  RosbagFileInfo fallback;
  fallback.fault_code = "CLEARED";
  fallback.file_path = "/bags/fault_CLEARED_1000";
  fallback.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(fallback.file_path);
  retention.track_new_recording(fallback);
  retention.store({}, {}, true);
  EXPECT_EQ(calls, 1u);
  fallback.file_path = "/bags/fault_CLEARED_2000";
  fallback.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(fallback.file_path);
  retention.track_new_recording(fallback);
  retention.store({}, {}, true);
  EXPECT_EQ(calls, 2u);
}

TEST_F(RosbagRetentionStore, HiddenPendingPathDoesNotExemptSameNamedVisibleBag) {
  constexpr size_t kMiB = 1024 * 1024;
  const std::string name = "fault_COLLIDE_1000";
  const auto old_parent = dir_ / "old";
  const auto visible_parent = dir_ / "visible";
  std::filesystem::create_directories(old_parent);
  std::filesystem::create_directories(visible_parent);
  RosbagFileInfo pending;
  pending.fault_code = "OLD";
  pending.file_path = (old_parent / name).string();
  pending.recording_id = name;
  pending.size_bytes = 2 * kMiB;
  pending.created_at_ns = 1000;
  std::filesystem::create_directory(pending.file_path);
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(pending);
  InMemoryFaultStorage storage;
  storage.apply_rosbag_changes(changes);
  storage.set_rosbag_removal_progress(pending.file_path, "1:1/1:1");
  std::filesystem::rename(old_parent, dir_ / "old.hidden");
  std::filesystem::create_directory(old_parent);

  RosbagFileInfo visible = pending;
  visible.fault_code = "VISIBLE";
  visible.file_path = (visible_parent / name).string();
  visible.created_at_ns = 2000;
  std::filesystem::create_directory(visible.file_path);
  seed_rosbag_rows(storage, {visible});

  auto hidden = RetentionWorker::hidden_removals(storage.get_pending_rosbag_removals());
  ASSERT_EQ(hidden.size(), 1u);
  RosbagRetention retention(storage, limits(0, 3 * kMiB), test_log_sink(), kLogger);
  ros2_medkit_fault_manager::core::FlatParams params;
  params["defaults.over_quota"] = std::string("drop");
  params["fault_codes.VISIBLE.priority"] = int64_t{100};
  params["fault_codes.NEXT.priority"] = int64_t{10};
  auto parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  retention.set_policy(RetentionMode::kConfigured, std::make_shared<const RetentionPolicy>(std::move(*parsed.policy)));
  retention.set_hidden_removals(std::move(hidden));
  EXPECT_FALSE(retention.admits_new_recording("NEXT", 2 * kMiB, {}))
      << "the visible bag with the same basename was excluded with the hidden pending bag";
}

TEST_F(RosbagRetentionStore, ProtectedLiveBasenameDoesNotExemptVisiblePendingBag) {
  constexpr size_t kMiB = 1024 * 1024;
  auto missing = row("MISSING", "old/fault_COLLIDE_2", 1000, 2 * kMiB);
  missing.recording_id = "fault_COLLIDE_2";
  std::filesystem::remove_all(missing.file_path);
  auto pending = row("PENDING", "visible/fault_COLLIDE_2", 2000, 2 * kMiB);
  pending.recording_id = missing.recording_id;
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {missing});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(pending);
  storage.apply_rosbag_changes(changes);

  RosbagRetention retention(storage, limits(0, 3 * kMiB), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));
  retention.protect_paths({missing.file_path}, {missing.file_path});
  EXPECT_FALSE(retention.admits_new_recording("NEXT", 2 * kMiB, {}))
      << "a visible pending bag must remain charged even when a missing live bag shares its basename";
}

TEST_F(RosbagRetentionStore, ProtectedMissingLivePathDoesNotExemptVisibleLiveBag) {
  constexpr size_t kMiB = 1024 * 1024;
  auto missing = row("MISSING", "old/fault_COLLIDE_5", 1000, 2 * kMiB);
  auto visible = row("VISIBLE", "visible/fault_COLLIDE_5", 2000, 2 * kMiB);
  missing.recording_id = "fault_COLLIDE_5";
  visible.recording_id = missing.recording_id;
  std::filesystem::remove_all(missing.file_path);
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {missing, visible});

  RosbagRetention retention(storage, limits(0, 3 * kMiB), test_log_sink(), kLogger);
  ros2_medkit_fault_manager::core::FlatParams params;
  params["defaults.over_quota"] = std::string("drop");
  params["fault_codes.VISIBLE.priority"] = int64_t{100};
  params["fault_codes.NEXT.priority"] = int64_t{10};
  auto parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  retention.set_policy(RetentionMode::kConfigured, std::make_shared<const RetentionPolicy>(std::move(*parsed.policy)));
  retention.protect_paths({missing.file_path}, {missing.file_path});
  EXPECT_FALSE(retention.admits_new_recording("NEXT", 2 * kMiB, {}))
      << "a missing live bag must not exempt a visible same-named bag from quota";
}

TEST_F(RosbagRetentionStore, UnverifiedBagOnReturnedVolumeStillConsumesQuota) {
  constexpr size_t kMiB = 1024 * 1024;
  auto unverified = row("HELD", "fault_HELD_1000", 1000, 2 * kMiB);
  unverified.publication_verified = false;
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {unverified});
  RosbagRetention retention(storage, limits(0, 3 * kMiB), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("drop"));
  retention.protect_paths({unverified.file_path}, {});

  EXPECT_FALSE(retention.admits_new_recording("NEXT", 2 * kMiB, {}));
  const auto incoming = row("NEXT", "fault_NEXT_2000", 2000, 2 * kMiB);
  const auto outcome = retention.store({incoming});
  EXPECT_EQ(outcome.result, StoreResult::kDroppedOverQuota);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 2 * kMiB);
  EXPECT_EQ(storage.get_rosbag_files("HELD").size(), 1u);
  EXPECT_TRUE(storage.get_rosbag_files("NEXT").empty());
}

TEST_F(RosbagRetentionStore, RankedQuotaEvictsOnlyTheLowerPrioritySameNamedPath) {
  constexpr size_t kMiB = 1024 * 1024;
  auto old = row("LOW", "old/fault_COLLIDE_3", 1000, 2 * kMiB);
  old.recording_id = "fault_COLLIDE_3";
  auto protected_bag = row("HIGH", "visible/fault_COLLIDE_3", 2000, 2 * kMiB);
  protected_bag.recording_id = old.recording_id;
  auto fresh = row("FRESH", "fault_FRESH_3000", 3000, 2 * kMiB);
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {old, protected_bag});
  RosbagRetention retention(storage, limits(0, 5 * kMiB), test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, policy_with_priorities({{"LOW", 10}, {"HIGH", 100}, {"FRESH", 50}}));

  const auto outcome = retention.store({fresh});
  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_EQ(paths_of(outcome.unlink_paths), (std::vector<std::string>{old.file_path}));
  EXPECT_TRUE(storage.get_rosbag_files("LOW").empty());
  ASSERT_EQ(storage.get_rosbag_files("HIGH").size(), 1u);
  ASSERT_EQ(storage.get_rosbag_files("FRESH").size(), 1u);
}

TEST_F(RosbagRetentionStore, OldestQuotaKeepsOnlyTheNewSameNamedPath) {
  constexpr size_t kMiB = 1024 * 1024;
  auto old = row("OLD", "old/fault_COLLIDE_4", 1000, 2 * kMiB);
  auto fresh = row("FRESH", "visible/fault_COLLIDE_4", 2000, 2 * kMiB);
  old.recording_id = "fault_COLLIDE_4";
  fresh.recording_id = old.recording_id;
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {old});
  RosbagRetention retention(storage, limits(0, 3 * kMiB), test_log_sink(), kLogger);

  const auto outcome = retention.store({fresh});
  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_EQ(paths_of(outcome.unlink_paths), (std::vector<std::string>{old.file_path}));
  EXPECT_TRUE(storage.get_rosbag_files("OLD").empty());
  ASSERT_EQ(storage.get_rosbag_files("FRESH").size(), 1u);
}

TEST_F(RosbagRetentionStore, CapStorageFailureStopsFurtherQuotaVictims) {
  for (const bool configured : {false, true}) {
    InMemoryFaultStorage storage;
    const auto old = row("CAP", "fault_CAP_old", 1000, 600);
    const auto other = row("OTHER", "fault_OTHER", 1500, 600);
    const auto fresh = row("CAP", "fault_CAP_fresh", 2000, 600);
    seed_rosbag_rows(storage, {old, other});
    RosbagRetention retention(storage, limits(1, 1200), test_log_sink(), kLogger);
    if (configured) {
      retention.set_policy(RetentionMode::kConfigured, policy_with_over_quota("keep"));
    }
    std::vector<std::string> attempts;
    retention.set_store_remover([&](const auto & recording) {
      attempts.push_back(recording.path);
      return true;  // A committed cap victim could not update its pending progress.
    });
    const auto outcome = retention.store({fresh});
    EXPECT_TRUE(outcome.quota_failed);
    EXPECT_EQ(attempts, (std::vector<std::string>{old.file_path}));
    EXPECT_EQ(storage.get_rosbag_files("OTHER").size(), 1u);
    EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  }
}

TEST_F(RosbagRetentionStore, CapRejectedOlderBagNeverEvictsItsNewerWinner) {
  auto newer = row("CAP_WINNER", "fault_CAP_WINNER_2000", 2000, 600);
  auto older = row("CAP_WINNER", "fault_CAP_WINNER_1000", 1000, 600);
  InMemoryFaultStorage storage;
  seed_rosbag_rows(storage, {newer});
  RosbagRetention retention(storage, limits(1, 1000), test_log_sink(), kLogger);
  retention.set_store_remover([](const ros2_medkit_fault_manager::core::FreedRecording &) {
    // The unlink is still pending; its bytes remain charged.
    return false;
  });

  const auto outcome = retention.store({older});
  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_FALSE(outcome.new_rows_stored);
  ASSERT_EQ(storage.get_rosbag_files("CAP_WINNER").size(), 1u);
  EXPECT_EQ(storage.get_rosbag_files("CAP_WINNER").front().file_path, newer.file_path);
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_pending_rosbag_removals().front().file_path, older.file_path);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), 1200u);
}

TEST(RosbagRetention, RecordingPrioritiesReadsDoNotGrowWithRecordings) {
  // The read count is not observable outside the process: one list call must not cost one
  // storage transaction per recording.
  ros2_medkit_fault_manager::core::FlatParams params;
  params["defaults.priority"] = int64_t{10};
  params["severity.ERROR.priority"] = int64_t{50};
  params["severity.CRITICAL.priority"] = int64_t{900};
  auto parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  const auto policy = std::make_shared<const RetentionPolicy>(std::move(*parsed.policy));
  const std::vector<std::pair<std::string, uint8_t>> faults = {
      {"F_WARN", fd::severity::kWarn}, {"F_ERROR", fd::severity::kError}, {"F_CRITICAL", fd::severity::kCritical}};

  // Every fault code is linked in both runs: recording 0 links all of them, the others one each.
  const auto reads_for = [&](size_t recordings) {
    CountingReadStorage storage;
    for (const auto & fault : faults) {
      storage.report_fault_event(fault.first, fd::ReportKind::kFailed, fault.second, "reads", "/node", 1000,
                                 DebounceConfig{});
    }
    std::vector<RosbagFileInfo> rows;
    std::vector<std::string> ids;
    for (size_t i = 0; i < recordings; ++i) {
      const std::string id = "fault_rec_" + std::to_string(i);
      ids.push_back(id);
      for (size_t f = 0; f < faults.size(); ++f) {
        if (i == 0 || i % faults.size() == f) {
          RosbagFileInfo row;
          row.fault_code = faults[f].first;
          row.file_path = "/bags/" + id;
          row.recording_id = id;
          row.format = "mcap";
          row.size_bytes = 1024;
          row.created_at_ns = static_cast<int64_t>(1000 + i);
          rows.push_back(row);
        }
      }
    }
    seed_rosbag_rows(storage, rows);
    RosbagRetention retention(storage, RosbagRetentionLimits{}, test_log_sink(), kLogger);
    retention.set_policy(RetentionMode::kConfigured, policy);

    storage.reads = 0;
    const auto priorities = retention.recording_priorities(ids);
    const size_t reads = storage.reads;

    EXPECT_EQ(priorities.size(), ids.size());
    for (const auto & id : ids) {
      const auto found = priorities.find(id);
      EXPECT_NE(found, priorities.end()) << id;
      if (found != priorities.end()) {
        EXPECT_EQ(found->second, retention.recording_priority(id)) << id;
      }
    }
    return reads;
  };

  const size_t one = reads_for(1);
  const size_t fifty = reads_for(50);
  EXPECT_EQ(one, fifty) << "reads grow with the number of recordings";
  EXPECT_GT(one, 0u);
}

TEST(RosbagRetention, StatusActionSkipsAFaultActiveAgain) {
  // In process: a FAILED report between the job's listing and its action cannot be forced in a
  // real fault manager. The action re-reads the fault and acts only while it is still CLEARED.
  const auto dir = std::filesystem::temp_directory_path() / ("medkit_status_action_" + std::to_string(::getpid()));
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir / "fault_AGAIN_1");
  SqliteFaultStorage storage((dir / "faults.db").string(), test_log_sink());
  storage.report_fault_event("AGAIN", fd::ReportKind::kFailed, kSeverityError, "again", "/node", 1000,
                             DebounceConfig{});
  ASSERT_TRUE(storage.clear_fault("AGAIN"));
  RosbagFileInfo bag;
  bag.fault_code = "AGAIN";
  bag.file_path = (dir / "fault_AGAIN_1").string();
  bag.recording_id = "fault_AGAIN_1";
  bag.format = "mcap";
  bag.size_bytes = 1024;
  bag.created_at_ns = 1000;
  seed_rosbag_rows(storage, {bag});
  ros2_medkit_fault_manager::core::FlatParams params;
  params["fault_codes.AGAIN.on_cleared"] = std::string("delete");
  auto parsed = RetentionPolicy::parse(params);
  ASSERT_TRUE(parsed.errors.empty());
  RosbagRetentionLimits no_cap;
  no_cap.max_bags_per_fault = 0;
  RosbagRetention retention(storage, no_cap, test_log_sink(), kLogger);
  retention.set_policy(RetentionMode::kConfigured, std::make_shared<const RetentionPolicy>(std::move(*parsed.policy)));

  // Listed as CLEARED by the job, then CONFIRMED again before its action.
  storage.report_fault_event("AGAIN", fd::ReportKind::kFailed, kSeverityError, "again", "/node", 2000,
                             DebounceConfig{});
  ASSERT_EQ(storage.get_fault("AGAIN")->status, fd::fault_status::kConfirmed);
  const uint64_t generation = retention.delete_generation("AGAIN");
  const auto skipped = retention.apply_status_action_if_current(RosbagRetention::StatusChange::kCleared, "AGAIN");
  EXPECT_FALSE(skipped.deletes);
  EXPECT_EQ(skipped.removed_rows, 0u);
  EXPECT_TRUE(skipped.unlink_paths.empty());
  EXPECT_EQ(retention.delete_generation("AGAIN"), generation) << "the generation advanced for an active fault";
  EXPECT_EQ(storage.get_rosbag_files("AGAIN").size(), 1u) << "the recording of an active fault was removed";

  // Cleared again: the same call acts.
  ASSERT_TRUE(storage.clear_fault("AGAIN"));
  const auto applied = retention.apply_status_action_if_current(RosbagRetention::StatusChange::kCleared, "AGAIN");
  EXPECT_TRUE(applied.deletes);
  EXPECT_EQ(applied.removed_rows, 1u);
  EXPECT_EQ(paths_of(applied.unlink_paths), std::vector<std::string>{bag.file_path});
  EXPECT_EQ(retention.delete_generation("AGAIN"), generation + 1);
  EXPECT_TRUE(storage.get_rosbag_files("AGAIN").empty());
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
}

TEST(RetentionAge, SaturatesAndNeverNegative) {
  constexpr int64_t kMax = std::numeric_limits<int64_t>::max();
  constexpr int64_t kMin = std::numeric_limits<int64_t>::min();
  constexpr int64_t kSec = 1'000'000'000;
  constexpr int64_t kNow = 1'800'000'000 * kSec;

  // The limit counts whole seconds: an age of limit + 1 s is over it, one ns less is not.
  EXPECT_FALSE(age_exceeds(kNow + 6 * kSec - 1, kNow, 5));
  EXPECT_TRUE(age_exceeds(kNow + 6 * kSec, kNow, 5));
  // A limit of 0 is no limit.
  EXPECT_FALSE(age_exceeds(kMax, kMin, 0));
  // A negative age never expires, also when the difference underflows.
  EXPECT_FALSE(age_exceeds(kNow, kNow + 1, 1));
  EXPECT_FALSE(age_exceeds(kNow, kNow + 3600 * kSec, 1));
  EXPECT_FALSE(age_exceeds(0, kMax, 1));
  EXPECT_FALSE(age_exceeds(kMin, kMax, 1));
  EXPECT_FALSE(age_exceeds(kMin, 0, 1));
  EXPECT_FALSE(age_exceeds(kMin, kMin, 1));
  EXPECT_FALSE(age_exceeds(kMax, kMax, 1));
  // A difference past the int64 bound saturates at the largest age instead of wrapping negative.
  EXPECT_TRUE(age_exceeds(kMax, kMin, 1));
  EXPECT_TRUE(age_exceeds(kMax, -1, 1));
  EXPECT_TRUE(age_exceeds(kMax, 0, 1));
  // The largest limit is never exceeded; the largest age is over the limit one second below it.
  EXPECT_FALSE(age_exceeds(kMax, kMin, kMax));
  EXPECT_FALSE(age_exceeds(kMax, kMin, kMax / kSec));
  EXPECT_TRUE(age_exceeds(kMax, kMin, kMax / kSec - 1));
}

/// Counts the runs of a job and lets a test wait for the next one.
class RunLog {
 public:
  void record() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      runs_.push_back(std::chrono::steady_clock::now());
    }
    cv_.notify_all();
  }

  /// True once the job ran @p count times, false at the deadline.
  bool wait_for(size_t count) {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, std::chrono::seconds(60), [&]() {
      return runs_.size() >= count;
    });
  }

  size_t count() {
    std::lock_guard<std::mutex> lock(mutex_);
    return runs_.size();
  }

  std::chrono::steady_clock::time_point at(size_t index) {
    std::lock_guard<std::mutex> lock(mutex_);
    return runs_.at(index);
  }

 private:
  std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<std::chrono::steady_clock::time_point> runs_;
};

/// Post a job to @p worker and return once it ran.
void sync_with(RetentionWorker & worker) {
  std::promise<void> ran;
  auto done = ran.get_future();
  worker.post("sync", [&ran]() {
    ran.set_value();
  });
  ASSERT_EQ(done.wait_for(std::chrono::seconds(60)), std::future_status::ready);
}

RosbagFileInfo unstored_row(const std::string & path, const std::string & fault_code) {
  RosbagFileInfo row;
  row.fault_code = fault_code;
  row.recording_id = std::filesystem::path(path).filename().string();
  row.file_path = path;
  row.format = "mcap";
  return row;
}

TEST_F(RosbagRetentionStore, StaleRemovalNeverTouchesReusedDirectory) {
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, &storage);
  std::promise<void> started;
  std::promise<void> release;
  const auto released = release.get_future().share();
  worker.post("hold", [&started, released]() {
    started.set_value();
    released.wait();
  });
  started.get_future().wait();
  const auto path = (dir_ / "fault_REUSED_1").string();
  std::filesystem::create_directory(path);
  worker.remember_directory(path);
  std::filesystem::rename(path, dir_ / "old-directory-identity");
  worker.post_removals("stale", {{path, "fault_REUSED_1", RemovalReason::kStale, ""}});
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "sentinel") << "keep";
  worker.remember_directory(path, true);
  release.set_value();
  sync_with(worker);
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "sentinel"));
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "REUSED")), RetentionWorker::UnstoredRemoval::kRemoved)
      << "stale cleanup retired the new bag's cached identity";
}

TEST_F(RosbagRetentionStore, DiscoveryDoesNotClaimReplacementOfCachedDirectory) {
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  const auto path = (dir_ / "fault_REUSED_2").string();
  std::filesystem::create_directory(path);
  worker.remember_directory(path);
  std::filesystem::rename(path, dir_ / "old-discovered-identity");
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "sentinel") << "keep";
  worker.remember_directory(path);
  EXPECT_NE(worker.discard_unstored_recording(unstored_row(path, "REUSED")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "sentinel"));
}

TEST_F(RosbagRetentionStore, UnstoredDiscardDoesNotDeleteNameSwappedAfterTraversal) {
  SwapAtEmptyProgressStorage storage;
  const auto path = (dir_ / "unstored_swap_after_traversal").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "original") << "old";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path, true));

  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "SWAPPED")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  EXPECT_TRUE(storage.swapped);
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "foreign"));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalRecoversPartlyRemovedUnstoredBagAfterRestart) {
  RecoveringUnstoredStorage storage;
  const auto path = (dir_ / "unstored_partial").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "already_removed") << "old";
  std::ofstream(std::filesystem::path(path) / "remaining") << "keep until charged";
  RosbagFileInfo row;
  row.fault_code = "UNSTORED";
  row.recording_id = "unstored_partial";
  row.file_path = path;
  row.format = "mcap";
  row.size_bytes = 128;
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    first.remember_directory(path, true);
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, row));
    std::filesystem::remove(std::filesystem::path(path) / "already_removed");
    EXPECT_FALSE(first.recover_unstored(dir_.string())) << "a failed stage must block another capture";
  }
  const auto marker = path + ".ros2_medkit_unstored";
  ASSERT_TRUE(std::filesystem::exists(marker));
  ASSERT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "remaining"));

  storage.fail_stage = false;
  storage.fail_progress = true;
  CapturingLogSink log;
  RetentionWorker restarted(log, kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()))
      << "the atomic pending insert charges the recording even when a later progress write fails";
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().size_bytes, 128u);
  EXPECT_TRUE(std::filesystem::exists(marker)) << "the pending retry still needs this traversal journal";
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "remaining"));

  // Model an old startup retry queued after staging but before progress was
  // persisted. The journal's later recovery becomes the sole removal owner.
  ros2_medkit_fault_manager::core::FreedRecording stale{path, row.recording_id, RemovalReason::kRetry, ""};
  EXPECT_FALSE(restarted.remove_recording(stale));

  storage.fail_progress = false;
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  log.lines.clear();
  restarted.retry_removals();
  restarted.retry_removals();
  EXPECT_FALSE(log.has("no saved directory identity")) << "an unbound retry continued after journal recovery";
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_FALSE(std::filesystem::exists(marker));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalEmptyPhaseFromFailedProgressWriteSurvivesRestart) {
  RecoveringUnstoredStorage storage;
  storage.fail_stage = false;
  storage.fail_empty_once = true;
  const auto path = (dir_ / "empty_phase_after_progress_failure").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  const auto row = unstored_row(path, "EMPTY_PROGRESS_FAILURE");
  std::string progress;
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.remember_directory(path, true));
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, row));
    EXPECT_TRUE(first.recover_unstored(dir_.string()));
    EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(path) / "old"));
    const auto pending = storage.get_pending_rosbag_removals();
    ASSERT_EQ(pending.size(), 1u);
    progress = pending.front().removal_progress;
    EXPECT_EQ(progress.rfind("empty:", 0), 0u);
  }
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "fresh") << "keep";
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  const ros2_medkit_fault_manager::core::FreedRecording removal{path, row.recording_id, RemovalReason::kRetry,
                                                                progress};
  EXPECT_FALSE(restarted.remove_recording(removal));
  std::vector<std::filesystem::path> fresh_paths;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_)) {
    if (entry.path().filename() == "fresh") {
      fresh_paths.push_back(entry.path());
    }
  }
  ASSERT_EQ(fresh_paths.size(), 1u);
  EXPECT_EQ(read_file_text(fresh_paths.front()), "keep");
  EXPECT_TRUE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, InitialJournalDiscardKeepsEmptyPhaseAcrossRestart) {
  RecoveringUnstoredStorage storage;
  storage.fail_stage = false;
  storage.fail_empty_once = true;
  const auto path = (dir_ / "initial_discard_empty_phase").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  const auto row = unstored_row(path, "INITIAL_EMPTY_PHASE");
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.remember_directory(path, true));
    EXPECT_EQ(first.discard_unstored_recording(row), RetentionWorker::UnstoredRemoval::kPending);
  }
  EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(path) / "old"));
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "fresh") << "keep";
  storage.fail_empty_once = true;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  std::vector<std::filesystem::path> fresh_paths;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_)) {
    if (entry.path().filename() == "fresh") {
      fresh_paths.push_back(entry.path());
    }
  }
  ASSERT_EQ(fresh_paths.size(), 1u);
  EXPECT_EQ(read_file_text(fresh_paths.front()), "keep");
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  restarted.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(fresh_paths.front()));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, PartialWriterCleanupKeepsItsPendingChargeAcrossRestart) {
  RecoveringUnstoredStorage storage;
  storage.fail_stage = false;
  storage.fail_progress = true;
  const auto path = (dir_ / "partial_writer").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "unfinished.mcap") << "partial output";
  RosbagFileInfo row;
  row.fault_code = "PARTIAL";
  row.recording_id = "partial_writer";
  row.file_path = path;
  row.format = "mcap";
  row.size_bytes = 1024 * 1024;
  CapturingLogSink log;
  {
    RetentionWorker first(log, kLogger, RetentionWorker::Mode::kInline, &storage);
    first.remember_directory(path, true);
    EXPECT_EQ(first.discard_unstored_recording(row), RetentionWorker::UnstoredRemoval::kPending);
  }
  EXPECT_TRUE(std::any_of(log.lines.begin(), log.lines.end(), [](const auto & line) {
    return line.find("pending progress unavailable") != std::string::npos;
  }));
  EXPECT_FALSE(std::any_of(log.lines.begin(), log.lines.end(), [](const auto & line) {
    return line.find("no saved directory identity") != std::string::npos;
  }));
  auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().size_bytes, row.size_bytes);
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "unfinished.mcap"));

  storage.fail_progress = false;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, RecoveryWaitsForJournalLeaseAndRechecksItsName) {
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "leased_unstored").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep while publisher owns the journal";
  RosbagFileInfo row;
  row.fault_code = "LEASED";
  row.recording_id = "leased_unstored";
  row.file_path = path;
  row.format = "mcap";
  row.size_bytes = 40;
  RetentionWorker publisher(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  publisher.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(publisher, row));

  const auto marker = path + RetentionWorker::kUnstoredJournalSuffix;
  const int fd = ::open(marker.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
  ASSERT_GE(fd, 0);
  ASSERT_EQ(::flock(fd, LOCK_EX), 0);
  int state_pipe[2];
  ASSERT_EQ(::pipe(state_pipe), 0);
  const pid_t child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    ::close(state_pipe[0]);
    const char ready = 'r';
    if (::write(state_pipe[1], &ready, 1) != 1) {
      ::_exit(3);
    }
    RetentionWorker recovery(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    const bool recovered = recovery.recover_unstored(dir_.string());
    const char finished = 'f';
    if (::write(state_pipe[1], &finished, 1) != 1) {
      ::_exit(4);
    }
    ::close(state_pipe[1]);
    ::_exit(recovered ? 0 : 2);
  }
  ::close(state_pipe[1]);
  char ready = 0;
  EXPECT_EQ(::read(state_pipe[0], &ready, 1), 1);
  EXPECT_EQ(ready, 'r');
  pollfd completion{state_pipe[0], POLLIN | POLLHUP, 0};
  int early;
  do {
    early = ::poll(&completion, 1, 150);
  } while (early < 0 && errno == EINTR);
  EXPECT_EQ(early, 0) << "recovery consumed a marker still leased by its publisher";
  int child_status = 0;
  std::filesystem::remove(marker);
  EXPECT_EQ(::flock(fd, LOCK_UN), 0);
  ::close(fd);
  EXPECT_EQ(::waitpid(child, &child_status, 0), child);
  ::close(state_pipe[0]);
  EXPECT_TRUE(WIFEXITED(child_status));
  EXPECT_EQ(WEXITSTATUS(child_status), 0);
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "data"));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalBelongsToTheStorageThatCreatedIt) {
  RecoveringUnstoredStorage first_storage;
  InMemoryFaultStorage second_storage;
  const auto path = (dir_ / "shared_tmp_bag").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "first manager";
  RosbagFileInfo row;
  row.fault_code = "FIRST";
  row.recording_id = "shared_tmp_bag";
  row.file_path = path;
  row.format = "mcap";
  row.size_bytes = 13;
  RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &first_storage);
  first.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, row));

  RetentionWorker second(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &second_storage);
  EXPECT_TRUE(second.recover_unstored(dir_.string()));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "data"));
  EXPECT_TRUE(second_storage.get_pending_rosbag_removals().empty());

  first_storage.fail_stage = false;
  EXPECT_TRUE(first.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(RosbagRetentionStore, JournalPublicationDoesNotReplaceAnExistingMarker) {
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "existing_journal_bag").string();
  std::filesystem::create_directory(path);
  const auto marker = path + RetentionWorker::kUnstoredJournalSuffix;
  std::ofstream(marker) << "original marker";
  RosbagFileInfo row;
  row.fault_code = "FIRST";
  row.recording_id = "existing_journal_bag";
  row.file_path = path;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  EXPECT_FALSE(RetentionWorkerTestAccess::publish_journal(worker, row));
  std::ifstream saved(marker);
  std::string contents;
  std::getline(saved, contents);
  EXPECT_EQ(contents, "original marker");
  for (const auto & entry : std::filesystem::directory_iterator(dir_)) {
    EXPECT_EQ(entry.path().filename().string().find(".ros2_medkit_unstored_tmp_"), std::string::npos)
        << "failed journal publication left an incomplete temp file";
  }
}

TEST_F(RosbagRetentionStore, JournalOwnedByAnotherOsAccountDoesNotBlockRecovery) {
  if (::geteuid() != 0) {
    GTEST_SKIP() << "changing marker ownership requires root";
  }
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "foreign_account_bag").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "foreign";
  RosbagFileInfo bag;
  bag.fault_code = "FOREIGN";
  bag.recording_id = "foreign_account_bag";
  bag.file_path = path;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
  const auto marker = path + RetentionWorker::kUnstoredJournalSuffix;
  ASSERT_EQ(::chown(marker.c_str(), 65534, 65534), 0);
  EXPECT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "data"));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  ASSERT_EQ(::chown(marker.c_str(), 0, 0), 0);
  EXPECT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(RosbagRetentionStore, DifferentAccountsCanDiscardInSharedTemporaryRoot) {
  if (::geteuid() != 0) {
    GTEST_SKIP() << "two-account removal requires root";
  }
  const auto shared = std::filesystem::temp_directory_path() / ("medkit_shared_" + dir_.filename().string());
  ASSERT_TRUE(std::filesystem::create_directory(shared));
  ASSERT_EQ(::chmod(shared.c_str(), 01777), 0);
  const auto first = (shared / "first").string();
  std::filesystem::create_directory(first);
  InMemoryFaultStorage storage;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(first, true);
  ASSERT_EQ(worker.discard_unstored_recording(unstored_row(first, "FIRST")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  const auto child = ::fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    const bool account_ready = ::setgid(65534) == 0 && ::setuid(65534) == 0;
    if (!account_ready) {
      ::_exit(2);
    }
    const auto second = (shared / "second").string();
    try {
      std::filesystem::create_directory(second);
      InMemoryFaultStorage child_storage;
      RetentionWorker child_worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &child_storage);
      child_worker.remember_directory(second, true);
      ::_exit(child_worker.discard_unstored_recording(unstored_row(second, "SECOND")) ==
                      RetentionWorker::UnstoredRemoval::kRemoved
                  ? 0
                  : 3);
    } catch (...) {
      ::_exit(4);
    }
  }
  int status = 0;
  ASSERT_EQ(::waitpid(child, &status, 0), child);
  EXPECT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_FALSE(std::filesystem::exists(shared / "second"));
  EXPECT_TRUE(std::filesystem::is_directory(shared / ".ros2_medkit_removing_0"));
  EXPECT_TRUE(std::filesystem::is_directory(shared / ".ros2_medkit_removing_65534"));
  std::filesystem::remove_all(shared);
}

TEST_F(RosbagRetentionStore, JournalRetryOwnsInterruptedEmptyPhaseBeforeStartupDispatch) {
  RecoveringUnstoredStorage storage;
  storage.fail_stage = false;
  storage.fail_empty_once = true;
  const auto path = (dir_ / "journal_empty_phase").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  RosbagFileInfo bag;
  bag.fault_code = "EMPTY_PHASE";
  bag.recording_id = "journal_empty_phase";
  bag.file_path = path;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
  ASSERT_TRUE(worker.recover_unstored(dir_.string()));
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_TRUE(worker.has_removal_retry(path, pending.front().removal_progress));
  const auto fresh = std::filesystem::path(path) / "fresh";
  std::filesystem::create_directory(path);
  std::ofstream(fresh) << "must not be reaped by stale startup work";
  worker.post_removals("startup", {{path, bag.recording_id, RemovalReason::kRetry, pending.front().removal_progress}});
  EXPECT_TRUE(std::filesystem::exists(fresh));
  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(fresh)) << "the empty-phase retry recursed into new content";
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  // The pending row owns this blocked directory. Scanning the root must not
  // block unrelated captures or another manager with its own database.
  EXPECT_TRUE(worker.recover_unstored(dir_.string()));
  InMemoryFaultStorage other_storage;
  RetentionWorker other(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &other_storage);
  EXPECT_TRUE(other.recover_unstored(dir_.string()));
  EXPECT_TRUE(std::filesystem::exists(fresh));
  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(fresh));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalRecoveryStagesCompletedEmptyPhaseBeforeRetry) {
  if (::geteuid() == 0) {
    GTEST_SKIP() << "Run this permission test as an unprivileged user";
  }
  RecoveringUnstoredStorage storage;
  const auto path = (dir_ / "journal_empty_before_stage").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  auto bag = unstored_row(path, "EMPTY_BEFORE_STAGE");
  std::string identity;
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.remember_directory(path, true));
    identity = *first.remembered_directory_id(path);
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, bag));
    ASSERT_EQ(::chmod(dir_.c_str(), 0555), 0);
    EXPECT_FALSE(RetentionWorkerTestAccess::discard_bound_directory(first, path));
    ASSERT_EQ(::chmod(dir_.c_str(), 0755), 0);
  }
  EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(path) / "old"));
  EXPECT_TRUE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));
  std::ofstream(std::filesystem::path(path) / "fresh") << "keep";
  storage.fail_stage = false;
  storage.fail_empty_once = true;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_EQ(pending.front().removal_progress, "empty:" + identity);
  restarted.retry_removals();
  bool fresh_survives = false;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_)) {
    fresh_survives |= entry.path().filename() == "fresh";
  }
  EXPECT_TRUE(fresh_survives);
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
}

TEST_F(RosbagRetentionStore, UnsupportedUnchargedIntentDoesNotRecurseIntoNewContent) {
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "uncharged_intent").string();
  std::filesystem::create_directory(path);
  const auto old = std::filesystem::path(path) / "old";
  std::ofstream(old) << "old";
  RosbagFileInfo bag;
  bag.fault_code = "UNCHARGED";
  bag.recording_id = "uncharged_intent";
  bag.file_path = path;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path, true));
  const auto identity = worker.remembered_directory_id(path);
  ASSERT_TRUE(identity.has_value());
  bag.directory_identity = *identity;
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, path});
  changes.bound_removals.emplace(path, *identity);
  storage.apply_rosbag_changes(changes);
  const auto quarantine = dir_ / (".ros2_medkit_removing_" + std::to_string(::geteuid()));
  std::filesystem::create_directory(quarantine);
  ASSERT_EQ(::chmod(quarantine.c_str(), 0700), 0);
  uint64_t hash = 14695981039346656037ULL;
  for (const unsigned char byte : std::filesystem::path(path).filename().string() + "\n" + *identity) {
    hash = (hash ^ byte) * 1099511628211ULL;
  }
  const auto marker = quarantine / ("bag_" + std::to_string(hash) + ".intent");
  const auto owner = storage.get_or_create_rosbag_journal_owner_id("test_owner");
  std::ofstream(marker) << nlohmann::json{
      {"version", 2},
      {"name", std::filesystem::path(path).filename().string()},
      {"directory_id", *identity},
      {"moved", 0},
      {"owner_id", owner},
      {"charged", false}}.dump();
  EXPECT_FALSE(worker.remove_recording({path, bag.recording_id, RemovalReason::kRetry, *identity}));
  EXPECT_TRUE(std::filesystem::exists(old));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  std::filesystem::remove(marker);
  EXPECT_TRUE(worker.remove_recording({path, bag.recording_id, RemovalReason::kRetry, *identity}));
  EXPECT_FALSE(std::filesystem::exists(old));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, RetryBatchReadsPendingInventoryOnceAndRetainsWorkOnReadFailure) {
  CountingPendingStorage storage;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  for (int index = 0; index != 3; ++index) {
    changes.pending_insert.push_back(row("BATCH", "batch_" + std::to_string(index), index));
  }
  storage.apply_rosbag_changes(changes);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  for (const auto & bag : changes.pending_insert) {
    RetentionWorkerTestAccess::schedule_retry(worker, {bag.file_path, bag.recording_id, RemovalReason::kRetry, ""});
  }
  storage.pending_reads = 0;
  storage.fail_read = true;
  worker.retry_removals();
  EXPECT_EQ(storage.pending_reads, 1u);
  worker.retry_removals();
  EXPECT_EQ(storage.pending_reads, 2u);
  worker.retry_removals();
  EXPECT_EQ(storage.pending_reads, 3u);
  storage.fail_read = false;
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 3u);
}

TEST_F(RosbagRetentionStore, JournalMarkerCleanupFailureKeepsTheBoundRemovalJob) {
  MarkerRemovalFailureStorage storage;
  storage.fail_stage = false;
  const auto path = (dir_ / "marker_cleanup_failure").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  RosbagFileInfo bag;
  bag.fault_code = "MARKER_FAILURE";
  bag.recording_id = "marker_cleanup_failure";
  bag.file_path = path;
  storage.marker = path + RetentionWorker::kUnstoredJournalSuffix;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
  EXPECT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_TRUE(storage.injected);
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_TRUE(worker.has_removal_retry(path, pending.front().removal_progress));
  EXPECT_TRUE(worker.recover_unstored(dir_.string()))
      << "an obstructed marker cannot make a charged removal block the next scan";
  EXPECT_TRUE(worker.has_removal_retry(path, pending.front().removal_progress));
  const auto next = (dir_ / "unrelated_after_marker_failure").string();
  std::filesystem::create_directory(next);
  worker.remember_directory(next, true);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(next, "UNRELATED")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "sentinel") << "foreign";
  EXPECT_TRUE(worker.recover_unstored(dir_.string()))
      << "a replacement recording cannot inherit the old pending row's charge";
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "sentinel"));
  std::filesystem::remove_all(storage.marker);
  worker.retry_removals();
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "sentinel"));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, CompletedRetryKeepsChargeUntilObstructedMarkerIsCleared) {
  MarkerRemovalFailureStorage storage;
  storage.fail_stage = false;
  const auto path = (dir_ / "marker_retry_charge").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  auto bag = unstored_row(path, "MARKER_RETRY");
  storage.marker = path + RetentionWorker::kUnstoredJournalSuffix;
  {
    RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    worker.remember_directory(path, true);
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
    ASSERT_TRUE(worker.recover_unstored(dir_.string()));
    ASSERT_TRUE(storage.injected);
    ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
    worker.retry_removals();
    EXPECT_FALSE(std::filesystem::exists(path));
    EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u)
        << "the obstructed marker still needs a durable charged row";
    EXPECT_TRUE(worker.recover_unstored(dir_.string()));
    const auto unmounted = std::filesystem::path(dir_.string() + ".unmounted");
    std::filesystem::rename(dir_, unmounted);
    std::filesystem::create_directory(dir_);
    worker.retry_removals();
    EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u)
        << "a different mounted directory cannot release the old disk's charge";
    std::filesystem::remove(dir_);
    std::filesystem::rename(unmounted, dir_);
  }
  {
    RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
    EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
    const auto unrelated = (dir_ / "unrelated_after_retry").string();
    std::filesystem::create_directory(unrelated);
    restarted.remember_directory(unrelated, true);
    EXPECT_EQ(restarted.discard_unstored_recording(unstored_row(unrelated, "UNRELATED")),
              RetentionWorker::UnstoredRemoval::kRemoved);
    std::filesystem::remove_all(storage.marker);
    restarted.retry_removals();
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
  }
}

TEST_F(RosbagRetentionStore, RestoredJournalFinalizesCompletedRetryBeforeQuotaAdmission) {
  constexpr size_t kMiB = 1024 * 1024;
  MarkerRemovalFailureStorage storage;
  storage.fail_stage = false;
  const auto path = (dir_ / "restored_completed_journal").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  auto abandoned = unstored_row(path, "RESTORED");
  abandoned.size_bytes = kMiB;
  storage.marker = path + RetentionWorker::kUnstoredJournalSuffix;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, abandoned));
  ASSERT_TRUE(worker.recover_unstored(dir_.string()));
  ASSERT_TRUE(storage.injected);
  worker.retry_removals();
  ASSERT_FALSE(std::filesystem::exists(path));
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  std::filesystem::remove_all(storage.marker);
  std::filesystem::rename(storage.marker + ".saved", storage.marker);
  ASSERT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(storage.marker));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty())
      << "completed removal must release its charge when the valid marker is cleared";
  const auto healthy = row("HEALTHY", "fault_HEALTHY_1000", 1000, kMiB);
  seed_rosbag_rows(storage, {healthy});
  RosbagRetention retention(storage, limits(0, 2 * kMiB), test_log_sink(), kLogger);
  const auto incoming = row("INCOMING", "fault_INCOMING_2000", 2000, kMiB);
  const auto outcome = retention.store({incoming});
  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_TRUE(outcome.unlink_paths.empty()) << "stale journal charge evicted a healthy recording";
}

TEST_F(RosbagRetentionStore, MissingUnemptiedJournalRetainsItsOriginalDirectory) {
  RecoveringUnstoredStorage storage;
  const auto path = (dir_ / "unemptied_journal_missing").string();
  const auto saved = path + ".saved";
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "keep";
  RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  first.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, unstored_row(path, "UNEMPTIED")));
  std::filesystem::rename(path, saved);
  EXPECT_FALSE(first.recover_unstored(dir_.string()));
  EXPECT_TRUE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));
  std::filesystem::rename(saved, path);
  storage.fail_stage = false;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, StagedMissingJournalKeepsChargeWithoutBlockingOtherWork) {
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "staged_missing_journal").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  const auto bag = unstored_row(path, "STAGED");
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    first.remember_directory(path, true);
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, bag));
    RosbagChangeSet changes;
    changes.defer_removal = true;
    changes.pending_insert.push_back(bag);
    ASSERT_EQ(storage.apply_rosbag_changes(changes).orphaned_paths.size(), 1u);
  }
  const auto hidden = dir_ / "staged_missing_hidden";
  std::filesystem::rename(path, hidden);
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_TRUE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));
  EXPECT_TRUE(restarted.has_removal_retry(path, pending.front().removal_progress));
  std::filesystem::rename(hidden, path);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  restarted.retry_removals();
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalPublicationFailureStillStagesBoundPendingCharge) {
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "journal_denied").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  const auto marker = path + RetentionWorker::kUnstoredJournalSuffix;
  std::filesystem::create_directory(marker);
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    first.remember_directory(path, true);
    EXPECT_EQ(first.discard_unstored_recording(unstored_row(path, "DENIED")),
              RetentionWorker::UnstoredRemoval::kPending);
  }
  const auto pending = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending.size(), 1u);
  EXPECT_TRUE(pending.front().removal_progress.empty());
  ASSERT_FALSE(pending.front().directory_identity.empty());
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_FALSE(restarted.remove_recording(
      {path, pending.front().recording_id, RemovalReason::kRetry, pending.front().directory_identity}));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "old"))
      << "an invalid journal must block traversal until it is repaired";
  std::filesystem::remove(marker);
  RetentionWorker after_restart(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(after_restart.remove_recording(
      {path, pending.front().recording_id, RemovalReason::kRetry, pending.front().directory_identity}));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, ConcurrentResumeCannotDowngradeCompletedTraversal) {
  GatedEmptyPhaseStorage storage;
  auto bag = row("RACE", "fault_RACE_1000", 1000);
  std::ofstream(std::filesystem::path(bag.file_path) / "old") << "remove";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(bag.file_path, true));
  bag.directory_identity = *worker.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bag});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bag.fault_code, bag.file_path});
  changes.bound_removals.emplace(bag.file_path, bag.directory_identity);
  ASSERT_EQ(storage.apply_rosbag_changes(changes).orphaned_paths.size(), 1u);

  bool first_removed = false;
  std::thread first([&]() {
    first_removed =
        worker.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kQuota, bag.directory_identity});
  });
  if (!storage.wait_for_empty()) {
    storage.release();
    first.join();
    FAIL() << "first removal did not finish its directory traversal";
    return;
  }
  const auto staged = storage.get_pending_rosbag_removal(bag.file_path);
  if (!staged || staged->removal_progress.empty()) {
    storage.release();
    first.join();
    FAIL() << "first removal did not bind its pending identity";
    return;
  }
  const auto fresh = std::filesystem::path(bag.file_path) / "fresh";
  std::filesystem::create_directory(bag.file_path);
  std::ofstream(fresh) << "keep";
  const size_t lookups_before_resume = storage.pending_lookups();
  std::promise<void> started;
  auto entered = started.get_future();
  bool second_removed = false;
  std::thread second([&]() {
    started.set_value();
    second_removed =
        worker.remove_recording({bag.file_path, bag.recording_id, RemovalReason::kRetry, staged->removal_progress});
  });
  entered.wait();
  const bool read_old_phase_before_handoff = storage.wait_for_lookup_after(lookups_before_resume);
  storage.release();
  first.join();
  second.join();
  EXPECT_FALSE(read_old_phase_before_handoff);
  EXPECT_TRUE(first_removed);
  EXPECT_FALSE(second_removed);
  std::vector<std::filesystem::path> retained_children;
  for (const auto & entry : std::filesystem::recursive_directory_iterator(dir_)) {
    if (entry.path().filename() == "fresh") {
      retained_children.push_back(entry.path());
    }
  }
  ASSERT_EQ(retained_children.size(), 1u);
  EXPECT_EQ(read_file_text(retained_children.front()), "keep");
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, PreUpgradeLongNameFinalizesWithoutImpossibleJournal) {
  InMemoryFaultStorage storage;
  const std::string name(240, 'L');
  const auto path = (dir_ / name).string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  const auto identity = worker.remembered_directory_id(path);
  ASSERT_TRUE(identity.has_value());
  auto pending = unstored_row(path, "LONG_NAME");
  pending.removal_progress = *identity;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(pending);
  ASSERT_EQ(storage.apply_rosbag_changes(changes).orphaned_paths.size(), 1u);
  EXPECT_FALSE(worker.remove_recording({path, name, RemovalReason::kRetry, *identity}));
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(path) / "old"));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
}

TEST_F(RosbagRetentionStore, OrdinaryRemovalOfLongLegacyNameUsesFallbackJournal) {
  InMemoryFaultStorage storage;
  const std::string name(240, 'L');
  const auto path = (dir_ / name).string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "remove";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  const auto identity = worker.remembered_directory_id(path);
  ASSERT_TRUE(identity.has_value());
  auto row = unstored_row(path, name);
  row.directory_identity = *identity;
  seed_rosbag_rows(storage, {row});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({row.fault_code, path});
  changes.bound_removals.emplace(path, *identity);
  storage.apply_rosbag_changes(changes);

  EXPECT_TRUE(worker.remove_recording({path, name, RemovalReason::kCleared, *identity}));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalOwnerFailureIsAStorageFailureForFloorPasses) {
  FailingOwnerStorage storage;
  const auto bag = row("OWNER_FAIL", "owner_fail", 1000);
  std::ofstream(std::filesystem::path(bag.file_path) / "old") << "keep";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(bag.file_path));
  auto bound = bag;
  bound.directory_identity = *worker.remembered_directory_id(bag.file_path);
  seed_rosbag_rows(storage, {bound});
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.remove.push_back({bound.fault_code, bound.file_path});
  changes.bound_removals.emplace(bound.file_path, bound.directory_identity);
  storage.apply_rosbag_changes(changes);
  storage.owner_unavailable = true;

  bool storage_failure = false;
  EXPECT_FALSE(worker.remove_recording(
      {bound.file_path, bound.recording_id, RemovalReason::kFreeSpace, bound.directory_identity}, true,
      &storage_failure));
  EXPECT_TRUE(storage_failure);
  EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bag.file_path) / "old"));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
}

TEST_F(RosbagRetentionStore, PreparedJournalOwnerFinalizesMultiplePendingBagsDuringOwnerOutage) {
  FailingOwnerStorage storage;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.prepare_journal_owner());
  std::vector<ros2_medkit_fault_manager::core::FreedRecording> pending_jobs;
  for (int i = 0; i != 2; ++i) {
    const auto name = "owner_outage_" + std::to_string(i);
    const auto path = (dir_ / name).string();
    std::filesystem::create_directory(path);
    std::ofstream(std::filesystem::path(path) / "data") << "keep";
    ASSERT_TRUE(worker.remember_directory(path));
    const auto identity = worker.remembered_directory_id(path);
    ASSERT_TRUE(identity.has_value());
    auto pending = unstored_row(path, name);
    pending.removal_progress = *identity;
    RosbagChangeSet changes;
    changes.defer_removal = true;
    changes.pending_insert.push_back(pending);
    ASSERT_EQ(storage.apply_rosbag_changes(changes).orphaned_paths.size(), 1u);
    pending_jobs.push_back({path, pending.recording_id, RemovalReason::kRetry, *identity, true});
  }
  storage.owner_unavailable = true;
  for (const auto & job : pending_jobs) {
    EXPECT_TRUE(worker.remove_recording(job));
    EXPECT_FALSE(std::filesystem::exists(job.path));
  }
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, FailedParentDupKeepsWriterDirectoryIdentity) {
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "fd_limited").string();
  std::filesystem::create_directory(path);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  struct rlimit original {};
  ASSERT_EQ(::getrlimit(RLIMIT_NOFILE, &original), 0);
  const auto open_count = static_cast<rlim_t>(
      std::distance(std::filesystem::directory_iterator("/proc/self/fd"), std::filesystem::directory_iterator()));
  struct rlimit limited = original;
  limited.rlim_cur = std::min(original.rlim_cur, open_count);
  ASSERT_EQ(::setrlimit(RLIMIT_NOFILE, &limited), 0);
  const bool registered = worker.remember_directory(path, true);
  ASSERT_EQ(::setrlimit(RLIMIT_NOFILE, &original), 0);
  EXPECT_FALSE(registered);
  EXPECT_TRUE(worker.remembered_directory_id(path).has_value());
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "FD_LIMITED")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, CommittedClearKeepsItsBindingThroughFailedFirstPendingLookup) {
  OneFailedPendingLookupStorage storage;
  storage.report_fault_event("LOOKUP", fd::ReportKind::kFailed, kSeverityError, "lookup", "/node", 1000,
                             DebounceConfig{});
  auto bag = row("LOOKUP", "fault_LOOKUP_1", 1000);
  {
    RetentionWorker original(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(original.remember_directory(bag.file_path));
    bag.directory_identity = *original.remembered_directory_id(bag.file_path);
  }
  seed_rosbag_rows(storage, {bag});
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  RosbagRetention retention(storage, limits(1), test_log_sink(), kLogger);
  retention.set_removal_binding([&restarted](const std::string & path) {
    return restarted.remembered_directory_id(path);
  });
  const auto removal = retention.on_fault_cleared("LOOKUP");
  ASSERT_EQ(removal.unlink_paths.size(), 1u);
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  storage.fail_next_pending_lookup = true;
  EXPECT_FALSE(restarted.remove_recording(removal.unlink_paths.front()));
  restarted.retry_removals();
  EXPECT_FALSE(std::filesystem::exists(bag.file_path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, JournalIsRemovedBeforeChargeIsFinalized) {
  JournalOrderingStorage storage;
  const auto path = (dir_ / "journal_order").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "ORDER")), RetentionWorker::UnstoredRemoval::kRemoved);
  EXPECT_FALSE(storage.finalized_with_marker);
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, CompletedCaptureDoesNotBlockReplacementStorageRoot) {
  InMemoryFaultStorage storage;
  const auto root = dir_ / "completed_capture_root";
  std::filesystem::create_directory(root);
  const auto path = (root / "finished").string();
  std::filesystem::create_directory(path);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "FINISHED")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  std::filesystem::rename(root, dir_ / "old_completed_capture_root");
  std::filesystem::create_directory(root);
  EXPECT_FALSE(worker.has_displaced_capture(root.string()));
  EXPECT_TRUE(worker.recover_unstored(root.string()));
  const auto next = (root / "next").string();
  std::filesystem::create_directory(next);
  worker.remember_directory(next, true);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(next, "NEXT")), RetentionWorker::UnstoredRemoval::kRemoved);
}

TEST_F(RosbagRetentionStore, ChargedOldVolumeAllowsNewCaptureButNotOldMarker) {
  InMemoryFaultStorage storage;
  const auto root = dir_ / "charged_old_volume";
  std::filesystem::create_directory(root);
  const auto path = (root / "old").string();
  std::filesystem::create_directory(path);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path, true));
  const auto identity = worker.remembered_directory_id(path);
  ASSERT_TRUE(identity.has_value());
  RosbagChangeSet changes;
  changes.insert.push_back(unstored_row(path, "OLD"));
  storage.apply_rosbag_changes(changes);
  std::filesystem::rename(root, dir_ / "charged_old_volume_hidden");
  std::filesystem::create_directory(root);
  EXPECT_FALSE(worker.has_displaced_capture(root.string()));
  EXPECT_TRUE(worker.has_displaced_capture(root.string(), true));
  EXPECT_TRUE(worker.recover_unstored(root.string()));

  RosbagChangeSet pending;
  pending.defer_removal = true;
  pending.remove.push_back({"OLD", path});
  pending.bound_removals.emplace(path, *identity);
  storage.apply_rosbag_changes(pending);
  EXPECT_FALSE(worker.has_displaced_capture(root.string()));
  EXPECT_TRUE(worker.has_displaced_capture(root.string(), true));
}

TEST_F(RosbagRetentionStore, UntrackedCaptureRootDoesNotReadInventory) {
  CountingReadStorage storage;
  const auto root = dir_ / "untracked_capture_root";
  std::filesystem::create_directory(root);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  storage.reads = 0;
  EXPECT_FALSE(worker.has_displaced_capture(root.string()));
  EXPECT_FALSE(worker.has_displaced_capture(root.string(), true));
  EXPECT_EQ(storage.reads, 0u);
}

TEST_F(RosbagRetentionStore, RelativeCaptureRootStillProtectsTheOpenedVolume) {
  InMemoryFaultStorage storage;
  const auto root = dir_ / "relative_capture_root";
  std::filesystem::create_directory(root);
  const auto relative_root = std::filesystem::relative(root);
  const auto path = (relative_root / "opened").string();
  std::filesystem::create_directory(root / "opened");
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  std::filesystem::rename(root, dir_ / "hidden_relative_capture_root");
  std::filesystem::create_directory(root);
  EXPECT_TRUE(worker.has_displaced_capture(root.string()));
  std::filesystem::remove(root);
  std::filesystem::rename(dir_ / "hidden_relative_capture_root", root);
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "RELATIVE")),
            RetentionWorker::UnstoredRemoval::kRemoved);
  EXPECT_FALSE(worker.has_displaced_capture(root.string()));
}

TEST_F(RosbagRetentionStore, CaptureRootFollowsSymlinkBeforeDotDot) {
  namespace fs = std::filesystem;
  InMemoryFaultStorage storage;
  fs::create_directories(dir_ / "actual/child");
  fs::create_directory_symlink(dir_ / "actual/child", dir_ / "link");
  const auto root = dir_ / "link/../bags";
  fs::create_directory(root);
  const auto path = (root / "opened").string();
  fs::create_directory(path);
  fs::create_directory(dir_ / "bags");
  std::ofstream(dir_ / "bags/foreign") << "keep";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  EXPECT_FALSE(worker.has_displaced_capture(root.string()));
  EXPECT_EQ(worker.discard_unstored_recording(unstored_row(path, "LINK")), RetentionWorker::UnstoredRemoval::kRemoved);
  EXPECT_TRUE(fs::exists(dir_ / "bags/foreign"));
}

TEST_F(RosbagRetentionStore, UncertainPendingCommitHasRestartRecoveryOwner) {
  for (const bool committed : {false, true}) {
    UncertainPendingStorage storage;
    storage.committed = committed;
    const auto actual_root = dir_ / (committed ? "committed_root" : "aborted_root");
    const auto alias_root = dir_ / (committed ? "committed_alias" : "aborted_alias");
    std::filesystem::create_directory(actual_root);
    std::filesystem::create_directory_symlink(actual_root, alias_root);
    const auto path = (alias_root / (committed ? "uncertain_committed" : "uncertain_aborted")).string();
    std::filesystem::create_directory(path);
    std::ofstream(std::filesystem::path(path) / "old") << "keep";
    {
      RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
      first.remember_directory(path, true);
      EXPECT_EQ(first.discard_unstored_recording(unstored_row(path, "UNCERTAIN")),
                RetentionWorker::UnstoredRemoval::kInDoubt);
    }
    EXPECT_TRUE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix))
        << "uncertain COMMIT needs a durable owner before restart";
    RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    EXPECT_TRUE(restarted.recover_unstored(actual_root.string()));
    EXPECT_FALSE(std::filesystem::exists(path));
    EXPECT_FALSE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));
    EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
    EXPECT_FALSE(restarted.has_displaced_capture(actual_root.string()));
  }
}

TEST_F(RosbagRetentionStore, SuccessfulJournalRecoveryFinalizesChargeBeforeNextCapture) {
  constexpr size_t kMiB = 1024 * 1024;
  InMemoryFaultStorage storage;
  const auto path = (dir_ / "journal_clean_handoff").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  auto abandoned = unstored_row(path, "CLEAN");
  abandoned.size_bytes = kMiB;
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, abandoned));
  ASSERT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_FALSE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty())
      << "successful marker cleanup must release quota before another capture";
  const auto healthy = row("HEALTHY", "fault_HEALTHY_1000", 1000, kMiB);
  seed_rosbag_rows(storage, {healthy});
  RosbagRetention retention(storage, limits(0, 2 * kMiB), test_log_sink(), kLogger);
  const auto incoming = row("INCOMING", "fault_INCOMING_2000", 2000, kMiB);
  const auto outcome = retention.store({incoming});
  EXPECT_EQ(outcome.result, StoreResult::kStored);
  EXPECT_TRUE(outcome.unlink_paths.empty()) << "a stale journal charge evicted a healthy recording";
  EXPECT_EQ(storage.get_rosbag_files("HEALTHY").size(), 1u);
}

TEST_F(RosbagRetentionStore, ChangedStorageRootKeepsJournaledEmptyPhaseBeforeRetry) {
  RecoveringUnstoredStorage storage;
  storage.fail_stage = false;
  storage.fail_empty_once = true;
  const auto old_root = dir_ / "old_empty_root";
  const auto new_root = dir_ / "new_empty_root";
  std::filesystem::create_directory(old_root);
  std::filesystem::create_directory(new_root);
  const auto path = (old_root / "old_bag").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "remove";
  const auto row = unstored_row(path, "CHANGED_ROOT_EMPTY");
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.remember_directory(path, true));
    EXPECT_EQ(first.discard_unstored_recording(row), RetentionWorker::UnstoredRemoval::kPending);
  }
  const auto marker = path + RetentionWorker::kUnstoredJournalSuffix;
  ASSERT_TRUE(std::filesystem::exists(marker));
  ASSERT_FALSE(std::filesystem::exists(std::filesystem::path(path) / "old"));
  const auto pending_before = storage.get_pending_rosbag_removals();
  ASSERT_EQ(pending_before.size(), 1u);
  EXPECT_EQ(pending_before.front().removal_progress.rfind("empty:", 0), std::string::npos);
  const auto fresh = std::filesystem::path(path) / "fresh";
  std::filesystem::create_directory(path);
  std::ofstream(fresh) << "keep";

  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(restarted.recover_unstored(new_root.string()));
  const ros2_medkit_fault_manager::core::FreedRecording removal{path, row.recording_id, RemovalReason::kRetry,
                                                                pending_before.front().removal_progress};
  EXPECT_TRUE(restarted.remove_recording(removal));
  EXPECT_TRUE(std::filesystem::exists(fresh)) << "the old journal's empty phase was ignored after the root changed";
  EXPECT_EQ(read_file_text(fresh), "keep");
  EXPECT_FALSE(std::filesystem::exists(marker));
  const auto pending_after = storage.get_pending_rosbag_removals();
  EXPECT_TRUE(pending_after.empty());
}

TEST_F(RosbagRetentionStore, ChangedStorageRootSchedulesTheOldChargedJournal) {
  InMemoryFaultStorage storage;
  const auto old_root = dir_ / "old_storage";
  const auto new_root = dir_ / "new_storage";
  std::filesystem::create_directory(old_root);
  std::filesystem::create_directory(new_root);
  const auto path = (old_root / "old_bag").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "old recording";
  auto pending = unstored_row(path, "MOVED_ROOT");
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.remember_directory(path, true));
    pending.removal_progress = *first.remembered_directory_id(path);
    pending.directory_identity = pending.removal_progress;
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, pending));
  }
  RosbagChangeSet stage;
  stage.defer_removal = true;
  stage.pending_insert.push_back(pending);
  ASSERT_EQ(storage.apply_rosbag_changes(stage).orphaned_paths.size(), 1u);
  std::filesystem::remove_all(path);
  const auto empty_progress = "empty:" + pending.removal_progress;
  storage.set_rosbag_removal_progress(path, empty_progress);
  const auto marker = path + RetentionWorker::kUnstoredJournalSuffix;
  ASSERT_TRUE(std::filesystem::exists(marker));

  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, &storage);
  ASSERT_TRUE(restarted.recover_unstored(new_root.string()));
  RetentionWorkerTestAccess::finish_removal(restarted,
                                            {path, pending.recording_id, RemovalReason::kRetry, empty_progress});
  EXPECT_TRUE(RetentionWorkerTestAccess::journal_root_scheduled(restarted, old_root.string()))
      << "the new storage root cannot scan a charged journal under the old root";
  EXPECT_TRUE(std::filesystem::exists(marker));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);

  ASSERT_TRUE(restarted.recover_unstored(old_root.string()));
  EXPECT_FALSE(std::filesystem::exists(marker));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, RelativeRootFindsTheBoundChargeForAnObstructedMarker) {
  struct RestoreCurrentPath {
    std::filesystem::path saved = std::filesystem::current_path();
    ~RestoreCurrentPath() {
      std::filesystem::current_path(saved);
    }
  } restore;
  std::filesystem::create_directory(dir_ / "bags");
  std::filesystem::current_path(dir_);
  MarkerRemovalFailureStorage storage;
  storage.fail_stage = false;
  const std::string path = "bags/relative_marker";
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "old") << "old";
  storage.marker = path + RetentionWorker::kUnstoredJournalSuffix;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  worker.remember_directory(path, true);
  ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, unstored_row(path, "RELATIVE")));
  ASSERT_TRUE(worker.recover_unstored("bags"));
  ASSERT_TRUE(storage.injected);
  EXPECT_TRUE(worker.recover_unstored("bags"))
      << "the absolute scan path must find the charged row stored under a relative key";
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
}

TEST_F(RosbagRetentionStore, PreparedJournalOwnerAllowsPublicationAfterDatabaseOutage) {
  FailingOwnerStorage storage;
  const auto path = (dir_ / "offline_journal_bag").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  RosbagFileInfo bag;
  bag.fault_code = "OFFLINE";
  bag.recording_id = "offline_journal_bag";
  bag.file_path = path;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.prepare_journal_owner());
  worker.remember_directory(path, true);
  storage.owner_unavailable = true;
  EXPECT_TRUE(RetentionWorkerTestAccess::publish_journal(worker, bag));
  EXPECT_TRUE(std::filesystem::exists(path + RetentionWorker::kUnstoredJournalSuffix));
  storage.owner_unavailable = false;
  EXPECT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(RosbagRetentionStore, FailedJournalAndUnknownPendingCommitStayHeldUntilReadback) {
  FailingHandoffStorage storage;
  const auto path = (dir_ / "uncertain_unstored_handoff").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  RosbagFileInfo bag;
  bag.fault_code = "UNSTORED";
  bag.recording_id = "uncertain_unstored_handoff";
  bag.file_path = path;
  bag.size_bytes = 1024;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path, true));
  storage.owner_unavailable = true;
  storage.handoff_unavailable = true;

  EXPECT_EQ(worker.discard_unstored_recording(bag), RetentionWorker::UnstoredRemoval::kInDoubt);
  EXPECT_FALSE(worker.recover_unstored(dir_.string()));
  EXPECT_TRUE(std::filesystem::exists(path));

  storage.owner_unavailable = false;
  storage.handoff_unavailable = false;
  EXPECT_TRUE(worker.recover_unstored(dir_.string()));
  EXPECT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), bag.size_bytes);
  worker.retry_removals();
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, ReadOnlyWriterVolumeUsesRestartableFallbackJournal) {
  if (::geteuid() == 0) {
    GTEST_SKIP() << "Run this permission test as an unprivileged user";
  }
  FailingHandoffStorage storage;
  const auto path = (dir_ / "readonly_handoff").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  RosbagFileInfo bag;
  bag.fault_code = "UNSTORED";
  bag.recording_id = "readonly_handoff";
  bag.file_path = path;
  bag.size_bytes = 1024;
  {
    RetentionWorker writer(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(writer.prepare_journal_owner());
    ASSERT_TRUE(writer.remember_directory(path, true));
    storage.handoff_unavailable = true;
    ASSERT_EQ(::chmod(dir_.c_str(), 0555), 0);
    const auto outcome = writer.discard_unstored_recording(bag);
    EXPECT_EQ(::chmod(dir_.c_str(), 0755), 0);
    EXPECT_EQ(outcome, RetentionWorker::UnstoredRemoval::kInDoubt);
    EXPECT_TRUE(std::filesystem::exists(path));
  }
  storage.handoff_unavailable = false;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, SharedPathCannotClearAnotherDatabaseFallbackJournal) {
  if (::geteuid() == 0) {
    GTEST_SKIP() << "Run this permission test as an unprivileged user";
  }
  FailingHandoffStorage first_storage;
  InMemoryFaultStorage second_storage;
  const auto path = (dir_ / "shared_fallback_handoff").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  const auto first_row = unstored_row(path, "FIRST_OWNER");
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &first_storage);
    ASSERT_TRUE(first.prepare_journal_owner());
    ASSERT_TRUE(first.remember_directory(path, true));
    first_storage.handoff_unavailable = true;
    ASSERT_EQ(::chmod(dir_.c_str(), 0555), 0);
    EXPECT_EQ(first.discard_unstored_recording(first_row), RetentionWorker::UnstoredRemoval::kInDoubt);
    ASSERT_EQ(::chmod(dir_.c_str(), 0755), 0);
  }

  const auto journals = fallback_journals_for_path(path);
  ASSERT_EQ(journals.size(), 1u);
  const auto fallback = journals.front();
  ASSERT_TRUE(std::filesystem::is_regular_file(fallback));
  const std::string before = read_file_text(fallback);

  auto second_row = first_row;
  second_row.fault_code = "SECOND_OWNER";
  second_row.recording_id = "second_owner";
  RosbagChangeSet live;
  live.insert.push_back(second_row);
  second_storage.apply_rosbag_changes(live);
  RetentionWorker second(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &second_storage);
  ASSERT_TRUE(second.prepare_journal_owner());
  ASSERT_TRUE(second.remember_directory(path, true));
  EXPECT_EQ(second.discard_unstored_recording(second_row), RetentionWorker::UnstoredRemoval::kInDoubt);
  const std::string after = read_file_text(fallback);
  EXPECT_EQ(after, before) << "the second database altered the first owner's fallback journal";
  EXPECT_TRUE(std::filesystem::exists(path));

  first_storage.handoff_unavailable = false;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &first_storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_FALSE(std::filesystem::exists(fallback));
}

TEST_F(RosbagRetentionStore, FailedFallbackCleanupKeepsPendingCharge) {
  if (::geteuid() == 0) {
    GTEST_SKIP() << "Run this permission test as an unprivileged user";
  }
  FailingHandoffStorage storage;
  const auto path = (dir_ / "fallback_cleanup_failure").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  auto bag = unstored_row(path, "FALLBACK_CLEANUP");
  bag.size_bytes = 1024;
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.prepare_journal_owner());
    ASSERT_TRUE(first.remember_directory(path, true));
    storage.handoff_unavailable = true;
    ASSERT_EQ(::chmod(dir_.c_str(), 0555), 0);
    EXPECT_EQ(first.discard_unstored_recording(bag), RetentionWorker::UnstoredRemoval::kInDoubt);
    ASSERT_EQ(::chmod(dir_.c_str(), 0755), 0);
  }
  storage.handoff_unavailable = false;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  RetentionWorkerTestAccess::before_journal_cleanup_isolation(restarted, [](const std::string &) {
    throw std::runtime_error("journal cleanup interrupted");
  });
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), bag.size_bytes);
  RetentionWorkerTestAccess::before_journal_cleanup_isolation(restarted, {});
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, RemountDuringJournalFinalizationKeepsOriginalCharge) {
  SwapOnJournalOwnerStorage storage;
  const auto root = dir_ / "writer_volume";
  const auto hidden = dir_ / "writer_volume.hidden";
  std::filesystem::create_directory(root);
  const auto path = (root / "bag").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  auto bag = unstored_row(path, "REMOUNT_FINALIZE");
  bag.size_bytes = 1024;
  std::string identity;
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
    ASSERT_TRUE(first.remember_directory(path, true));
    identity = *first.remembered_directory_id(path);
    ASSERT_TRUE(RetentionWorkerTestAccess::publish_journal(first, bag));
  }
  bag.removal_progress = identity;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(bag);
  ASSERT_EQ(storage.apply_rosbag_changes(changes).orphaned_paths.size(), 1u);
  std::filesystem::remove_all(path);
  storage.before_owner = [&]() {
    std::filesystem::rename(root, hidden);
    std::filesystem::create_directory(root);
  };
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  RetentionWorkerTestAccess::finish_removal(restarted,
                                            {path, bag.recording_id, RemovalReason::kRetry, bag.removal_progress});
  ASSERT_EQ(storage.get_pending_rosbag_removals().size(), 1u);
  EXPECT_EQ(storage.get_total_rosbag_storage_bytes(), bag.size_bytes);
  EXPECT_TRUE(std::filesystem::exists(hidden / "bag.ros2_medkit_unstored"));
  std::filesystem::remove(root);
  std::filesystem::rename(hidden, root);
}

TEST_F(RosbagRetentionStore, JournalOwnerInitializesOnceDuringConcurrentFinalization) {
  GatedJournalOwnerStorage storage;
  const auto path = (dir_ / "concurrent_owner").string();
  std::filesystem::create_directory(path);
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &storage);
  ASSERT_TRUE(worker.remember_directory(path));
  const auto progress = "empty:" + *worker.remembered_directory_id(path);
  auto pending = unstored_row(path, "CONCURRENT_OWNER");
  pending.removal_progress = progress;
  RosbagChangeSet changes;
  changes.defer_removal = true;
  changes.pending_insert.push_back(pending);
  ASSERT_EQ(storage.apply_rosbag_changes(changes).orphaned_paths.size(), 1u);
  std::filesystem::remove(path);

  auto preparing = std::async(std::launch::async, [&]() {
    return worker.prepare_journal_owner();
  });
  const bool entered = storage.wait_entered();
  std::promise<void> finalizing_started;
  auto finalizing_started_future = finalizing_started.get_future();
  auto finalizing = std::async(std::launch::async, [&]() {
    finalizing_started.set_value();
    RetentionWorkerTestAccess::finish_removal(worker, {path, pending.recording_id, RemovalReason::kRetry, progress});
  });
  EXPECT_EQ(finalizing_started_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);
  storage.release();
  EXPECT_TRUE(entered);
  EXPECT_TRUE(preparing.get());
  finalizing.get();
  EXPECT_EQ(storage.calls(), 1u);
  EXPECT_TRUE(storage.get_pending_rosbag_removals().empty());
}

TEST_F(RosbagRetentionStore, CleanupSwapKeepsForeignJournal) {
  if (::geteuid() == 0) {
    GTEST_SKIP() << "Run this permission test as an unprivileged user";
  }
  FailingHandoffStorage first_storage;
  InMemoryFaultStorage second_storage;
  const auto path = (dir_ / "journal_cleanup_swap").string();
  std::filesystem::create_directory(path);
  std::ofstream(std::filesystem::path(path) / "data") << "keep";
  const auto first_row = unstored_row(path, "FIRST_SWAP_OWNER");
  {
    RetentionWorker first(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &first_storage);
    ASSERT_TRUE(first.prepare_journal_owner());
    ASSERT_TRUE(first.remember_directory(path, true));
    first_storage.handoff_unavailable = true;
    ASSERT_EQ(::chmod(dir_.c_str(), 0555), 0);
    EXPECT_EQ(first.discard_unstored_recording(first_row), RetentionWorker::UnstoredRemoval::kInDoubt);
    ASSERT_EQ(::chmod(dir_.c_str(), 0755), 0);
  }
  const auto journals = fallback_journals_for_path(path);
  ASSERT_EQ(journals.size(), 1u);
  const auto fallback = journals.front();
  ASSERT_TRUE(std::filesystem::is_regular_file(fallback));

  auto second_row = first_row;
  second_row.fault_code = "SECOND_SWAP_OWNER";
  second_row.recording_id = "second_swap_owner";
  RosbagChangeSet live;
  live.insert.push_back(second_row);
  second_storage.apply_rosbag_changes(live);
  RetentionWorker second(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &second_storage);
  ASSERT_TRUE(second.prepare_journal_owner());
  ASSERT_TRUE(second.remember_directory(path, true));
  const auto adjacent = path + RetentionWorker::kUnstoredJournalSuffix;
  const auto saved = path + ".own_journal_saved";
  bool swapped = false;
  RetentionWorkerTestAccess::before_journal_cleanup_isolation(second, [&](const std::string & checked_path) {
    EXPECT_EQ(checked_path, path);
    std::filesystem::rename(adjacent, saved);
    std::filesystem::copy_file(fallback, adjacent);
    swapped = true;
  });
  EXPECT_EQ(second.discard_unstored_recording(second_row), RetentionWorker::UnstoredRemoval::kInDoubt);
  EXPECT_TRUE(swapped);
  EXPECT_TRUE(std::filesystem::is_regular_file(adjacent)) << "a foreign journal was unlinked after the name swap";
  EXPECT_TRUE(std::filesystem::is_regular_file(fallback));
  EXPECT_TRUE(std::filesystem::exists(path));
  std::filesystem::remove(saved);

  first_storage.handoff_unavailable = false;
  RetentionWorker restarted(test_log_sink(), kLogger, RetentionWorker::Mode::kInline, &first_storage);
  EXPECT_TRUE(restarted.recover_unstored(dir_.string()));
  EXPECT_FALSE(std::filesystem::exists(path));
  EXPECT_FALSE(std::filesystem::exists(fallback));
  EXPECT_FALSE(std::filesystem::exists(adjacent));
}

TEST(RetentionWorker, NoPeriodicJobNoWake) {
  InMemoryFaultStorage storage;
  // The wakes of the worker thread are not observable from outside the process. A second
  // worker's periodic job is the clock the test waits on. The logs outlive the workers.
  RunLog ticks;
  RunLog own;
  RetentionWorker idle(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, &storage);
  RetentionWorker clock(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, &storage);
  clock.set_periodic(std::chrono::seconds(1), [&ticks]() {
    ticks.record();
  });

  sync_with(idle);
  const uint64_t woke = idle.wakes();
  ASSERT_TRUE(ticks.wait_for(2));
  EXPECT_EQ(idle.wakes(), woke) << "the worker woke with no job and no periodic job";

  // After clear_periodic() the worker waits for jobs alone again.
  idle.set_periodic(std::chrono::seconds(1), [&own]() {
    own.record();
  });
  ASSERT_TRUE(own.wait_for(1));
  idle.clear_periodic();
  sync_with(idle);
  const uint64_t cleared = idle.wakes();
  const size_t runs = own.count();
  ASSERT_TRUE(ticks.wait_for(ticks.count() + 2));
  EXPECT_EQ(idle.wakes(), cleared) << "the worker woke after clear_periodic()";
  EXPECT_EQ(own.count(), runs);
}

TEST(RetentionWorker, RequiresStorageBeforeStartingThread) {
  EXPECT_THROW(RetentionWorker(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, nullptr),
               std::invalid_argument);
}

TEST(RetentionWorker, PeriodicJobCoalescesAndStops) {
  InMemoryFaultStorage storage;
  RunLog periodic;
  RunLog ticks;
  RunLog last;
  RetentionWorker worker(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, &storage);
  RetentionWorker clock(test_log_sink(), kLogger, RetentionWorker::Mode::kThread, &storage);
  worker.set_periodic(std::chrono::seconds(1), [&periodic]() {
    periodic.record();
  });

  // A slow job holds the worker over three periods.
  std::promise<void> started;
  std::promise<void> release;
  std::shared_future<void> released = release.get_future().share();
  worker.post("slow", [&started, released]() {
    started.set_value();
    released.wait();
  });
  started.get_future().wait();
  clock.set_periodic(std::chrono::seconds(1), [&ticks]() {
    ticks.record();
  });
  ASSERT_TRUE(ticks.wait_for(3));
  EXPECT_EQ(periodic.count(), 0u);
  release.set_value();

  // The missed periods run once; the next run waits a whole period after it.
  ASSERT_TRUE(periodic.wait_for(2));
  EXPECT_GE(periodic.at(1) - periodic.at(0), std::chrono::seconds(1));

  // drain_and_stop() ends the wait for a far deadline and runs no periodic job.
  worker.set_periodic(std::chrono::seconds(3600), [&last]() {
    last.record();
  });
  auto stopped = std::async(std::launch::async, [&worker]() {
    worker.drain_and_stop();
  });
  ASSERT_EQ(stopped.wait_for(std::chrono::seconds(60)), std::future_status::ready);
  EXPECT_EQ(last.count(), 0u);
}

}  // namespace
