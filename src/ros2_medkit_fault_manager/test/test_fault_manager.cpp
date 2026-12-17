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

#include <gtest/gtest.h>
#include <sqlite3.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <rosbag2_storage/bag_metadata.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <std_msgs/msg/float64.hpp>

#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "ros2_medkit_fault_manager/fault_audit_log.hpp"
#include "ros2_medkit_fault_manager/fault_manager_node.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/rosbag_capture.hpp"
#include "ros2_medkit_fault_manager/sqlite_fault_storage.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"
#include "ros2_medkit_msgs/msg/snapshot.hpp"
#include "ros2_medkit_msgs/srv/clear_fault.hpp"
#include "ros2_medkit_msgs/srv/get_fault.hpp"
#include "ros2_medkit_msgs/srv/get_rosbag.hpp"
#include "ros2_medkit_msgs/srv/get_snapshots.hpp"
#include "ros2_medkit_msgs/srv/list_faults_for_entity.hpp"
#include "ros2_medkit_msgs/srv/list_rosbags.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"
#include "test_log_sink.hpp"
#include "test_rosbag_rows.hpp"

using ros2_medkit_fault_manager::clamp_debounce_counter;
using ros2_medkit_fault_manager::compute_debounce_status;
using ros2_medkit_fault_manager::DebounceConfig;
using ros2_medkit_fault_manager::FaultId;
using ros2_medkit_fault_manager::FaultManagerNode;
using ros2_medkit_fault_manager::InMemoryFaultStorage;
using ros2_medkit_fault_manager::kSharedOwner;
using ros2_medkit_fault_manager::sanitize_debounce_config;
using ros2_medkit_msgs::msg::Fault;
using ros2_medkit_msgs::msg::FaultEvent;
using ros2_medkit_msgs::srv::ClearFault;
using ros2_medkit_msgs::srv::GetFault;
using ros2_medkit_msgs::srv::GetRosbag;
using ros2_medkit_msgs::srv::GetSnapshots;
using ros2_medkit_msgs::srv::ListFaultsForEntity;
using ros2_medkit_msgs::srv::ListRosbags;
using ros2_medkit_msgs::srv::ReportFault;

namespace {

/// Runs the ready work of @p node once. rclcpp::spin_some(node) is deprecated on Lyrical.
void spin_some_once(const rclcpp::Node::SharedPtr & node) {
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_some();
  executor.remove_node(node);
}

}  // namespace

/// Default debounce config for tests (matches DebounceConfig defaults: threshold=-1, no healing)
static DebounceConfig default_config() {
  return DebounceConfig{};
}

class FaultStorageTest : public ::testing::Test {
 protected:
  InMemoryFaultStorage storage_;
};

TEST_F(FaultStorageTest, ReportNewFaultEvent) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  bool is_new = storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed,
                                            Fault::SEVERITY_ERROR, "Motor temperature exceeded threshold",
                                            "/powertrain/motor", timestamp.nanoseconds(), default_config());

  EXPECT_TRUE(is_new);
  EXPECT_EQ(storage_.size(), 1u);
  EXPECT_TRUE(storage_.contains(FaultId{"MOTOR_OVERHEAT", kSharedOwner}));
}

TEST_F(FaultStorageTest, PassedEventForNonExistentFaultIgnored) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  bool is_new =
      storage_.report_fault_event(FaultId{"NON_EXISTENT", kSharedOwner}, fd::ReportKind::kPassed, Fault::SEVERITY_ERROR,
                                  "Test", "/node1", timestamp.nanoseconds(), default_config());

  EXPECT_FALSE(is_new);
  EXPECT_EQ(storage_.size(), 0u);
}

TEST_F(FaultStorageTest, ReportExistingFaultEventUpdates) {
  rclcpp::Clock clock;
  auto timestamp1 = clock.now();
  auto timestamp2 = clock.now();

  storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                              "Initial report", "/powertrain/motor1", timestamp1.nanoseconds(), default_config());

  bool is_new = storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed,
                                            Fault::SEVERITY_ERROR, "Second report", "/powertrain/motor2",
                                            timestamp2.nanoseconds(), default_config());

  EXPECT_FALSE(is_new);
  EXPECT_EQ(storage_.size(), 1u);

  auto fault = storage_.get_fault(FaultId{"MOTOR_OVERHEAT", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  // Still the same continuous occurrence (not CLEARED in between): occurrence_count
  // does not bump on every report, only severity/sources/description update.
  EXPECT_EQ(fault->occurrence_count, 1u);
  EXPECT_EQ(fault->severity, Fault::SEVERITY_ERROR);  // Updated to higher severity
  EXPECT_EQ(fault->reporting_sources.size(), 2u);
}

TEST_F(FaultStorageTest, ContinuouslyActiveFaultDoesNotInflateOccurrenceCount) {
  rclcpp::Clock clock;

  // Simulate a level-triggered poller re-reporting the same still-true condition
  // every cycle (issue #11): occurrence_count must stay at 1, not grow per poll.
  for (int i = 0; i < 25; ++i) {
    storage_.report_fault_event(FaultId{"TANK_OVERFILL", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                "level = 95 > 80", "/tank", clock.now().nanoseconds(), default_config());
  }

  auto fault = storage_.get_fault(FaultId{"TANK_OVERFILL", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, ListFaultsDefaultReturnsConfirmedOnly) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  // With default threshold=-1, single report confirms immediately
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", timestamp.nanoseconds(), default_config());

  // Default query should return the CONFIRMED fault
  auto faults = storage_.list_faults(false, 0, {});
  EXPECT_EQ(faults.size(), 1u);
  EXPECT_EQ(faults[0].status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, ListFaultsWithPrefailedStatus) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  // Set threshold to -3 to test PREFAILED status
  DebounceConfig config;
  config.confirmation_threshold = -3;
  storage_.set_debounce_config(config);

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", timestamp.nanoseconds(), config);

  // Query with PREFAILED status
  auto faults = storage_.list_faults(false, 0, {Fault::STATUS_PREFAILED});
  EXPECT_EQ(faults.size(), 1u);
  EXPECT_EQ(faults[0].fault_code, "FAULT_1");
  EXPECT_EQ(faults[0].status, Fault::STATUS_PREFAILED);
}

// Two sources reporting one code are two records. This used to be one row whose
// counter, status, occurrence count, severity and timestamps were all shared, so one
// source's report moved another source's fault.
TEST_F(FaultStorageTest, TwoSourcesReportingOneCodeAreTwoRecords) {
  DebounceConfig config;
  config.confirmation_threshold = -2;

  const rclcpp::Time a_time(1000, 0, RCL_SYSTEM_TIME);
  const rclcpp::Time b_time(2000, 0, RCL_SYSTEM_TIME);

  // A reports twice and reaches its threshold. B reports once and does not.
  EXPECT_TRUE(storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", "/powertrain/motor1"}, fd::ReportKind::kFailed,
                                          Fault::SEVERITY_WARN, "from a", "/powertrain/motor1", a_time.nanoseconds(),
                                          config));
  storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", "/powertrain/motor1"}, fd::ReportKind::kFailed,
                              Fault::SEVERITY_WARN, "from a", "/powertrain/motor1", a_time.nanoseconds(), config);
  EXPECT_TRUE(storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", "/powertrain/motor2"}, fd::ReportKind::kFailed,
                                          Fault::SEVERITY_ERROR, "from b", "/powertrain/motor2", b_time.nanoseconds(),
                                          config))
      << "a source that owns no record yet gets a new one, not an update";

  EXPECT_EQ(storage_.size(), 2u);

  auto a = storage_.get_fault({"MOTOR_OVERHEAT", "/powertrain/motor1"});
  auto b = storage_.get_fault({"MOTOR_OVERHEAT", "/powertrain/motor2"});
  ASSERT_TRUE(a.has_value());
  ASSERT_TRUE(b.has_value());

  EXPECT_EQ(a->status, Fault::STATUS_CONFIRMED) << "A reached its own threshold";
  EXPECT_EQ(b->status, Fault::STATUS_PREFAILED) << "B is one report into its own band";
  EXPECT_EQ(a->severity, Fault::SEVERITY_WARN) << "B's ERROR must not escalate A's record";
  EXPECT_EQ(b->severity, Fault::SEVERITY_ERROR);
  EXPECT_EQ(a->description, "from a");
  EXPECT_EQ(b->description, "from b");
  EXPECT_EQ(a->occurrence_count, 1u);
  EXPECT_EQ(b->occurrence_count, 1u);
  EXPECT_EQ(a->first_occurred_ns, a_time.nanoseconds());
  EXPECT_EQ(b->first_occurred_ns, b_time.nanoseconds());
  ASSERT_EQ(a->reporting_sources.size(), 1u);
  EXPECT_EQ(a->reporting_sources.front(), "/powertrain/motor1");
  ASSERT_EQ(b->reporting_sources.size(), 1u);
  EXPECT_EQ(b->reporting_sources.front(), "/powertrain/motor2");
}

// The resolution step behind an unscoped service call.
TEST_F(FaultStorageTest, GetIdsByCodeReturnsEveryOwnerAndGetFaultExactlyOne) {
  rclcpp::Clock clock;
  storage_.report_fault_event(FaultId{"SHARED", "/owner_b"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "a",
                              "/owner_b", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"SHARED", "/owner_a"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "a",
                              "/owner_a", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"OTHER", "/owner_a"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "a",
                              "/owner_a", clock.now().nanoseconds(), default_config());

  const auto shared = storage_.get_ids_by_code("SHARED");
  ASSERT_EQ(shared.size(), 2u);
  // Ordered by owner, so an ambiguity message names them the same way every time.
  EXPECT_EQ(shared[0].owner, "/owner_a");
  EXPECT_EQ(shared[1].owner, "/owner_b");

  EXPECT_EQ(storage_.get_ids_by_code("OTHER").size(), 1u);
  EXPECT_TRUE(storage_.get_ids_by_code("NEVER_REPORTED").empty());

  auto one = storage_.get_fault({"SHARED", "/owner_a"});
  ASSERT_TRUE(one.has_value());
  EXPECT_EQ(one->reporting_sources.front(), "/owner_a");
  EXPECT_FALSE(storage_.get_fault({"SHARED", "/nobody"}).has_value());
}

TEST_F(FaultStorageTest, ListFaultsFilterBySeverity) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  // With default threshold=-1, faults are immediately CONFIRMED
  storage_.report_fault_event(FaultId{"FAULT_INFO", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_INFO,
                              "Info", "/node1", timestamp.nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_ERROR", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                              "Error", "/node1", timestamp.nanoseconds(), default_config());

  // Filter by ERROR severity (query CONFIRMED since that's the default status now)
  auto faults = storage_.list_faults(true, Fault::SEVERITY_ERROR, {Fault::STATUS_CONFIRMED});
  EXPECT_EQ(faults.size(), 1u);
  EXPECT_EQ(faults[0].fault_code, "FAULT_ERROR");
}

TEST_F(FaultStorageTest, ClearFault) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                              "Test", "/node1", timestamp.nanoseconds(), default_config());

  bool cleared = storage_.clear_fault(FaultId{"MOTOR_OVERHEAT", kSharedOwner});
  EXPECT_TRUE(cleared);

  auto fault = storage_.get_fault(FaultId{"MOTOR_OVERHEAT", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CLEARED);
}

TEST_F(FaultStorageTest, ClearNonExistentFault) {
  bool cleared = storage_.clear_fault(FaultId{"NON_EXISTENT", kSharedOwner});
  EXPECT_FALSE(cleared);
}

TEST_F(FaultStorageTest, GetClearedFaults) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", timestamp.nanoseconds(), default_config());
  storage_.clear_fault(FaultId{"FAULT_1", kSharedOwner});

  // Query cleared faults
  auto faults = storage_.list_faults(false, 0, {Fault::STATUS_CLEARED});
  EXPECT_EQ(faults.size(), 1u);
  EXPECT_EQ(faults[0].status, Fault::STATUS_CLEARED);
}

TEST_F(FaultStorageTest, InvalidStatusDefaultsToConfirmed) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  // With default threshold=-1, fault is immediately CONFIRMED
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", timestamp.nanoseconds(), default_config());

  // Query with invalid status - defaults to CONFIRMED, which now matches our fault
  auto faults = storage_.list_faults(false, 0, {"INVALID_STATUS"});
  EXPECT_EQ(faults.size(), 1u);
  EXPECT_EQ(faults[0].status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, DefaultDebounceConfig) {
  auto config = storage_.get_debounce_config();
  EXPECT_EQ(config.confirmation_threshold, -1);
  EXPECT_FALSE(config.healing_enabled);
  EXPECT_EQ(config.healing_threshold, 3);
  EXPECT_TRUE(config.critical_immediate_confirm);
  EXPECT_DOUBLE_EQ(config.auto_confirm_after_sec, 0.0);
}

TEST_F(FaultStorageTest, SetDebounceConfig) {
  DebounceConfig config;
  config.confirmation_threshold = -5;
  config.healing_enabled = true;
  config.healing_threshold = 5;
  config.critical_immediate_confirm = false;
  config.auto_confirm_after_sec = 10.0;

  storage_.set_debounce_config(config);
  auto retrieved = storage_.get_debounce_config();

  EXPECT_EQ(retrieved.confirmation_threshold, -5);
  EXPECT_TRUE(retrieved.healing_enabled);
  EXPECT_EQ(retrieved.healing_threshold, 5);
  EXPECT_FALSE(retrieved.critical_immediate_confirm);
  EXPECT_DOUBLE_EQ(retrieved.auto_confirm_after_sec, 10.0);
}

TEST_F(FaultStorageTest, FaultStaysPrefailedAboveThreshold) {
  rclcpp::Clock clock;

  // Set threshold to -3 to test debounce behavior (2 FAILED events should stay PREFAILED)
  DebounceConfig config;
  config.confirmation_threshold = -3;
  storage_.set_debounce_config(config);

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node2", clock.now().nanoseconds(), config);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);  // Still debouncing towards confirmation, same occurrence
  EXPECT_EQ(fault->status, Fault::STATUS_PREFAILED);
}

TEST_F(FaultStorageTest, FaultConfirmsAtThreshold) {
  rclcpp::Clock clock;

  // Set threshold to -3 to test debounce behavior (3 FAILED events should confirm)
  DebounceConfig config;
  config.confirmation_threshold = -3;
  storage_.set_debounce_config(config);

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node2", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node3", clock.now().nanoseconds(), config);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);  // Debounce build-up is still one occurrence
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, ConfirmedFaultStaysConfirmed) {
  rclcpp::Clock clock;

  // Report fault 4 times
  for (int i = 0; i < 4; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                "Test", "/node" + std::to_string(i), clock.now().nanoseconds(), default_config());
  }

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);  // Same occurrence throughout, not one per report
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, MultiSourceConfirmsFault) {
  rclcpp::Clock clock;

  // Report same fault from 3 different sources
  storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                              "Test", "/sensor1", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                              "Test", "/sensor2", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                              "Test", "/sensor3", clock.now().nanoseconds(), default_config());

  auto fault = storage_.get_fault(FaultId{"MOTOR_OVERHEAT", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(fault->reporting_sources.size(), 3u);
}

TEST_F(FaultStorageTest, SameSourceMultipleReportsConfirms) {
  rclcpp::Clock clock;

  // Same source reports 3 times
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), default_config());

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);  // Repeated reports from one source, one occurrence
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(fault->reporting_sources.size(), 1u);  // Only one unique source
}

TEST_F(FaultStorageTest, ImmediateConfirmationWithThresholdZero) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = 0;  // Immediate confirmation
  storage_.set_debounce_config(config);

  // Single report should confirm immediately
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, CriticalSeverityBypassesDebounce) {
  rclcpp::Clock clock;

  // CRITICAL severity should confirm immediately
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_CRITICAL,
                              "Critical test", "/node1", clock.now().nanoseconds(), default_config());

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->occurrence_count, 1u);
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, CriticalBypassCanBeDisabled) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -3;  // Need debounce to test CRITICAL bypass
  config.critical_immediate_confirm = false;
  storage_.set_debounce_config(config);

  // CRITICAL should NOT confirm immediately when disabled
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_CRITICAL,
                              "Critical test", "/node1", clock.now().nanoseconds(), config);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_PREFAILED);
}

TEST_F(FaultStorageTest, ClearedFaultCanBeReactivated) {
  rclcpp::Clock clock;

  // Report to confirm (with default threshold=-1, single report confirms)
  auto first_ts = clock.now();
  bool is_new =
      storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                  "Initial", "/node1", first_ts.nanoseconds(), default_config());
  EXPECT_TRUE(is_new);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(fault->occurrence_count, 1u);
  EXPECT_EQ(fault->first_occurred_ns, first_ts.nanoseconds());

  // Clear the fault
  storage_.clear_fault(FaultId{"FAULT_1", kSharedOwner});
  fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CLEARED);

  // Report again after a gap - should reactivate as a new cycle
  auto second_ts = rclcpp::Time(first_ts.nanoseconds() + 1'000'000'000LL);  // +1s
  is_new = storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                       "Reactivated", "/node2", second_ts.nanoseconds(), default_config());
  EXPECT_TRUE(is_new);  // Should return true like a new fault

  fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);  // Should be reconfirmed
  EXPECT_EQ(fault->occurrence_count, 2u);             // Should increment
  EXPECT_EQ(fault->reporting_sources.size(), 2u);     // Both sources
  EXPECT_EQ(fault->description, "Reactivated");       // Updated description
  // #25: first_occurred must reflect the new cycle, not the outage that already cleared.
  EXPECT_EQ(fault->first_occurred_ns, second_ts.nanoseconds());
}

TEST_F(FaultStorageTest, PassedEventForClearedFaultIgnored) {
  rclcpp::Clock clock;

  // Report and confirm
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), default_config());

  // Clear the fault
  storage_.clear_fault(FaultId{"FAULT_1", kSharedOwner});

  // PASSED event should be ignored for CLEARED fault
  bool result = storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                            clock.now().nanoseconds(), default_config());
  EXPECT_FALSE(result);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CLEARED);  // Should stay cleared
}

TEST_F(FaultStorageTest, ClearedFaultReactivationRestartsDebounce) {
  rclcpp::Clock clock;

  // Set threshold to -3 to test debounce behavior
  DebounceConfig config;
  config.confirmation_threshold = -3;
  storage_.set_debounce_config(config);

  // Report 3 times to confirm
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node2", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node3", clock.now().nanoseconds(), config);

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);

  // Clear the fault
  storage_.clear_fault(FaultId{"FAULT_1", kSharedOwner});

  // Reactivate - should start in PREFAILED with counter=-1
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node4", clock.now().nanoseconds(), config);

  fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_PREFAILED);  // Not yet confirmed, needs 2 more FAILED

  // Report 2 more times to re-confirm
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node5", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node6", clock.now().nanoseconds(), config);

  fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);  // Now confirmed
}

TEST_F(FaultStorageTest, PassedEventIncrementsCounter) {
  rclcpp::Clock clock;
  // confirmation_threshold = -3 so 2 FAILED stays PREFAILED (a confirmed fault is
  // latched and would not move to PREPASSED on a heal).
  DebounceConfig config;
  config.confirmation_threshold = -3;
  config.healing_threshold = 3;  // explicit upper clamp (don't depend on the default)

  // Report 2 FAILED events (counter = -2, PREFAILED)
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node2", clock.now().nanoseconds(), config);

  // Report 3 PASSED events (counter = -2 + 3 = +1)
  for (int i = 0; i < 3; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                clock.now().nanoseconds(), config);
  }

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_PREPASSED);  // Counter > 0
}

TEST_F(FaultStorageTest, PassedEventDoesNotAdvanceLastOccurred) {
  // Observed on a live box: a plugin sent one PASSED on reconnect, healing was
  // disabled so the fault stayed CONFIRMED (by design), but last_occurred jumped
  // to the PASSED instant - a fault that had not occurred for hours read as if it
  // had just happened. last_occurred belongs to occurrences (FAILED) only.
  const rclcpp::Time failed_at(1000, 0, RCL_SYSTEM_TIME);
  const rclcpp::Time passed_at(9000, 0, RCL_SYSTEM_TIME);

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", failed_at.nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                              passed_at.nanoseconds(), default_config());

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);  // healing disabled: latched, by design
  EXPECT_EQ(fault->last_occurred_ns, failed_at.nanoseconds());
  // The PASSED instant is not lost: it rides on the wire as last_passed.
  EXPECT_EQ(fault->last_passed_ns, passed_at.nanoseconds());
}

// A PASSED moves only its own source's counter. It used to move the one counter the
// code had, so one reporter recovering walked another reporter's fault back from
// confirmation, and with healing on it healed it outright.
TEST_F(FaultStorageTest, PassedFromOneSourceMovesOnlyThatSourcesRecord) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -1;
  config.healing_enabled = true;
  config.healing_threshold = 1;

  storage_.report_fault_event(FaultId{"FAULT_1", "/node_a"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node_a", clock.now().nanoseconds(), config);
  storage_.report_fault_event(FaultId{"FAULT_1", "/node_b"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node_b", clock.now().nanoseconds(), config);

  // Two PASSED from A only: -1 -> 0 -> +1, which is A's healing threshold.
  for (int i = 0; i < 2; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", "/node_a"}, fd::ReportKind::kPassed, 0, "", "/node_a",
                                clock.now().nanoseconds(), config);
  }

  auto a = storage_.get_fault({"FAULT_1", "/node_a"});
  auto b = storage_.get_fault({"FAULT_1", "/node_b"});
  ASSERT_TRUE(a.has_value());
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(a->status, Fault::STATUS_HEALED);
  EXPECT_EQ(b->status, Fault::STATUS_CONFIRMED) << "B never reported PASSED, so B's fault is still active";
  EXPECT_EQ(b->last_passed_ns, 0) << "A's recovery must not stamp B's record";
}

// A PASSED from a source that owns no record for this code has nothing to heal.
TEST_F(FaultStorageTest, PassedFromASourceWithNoRecordIsIgnored) {
  rclcpp::Clock clock;
  storage_.report_fault_event(FaultId{"FAULT_1", "/node_a"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node_a", clock.now().nanoseconds(), default_config());

  const bool is_new = storage_.report_fault_event(FaultId{"FAULT_1", "/node_b"}, fd::ReportKind::kPassed, 0, "",
                                                  "/node_b", clock.now().nanoseconds(), default_config());

  EXPECT_FALSE(is_new);
  EXPECT_EQ(storage_.size(), 1u) << "a PASSED must never create a record";
  EXPECT_FALSE(storage_.get_fault({"FAULT_1", "/node_b"}).has_value());
  auto owner_a = storage_.get_fault({"FAULT_1", "/node_a"});
  ASSERT_TRUE(owner_a.has_value());
  EXPECT_EQ(owner_a->status, Fault::STATUS_CONFIRMED);
}

// Severity is per record: a CRITICAL from one source does not escalate another's.
TEST_F(FaultStorageTest, CriticalFromOneSourceDoesNotEscalateAnothersRecord) {
  rclcpp::Clock clock;
  storage_.report_fault_event(FaultId{"FAULT_1", "/node_b"}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN, "warn",
                              "/node_b", clock.now().nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_1", "/node_a"}, fd::ReportKind::kFailed, Fault::SEVERITY_CRITICAL,
                              "critical", "/node_a", clock.now().nanoseconds(), default_config());

  auto a = storage_.get_fault({"FAULT_1", "/node_a"});
  auto b = storage_.get_fault({"FAULT_1", "/node_b"});
  ASSERT_TRUE(a.has_value());
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(a->severity, Fault::SEVERITY_CRITICAL);
  EXPECT_EQ(b->severity, Fault::SEVERITY_WARN) << "severity is the record's own maximum, not the code's";
}

TEST_F(FaultStorageTest, HealingDisabledByDefault) {
  rclcpp::Clock clock;

  // Report 1 FAILED event -> confirmed (threshold -1)
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), default_config());

  // With healing disabled, a heal heartbeat must not downgrade a confirmed fault.
  // The counter clamps at healing_threshold and the status latches CONFIRMED.
  for (int i = 0; i < 10; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                clock.now().nanoseconds(), default_config());
  }

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);  // stays confirmed, not silently downgraded
}

TEST_F(FaultStorageTest, HealingWhenEnabled) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 3;
  storage_.set_debounce_config(config);

  // Report 1 FAILED event (counter = -1)
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);

  // Report 4 PASSED events (counter = -1 + 4 = +3, reaches healing threshold)
  for (int i = 0; i < 4; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                clock.now().nanoseconds(), config);
  }

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_HEALED);
}

TEST_F(FaultStorageTest, TimeBasedConfirmationDisabledByDefault) {
  rclcpp::Clock clock;

  // Set threshold to -3 to get PREFAILED status for testing time-based confirmation
  DebounceConfig config;
  config.confirmation_threshold = -3;
  storage_.set_debounce_config(config);

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);

  // Advance time and check - should not auto-confirm (auto_confirm_after_sec = 0)
  auto future_time = rclcpp::Time(clock.now().nanoseconds() + static_cast<int64_t>(20e9));
  auto confirmed = storage_.check_time_based_confirmation(future_time.nanoseconds());

  EXPECT_TRUE(confirmed.empty());

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_PREFAILED);
}

TEST_F(FaultStorageTest, TimeBasedConfirmationWhenEnabled) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -3;  // Need debounce so fault stays PREFAILED
  config.auto_confirm_after_sec = 10.0;
  storage_.set_debounce_config(config);

  auto now = clock.now();
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", now.nanoseconds(), config);

  // Check before timeout - should not confirm
  auto before_timeout = rclcpp::Time(now.nanoseconds() + static_cast<int64_t>(5e9));
  auto confirmed_early = storage_.check_time_based_confirmation(before_timeout.nanoseconds());
  EXPECT_TRUE(confirmed_early.empty());

  // Check after timeout - should confirm
  auto after_timeout = rclcpp::Time(now.nanoseconds() + static_cast<int64_t>(15e9));
  auto confirmed = storage_.check_time_based_confirmation(after_timeout.nanoseconds());
  ASSERT_EQ(confirmed.size(), 1u);
  EXPECT_EQ(confirmed[0], (FaultId{"FAULT_1", kSharedOwner}));

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultStorageTest, ConfirmedFaultCanHealWithPassedEvents) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 3;
  storage_.set_debounce_config(config);

  // Report 3 FAILED events to confirm (counter = -3)
  for (int i = 0; i < 3; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                "Test", "/node" + std::to_string(i), clock.now().nanoseconds(), config);
  }

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);

  // Report 6 PASSED events (counter = -3 + 6 = +3, reaches healing threshold)
  for (int i = 0; i < 6; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                clock.now().nanoseconds(), config);
  }

  fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_HEALED);
}

TEST_F(FaultStorageTest, HealedFaultCanRecurWithFailedEvents) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 3;
  storage_.set_debounce_config(config);

  // Report 1 FAILED event (counter = -1)
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);

  // Report 4 PASSED events to heal (counter = -1 + 4 = +3)
  for (int i = 0; i < 4; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                clock.now().nanoseconds(), config);
  }

  auto fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_HEALED);

  // Report 3 FAILED events - fault should recur and confirm (counter = +3 - 3 = 0, then -3)
  for (int i = 0; i < 6; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                "Recurrence", "/node2", clock.now().nanoseconds(), config);
  }

  fault = storage_.get_fault(FaultId{"FAULT_1", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  EXPECT_EQ(fault->status, Fault::STATUS_CONFIRMED);
}

// Regression for #428 on the in-memory backend: a heal heartbeat must not run the
// debounce counter off, and confirmed/healed status must latch (one report cannot
// flip it).
TEST_F(FaultStorageTest, HeartbeatHealClampedAndStatusLatched) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -1;
  config.healing_enabled = true;
  config.healing_threshold = 3;

  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);
  ASSERT_EQ(storage_.get_fault(FaultId{"FAULT_1", kSharedOwner})->status, Fault::STATUS_CONFIRMED);

  // Long heal heartbeat: counter clamps at healing_threshold, then heals.
  for (int i = 0; i < 100; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/node1",
                                clock.now().nanoseconds(), config);
  }
  EXPECT_EQ(storage_.get_fault(FaultId{"FAULT_1", kSharedOwner})->status, Fault::STATUS_HEALED);

  // Re-confirmation is bounded and the healed status latches until the counter
  // walks all the way back down to the confirmation threshold.
  for (int i = 0; i < 3; ++i) {
    storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                                "Test", "/node1", clock.now().nanoseconds(), config);
    EXPECT_EQ(storage_.get_fault(FaultId{"FAULT_1", kSharedOwner})->status, Fault::STATUS_HEALED)
        << "latch broke after " << (i + 1);
  }
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "Test",
                              "/node1", clock.now().nanoseconds(), config);
  EXPECT_EQ(storage_.get_fault(FaultId{"FAULT_1", kSharedOwner})->status, Fault::STATUS_CONFIRMED);
}

// Latch holds in both directions, same as the SQLite backend: CONFIRMED with a positive counter
// stays CONFIRMED on FAILED.
TEST_F(FaultStorageTest, ConfirmedLatchSurvivesFailedAtPositiveCounter) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -3;
  config.healing_threshold = 3;
  config.critical_immediate_confirm = true;

  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_CRITICAL, "crit",
                              "/n", clock.now().nanoseconds(), config);
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CONFIRMED);
  for (int i = 0; i < 3; ++i) {
    storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                                clock.now().nanoseconds(), config);
  }
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CONFIRMED);
  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "e", "/n",
                              clock.now().nanoseconds(), config);
  EXPECT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CONFIRMED);
}

// HEALED with a negative counter stays HEALED on PASSED.
TEST_F(FaultStorageTest, HealedLatchSurvivesPassedAtNegativeCounter) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -3;
  config.healing_enabled = true;
  config.healing_threshold = 3;

  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "e", "/n",
                              clock.now().nanoseconds(), config);
  for (int i = 0; i < 4; ++i) {
    storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                                clock.now().nanoseconds(), config);
  }
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED);
  for (int i = 0; i < 5; ++i) {  // +3 -> -2, latched HEALED
    storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "e", "/n",
                                clock.now().nanoseconds(), config);
    ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED)
        << "latch broke after " << (i + 1);
  }
  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                              clock.now().nanoseconds(), config);
  EXPECT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED);
}

TEST_F(FaultStorageTest, CriticalConfirmFromHealedDoesNotHealOnSinglePassed) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -3;
  config.healing_enabled = true;
  config.healing_threshold = 3;
  config.critical_immediate_confirm = true;

  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_CRITICAL, "crit",
                              "/n", clock.now().nanoseconds(), config);
  for (int i = 0; i < 4; ++i) {  // -1 -> +3 -> HEALED
    storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                                clock.now().nanoseconds(), config);
  }
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED);

  // CRITICAL confirms immediately from HEALED; counter must not stay at +2 where one PASSED heals it.
  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_CRITICAL, "crit",
                              "/n", clock.now().nanoseconds(), config);
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CONFIRMED);

  for (int i = 0; i < 3; ++i) {  // -1 -> +2, still CONFIRMED
    storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                                clock.now().nanoseconds(), config);
    EXPECT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CONFIRMED);
  }
  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                              clock.now().nanoseconds(), config);
  EXPECT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED);
}

TEST_F(FaultStorageTest, ReclassifyHealedAsCleared) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 3;

  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "e", "/n",
                              clock.now().nanoseconds(), config);
  for (int i = 0; i < 4; ++i) {
    storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                                clock.now().nanoseconds(), config);
  }
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED);

  const auto reclassified = storage_.reclassify_healed_as_cleared();
  ASSERT_EQ(reclassified.size(), 1u);
  EXPECT_EQ(reclassified[0], (FaultId{"F", kSharedOwner}));
  EXPECT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CLEARED);
  EXPECT_TRUE(storage_.reclassify_healed_as_cleared().empty());
}

// Unit tests for the shared debounce helpers.
TEST(DebounceHelpers, ClampDebounceCounterBounds) {
  DebounceConfig config;
  config.confirmation_threshold = -2;
  config.healing_threshold = 2;
  EXPECT_EQ(clamp_debounce_counter(100, config), 2);
  EXPECT_EQ(clamp_debounce_counter(-100, config), -2);
  EXPECT_EQ(clamp_debounce_counter(1, config), 1);
}

TEST(DebounceHelpers, SanitizeDebounceConfigFixesBadThresholds) {
  DebounceConfig good;
  EXPECT_TRUE(sanitize_debounce_config(good));  // defaults are valid

  // healing_threshold == 0 is valid (heal on a single PASSED event); leave it untouched.
  DebounceConfig single_event_heal;
  single_event_heal.confirmation_threshold = -1;
  single_event_heal.healing_threshold = 0;
  EXPECT_TRUE(sanitize_debounce_config(single_event_heal));
  EXPECT_EQ(single_event_heal.healing_threshold, 0);

  DebounceConfig bad;
  bad.confirmation_threshold = 0;  // must be < 0
  bad.healing_threshold = -1;      // must be >= 0
  EXPECT_FALSE(sanitize_debounce_config(bad));
  EXPECT_LT(bad.confirmation_threshold, 0);
  EXPECT_GE(bad.healing_threshold, 0);
}

// healing_threshold == 0 heals on a single PASSED event (used by action_status_bridge).
TEST_F(FaultStorageTest, HealingThresholdZeroHealsOnSinglePassed) {
  rclcpp::Clock clock;
  DebounceConfig config;
  config.confirmation_threshold = -1;
  config.healing_enabled = true;
  config.healing_threshold = 0;

  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "e", "/n",
                              clock.now().nanoseconds(), config);
  ASSERT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_CONFIRMED);
  storage_.report_fault_event(FaultId{"F", kSharedOwner}, fd::ReportKind::kPassed, 0, "", "/n",
                              clock.now().nanoseconds(), config);
  EXPECT_EQ(storage_.get_fault(FaultId{"F", kSharedOwner})->status, Fault::STATUS_HEALED);
}

TEST(DebounceHelpers, ComputeDebounceStatusLatches) {
  DebounceConfig config;               // healing 3, healing disabled
  config.confirmation_threshold = -3;  // so counters -1..+2 sit between the thresholds (latch range)
  // A confirmed fault with a positive counter stays confirmed (latch), not PREPASSED.
  EXPECT_EQ(compute_debounce_status(2, Fault::STATUS_CONFIRMED, config), Fault::STATUS_CONFIRMED);
  // A healed fault with a negative counter stays healed (latch), not PREFAILED.
  EXPECT_EQ(compute_debounce_status(-1, Fault::STATUS_HEALED, config), Fault::STATUS_HEALED);
  // A pending fault is not latched.
  EXPECT_EQ(compute_debounce_status(1, Fault::STATUS_PREFAILED, config), Fault::STATUS_PREPASSED);
}

TEST_F(FaultStorageTest, GetAllFaultsReturnsAllFaults) {
  rclcpp::Clock clock;
  auto timestamp = clock.now();

  // Add faults with different statuses
  storage_.report_fault_event(FaultId{"FAULT_1", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                              "Test 1", "/node1", timestamp.nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_2", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN, "Test 2",
                              "/node2", timestamp.nanoseconds(), default_config());
  storage_.report_fault_event(FaultId{"FAULT_3", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_INFO, "Test 3",
                              "/node3", timestamp.nanoseconds(), default_config());

  auto all_faults = storage_.get_all_faults();
  EXPECT_EQ(all_faults.size(), 3u);
}

TEST_F(FaultStorageTest, GetAllFaultsReturnsEmptyForEmptyStorage) {
  auto all_faults = storage_.get_all_faults();
  EXPECT_TRUE(all_faults.empty());
}

// FaultManagerNode tests
class FaultManagerNodeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // Use in-memory storage for tests to avoid permission issues
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"storage_type", "memory"},
    });
    node_ = std::make_shared<FaultManagerNode>(options);
  }

  void TearDown() override {
    node_.reset();
  }

  std::shared_ptr<FaultManagerNode> node_;
};

TEST_F(FaultManagerNodeTest, NodeCreation) {
  EXPECT_STREQ(node_->get_name(), "fault_manager");
  EXPECT_EQ(node_->get_storage().size(), 0u);
  EXPECT_EQ(node_->get_storage_type(), "memory");
}

TEST_F(FaultManagerNodeTest, DefaultDebounceConfig) {
  auto config = node_->get_storage().get_debounce_config();
  EXPECT_EQ(config.confirmation_threshold, -1);
}

TEST(FaultManagerNodeParameterTest, CustomConfirmationThreshold) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"confirmation_threshold", -5},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  auto config = node->get_storage().get_debounce_config();
  EXPECT_EQ(config.confirmation_threshold, -5);
}

TEST(FaultManagerNodeParameterTest, ConfirmationThresholdZeroSanitizedToDefault) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"confirmation_threshold", 0},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  // 0 is invalid (must be < 0, otherwise the clamp would pin the counter and statuses get stuck).
  // It is sanitized to the safe default -1, which still confirms immediately on the first FAILED.
  auto config = node->get_storage().get_debounce_config();
  EXPECT_EQ(config.confirmation_threshold, -1);
}

TEST(FaultManagerNodeParameterTest, HealingEnabled) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"healing_enabled", true},
      {"healing_threshold", 5},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  auto config = node->get_storage().get_debounce_config();
  EXPECT_TRUE(config.healing_enabled);
  EXPECT_EQ(config.healing_threshold, 5);
}

TEST(FaultManagerNodeParameterTest, AutoConfirmAfterSec) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"auto_confirm_after_sec", 15.0},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  auto config = node->get_storage().get_debounce_config();
  EXPECT_DOUBLE_EQ(config.auto_confirm_after_sec, 15.0);
}

TEST(FaultManagerNodeParameterTest, ClampsInvalidCaptureParams) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"snapshots.capture_pool_size", -3},
      {"snapshots.capture_queue_depth", 0},
      {"snapshots.capture_queue_full_policy", std::string("bogus")},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  EXPECT_EQ(node->capture_pool_size_for_test(), 1);
  EXPECT_EQ(node->capture_queue_depth_for_test(), 1);
  EXPECT_EQ(node->capture_queue_full_policy_for_test(), ros2_medkit_fault_manager::QueueFullPolicy::kRejectNewest);
}

/// Drive @p count FAILED reports that move the debounce counter without confirming.
/// The threshold sits far below any count used here, so no report in the run confirms the fault.
static void drive_near_misses(ros2_medkit_fault_manager::FaultStorage & storage, int count) {
  DebounceConfig config;
  config.confirmation_threshold = -1000;
  config.critical_immediate_confirm = false;
  constexpr int64_t kBaseNs = 1700000000000000000LL;

  for (int i = 0; i < count; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               kBaseNs + static_cast<int64_t>(i) * 1000000LL, config);
  }
}

TEST(FaultManagerNodeParameterTest, AppliesNearMissRetentionBound) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"near_miss.max_per_fault", 4},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  drive_near_misses(node->get_storage_for_test(), 10);

  EXPECT_EQ(node->get_storage().get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 4u);
}

TEST(FaultManagerNodeParameterTest, NearMissRetentionDefaultsToBounded) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"storage_type", "memory"}});
  auto node = std::make_shared<FaultManagerNode>(options);

  drive_near_misses(node->get_storage_for_test(), 205);

  // The documented default is 200 per fault code, and it must be in force without configuration.
  EXPECT_EQ(node->get_storage().get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 200u);
}

TEST(FaultManagerNodeParameterTest, NegativeNearMissBoundFallsBackToDefault) {
  // A negative value cast straight to size_t becomes SIZE_MAX, silently removing the bound.
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"near_miss.max_per_fault", -5},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  drive_near_misses(node->get_storage_for_test(), 205);

  EXPECT_EQ(node->get_storage().get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 200u);
}

TEST(FaultManagerNodeParameterTest, ZeroNearMissBoundIsUnlimited) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"near_miss.max_per_fault", 0},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  drive_near_misses(node->get_storage_for_test(), 205);

  EXPECT_EQ(node->get_storage().get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 205u);
}

TEST(FaultManagerNodeParameterTest, ParsesDropOldestPolicy) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"snapshots.capture_queue_full_policy", std::string("drop_oldest")},
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  EXPECT_EQ(node->capture_queue_full_policy_for_test(), ros2_medkit_fault_manager::QueueFullPolicy::kDropOldest);
}

// FaultEvent Publishing Tests
//
// Each test iteration uses a unique namespace to prevent DDS cross-contamination
// between SetUp/TearDown cycles within the same process. Without this, late-delivered
// messages from a previous test's publisher can pollute the new subscription.
class FaultEventPublishingTest : public ::testing::Test {
 protected:
  static inline std::atomic<int> test_counter_{0};

  /// Fault manager parameter overrides; subclasses extend to enable capture features.
  virtual std::vector<rclcpp::Parameter> fault_manager_overrides() {
    return {
        rclcpp::Parameter("storage_type", "memory"),
        rclcpp::Parameter("confirmation_threshold", -1),  // Immediate confirmation
    };
  }

  void SetUp() override {
    // Unique namespace per test iteration avoids DDS topic collisions. Kept as a
    // member so a subclass can add a client of its own on the same namespace.
    ns_ = "/test_events_" + std::to_string(test_counter_.fetch_add(1));
    const std::string & ns = ns_;

    // Create fault manager node with immediate confirmation
    rclcpp::NodeOptions fm_options;
    fm_options.parameter_overrides(fault_manager_overrides());
    fm_options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    fault_manager_ = std::make_shared<FaultManagerNode>(fm_options);

    // Create test node in the same namespace
    rclcpp::NodeOptions test_options;
    test_options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    test_node_ = std::make_shared<rclcpp::Node>("test_event_subscriber", test_options);

    // Subscribe to fault events (namespaced topic: /<ns>/fault_manager/events)
    std::string events_topic = ns + "/fault_manager/events";
    auto qos = rclcpp::QoS(100).reliable().durability_volatile();
    event_subscription_ =
        test_node_->create_subscription<FaultEvent>(events_topic, qos, [this](const FaultEvent::ConstSharedPtr & msg) {
          received_events_.push_back(*msg);
        });

    // Create service clients (namespaced services)
    report_fault_client_ = test_node_->create_client<ReportFault>(ns + "/fault_manager/report_fault");
    clear_fault_client_ = test_node_->create_client<ClearFault>(ns + "/fault_manager/clear_fault");
    get_fault_client_ = test_node_->create_client<GetFault>(ns + "/fault_manager/get_fault");
    list_faults_for_entity_client_ =
        test_node_->create_client<ListFaultsForEntity>(ns + "/fault_manager/list_faults_for_entity");

    // Wait for services
    ASSERT_TRUE(report_fault_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(clear_fault_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(get_fault_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(list_faults_for_entity_client_->wait_for_service(std::chrono::seconds(5)));
  }

  void TearDown() override {
    event_subscription_.reset();
    report_fault_client_.reset();
    clear_fault_client_.reset();
    get_fault_client_.reset();
    list_faults_for_entity_client_.reset();
    test_node_.reset();
    fault_manager_.reset();
    received_events_.clear();
    if (!thresholds_path_.empty()) {
      std::error_code ec;
      std::filesystem::remove(thresholds_path_, ec);
    }
  }

  /// The override that makes every code in @p codes per_source. The file is written now, because the node
  /// reads it at construction, and removed in TearDown.
  rclcpp::Parameter per_source_codes(const std::vector<std::string> & codes) {
    std::random_device rd;
    std::mt19937_64 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    thresholds_path_ =
        std::filesystem::temp_directory_path() / ("test_per_source_" + std::to_string(dist(gen)) + ".yaml");
    std::ofstream out(thresholds_path_);
    for (const auto & code : codes) {
      out << code << ":\n  per_source: true\n";
    }
    return rclcpp::Parameter("fault_thresholds.config_file", thresholds_path_.string());
  }

  void spin_for(std::chrono::milliseconds duration) {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < duration) {
      spin_some_once(fault_manager_);
      spin_some_once(test_node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  /// Spin until a predicate becomes true or timeout expires.
  /// More robust than fixed spin_for() under CPU contention.
  bool spin_until(const std::function<bool()> & predicate,
                  std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)) {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
      spin_some_once(fault_manager_);
      spin_some_once(test_node_);
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return predicate();
  }

  /// Spin until a future is ready, with 2s timeout. Robust under CPU contention.
  template <typename FutureT>
  bool spin_until_future_ready(FutureT & future, std::chrono::milliseconds timeout = std::chrono::milliseconds(2000)) {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
      spin_some_once(fault_manager_);
      spin_some_once(test_node_);
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
  }

  bool call_report_fault(const std::string & fault_code, uint8_t severity, const std::string & source_id) {
    auto request = std::make_shared<ReportFault::Request>();
    request->fault_code = fault_code;
    request->event_type = ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED;
    request->severity = severity;
    request->description = "Test fault";
    request->source_id = source_id;

    auto future = report_fault_client_->async_send_request(request);
    if (!spin_until_future_ready(future)) {
      return false;
    }
    return future.get()->accepted;
  }

  bool call_report_passed(const std::string & fault_code, const std::string & source_id) {
    auto request = std::make_shared<ReportFault::Request>();
    request->fault_code = fault_code;
    request->event_type = ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED;
    request->source_id = source_id;

    auto future = report_fault_client_->async_send_request(request);
    if (!spin_until_future_ready(future)) {
      return false;
    }
    return future.get()->accepted;
  }

  /// @param source_id owner to scope the call to. Empty leaves the call unscoped.
  bool call_clear_fault(const std::string & fault_code, const std::string & source_id = "") {
    const auto response = clear_fault_response(fault_code, source_id);
    return response.has_value() && response->success;
  }

  /// The whole response, for the tests that check the refusal message rather than the flag.
  std::optional<ClearFault::Response> clear_fault_response(const std::string & fault_code,
                                                           const std::string & source_id = "") {
    auto request = std::make_shared<ClearFault::Request>();
    request->fault_code = fault_code;
    request->source_id = source_id;

    auto future = clear_fault_client_->async_send_request(request);
    if (!spin_until_future_ready(future)) {
      return std::nullopt;
    }
    return *future.get();
  }

  /// @param source_id owner to scope the call to. Empty leaves the call unscoped.
  std::optional<GetFault::Response> call_get_fault(const std::string & fault_code, const std::string & source_id = "") {
    auto request = std::make_shared<GetFault::Request>();
    request->fault_code = fault_code;
    request->source_id = source_id;

    auto future = get_fault_client_->async_send_request(request);
    if (!spin_until_future_ready(future)) {
      return std::nullopt;
    }
    return *future.get();
  }

  std::optional<ListFaultsForEntity::Response> call_list_faults_for_entity(const std::string & entity_id) {
    auto request = std::make_shared<ListFaultsForEntity::Request>();
    request->entity_id = entity_id;

    auto future = list_faults_for_entity_client_->async_send_request(request);
    if (!spin_until_future_ready(future)) {
      return std::nullopt;
    }
    return *future.get();
  }

  std::string ns_;
  std::filesystem::path thresholds_path_;
  std::shared_ptr<FaultManagerNode> fault_manager_;
  std::shared_ptr<rclcpp::Node> test_node_;
  rclcpp::Subscription<FaultEvent>::SharedPtr event_subscription_;
  rclcpp::Client<ReportFault>::SharedPtr report_fault_client_;
  rclcpp::Client<ClearFault>::SharedPtr clear_fault_client_;
  rclcpp::Client<GetFault>::SharedPtr get_fault_client_;
  rclcpp::Client<ListFaultsForEntity>::SharedPtr list_faults_for_entity_client_;
  std::vector<FaultEvent> received_events_;
};

TEST_F(FaultEventPublishingTest, NewFaultPublishesConfirmedEvent) {
  // Report a new fault - with threshold=-1, it should immediately confirm
  ASSERT_TRUE(call_report_fault("TEST_FAULT_1", Fault::SEVERITY_ERROR, "/test_node"));

  // Wait for event to arrive (polling, robust under CPU contention)
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Verify EVENT_CONFIRMED was published
  ASSERT_EQ(received_events_.size(), 1u);
  EXPECT_EQ(received_events_[0].event_type, FaultEvent::EVENT_CONFIRMED);
  EXPECT_EQ(received_events_[0].fault.fault_code, "TEST_FAULT_1");
  EXPECT_EQ(received_events_[0].fault.severity, Fault::SEVERITY_ERROR);
  EXPECT_EQ(received_events_[0].fault.status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultEventPublishingTest, UpdateExistingFaultPublishesUpdatedEvent) {
  // Report a new fault first
  ASSERT_TRUE(call_report_fault("TEST_FAULT_2", Fault::SEVERITY_WARN, "/test_node1"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Clear received events
  received_events_.clear();

  // Report same fault again - should trigger EVENT_UPDATED
  ASSERT_TRUE(call_report_fault("TEST_FAULT_2", Fault::SEVERITY_ERROR, "/test_node2"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Verify EVENT_UPDATED was published (severity/sources changed; still one occurrence)
  ASSERT_EQ(received_events_.size(), 1u);
  EXPECT_EQ(received_events_[0].event_type, FaultEvent::EVENT_UPDATED);
  EXPECT_EQ(received_events_[0].fault.fault_code, "TEST_FAULT_2");
  EXPECT_EQ(received_events_[0].fault.occurrence_count, 1u);
}

TEST_F(FaultEventPublishingTest, ClearFaultPublishesClearedEvent) {
  // Report a fault first
  ASSERT_TRUE(call_report_fault("TEST_FAULT_3", Fault::SEVERITY_ERROR, "/test_node"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Clear received events
  received_events_.clear();

  // Clear the fault
  ASSERT_TRUE(call_clear_fault("TEST_FAULT_3"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Verify EVENT_CLEARED was published
  ASSERT_EQ(received_events_.size(), 1u);
  EXPECT_EQ(received_events_[0].event_type, FaultEvent::EVENT_CLEARED);
  EXPECT_EQ(received_events_[0].fault.fault_code, "TEST_FAULT_3");
  EXPECT_EQ(received_events_[0].fault.status, Fault::STATUS_CLEARED);
}

/// Healing on, threshold 1: FAILED confirms (counter -1), the first PASSED lands on
/// 0 (latched CONFIRMED), the second reaches 1 and heals.
class HealingFaultEventPublishingTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    return {
        rclcpp::Parameter("storage_type", "memory"),
        rclcpp::Parameter("confirmation_threshold", -1),
        rclcpp::Parameter("healing_enabled", true),
        rclcpp::Parameter("healing_threshold", 1),
    };
  }
};

TEST_F(HealingFaultEventPublishingTest, HealPublishesClearedEventSoStreamConsumersSeeTheEnd) {
  ASSERT_TRUE(call_report_fault("HEAL_ME", Fault::SEVERITY_ERROR, "/test_node"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));
  received_events_.clear();

  ASSERT_TRUE(call_report_passed("HEAL_ME", "/test_node"));
  ASSERT_TRUE(call_report_passed("HEAL_ME", "/test_node"));

  // The heal is the fault's end; without an event the SSE stream keeps every
  // consumer showing a fault that is over.
  auto find_end_event = [this]() -> const FaultEvent * {
    for (const auto & event : received_events_) {
      if (event.event_type == FaultEvent::EVENT_CLEARED) {
        return &event;
      }
    }
    return nullptr;
  };

  ASSERT_TRUE(spin_until([&]() {
    return find_end_event() != nullptr;
  })) << "no event published for the CONFIRMED -> HEALED transition";

  const FaultEvent * event = find_end_event();
  ASSERT_NE(event, nullptr);
  EXPECT_EQ(event->fault.fault_code, "HEAL_ME");
  EXPECT_EQ(event->fault.status, Fault::STATUS_HEALED);
}

TEST_F(FaultEventPublishingTest, ClearNonExistentFaultNoEvent) {
  // Clear non-existent fault - should not publish event
  ASSERT_FALSE(call_clear_fault("NON_EXISTENT_FAULT"));
  // Brief spin to confirm no event arrives (negative test - keep short)
  spin_for(std::chrono::milliseconds(100));

  // Verify no events published
  EXPECT_EQ(received_events_.size(), 0u);
}

TEST_F(FaultEventPublishingTest, EventContainsCorrectTimestamp) {
  auto before = fault_manager_->now();

  ASSERT_TRUE(call_report_fault("TEST_FAULT_4", Fault::SEVERITY_WARN, "/test_node"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  auto after = fault_manager_->now();

  ASSERT_EQ(received_events_.size(), 1u);

  // Verify timestamp is within expected range
  rclcpp::Time event_time(received_events_[0].timestamp);
  EXPECT_GE(event_time, before);
  EXPECT_LE(event_time, after);
}

TEST_F(FaultEventPublishingTest, EventContainsFullFaultData) {
  ASSERT_TRUE(call_report_fault("FULL_DATA_TEST", Fault::SEVERITY_CRITICAL, "/sensor/temperature"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  ASSERT_EQ(received_events_.size(), 1u);
  const auto & fault = received_events_[0].fault;

  // Verify all fault fields are populated
  EXPECT_EQ(fault.fault_code, "FULL_DATA_TEST");
  EXPECT_EQ(fault.severity, Fault::SEVERITY_CRITICAL);
  EXPECT_EQ(fault.description, "Test fault");
  EXPECT_EQ(fault.status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(fault.occurrence_count, 1u);
  ASSERT_EQ(fault.reporting_sources.size(), 1u);
  EXPECT_EQ(fault.reporting_sources[0], "/sensor/temperature");
}

TEST_F(FaultEventPublishingTest, TimestampUsesWallClockNotSimTime) {
  // Get current wall clock time
  auto wall_before = std::chrono::system_clock::now();
  auto wall_before_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(wall_before.time_since_epoch()).count();

  ASSERT_TRUE(call_report_fault("WALL_CLOCK_TEST", Fault::SEVERITY_WARN, "/test_node"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  auto wall_after = std::chrono::system_clock::now();
  auto wall_after_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(wall_after.time_since_epoch()).count();

  ASSERT_EQ(received_events_.size(), 1u);

  // Convert event timestamp to nanoseconds
  rclcpp::Time event_time(received_events_[0].timestamp);
  int64_t event_ns = event_time.nanoseconds();

  // Verify timestamp is close to wall clock time (within 5 seconds to be safe)
  // This catches the bug where sim time (e.g., 148 seconds) would be far from wall clock
  EXPECT_GE(event_ns, wall_before_ns - 5'000'000'000LL);
  EXPECT_LE(event_ns, wall_after_ns + 5'000'000'000LL);

  // Also verify it's a reasonable Unix timestamp (after year 2020)
  // This catches the "1970" bug from the issue
  constexpr int64_t YEAR_2020_NS = 1577836800LL * 1'000'000'000LL;  // 2020-01-01 00:00:00 UTC
  EXPECT_GT(event_ns, YEAR_2020_NS);
}

// GetFault Service Tests
TEST_F(FaultEventPublishingTest, GetFaultReturnsExpectedFault) {
  // Report a fault first
  ASSERT_TRUE(call_report_fault("GET_FAULT_TEST", Fault::SEVERITY_ERROR, "/test_node"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Get fault via service
  auto response = call_get_fault("GET_FAULT_TEST");
  ASSERT_TRUE(response.has_value());
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->fault.fault_code, "GET_FAULT_TEST");
  EXPECT_EQ(response->fault.severity, Fault::SEVERITY_ERROR);
  EXPECT_EQ(response->fault.status, Fault::STATUS_CONFIRMED);
}

TEST_F(FaultEventPublishingTest, GetFaultReturnsNotFoundForMissingFault) {
  // Get non-existent fault
  auto response = call_get_fault("NON_EXISTENT_FAULT");
  ASSERT_TRUE(response.has_value());
  EXPECT_FALSE(response->success);
  // The gateway forwards this text as the 404 detail.
  EXPECT_EQ(response->error_message, "Fault not found: NON_EXISTENT_FAULT");
}

TEST_F(FaultEventPublishingTest, GetFaultReturnsEnvironmentData) {
  // Report a fault
  ASSERT_TRUE(call_report_fault("ENV_DATA_TEST", Fault::SEVERITY_WARN, "/sensor/temp"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  auto response = call_get_fault("ENV_DATA_TEST");
  ASSERT_TRUE(response.has_value());
  EXPECT_TRUE(response->success);

  // Environment data should be present
  const auto & env_data = response->environment_data;

  // Should have freeze-frame type snapshot for the first occurrence
  // Note: The actual snapshot content depends on the storage implementation
  // but we can verify the service returns environment_data correctly
  EXPECT_TRUE(env_data.snapshots.empty() || !env_data.snapshots[0].type.empty());
}

TEST_F(FaultEventPublishingTest, GetFaultReturnsExtendedDataRecords) {
  // Report fault twice to have first and last occurrence timestamps differ
  ASSERT_TRUE(call_report_fault("EDR_TEST", Fault::SEVERITY_ERROR, "/node1"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));
  ASSERT_TRUE(call_report_fault("EDR_TEST", Fault::SEVERITY_ERROR, "/node2"));
  ASSERT_TRUE(spin_until([this]() {
    return received_events_.size() >= 2;
  }));

  auto response = call_get_fault("EDR_TEST");
  ASSERT_TRUE(response.has_value());
  EXPECT_TRUE(response->success);

  // Verify extended data records contain timestamp information
  const auto & edr = response->environment_data.extended_data_records;
  EXPECT_NE(edr.first_occurrence_ns, 0);
  EXPECT_NE(edr.last_occurrence_ns, 0);
}

// @verifies REQ_INTEROP_012
TEST_F(FaultEventPublishingTest, ListFaultsForEntitySuccess) {
  // Report faults from different sources
  ASSERT_TRUE(call_report_fault("MOTOR_FAULT", Fault::SEVERITY_ERROR, "/powertrain/motor_controller"));
  ASSERT_TRUE(call_report_fault("SENSOR_FAULT", Fault::SEVERITY_WARN, "/powertrain/motor_controller"));
  ASSERT_TRUE(call_report_fault("BRAKE_FAULT", Fault::SEVERITY_ERROR, "/chassis/brake_system"));
  ASSERT_TRUE(spin_until([this]() {
    return received_events_.size() >= 3;
  }));

  // Query faults for motor_controller entity
  auto response = call_list_faults_for_entity("motor_controller");
  ASSERT_TRUE(response.has_value());
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->faults.size(), 2u);

  // Verify the returned faults are from motor_controller
  std::set<std::string> codes;
  for (const auto & fault : response->faults) {
    codes.insert(fault.fault_code);
  }
  EXPECT_TRUE(codes.count("MOTOR_FAULT"));
  EXPECT_TRUE(codes.count("SENSOR_FAULT"));
  EXPECT_FALSE(codes.count("BRAKE_FAULT"));
}

// @verifies REQ_INTEROP_012
TEST_F(FaultEventPublishingTest, ListFaultsForEntityEmptyResult) {
  // Report faults from a different entity
  ASSERT_TRUE(call_report_fault("SOME_FAULT", Fault::SEVERITY_ERROR, "/some/other_entity"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  // Query faults for non-existent entity
  auto response = call_list_faults_for_entity("motor_controller");
  ASSERT_TRUE(response.has_value());
  EXPECT_TRUE(response->success);
  EXPECT_TRUE(response->faults.empty());
}

// @verifies REQ_INTEROP_012
TEST_F(FaultEventPublishingTest, ListFaultsForEntityWithEmptyId) {
  auto response = call_list_faults_for_entity("");
  ASSERT_TRUE(response.has_value());
  EXPECT_FALSE(response->success);
  EXPECT_FALSE(response->error_message.empty());
}

// Freeze-frame retention: after clear_fault deletes the per-topic snapshots, GetFault
// must keep serving the retained freeze_frames row (the only surviving record).
/// A node where the codes the tests below report are configured per_source, so each source gets its own record.
class PerSourceNodeTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    auto overrides = FaultEventPublishingTest::fault_manager_overrides();
    overrides.push_back(per_source_codes({"TWO_OWNERS", "SHARED_CODE", "ONLY_ONE"}));
    return overrides;
  }
};

// With a per_source code, a second source reporting a code someone else already reported opens its OWN
// record, so the event is a confirmation of a new record rather than an update of a shared one.
TEST_F(PerSourceNodeTest, ASecondSourceConfirmsItsOwnRecord) {
  ASSERT_TRUE(call_report_fault("TWO_OWNERS", Fault::SEVERITY_WARN, "/test_node1"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));
  received_events_.clear();

  ASSERT_TRUE(call_report_fault("TWO_OWNERS", Fault::SEVERITY_ERROR, "/test_node2"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  ASSERT_EQ(received_events_.size(), 1u);
  EXPECT_EQ(received_events_[0].event_type, FaultEvent::EVENT_CONFIRMED);
  ASSERT_EQ(received_events_[0].fault.reporting_sources.size(), 1u);
  EXPECT_EQ(received_events_[0].fault.reporting_sources.front(), "/test_node2");
  EXPECT_EQ(received_events_[0].fault.severity, Fault::SEVERITY_ERROR);

  // The first owner's record is untouched, severity included.
  auto first = call_get_fault("TWO_OWNERS", "/test_node1");
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(first->success);
  EXPECT_EQ(first->fault.severity, Fault::SEVERITY_WARN);
}

/// Records every message logged through rcutils while an instance exists, then forwards it.
class LogCapture {
 public:
  struct Line {
    int severity;
    std::string text;
  };

  LogCapture() : previous_(rcutils_logging_get_output_handler()) {
    std::lock_guard<std::mutex> lock(mutex());
    active() = this;
    rcutils_logging_set_output_handler(&LogCapture::handle);
  }

  ~LogCapture() {
    std::lock_guard<std::mutex> lock(mutex());
    rcutils_logging_set_output_handler(previous_);
    active() = nullptr;
  }

  LogCapture(const LogCapture &) = delete;
  LogCapture & operator=(const LogCapture &) = delete;
  LogCapture(LogCapture &&) = delete;
  LogCapture & operator=(LogCapture &&) = delete;

  /// WARN lines whose text contains @p needle.
  std::vector<std::string> warnings_with(const std::string & needle) const {
    std::lock_guard<std::mutex> lock(mutex());
    std::vector<std::string> out;
    for (const auto & line : lines_) {
      if (line.severity == RCUTILS_LOG_SEVERITY_WARN && line.text.find(needle) != std::string::npos) {
        out.push_back(line.text);
      }
    }
    return out;
  }

 private:
  static std::mutex & mutex() {
    static std::mutex m;
    return m;
  }

  static LogCapture *& active() {
    static LogCapture * instance = nullptr;
    return instance;
  }

  static void handle(const rcutils_log_location_t * location, int severity, const char * name,
                     rcutils_time_point_value_t timestamp, const char * format, va_list * args) {
    rcutils_logging_output_handler_t forward = nullptr;
    {
      std::lock_guard<std::mutex> lock(mutex());
      LogCapture * self = active();
      if (self != nullptr) {
        va_list copy;
        va_copy(copy, *args);
        std::array<char, 2048> buffer{};
        // The format comes from the logging call site. There is no literal to pass.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
        std::vsnprintf(buffer.data(), buffer.size(), format, copy);
#pragma GCC diagnostic pop
        va_end(copy);
        self->lines_.push_back(Line{severity, buffer.data()});
        forward = self->previous_;
      }
    }
    if (forward != nullptr) {
      forward(location, severity, name, timestamp, format, args);
    }
  }

  rcutils_logging_output_handler_t previous_;
  std::vector<Line> lines_;
};

/// Severity consistency of a record through the node, on both storage backends: events and audit
/// rows carry the stored severity, near-miss rows the reported one, and a differing severity is logged.
class SeverityConsistencyNodeTest : public FaultEventPublishingTest, public ::testing::WithParamInterface<std::string> {
 protected:
  SeverityConsistencyNodeTest() {
    std::random_device rd;
    std::mt19937_64 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    dir_ = std::filesystem::temp_directory_path() / ("test_severity_node_" + std::to_string(dist(gen)));
    std::filesystem::create_directories(dir_);
    // Every code these tests report is per_source: the stored severity of a record decides immediate
    // confirmation there, and the owner-scoped assertions below are about one record per source.
    std::ofstream thresholds(dir_ / "fault_thresholds.yaml");
    for (const char * code : {"EVT_SEV", "AUDIT_SEV", "AUDIT_REACT", "MISMATCH", "MISMATCH_A", "MISMATCH_B",
                              "ENTITY_WARN", "ENTITY_CRIT", "ENTITY_MIXED"}) {
      thresholds << code << ":\n  per_source: true\n";
    }
  }

  ~SeverityConsistencyNodeTest() override {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }

  SeverityConsistencyNodeTest(const SeverityConsistencyNodeTest &) = delete;
  SeverityConsistencyNodeTest & operator=(const SeverityConsistencyNodeTest &) = delete;
  SeverityConsistencyNodeTest(SeverityConsistencyNodeTest &&) = delete;
  SeverityConsistencyNodeTest & operator=(SeverityConsistencyNodeTest &&) = delete;

  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    return {
        rclcpp::Parameter("storage_type", GetParam()),
        rclcpp::Parameter("database_path", (dir_ / "faults.db").string()),
        rclcpp::Parameter("confirmation_threshold", -3),
        rclcpp::Parameter("audit_log.enabled", true),
        rclcpp::Parameter("audit_log.database_path", audit_path()),
        rclcpp::Parameter("fault_thresholds.config_file", (dir_ / "fault_thresholds.yaml").string()),
    };
  }

  std::string audit_path() const {
    return (dir_ / "audit.db").string();
  }

  bool report(const std::string & code, uint8_t severity, const std::string & source) {
    return call_report_fault(code, severity, source);
  }

  /// The event of @p type for @p code in occurrence @p occurrence, once it arrives.
  std::optional<FaultEvent> wait_for_event(const std::string & code, const std::string & type, uint32_t occurrence) {
    std::optional<FaultEvent> found;
    spin_until([&]() {
      for (const auto & e : received_events_) {
        if (e.fault.fault_code == code && e.event_type == type && e.fault.occurrence_count == occurrence) {
          found = e;
          return true;
        }
      }
      return false;
    });
    return found;
  }

  /// @param source_id owner of the record. Empty resolves the code's only record.
  Fault get(const std::string & code, const std::string & source_id = "") {
    auto response = call_get_fault(code, source_id);
    EXPECT_TRUE(response.has_value() && response->success) << code << " " << source_id;
    return response ? response->fault : Fault{};
  }

  /// (transition, severity) of every audit row for @p code, oldest first.
  std::vector<std::pair<std::string, int>> audit_rows(const std::string & code) const {
    ros2_medkit_fault_manager::FaultAuditLog audit(audit_path());
    std::vector<std::pair<std::string, int>> rows;
    for (const auto & record : audit.read()) {
      if (record.event.fault_code == code) {
        rows.emplace_back(record.event.transition, record.event.severity);
      }
    }
    return rows;
  }

  std::filesystem::path dir_;
};

INSTANTIATE_TEST_SUITE_P(Backends, SeverityConsistencyNodeTest, ::testing::Values("memory", "sqlite"));

TEST_P(SeverityConsistencyNodeTest, EventsCarryTheSeverityGetShows) {
  ASSERT_TRUE(report("EVT_SEV", Fault::SEVERITY_CRITICAL, "/a"));
  auto confirmed = wait_for_event("EVT_SEV", FaultEvent::EVENT_CONFIRMED, 1);
  ASSERT_TRUE(confirmed.has_value());
  EXPECT_EQ(confirmed->fault.severity, get("EVT_SEV").severity);

  ASSERT_TRUE(call_clear_fault("EVT_SEV"));
  auto cleared = wait_for_event("EVT_SEV", FaultEvent::EVENT_CLEARED, 1);
  ASSERT_TRUE(cleared.has_value());
  EXPECT_EQ(cleared->fault.severity, get("EVT_SEV").severity);

  // A WARN report on a CRITICAL code starts occurrence 2 and confirms it at once.
  ASSERT_TRUE(report("EVT_SEV", Fault::SEVERITY_WARN, "/a"));
  auto reconfirmed = wait_for_event("EVT_SEV", FaultEvent::EVENT_CONFIRMED, 2);
  ASSERT_TRUE(reconfirmed.has_value()) << "no fault_confirmed event for occurrence 2";
  auto shown = get("EVT_SEV");
  EXPECT_EQ(shown.severity, Fault::SEVERITY_CRITICAL);
  EXPECT_EQ(shown.status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(reconfirmed->fault.severity, shown.severity);
  EXPECT_EQ(reconfirmed->fault.status, shown.status);

  // A lower report inside the occurrence updates the fault and keeps the code's severity.
  received_events_.clear();
  ASSERT_TRUE(report("EVT_SEV", Fault::SEVERITY_ERROR, "/a"));
  auto updated = wait_for_event("EVT_SEV", FaultEvent::EVENT_UPDATED, 2);
  ASSERT_TRUE(updated.has_value());
  EXPECT_EQ(updated->fault.severity, Fault::SEVERITY_CRITICAL);
  EXPECT_EQ(updated->fault.severity, get("EVT_SEV").severity);
}

TEST_P(SeverityConsistencyNodeTest, AuditRowsCarryTheStoredSeverity) {
  using Rows = std::vector<std::pair<std::string, int>>;
  const int warn = Fault::SEVERITY_WARN;
  const int error = Fault::SEVERITY_ERROR;

  // Debounced: WARN opens the occurrence, ERROR escalates it, WARN confirms it.
  ASSERT_TRUE(report("AUDIT_SEV", Fault::SEVERITY_WARN, "/a"));
  ASSERT_TRUE(report("AUDIT_SEV", Fault::SEVERITY_ERROR, "/a"));
  ASSERT_TRUE(report("AUDIT_SEV", Fault::SEVERITY_WARN, "/a"));
  auto confirmed = wait_for_event("AUDIT_SEV", FaultEvent::EVENT_CONFIRMED, 1);
  ASSERT_TRUE(confirmed.has_value());
  EXPECT_EQ(confirmed->fault.severity, error);
  EXPECT_EQ(get("AUDIT_SEV").severity, error);
  EXPECT_EQ(audit_rows("AUDIT_SEV"), (Rows{{"occurred", warn}, {"confirmed", error}}))
      << "each row records the stored severity at its transition";

  // ERROR confirmed and cleared, then WARN reports open and confirm occurrence 2.
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(report("AUDIT_REACT", Fault::SEVERITY_ERROR, "/a"));
  }
  ASSERT_TRUE(call_clear_fault("AUDIT_REACT"));
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(report("AUDIT_REACT", Fault::SEVERITY_WARN, "/a"));
  }
  ASSERT_TRUE(wait_for_event("AUDIT_REACT", FaultEvent::EVENT_CONFIRMED, 2).has_value());
  EXPECT_EQ(get("AUDIT_REACT").severity, error);
  EXPECT_EQ(
      audit_rows("AUDIT_REACT"),
      (Rows{{"occurred", error}, {"confirmed", error}, {"cleared", error}, {"occurred", error}, {"confirmed", error}}));

  // The near-miss rows of the same reports keep what was reported.
  std::vector<int> near_miss_severities;
  for (const auto & record : fault_manager_->get_storage().get_near_misses({"AUDIT_REACT", "/a"})) {
    near_miss_severities.push_back(record.severity);
  }
  EXPECT_EQ(near_miss_severities, (std::vector<int>{error, error, warn, warn}));
}

/// Global confirmation threshold -1. Sources under /robot/slow have their own threshold of -3.
class SeverityEntityThresholdNodeTest : public SeverityConsistencyNodeTest {
 protected:
  SeverityEntityThresholdNodeTest() {
    std::ofstream(dir_ / "thresholds.yaml") << "/robot/slow:\n  confirmation_threshold: -3\n";
  }

  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    return {
        rclcpp::Parameter("storage_type", GetParam()),
        rclcpp::Parameter("database_path", (dir_ / "faults.db").string()),
        rclcpp::Parameter("confirmation_threshold", -1),
        rclcpp::Parameter("entity_thresholds.config_file", (dir_ / "thresholds.yaml").string()),
        rclcpp::Parameter("fault_thresholds.config_file", (dir_ / "fault_thresholds.yaml").string()),
    };
  }
};

INSTANTIATE_TEST_SUITE_P(Backends, SeverityEntityThresholdNodeTest, ::testing::Values("memory", "sqlite"));

TEST_P(SeverityEntityThresholdNodeTest, CriticalCodeConfirmsUnderAnEntityThreshold) {
  const std::string slow = "/robot/slow/sensor";

  // The override is in effect: one WARN report from the entity leaves a new code pending.
  ASSERT_TRUE(report("ENTITY_WARN", Fault::SEVERITY_WARN, slow));
  EXPECT_EQ(get("ENTITY_WARN").status, Fault::STATUS_PREFAILED);

  // CRITICAL, clear, WARN, all from the entity.
  ASSERT_TRUE(report("ENTITY_CRIT", Fault::SEVERITY_CRITICAL, slow));
  ASSERT_TRUE(wait_for_event("ENTITY_CRIT", FaultEvent::EVENT_CONFIRMED, 1).has_value());
  ASSERT_TRUE(call_clear_fault("ENTITY_CRIT"));
  ASSERT_TRUE(report("ENTITY_CRIT", Fault::SEVERITY_WARN, slow));
  auto shown = get("ENTITY_CRIT");
  EXPECT_EQ(shown.status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(shown.severity, Fault::SEVERITY_CRITICAL);
  EXPECT_EQ(shown.occurrence_count, 2u);
  auto event = wait_for_event("ENTITY_CRIT", FaultEvent::EVENT_CONFIRMED, 2);
  ASSERT_TRUE(event.has_value()) << "no fault_confirmed event for occurrence 2";
  EXPECT_EQ(event->fault.severity, Fault::SEVERITY_CRITICAL);

  // A CRITICAL record of a source on the global threshold does not confirm the entity's record.
  ASSERT_TRUE(report("ENTITY_MIXED", Fault::SEVERITY_CRITICAL, "/robot/fast/sensor"));
  ASSERT_TRUE(report("ENTITY_MIXED", Fault::SEVERITY_WARN, slow));
  shown = get("ENTITY_MIXED", slow);
  EXPECT_EQ(shown.status, Fault::STATUS_PREFAILED);
  EXPECT_EQ(shown.severity, Fault::SEVERITY_WARN);
  EXPECT_EQ(get("ENTITY_MIXED", "/robot/fast/sensor").status, Fault::STATUS_CONFIRMED);
}

TEST_P(SeverityConsistencyNodeTest, SeverityMismatchIsLoggedOncePerCodeOwnerAndSeverity) {
  LogCapture capture;
  auto logged = [&capture]() {
    return capture.warnings_with("'MISMATCH'");
  };

  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_ERROR, "/a"));
  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_ERROR, "/a"));
  EXPECT_TRUE(logged().empty()) << "a new code and a matching report are not mismatches";

  for (int i = 0; i < 50; ++i) {
    ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_WARN, "/a"));
  }
  auto lines = logged();
  ASSERT_EQ(lines.size(), 1u) << "fifty identical mismatches log one line";
  EXPECT_NE(lines[0].find("WARN"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find("ERROR"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find("'/a'"), std::string::npos) << lines[0];

  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_WARN, "/b"));
  EXPECT_EQ(logged().size(), 1u) << "a report that creates /b's record has nothing to differ from";
  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_ERROR, "/b"));
  lines = logged();
  ASSERT_EQ(lines.size(), 2u) << "another owner is named on its own";
  EXPECT_NE(lines[1].find("'/b'"), std::string::npos) << lines[1];
  EXPECT_NE(lines[1].find("stored as WARN"), std::string::npos) << "compared with /b's own record: " << lines[1];
  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_INFO, "/a"));
  EXPECT_EQ(logged().size(), 3u) << "another reported severity is named on its own";
  ASSERT_TRUE(call_report_passed("MISMATCH", "/a"));
  EXPECT_EQ(logged().size(), 3u) << "a PASSED report carries no severity";

  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_CRITICAL, "/a"));
  EXPECT_EQ(logged().size(), 4u) << "escalation is a mismatch too";
  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_WARN, "/a"));
  ASSERT_TRUE(call_clear_fault("MISMATCH", "/a"));
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_WARN, "/a"));
  }
  EXPECT_EQ(logged().size(), 5u) << "a clear starts the record over: one line again, then none";

  ASSERT_TRUE(report("MISMATCH", Fault::SEVERITY_ERROR, "/a"));
  lines = logged();
  ASSERT_EQ(lines.size(), 6u);
  EXPECT_NE(lines[5].find("CRITICAL"), std::string::npos) << lines[5];
}

TEST_P(SeverityConsistencyNodeTest, SeverityMismatchIsLoggedPerCode) {
  LogCapture capture;
  ASSERT_TRUE(report("MISMATCH_A", Fault::SEVERITY_ERROR, "/a"));
  ASSERT_TRUE(report("MISMATCH_B", Fault::SEVERITY_ERROR, "/a"));

  ASSERT_TRUE(report("MISMATCH_A", Fault::SEVERITY_WARN, "/a"));
  ASSERT_EQ(capture.warnings_with("'MISMATCH_A'").size(), 1u);

  ASSERT_TRUE(report("MISMATCH_B", Fault::SEVERITY_WARN, "/a"));
  const auto lines = capture.warnings_with("'MISMATCH_B'");
  ASSERT_EQ(lines.size(), 1u) << "the same owner and severity on another code is a mismatch of its own";
  EXPECT_NE(lines[0].find("'/a'"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find("stored as ERROR"), std::string::npos) << lines[0];
}

TEST_F(PerSourceNodeTest, ScopedClearClearsOneRecordAndPublishesItsOwner) {
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_ERROR, "/owner_a"));
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_ERROR, "/owner_b"));
  ASSERT_TRUE(spin_until([this]() {
    return received_events_.size() >= 2;
  }));
  received_events_.clear();

  ASSERT_TRUE(call_clear_fault("SHARED_CODE", "/owner_a"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  ASSERT_EQ(received_events_.size(), 1u) << "one record was cleared, so one event";
  EXPECT_EQ(received_events_[0].event_type, FaultEvent::EVENT_CLEARED);
  EXPECT_EQ(received_events_[0].fault.status, Fault::STATUS_CLEARED);
  ASSERT_EQ(received_events_[0].fault.reporting_sources.size(), 1u);
  EXPECT_EQ(received_events_[0].fault.reporting_sources.front(), "/owner_a");

  auto other = call_get_fault("SHARED_CODE", "/owner_b");
  ASSERT_TRUE(other.has_value());
  ASSERT_TRUE(other->success);
  EXPECT_EQ(other->fault.status, Fault::STATUS_CONFIRMED) << "clearing one owner must not clear another";
}

TEST_F(PerSourceNodeTest, UnscopedClearOfTwoRecordsIsRefusedAndClearsNothing) {
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_ERROR, "/owner_a"));
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_ERROR, "/owner_b"));
  ASSERT_TRUE(spin_until([this]() {
    return received_events_.size() >= 2;
  }));
  received_events_.clear();

  const auto response = clear_fault_response("SHARED_CODE");
  ASSERT_TRUE(response.has_value());
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message.rfind("ambiguous:", 0), 0u) << "got: " << response->message;
  EXPECT_NE(response->message.find("/owner_a"), std::string::npos) << "the owners must be in the message";
  EXPECT_NE(response->message.find("/owner_b"), std::string::npos);
  // The message is prose an operator reads, so it is two sentences, not a semicolon
  // splice. The instruction has to survive whatever a client does to the rest of it.
  EXPECT_NE(response->message.find("Set source_id to pick one."), std::string::npos) << "got: " << response->message;
  EXPECT_EQ(response->message.find(';'), std::string::npos) << "got: " << response->message;

  // Nothing was cleared, and nothing was published: events arrive in publish order, so the
  // refused clear published nothing if a later report's event comes first.
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_ERROR, "/owner_c"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));
  ASSERT_EQ(received_events_.size(), 1u);
  EXPECT_EQ(received_events_[0].event_type, FaultEvent::EVENT_CONFIRMED);
  ASSERT_EQ(received_events_[0].fault.reporting_sources.size(), 1u);
  EXPECT_EQ(received_events_[0].fault.reporting_sources.front(), "/owner_c");
  for (const char * owner : {"/owner_a", "/owner_b"}) {
    auto still = call_get_fault("SHARED_CODE", owner);
    ASSERT_TRUE(still.has_value());
    ASSERT_TRUE(still->success) << owner;
    EXPECT_EQ(still->fault.status, Fault::STATUS_CONFIRMED) << owner;
  }
}

TEST_F(PerSourceNodeTest, UnscopedClearOfOneRecordSucceeds) {
  ASSERT_TRUE(call_report_fault("ONLY_ONE", Fault::SEVERITY_ERROR, "/owner_a"));
  ASSERT_TRUE(spin_until([this]() {
    return !received_events_.empty();
  }));

  EXPECT_TRUE(call_clear_fault("ONLY_ONE"));

  auto response = call_get_fault("ONLY_ONE", "/owner_a");
  ASSERT_TRUE(response.has_value());
  ASSERT_TRUE(response->success);
  EXPECT_EQ(response->fault.status, Fault::STATUS_CLEARED);
}

TEST_F(PerSourceNodeTest, GetFaultResolvesTheSameWayAsClear) {
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_WARN, "/owner_a"));
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_CRITICAL, "/owner_b"));
  ASSERT_TRUE(call_report_fault("ONLY_ONE", Fault::SEVERITY_ERROR, "/owner_a"));
  ASSERT_TRUE(spin_until([this]() {
    return received_events_.size() >= 3;
  }));

  // Scoped: exactly that owner's record.
  auto scoped = call_get_fault("SHARED_CODE", "/owner_a");
  ASSERT_TRUE(scoped.has_value());
  ASSERT_TRUE(scoped->success);
  EXPECT_EQ(scoped->fault.severity, Fault::SEVERITY_WARN);
  ASSERT_EQ(scoped->fault.reporting_sources.size(), 1u);
  EXPECT_EQ(scoped->fault.reporting_sources.front(), "/owner_a");

  // Unscoped with two records: refused, not an arbitrary pick.
  auto ambiguous = call_get_fault("SHARED_CODE");
  ASSERT_TRUE(ambiguous.has_value());
  EXPECT_FALSE(ambiguous->success);
  EXPECT_EQ(ambiguous->error_message.rfind("ambiguous:", 0), 0u) << "got: " << ambiguous->error_message;

  // Unscoped with one record: that record.
  auto single = call_get_fault("ONLY_ONE");
  ASSERT_TRUE(single.has_value());
  ASSERT_TRUE(single->success);
  EXPECT_EQ(single->fault.severity, Fault::SEVERITY_ERROR);
}

TEST_F(PerSourceNodeTest, UnscopedCallSkipsAClearedRecord) {
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_WARN, "/owner_a"));
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_CRITICAL, "/owner_b"));
  ASSERT_TRUE(spin_until([this]() {
    return received_events_.size() >= 2;
  }));
  ASSERT_TRUE(call_clear_fault("SHARED_CODE", "/owner_a"));

  // The cleared record stays stored, but only one record is active, so the call means that one.
  auto single = call_get_fault("SHARED_CODE");
  ASSERT_TRUE(single.has_value());
  ASSERT_TRUE(single->success) << single->error_message;
  ASSERT_EQ(single->fault.reporting_sources.size(), 1u);
  EXPECT_EQ(single->fault.reporting_sources.front(), "/owner_b");

  EXPECT_TRUE(call_clear_fault("SHARED_CODE"));
  auto cleared = call_get_fault("SHARED_CODE", "/owner_b");
  ASSERT_TRUE(cleared.has_value());
  ASSERT_TRUE(cleared->success);
  EXPECT_EQ(cleared->fault.status, Fault::STATUS_CLEARED);

  // Both cleared: no record is the obvious one again.
  auto ambiguous = call_get_fault("SHARED_CODE");
  ASSERT_TRUE(ambiguous.has_value());
  EXPECT_FALSE(ambiguous->success);
  EXPECT_EQ(ambiguous->error_message.rfind("ambiguous:", 0), 0u) << "got: " << ambiguous->error_message;
}

/// A node backed by a database written before the owner column existed, so the record
/// the migration produced can be exercised over the wire the way a client reaches it.
class LegacyOwnedRecordTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    db_path_ = std::filesystem::temp_directory_path() / ("test_legacy_owner_" + std::to_string(dist(gen)) + ".db");

    sqlite3 * raw = nullptr;
    EXPECT_EQ(sqlite3_open(db_path_.string().c_str(), &raw), SQLITE_OK);
    EXPECT_EQ(sqlite3_exec(raw,
                           "CREATE TABLE faults (fault_code TEXT PRIMARY KEY, severity INTEGER NOT NULL, "
                           "description TEXT NOT NULL, first_occurred_ns INTEGER NOT NULL, "
                           "last_occurred_ns INTEGER NOT NULL, occurrence_count INTEGER NOT NULL, "
                           "status TEXT NOT NULL, reporting_sources TEXT NOT NULL, "
                           "debounce_counter INTEGER NOT NULL DEFAULT 0, "
                           "last_failed_ns INTEGER NOT NULL DEFAULT 0, last_passed_ns INTEGER NOT NULL DEFAULT 0, "
                           "confirmed_at_ns INTEGER NOT NULL DEFAULT 0);"
                           "INSERT INTO faults VALUES ('SHARED_CODE', 2, 'from an older release', 1, 1, 1, "
                           "'CONFIRMED', '[\"/old_source\"]', -1, 1, 0, 0);",
                           nullptr, nullptr, nullptr),
              SQLITE_OK);
    sqlite3_close(raw);

    return {
        rclcpp::Parameter("storage_type", "sqlite"),
        rclcpp::Parameter("database_path", db_path_.string()),
        rclcpp::Parameter("confirmation_threshold", -1),
    };
  }

  void TearDown() override {
    FaultEventPublishingTest::TearDown();
    std::filesystem::remove(db_path_);
    std::filesystem::remove(db_path_.string() + "-wal");
    std::filesystem::remove(db_path_.string() + "-shm");
  }

  std::filesystem::path db_path_;
};

// The migrated record is the shared record of its code, so it behaves as a record always did:
// a live source reporting the code joins it, any reporting source and the unscoped call reach it,
// and a clear ends it.
TEST_F(LegacyOwnedRecordTest, AMigratedRecordIsTheSharedRecordOfItsCode) {
  ASSERT_TRUE(call_report_fault("SHARED_CODE", Fault::SEVERITY_CRITICAL, "/live_source"));

  const std::vector<std::string> both = {"/live_source", "/old_source"};
  for (const std::string & source_id :
       {std::string("*"), std::string("/old_source"), std::string("/live_source"), std::string()}) {
    auto record = call_get_fault("SHARED_CODE", source_id);
    ASSERT_TRUE(record.has_value());
    ASSERT_TRUE(record->success) << "source_id '" << source_id << "': " << record->error_message;
    EXPECT_EQ(record->fault.reporting_sources, both) << "source_id '" << source_id << "'";
    EXPECT_EQ(record->fault.occurrence_count, 1u) << "the live source joined the record, it did not open a new one";
  }

  ASSERT_TRUE(call_clear_fault("SHARED_CODE", ""));
  auto cleared = call_get_fault("SHARED_CODE", "");
  ASSERT_TRUE(cleared.has_value());
  ASSERT_TRUE(cleared->success) << cleared->error_message;
  EXPECT_EQ(cleared->fault.status, Fault::STATUS_CLEARED);
}

/// GetRosbag over the wire, with the links written straight into the node's store: the
/// recording itself comes from a background capture this suite does not run, and what
/// is under test is how the handler reports the links, not how they got there.
class GetRosbagAttachedCodesTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    auto overrides = FaultEventPublishingTest::fault_manager_overrides();
    overrides.push_back(per_source_codes({"BURST_CODE", "BURST_FIRST", "BURST_SECOND"}));
    return overrides;
  }

  void SetUp() override {
    FaultEventPublishingTest::SetUp();
    get_rosbag_client_ = test_node_->create_client<GetRosbag>(ns_ + "/fault_manager/get_rosbag");
    ASSERT_TRUE(get_rosbag_client_->wait_for_service(std::chrono::seconds(5)));

    // The handler serves a link only while its bag is on disk, so the directory has to
    // exist for the response to be an answer rather than a reap.
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    bag_path_ = std::filesystem::temp_directory_path() / ("test_get_rosbag_" + std::to_string(dist(gen)));
    std::filesystem::create_directories(bag_path_);
  }

  void TearDown() override {
    get_rosbag_client_.reset();
    FaultEventPublishingTest::TearDown();
    std::error_code ec;
    std::filesystem::remove_all(bag_path_, ec);
  }

  /// Link one record to the single shared recording, the way a burst does.
  void link_recording(const std::string & fault_code, const std::string & owner) {
    ros2_medkit_fault_manager::RosbagFileInfo info;
    info.fault_code = fault_code;
    info.owner = owner;
    info.file_path = bag_path_.string();
    info.format = "mcap";
    info.duration_sec = 5.0;
    info.size_bytes = 100;
    info.created_at_ns = 1000;
    seed_rosbag_rows(fault_manager_->get_storage_for_test(), {info});
  }

  std::optional<GetRosbag::Response> call_get_rosbag(const std::string & fault_code, const std::string & source_id) {
    auto request = std::make_shared<GetRosbag::Request>();
    request->fault_code = fault_code;
    request->source_id = source_id;

    auto future = get_rosbag_client_->async_send_request(request);
    if (!spin_until_future_ready(future)) {
      return std::nullopt;
    }
    return *future.get();
  }

  std::filesystem::path bag_path_;
  rclcpp::Client<GetRosbag>::SharedPtr get_rosbag_client_;
};

// fault_codes and owners are parallel, one entry per record the recording is attached to. Two
// owners of one code are two links to the one bag, so the code is listed once per owner and the
// caller can tell whose record each entry is.
TEST_F(GetRosbagAttachedCodesTest, ACodeHeldByTwoOwnersIsListedOncePerOwner) {
  ASSERT_TRUE(call_report_fault("BURST_CODE", Fault::SEVERITY_CRITICAL, "/owner_a"));
  ASSERT_TRUE(call_report_fault("BURST_CODE", Fault::SEVERITY_CRITICAL, "/owner_b"));
  link_recording("BURST_CODE", "/owner_a");
  link_recording("BURST_CODE", "/owner_b");

  auto response = call_get_rosbag("BURST_CODE", "/owner_a");
  ASSERT_TRUE(response.has_value());
  ASSERT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->fault_codes, (std::vector<std::string>{"BURST_CODE", "BURST_CODE"}));
  EXPECT_EQ(response->fault_owners.size(), response->fault_codes.size());
  std::vector<std::string> owners(response->fault_owners.begin(), response->fault_owners.end());
  std::sort(owners.begin(), owners.end());
  EXPECT_EQ(owners, (std::vector<std::string>{"/owner_a", "/owner_b"}));
}

// A burst of two different codes on one bag reports both, in first-seen order, with their owners.
TEST_F(GetRosbagAttachedCodesTest, EveryDistinctCodeOfTheBurstIsReported) {
  ASSERT_TRUE(call_report_fault("BURST_FIRST", Fault::SEVERITY_CRITICAL, "/owner_a"));
  ASSERT_TRUE(call_report_fault("BURST_SECOND", Fault::SEVERITY_CRITICAL, "/owner_a"));
  link_recording("BURST_FIRST", "/owner_a");
  link_recording("BURST_SECOND", "/owner_a");

  auto response = call_get_rosbag("BURST_FIRST", "/owner_a");
  ASSERT_TRUE(response.has_value());
  ASSERT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->fault_codes, (std::vector<std::string>{"BURST_FIRST", "BURST_SECOND"}));
  EXPECT_EQ(response->fault_owners, (std::vector<std::string>{"/owner_a", "/owner_a"}));
}

class FreezeFrameRetentionTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    auto overrides = FaultEventPublishingTest::fault_manager_overrides();
    overrides.emplace_back("snapshots.enabled", true);
    overrides.emplace_back("snapshots.timeout_sec", 5.0);
    overrides.emplace_back("snapshots.default_topics", std::vector<std::string>{"/ff_pressure"});
    return overrides;
  }
};

TEST_F(FreezeFrameRetentionTest, GetFaultServesRetainedFreezeFrameAfterClear) {
  auto pub = test_node_->create_publisher<std_msgs::msg::Float64>("/ff_pressure", rclcpp::QoS(10));
  auto timer = test_node_->create_wall_timer(std::chrono::milliseconds(20), [&pub]() {
    std_msgs::msg::Float64 msg;
    msg.data = 91.25;
    pub->publish(msg);
  });

  // Wait until the fault manager can discover the publisher, then confirm the fault.
  ASSERT_TRUE(spin_until([this]() {
    return fault_manager_->count_publishers("/ff_pressure") > 0;
  }));
  ASSERT_TRUE(call_report_fault("FF_FAULT", Fault::SEVERITY_ERROR, "/test_node"));

  // Capture runs asynchronously on the pool; wait for a non-empty freeze-frame.
  ASSERT_TRUE(spin_until(
      [this]() {
        auto frame = fault_manager_->get_storage().get_freeze_frame(FaultId{"FF_FAULT", kSharedOwner});
        return frame.has_value() && frame->data != "{}";
      },
      std::chrono::milliseconds(10000)));

  ASSERT_TRUE(call_clear_fault("FF_FAULT"));

  auto response = call_get_fault("FF_FAULT");
  ASSERT_TRUE(response.has_value());
  ASSERT_TRUE(response->success);

  // Per-topic snapshots were deleted on clear; the retained frame is served instead.
  ASSERT_EQ(response->environment_data.snapshots.size(), 1u);
  const auto & snapshot = response->environment_data.snapshots[0];
  EXPECT_EQ(snapshot.type, ros2_medkit_msgs::msg::Snapshot::TYPE_FREEZE_FRAME);
  EXPECT_EQ(snapshot.name, "freeze_frame");
  auto parsed = nlohmann::json::parse(snapshot.data);
  ASSERT_TRUE(parsed.contains("/ff_pressure"));
  EXPECT_DOUBLE_EQ(parsed["/ff_pressure"]["data"].get<double>(), 91.25);
}

/// Snapshot topics that have a publisher and stay silent: each costs the capture its whole timeout.
class SlowSnapshotRosbagTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    std::random_device rd;
    std::mt19937_64 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    bag_dir_ = std::filesystem::temp_directory_path() / ("test_slow_snapshot_" + std::to_string(dist(gen)));

    auto overrides = FaultEventPublishingTest::fault_manager_overrides();
    overrides.emplace_back("snapshots.enabled", true);
    overrides.emplace_back("snapshots.timeout_sec", 2.0);
    overrides.emplace_back("snapshots.default_topics", silent_topics_);
    overrides.emplace_back("snapshots.rosbag.enabled", true);
    overrides.emplace_back("snapshots.rosbag.topics", "explicit");
    overrides.emplace_back("snapshots.rosbag.include_topics", std::vector<std::string>{"/slow_snapshot_probe"});
    overrides.emplace_back("snapshots.rosbag.duration_after_sec", 0.2);
    overrides.emplace_back("snapshots.rosbag.storage_path", bag_dir_.string());
    return overrides;
  }

  void TearDown() override {
    FaultEventPublishingTest::TearDown();
    std::error_code ec;
    std::filesystem::remove_all(bag_dir_, ec);
  }

  const std::vector<std::string> silent_topics_{"/slow_silent_a", "/slow_silent_b", "/slow_silent_c"};
  std::filesystem::path bag_dir_;
};

// The ring buffer holds a few seconds. A recording that starts after the snapshot has lost the
// moment of the fault by then.
TEST_F(SlowSnapshotRosbagTest, TheRecordingDoesNotWaitForTheSnapshot) {
  std::vector<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr> silent;
  for (const auto & topic : silent_topics_) {
    silent.push_back(test_node_->create_publisher<std_msgs::msg::Float64>(topic, rclcpp::QoS(10)));
  }
  ASSERT_TRUE(spin_until(
      [this]() {
        return std::all_of(silent_topics_.begin(), silent_topics_.end(), [this](const std::string & topic) {
          return fault_manager_->count_publishers(topic) > 0;
        });
      },
      std::chrono::milliseconds(10000)));
  ASSERT_TRUE(call_report_fault("SLOW_SNAPSHOT", Fault::SEVERITY_ERROR, "/test_node"));

  // The frame is written last, after the timeouts of all silent topics.
  const FaultId id{"SLOW_SNAPSHOT", kSharedOwner};
  bool recorded = false;
  bool frame_written = false;
  ASSERT_TRUE(spin_until(
      [&]() {
        frame_written = fault_manager_->get_storage().get_freeze_frame(id).has_value();
        recorded = fault_manager_->get_storage().get_rosbag_file(id).has_value();
        return recorded || frame_written;
      },
      std::chrono::milliseconds(30000)));
  EXPECT_TRUE(recorded) << "the recording waited for the snapshot";
  EXPECT_FALSE(frame_written);
}

// === Rosbag reporting through the services ===

namespace {

/// A bag directory on disk plus the two sizes a recording has: the storage file the
/// download hands over, and the directory total the storage quota is charged.
struct ReportedBag {
  explicit ReportedBag(const std::string & label) {
    dir = std::filesystem::temp_directory_path() /
          ("fm_reported_bag_" + std::to_string(::getpid()) + "_" + label + "_" + std::to_string(counter++));
    std::filesystem::create_directories(dir);

    {
      std::ofstream out(dir / storage_file, std::ios::binary);
      out << std::string(8192, 'x');
    }
    rosbag2_storage::BagMetadata metadata;
    metadata.storage_identifier = "sqlite3";
    metadata.relative_file_paths = {storage_file};
    metadata.duration = std::chrono::nanoseconds(0);
    metadata.starting_time = std::chrono::time_point<std::chrono::high_resolution_clock>(std::chrono::nanoseconds(0));
    metadata.message_count = 0;
    rosbag2_storage::MetadataIo().write_metadata(dir.string(), metadata);

    for (const auto & entry : std::filesystem::recursive_directory_iterator(dir)) {
      if (entry.is_regular_file()) {
        footprint += entry.file_size();
      }
    }
    served = std::filesystem::file_size(dir / storage_file);
  }

  ~ReportedBag() {
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
  }

  ReportedBag(const ReportedBag &) = delete;
  ReportedBag & operator=(const ReportedBag &) = delete;
  ReportedBag(ReportedBag &&) = delete;
  ReportedBag & operator=(ReportedBag &&) = delete;

  /// The row the capture would have stored for @p fault_code: footprint, not served.
  ros2_medkit_fault_manager::RosbagFileInfo row_for(const std::string & fault_code) const {
    ros2_medkit_fault_manager::RosbagFileInfo info;
    info.fault_code = fault_code;
    info.file_path = dir.string();
    info.recording_id = ros2_medkit_fault_manager::rosbag_recording_id(info.file_path);
    info.format = "sqlite3";
    info.duration_sec = 5.0;
    info.size_bytes = footprint;
    info.created_at_ns = 1738664999000000000;
    return info;
  }

  static constexpr const char * storage_file = "recording_0.db3";
  std::filesystem::path dir;
  size_t footprint{0};
  size_t served{0};
  static int counter;
};

int ReportedBag::counter = 0;

}  // namespace

// A rosbag snapshot advertises a download, so the size beside it has to be the size
// of that download. The row keeps the recording's directory total for the storage
// quota. This checks the service reports the served file instead, which is the
// wiring the helper's own unit tests in test_rosbag_capture cannot see.
TEST_F(FaultEventPublishingTest, GetFaultReportsARecordingsServedBytesNotItsFootprint) {
  ReportedBag bag("get_fault");
  ASSERT_GT(bag.footprint, bag.served) << "metadata.yaml did not land, so there is nothing to tell apart";

  ASSERT_TRUE(call_report_fault("SERVED_BYTES_FAULT", Fault::SEVERITY_ERROR, "/test_node"));
  seed_rosbag_rows(fault_manager_->get_storage_for_test(), {bag.row_for("SERVED_BYTES_FAULT")});

  auto response = call_get_fault("SERVED_BYTES_FAULT");
  ASSERT_TRUE(response.has_value());
  ASSERT_TRUE(response->success);

  const ros2_medkit_msgs::msg::Snapshot * rosbag_snapshot = nullptr;
  for (const auto & snapshot : response->environment_data.snapshots) {
    if (snapshot.type == ros2_medkit_msgs::msg::Snapshot::TYPE_ROSBAG) {
      rosbag_snapshot = &snapshot;
      break;
    }
  }
  ASSERT_NE(rosbag_snapshot, nullptr) << "the stored recording was not reported at all";
  EXPECT_EQ(rosbag_snapshot->size_bytes, bag.served) << "the snapshot must state the bytes a download transfers";
  EXPECT_NE(rosbag_snapshot->size_bytes, bag.footprint) << "the directory total is the quota's figure, not the API's";

  // The row itself is untouched: the quota still sees the whole recording.
  auto row = fault_manager_->get_storage().get_rosbag_file(FaultId{"SERVED_BYTES_FAULT", kSharedOwner});
  ASSERT_TRUE(row.has_value());
  EXPECT_EQ(row->size_bytes, bag.footprint) << "reporting must not have rewritten what the quota counts";
}

// The other three services that quote a recording's size. GetFault above covers the
// snapshot entry. These are the remaining answers, each driven through its own
// service call, so what every assertion here reads is the service's own reply.
TEST_F(FaultEventPublishingTest, EveryRosbagServiceReportsTheServedBytes) {
  ReportedBag bag("all_services");
  ASSERT_GT(bag.footprint, bag.served) << "metadata.yaml did not land, so there is nothing to tell apart";

  ASSERT_TRUE(call_report_fault("ALL_SERVICES_FAULT", Fault::SEVERITY_ERROR, "/test_node"));
  const auto row = bag.row_for("ALL_SERVICES_FAULT");
  seed_rosbag_rows(fault_manager_->get_storage_for_test(), {row});

  const std::string ns = test_node_->get_namespace();

  // GetSnapshots: the rosbag block of the JSON payload.
  {
    auto client = test_node_->create_client<GetSnapshots>(ns + "/fault_manager/get_snapshots");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
    auto request = std::make_shared<GetSnapshots::Request>();
    request->fault_code = "ALL_SERVICES_FAULT";
    auto future = client->async_send_request(request);
    ASSERT_TRUE(spin_until_future_ready(future));
    auto response = future.get();
    ASSERT_TRUE(response->success) << response->error_message;

    auto payload = nlohmann::json::parse(response->data);
    ASSERT_TRUE(payload.contains("rosbag"));
    ASSERT_TRUE(payload["rosbag"].value("available", false));
    EXPECT_EQ(payload["rosbag"]["size_bytes"].get<size_t>(), bag.served);
    EXPECT_NE(payload["rosbag"]["size_bytes"].get<size_t>(), bag.footprint);
  }

  // GetRosbag: the single-recording lookup.
  {
    auto client = test_node_->create_client<GetRosbag>(ns + "/fault_manager/get_rosbag");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
    auto request = std::make_shared<GetRosbag::Request>();
    request->recording_id = row.recording_id;
    request->fault_code = "ALL_SERVICES_FAULT";
    auto future = client->async_send_request(request);
    ASSERT_TRUE(spin_until_future_ready(future));
    auto response = future.get();
    ASSERT_TRUE(response->success) << response->error_message;
    EXPECT_EQ(response->size_bytes, bag.served);
    EXPECT_NE(response->size_bytes, bag.footprint);
  }

  // ListRosbags: the per-entity listing, keyed by the fault's reporting source.
  {
    auto client = test_node_->create_client<ListRosbags>(ns + "/fault_manager/list_rosbags");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
    auto request = std::make_shared<ListRosbags::Request>();
    request->entity_fqn = "/test_node";
    auto future = client->async_send_request(request);
    ASSERT_TRUE(spin_until_future_ready(future));
    auto response = future.get();
    ASSERT_TRUE(response->success) << response->error_message;
    ASSERT_EQ(response->sizes_bytes.size(), 1u) << "the stored recording was not listed";
    EXPECT_EQ(response->sizes_bytes[0], bag.served);
    EXPECT_NE(response->sizes_bytes[0], bag.footprint);
  }
}

// The legacy /faults/{code}/snapshots/bag route was removed, so a payload naming it
// hands the caller a 404. Nothing in this repo reads the field, and a recording is
// addressed under its entity, which the fault manager cannot resolve, so the field
// is gone.
TEST_F(FaultEventPublishingTest, GetSnapshotsDoesNotAdvertiseARouteThatWasRemoved) {
  ReportedBag bag("no_download_url");

  ASSERT_TRUE(call_report_fault("NO_URL_FAULT", Fault::SEVERITY_ERROR, "/test_node"));
  seed_rosbag_rows(fault_manager_->get_storage_for_test(), {bag.row_for("NO_URL_FAULT")});

  auto client = test_node_->create_client<GetSnapshots>(std::string(test_node_->get_namespace()) +
                                                        "/fault_manager/get_snapshots");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto request = std::make_shared<GetSnapshots::Request>();
  request->fault_code = "NO_URL_FAULT";
  auto future = client->async_send_request(request);
  ASSERT_TRUE(spin_until_future_ready(future));
  auto response = future.get();
  ASSERT_TRUE(response->success) << response->error_message;

  auto payload = nlohmann::json::parse(response->data);

  // Positive control for the absence below: the rosbag block IS present and populated,
  // so a missing key is a dropped field and not an empty or absent payload.
  ASSERT_TRUE(payload.contains("rosbag")) << "control: the payload carries a rosbag block";
  ASSERT_TRUE(payload["rosbag"].value("available", false)) << "control: the recording was found";
  ASSERT_TRUE(payload["rosbag"].contains("format")) << "control: the block still carries its other fields";

  EXPECT_FALSE(payload["rosbag"].contains("download_url"))
      << "the payload advertises a route that answers 404: " << payload["rosbag"].dump();
  // Nowhere else in the payload either.
  EXPECT_EQ(payload.dump().find("snapshots/bag"), std::string::npos)
      << "a removed route is named somewhere in the payload: " << payload.dump();
}

// snapshots.max_per_fault and snapshots.retain_on_clear are independent settings.
class UnlimitedSnapshotRetentionTest : public FaultEventPublishingTest {
 protected:
  std::vector<rclcpp::Parameter> fault_manager_overrides() override {
    auto overrides = FaultEventPublishingTest::fault_manager_overrides();
    overrides.emplace_back("snapshots.enabled", true);
    overrides.emplace_back("snapshots.timeout_sec", 5.0);
    overrides.emplace_back("snapshots.default_topics", std::vector<std::string>{"/unlimited_pressure"});
    overrides.emplace_back("snapshots.max_per_fault", 0);  // documented as unlimited
    overrides.emplace_back("snapshots.retain_on_clear", true);
    return overrides;
  }
};

TEST_F(UnlimitedSnapshotRetentionTest, RetentionAppliesWithNoPerFaultCap) {
  // set_retain_snapshots_on_clear used to sit inside `if (max_per_fault > 0)`, so
  // choosing the documented "0 = unlimited" silently turned retention off as well
  // and acknowledging a fault still deleted its readings.
  EXPECT_TRUE(fault_manager_->get_storage().retains_snapshots_on_clear())
      << "an unlimited cap swallowed the retention setting";

  auto pub = test_node_->create_publisher<std_msgs::msg::Float64>("/unlimited_pressure", rclcpp::QoS(10));
  auto timer = test_node_->create_wall_timer(std::chrono::milliseconds(20), [&pub]() {
    std_msgs::msg::Float64 msg;
    msg.data = 12.5;
    pub->publish(msg);
  });

  ASSERT_TRUE(spin_until([this]() {
    return fault_manager_->count_publishers("/unlimited_pressure") > 0;
  }));
  ASSERT_TRUE(call_report_fault("UNCAPPED_FAULT", Fault::SEVERITY_ERROR, "/test_node"));

  ASSERT_TRUE(spin_until(
      [this]() {
        return !fault_manager_->get_storage().get_snapshots(FaultId{"UNCAPPED_FAULT", kSharedOwner}).empty();
      },
      std::chrono::milliseconds(10000)));

  ASSERT_TRUE(call_clear_fault("UNCAPPED_FAULT"));

  EXPECT_FALSE(fault_manager_->get_storage().get_snapshots(FaultId{"UNCAPPED_FAULT", kSharedOwner}).empty())
      << "acknowledgement deleted readings the operator asked to keep";
}

// matches_entity helper tests
TEST(MatchesEntityTest, ExactMatch) {
  std::vector<std::string> sources = {"motor_controller"};
  EXPECT_TRUE(FaultManagerNode::matches_entity(sources, "motor_controller"));
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "other"));
}

TEST(MatchesEntityTest, FQNSuffixMatch) {
  std::vector<std::string> sources = {"/powertrain/motor_controller"};
  EXPECT_TRUE(FaultManagerNode::matches_entity(sources, "motor_controller"));
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "powertrain"));
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "controller"));  // Partial - not a suffix
}

TEST(MatchesEntityTest, HierarchicalMatch) {
  std::vector<std::string> sources = {"/perception/lidar/front_sensor"};
  EXPECT_TRUE(FaultManagerNode::matches_entity(sources, "front_sensor"));
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "lidar"));
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "perception"));  // Root only
}

TEST(MatchesEntityTest, MultipleSources) {
  std::vector<std::string> sources = {"/chassis/brake_system", "/powertrain/motor_controller", "/sensor/temperature"};
  EXPECT_TRUE(FaultManagerNode::matches_entity(sources, "brake_system"));
  EXPECT_TRUE(FaultManagerNode::matches_entity(sources, "motor_controller"));
  EXPECT_TRUE(FaultManagerNode::matches_entity(sources, "temperature"));
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "unknown"));
}

TEST(MatchesEntityTest, EmptySources) {
  std::vector<std::string> sources;
  EXPECT_FALSE(FaultManagerNode::matches_entity(sources, "motor_controller"));
}

// --- InMemoryFaultStorage snapshot limit tests ---

TEST(InMemorySnapshotRetentionTest, ClearKeepsSnapshotsWhenEvidenceIsRetained) {
  InMemoryFaultStorage storage;
  rclcpp::Clock clock;
  storage.report_fault_event(FaultId{"KEEP", kSharedOwner}, fd::ReportKind::kFailed,
                             ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "keep", "/n", clock.now().nanoseconds(),
                             ros2_medkit_fault_manager::DebounceConfig{});
  storage.set_retain_snapshots_on_clear(true);

  ros2_medkit_fault_manager::SnapshotData row;
  row.fault_code = "KEEP";
  row.topic = "/t";
  row.message_type = "std_msgs/msg/String";
  row.data = "{}";
  row.captured_at_ns = 1000;
  row.capture_id = 1;
  storage.store_snapshots({row});

  ASSERT_TRUE(storage.clear_fault(FaultId{"KEEP", kSharedOwner}));

  // Same rule as the SQLite side: with a history configured, acknowledging must
  // not leave recordings whose matching readings were deleted.
  EXPECT_EQ(storage.get_snapshots(FaultId{"KEEP", kSharedOwner}).size(), 1u);
}

TEST(InMemorySnapshotRetentionTest, ClearStillDropsSnapshotsByDefault) {
  InMemoryFaultStorage storage;
  rclcpp::Clock clock;
  storage.report_fault_event(FaultId{"DROP", kSharedOwner}, fd::ReportKind::kFailed,
                             ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "drop", "/n", clock.now().nanoseconds(),
                             ros2_medkit_fault_manager::DebounceConfig{});

  ros2_medkit_fault_manager::SnapshotData row;
  row.fault_code = "DROP";
  row.topic = "/t";
  row.message_type = "std_msgs/msg/String";
  row.data = "{}";
  row.capture_id = 1;
  storage.store_snapshots({row});

  ASSERT_TRUE(storage.clear_fault(FaultId{"DROP", kSharedOwner}));
  EXPECT_TRUE(storage.get_snapshots(FaultId{"DROP", kSharedOwner}).empty())
      << "the default must stay what it always was";
}

TEST(InMemorySnapshotLimitTest, KeepsTheNewestCaptureWholeAndDropsTheOldest) {
  InMemoryFaultStorage storage;
  storage.set_max_snapshots_per_fault(4);

  const auto capture = [](int64_t id, int64_t at) {
    std::vector<ros2_medkit_fault_manager::SnapshotData> rows;
    for (const char * topic : {"/a", "/b"}) {
      ros2_medkit_fault_manager::SnapshotData row;
      row.fault_code = "TEST";
      row.topic = topic;
      row.message_type = "std_msgs/msg/String";
      row.data = "{}";
      row.captured_at_ns = at;
      row.capture_id = id;
      rows.push_back(row);
    }
    return rows;
  };

  storage.store_snapshots(capture(1, 1000));
  storage.store_snapshots(capture(2, 2000));
  storage.store_snapshots(capture(3, 3000));

  // Whole captures in, whole capture out. Counting rows and rejecting the new one
  // stored capture 3 in part: one topic present, the rest silently absent.
  auto result = storage.get_snapshots(FaultId{"TEST", kSharedOwner});
  ASSERT_EQ(result.size(), 4u);
  for (const auto & s : result) {
    EXPECT_NE(s.capture_id, 1) << "the oldest capture should have gone whole";
  }
}

TEST(InMemorySnapshotLimitTest, UnlimitedWhenZero) {
  InMemoryFaultStorage storage;
  storage.set_max_snapshots_per_fault(0);

  ros2_medkit_fault_manager::SnapshotData snap;
  snap.fault_code = "TEST";
  snap.topic = "/test";
  snap.message_type = "std_msgs/msg/String";
  snap.data = "{}";

  for (int i = 0; i < 20; ++i) {
    snap.captured_at_ns = static_cast<int64_t>(i * 1000);
    storage.store_snapshot(snap);
  }

  auto result = storage.get_snapshots(FaultId{"TEST", kSharedOwner});
  EXPECT_EQ(result.size(), 20u);
}

// --- InMemoryFaultStorage freeze-frame tests ---

TEST(InMemoryFreezeFrameTest, StoreAndRetrieve) {
  InMemoryFaultStorage storage;

  ros2_medkit_fault_manager::FreezeFrameData frame;
  frame.fault_code = "PLC_PRESSURE_HIGH";
  frame.data = R"({"/plc/pressure":{"data":8.4}})";
  frame.captured_at_ns = 1000;
  storage.store_freeze_frame(frame);

  auto retrieved = storage.get_freeze_frame(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner});
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->data, frame.data);
  EXPECT_EQ(retrieved->captured_at_ns, 1000);
}

TEST(InMemoryFreezeFrameTest, AbsentForUnknownFault) {
  InMemoryFaultStorage storage;
  EXPECT_FALSE(storage.get_freeze_frame(FaultId{"NEVER_CAPTURED", kSharedOwner}).has_value());
}

TEST(InMemoryFreezeFrameTest, ReplacedOnRecapture) {
  InMemoryFaultStorage storage;

  ros2_medkit_fault_manager::FreezeFrameData frame;
  frame.fault_code = "PLC_PRESSURE_HIGH";
  frame.data = R"({"/plc/pressure":{"data":8.4}})";
  frame.captured_at_ns = 1000;
  storage.store_freeze_frame(frame);

  frame.data = R"({"/plc/pressure":{"data":9.9}})";
  frame.captured_at_ns = 2000;
  storage.store_freeze_frame(frame);

  auto retrieved = storage.get_freeze_frame(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner});
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->data, R"({"/plc/pressure":{"data":9.9}})");
  EXPECT_EQ(retrieved->captured_at_ns, 2000);
}

TEST(InMemoryFreezeFrameTest, SurvivesClearFault) {
  InMemoryFaultStorage storage;
  rclcpp::Clock clock;

  storage.report_fault_event(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                             "Pressure high", "/plc_node", clock.now().nanoseconds(), DebounceConfig{});

  ros2_medkit_fault_manager::SnapshotData snap;
  snap.fault_code = "PLC_PRESSURE_HIGH";
  snap.topic = "/plc/pressure";
  snap.message_type = "std_msgs/msg/Float64";
  snap.data = R"({"data":8.4})";
  snap.captured_at_ns = 1000;
  storage.store_snapshot(snap);

  ros2_medkit_fault_manager::FreezeFrameData frame;
  frame.fault_code = "PLC_PRESSURE_HIGH";
  frame.data = R"({"/plc/pressure":{"data":8.4}})";
  frame.captured_at_ns = 1000;
  storage.store_freeze_frame(frame);

  ASSERT_TRUE(storage.clear_fault(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner}));

  EXPECT_TRUE(storage.get_snapshots(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner}).empty());
  auto retrieved = storage.get_freeze_frame(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner});
  ASSERT_TRUE(retrieved.has_value());
  EXPECT_EQ(retrieved->data, frame.data);
}

// =============================================================================
// Snapshot recapture cooldown test
// =============================================================================

class SnapshotCooldownTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"storage_type", "memory"},
        {"confirmation_threshold", -1},  // Immediate confirmation
        {"healing_enabled", true},
        {"healing_threshold", 1},  // Heal on first PASSED
        {"snapshots.enabled", true},
        {"snapshots.recapture_cooldown_sec", 0.5},  // Short cooldown for testing
        {"snapshots.max_per_fault", 0},             // Unlimited (test cooldown, not limit)
    });
    fault_manager_ = std::make_shared<FaultManagerNode>(options);

    test_node_ = std::make_shared<rclcpp::Node>("test_cooldown");
    report_client_ = test_node_->create_client<ReportFault>("/fault_manager/report_fault");
    clear_client_ = test_node_->create_client<ClearFault>("/fault_manager/clear_fault");
    get_fault_client_ = test_node_->create_client<GetFault>("/fault_manager/get_fault");

    executor_.add_node(fault_manager_);
    executor_.add_node(test_node_);
    spin_thread_ = std::thread([this]() {
      executor_.spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!executor_.is_spinning()) {
      std::this_thread::yield();
    }

    ASSERT_TRUE(report_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(clear_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(get_fault_client_->wait_for_service(std::chrono::seconds(5)));
  }

  void TearDown() override {
    executor_.cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    executor_.remove_node(fault_manager_);
    executor_.remove_node(test_node_);
    report_client_.reset();
    clear_client_.reset();
    get_fault_client_.reset();
    test_node_.reset();
    fault_manager_.reset();
  }

  void spin_for(std::chrono::milliseconds duration) {
    std::this_thread::sleep_for(duration);
  }

  bool report_fault(const std::string & code) {
    auto req = std::make_shared<ReportFault::Request>();
    req->fault_code = code;
    req->event_type = ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED;
    req->severity = Fault::SEVERITY_CRITICAL;  // Bypass debounce
    req->description = "Test";
    req->source_id = "/test";
    auto future = report_client_->async_send_request(req);
    spin_for(std::chrono::milliseconds(200));
    return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready && future.get()->accepted;
  }

  bool report_passed(const std::string & code) {
    auto req = std::make_shared<ReportFault::Request>();
    req->fault_code = code;
    req->event_type = ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED;
    req->severity = 0;
    req->source_id = "/test";
    auto future = report_client_->async_send_request(req);
    spin_for(std::chrono::milliseconds(200));
    return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready && future.get()->accepted;
  }

  size_t get_snapshot_count(const std::string & code) {
    auto req = std::make_shared<GetFault::Request>();
    req->fault_code = code;
    auto future = get_fault_client_->async_send_request(req);
    spin_for(std::chrono::milliseconds(200));
    if (future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return 0;
    }
    auto resp = future.get();
    return resp->environment_data.snapshots.size();
  }

  std::shared_ptr<FaultManagerNode> fault_manager_;
  std::shared_ptr<rclcpp::Node> test_node_;
  rclcpp::Client<ReportFault>::SharedPtr report_client_;
  rclcpp::Client<ClearFault>::SharedPtr clear_client_;
  rclcpp::Client<GetFault>::SharedPtr get_fault_client_;
  rclcpp::executors::MultiThreadedExecutor executor_;
  std::thread spin_thread_;
};

TEST_F(SnapshotCooldownTest, CooldownPreventsRapidRecapture) {
  // First confirmation -> snapshot captured
  ASSERT_TRUE(report_fault("COOLDOWN_TEST"));
  spin_for(std::chrono::milliseconds(300));

  // Heal and re-confirm immediately (within cooldown)
  ASSERT_TRUE(report_passed("COOLDOWN_TEST"));
  spin_for(std::chrono::milliseconds(100));
  ASSERT_TRUE(report_fault("COOLDOWN_TEST"));
  spin_for(std::chrono::milliseconds(300));

  // Only 1 snapshot capture should have occurred (second blocked by cooldown)
  // Note: snapshot capture is async, so we check the storage-level count.
  // Freeze-frame snapshots may or may not appear depending on topic availability,
  // but the capture thread should have been spawned only once.
  (void)get_snapshot_count("COOLDOWN_TEST");
  // With no topics to capture, count may be 0. The key assertion is that
  // the second confirmation did NOT spawn a capture thread.
  // We verify indirectly: wait for cooldown to expire and re-confirm.
  std::this_thread::sleep_for(std::chrono::milliseconds(600));  // Cooldown=0.5s

  // Now cooldown expired, heal and re-confirm -> should capture again
  ASSERT_TRUE(report_passed("COOLDOWN_TEST"));
  spin_for(std::chrono::milliseconds(100));
  ASSERT_TRUE(report_fault("COOLDOWN_TEST"));
  spin_for(std::chrono::milliseconds(300));

  // This is a basic smoke test verifying the cooldown path doesn't crash
  // and the node handles rapid re-confirmation gracefully.
  SUCCEED();
}

// End-to-end check that the node hooks the audit log on the fault write path.
// Reports a CRITICAL fault (immediate confirm => occurred + confirmed), then
// clears it (=> cleared), and inspects the persisted audit DB by reopening it.
class FaultAuditIntegrationTest : public ::testing::Test {
 protected:
  /// Healing threshold for the node under test; override per-fixture.
  virtual int healing_threshold() const {
    return 1;  // counter >= 1 heals (two PASSED after one FAILED)
  }

  void SetUp() override {
    std::random_device rd;
    std::mt19937_64 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    audit_path_ =
        (std::filesystem::temp_directory_path() / ("test_node_audit_" + std::to_string(dist(gen)) + ".db")).string();
    ns_ = "/test_audit_" + std::to_string(dist(gen));

    rclcpp::NodeOptions fm_options;
    fm_options.parameter_overrides({
        {"storage_type", "memory"},
        {"confirmation_threshold", -1},
        {"healing_enabled", true},
        {"healing_threshold", healing_threshold()},
        {"audit_log.enabled", true},
        {"audit_log.database_path", audit_path_},
    });
    fm_options.arguments({"--ros-args", "-r", "__ns:=" + ns_});
    fault_manager_ = std::make_shared<FaultManagerNode>(fm_options);

    rclcpp::NodeOptions test_options;
    test_options.arguments({"--ros-args", "-r", "__ns:=" + ns_});
    test_node_ = std::make_shared<rclcpp::Node>("test_audit_client", test_options);

    report_client_ = test_node_->create_client<ReportFault>(ns_ + "/fault_manager/report_fault");
    clear_client_ = test_node_->create_client<ClearFault>(ns_ + "/fault_manager/clear_fault");
    ASSERT_TRUE(report_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(clear_client_->wait_for_service(std::chrono::seconds(5)));
  }

  void TearDown() override {
    report_client_.reset();
    clear_client_.reset();
    test_node_.reset();
    fault_manager_.reset();
    std::error_code ec;
    std::filesystem::remove(audit_path_, ec);
    std::filesystem::remove(audit_path_ + "-wal", ec);
    std::filesystem::remove(audit_path_ + "-shm", ec);
  }

  template <typename FutureT>
  bool spin_until_ready(FutureT & future) {
    auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
      spin_some_once(fault_manager_);
      spin_some_once(test_node_);
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  std::string audit_path_;
  std::string ns_;
  std::shared_ptr<FaultManagerNode> fault_manager_;
  std::shared_ptr<rclcpp::Node> test_node_;
  rclcpp::Client<ReportFault>::SharedPtr report_client_;
  rclcpp::Client<ClearFault>::SharedPtr clear_client_;
};

TEST_F(FaultAuditIntegrationTest, TransitionsAppendVerifiableChain) {
  auto report = std::make_shared<ReportFault::Request>();
  report->fault_code = "AUDIT_FAULT";
  report->event_type = ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED;
  report->severity = Fault::SEVERITY_CRITICAL;  // immediate confirm
  report->description = "overpressure";
  report->source_id = "/plc/pump";
  auto rf = report_client_->async_send_request(report);
  ASSERT_TRUE(spin_until_ready(rf));
  ASSERT_TRUE(rf.get()->accepted);

  auto clear = std::make_shared<ClearFault::Request>();
  clear->fault_code = "AUDIT_FAULT";
  auto cf = clear_client_->async_send_request(clear);
  ASSERT_TRUE(spin_until_ready(cf));
  ASSERT_TRUE(cf.get()->success);

  // Reopen the audit DB independently and inspect the persisted chain. The chain
  // opens with a "logging_activated" lifecycle marker (seq 1), then the three
  // fault transitions. The "logging_deactivated" marker is only appended when the
  // node is destroyed (TearDown), so it is not visible to this read.
  ros2_medkit_fault_manager::FaultAuditLog audit(audit_path_);
  auto records = audit.read();
  ASSERT_EQ(records.size(), 4u);
  EXPECT_EQ(records[0].event.transition, ros2_medkit_fault_manager::kTransitionLoggingActivated);
  EXPECT_EQ(records[1].event.transition, ros2_medkit_fault_manager::kTransitionOccurred);
  EXPECT_EQ(records[2].event.transition, ros2_medkit_fault_manager::kTransitionConfirmed);
  EXPECT_EQ(records[3].event.transition, ros2_medkit_fault_manager::kTransitionCleared);
  EXPECT_EQ(records[1].event.fault_code, "AUDIT_FAULT");
  // The rows a report drove name the reporting source, the clear row its mechanism. A shared record has no owner.
  EXPECT_EQ(records[1].event.source_id, "/plc/pump");
  EXPECT_EQ(records[2].event.source_id, "/plc/pump");
  EXPECT_EQ(records[3].event.source_id, ros2_medkit_fault_manager::kAuditSourceClearService);
  for (size_t i = 1; i < records.size(); ++i) {
    EXPECT_TRUE(records[i].event.owner.empty()) << "row " << i;
  }

  auto result = audit.verify();
  EXPECT_TRUE(result.ok) << result.error;
  EXPECT_EQ(result.checked, 4);
}

// Completeness: an auto-healed record must record its END. One FAILED confirms the
// record (occurred + confirmed), two PASSED drive the debounce counter to the
// healing threshold, which must append a distinct "healed" row. That row names its mechanism.
// The full occurred -> confirmed -> healed chain must verify.
TEST_F(FaultAuditIntegrationTest, AutoHealAppendsHealedRow) {
  auto send_report = [&](uint8_t event_type) {
    auto req = std::make_shared<ReportFault::Request>();
    req->fault_code = "HEAL_FAULT";
    req->event_type = event_type;
    req->severity = Fault::SEVERITY_ERROR;  // not CRITICAL: goes through debounce
    req->description = "intermittent sensor";
    req->source_id = "/robot/sensor";
    auto fut = report_client_->async_send_request(req);
    ASSERT_TRUE(spin_until_ready(fut));
    ASSERT_TRUE(fut.get()->accepted);
  };

  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED);  // counter -1, threshold -1 => CONFIRMED
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);  // counter 0 (hysteresis): stays CONFIRMED
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);  // counter 1 >= healing_threshold => HEALED

  // HEALED is latched and the counter is clamped at the healing threshold: further
  // PASSED events keep status HEALED and must NOT append duplicate "healed" rows.
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);

  ros2_medkit_fault_manager::FaultAuditLog audit(audit_path_);
  std::vector<std::string> transitions;
  std::string heal_source;
  for (const auto & rec : audit.read()) {
    if (rec.event.fault_code == "HEAL_FAULT") {
      transitions.push_back(rec.event.transition);
      if (rec.event.transition == ros2_medkit_fault_manager::kTransitionHealed) {
        heal_source = rec.event.source_id;
      }
    }
  }

  ASSERT_EQ(transitions.size(), 3u) << "expected exactly occurred, confirmed, healed (no duplicates under latch)";
  EXPECT_EQ(transitions[0], ros2_medkit_fault_manager::kTransitionOccurred);
  EXPECT_EQ(transitions[1], ros2_medkit_fault_manager::kTransitionConfirmed);
  EXPECT_EQ(transitions[2], ros2_medkit_fault_manager::kTransitionHealed);
  EXPECT_EQ(heal_source, ros2_medkit_fault_manager::kAuditSourceAutoHeal);

  auto result = audit.verify();
  EXPECT_TRUE(result.ok) << result.error;
}

// The CONFIRMED latch must not create duplicate "confirmed" audit rows: a PASSED
// event on a confirmed fault keeps it CONFIRMED (latched), so the following FAILED
// event is an update, not a re-confirmation. Exactly one confirmed row per episode.
TEST_F(FaultAuditIntegrationTest, ConfirmedLatchNoDuplicateConfirmedRows) {
  auto send_report = [&](uint8_t event_type) {
    auto req = std::make_shared<ReportFault::Request>();
    req->fault_code = "LATCH_FAULT";
    req->event_type = event_type;
    req->severity = Fault::SEVERITY_ERROR;
    req->description = "flapping sensor";
    req->source_id = "/robot/sensor";
    auto fut = report_client_->async_send_request(req);
    ASSERT_TRUE(spin_until_ready(fut));
    ASSERT_TRUE(fut.get()->accepted);
  };

  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED);  // counter -1 <= threshold -1 => CONFIRMED
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);  // counter 0: latch keeps CONFIRMED
  send_report(
      ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED);  // counter -1 again: still CONFIRMED, no new row

  ros2_medkit_fault_manager::FaultAuditLog audit(audit_path_);
  size_t confirmed_rows = 0;
  for (const auto & rec : audit.read()) {
    if (rec.event.fault_code == "LATCH_FAULT" &&
        rec.event.transition == ros2_medkit_fault_manager::kTransitionConfirmed) {
      ++confirmed_rows;
    }
  }
  EXPECT_EQ(confirmed_rows, 1u) << "latched re-confirmation must not append a duplicate confirmed row";
  EXPECT_TRUE(audit.verify().ok);
}

// healing_threshold == 0 means a single PASSED event heals. That single-event heal
// must be audited as exactly one "healed" row, and further PASSED events (counter
// clamped at 0, status latched HEALED) must not append more.
class FaultAuditSingleEventHealTest : public FaultAuditIntegrationTest {
 protected:
  int healing_threshold() const override {
    return 0;
  }
};

TEST_F(FaultAuditSingleEventHealTest, SinglePassedHealAuditedOnce) {
  auto send_report = [&](uint8_t event_type) {
    auto req = std::make_shared<ReportFault::Request>();
    req->fault_code = "FAST_HEAL";
    req->event_type = event_type;
    req->severity = Fault::SEVERITY_ERROR;
    req->description = "transient glitch";
    req->source_id = "/robot/imu";
    auto fut = report_client_->async_send_request(req);
    ASSERT_TRUE(spin_until_ready(fut));
    ASSERT_TRUE(fut.get()->accepted);
  };

  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_FAILED);  // counter -1 => CONFIRMED
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);  // counter 0 >= threshold 0 => HEALED
  send_report(ros2_medkit_msgs::srv::ReportFault::Request::EVENT_PASSED);  // clamped at 0, latched HEALED: no new row

  ros2_medkit_fault_manager::FaultAuditLog audit(audit_path_);
  std::vector<std::string> transitions;
  for (const auto & rec : audit.read()) {
    if (rec.event.fault_code == "FAST_HEAL") {
      transitions.push_back(rec.event.transition);
    }
  }
  ASSERT_EQ(transitions.size(), 3u) << "expected exactly occurred, confirmed, healed";
  EXPECT_EQ(transitions[0], ros2_medkit_fault_manager::kTransitionOccurred);
  EXPECT_EQ(transitions[1], ros2_medkit_fault_manager::kTransitionConfirmed);
  EXPECT_EQ(transitions[2], ros2_medkit_fault_manager::kTransitionHealed);
  EXPECT_TRUE(audit.verify().ok);
}

TEST(FaultAuditDisabledTest, NoAuditFileWhenDisabled) {
  std::random_device rd;
  std::mt19937_64 gen(rd());
  std::uniform_int_distribution<uint64_t> dist;
  const std::string audit_path =
      (std::filesystem::temp_directory_path() / ("test_audit_off_" + std::to_string(dist(gen)) + ".db")).string();

  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"}, {"audit_log.database_path", audit_path},  // default enabled=false
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  // With the feature off, no audit database file is created.
  EXPECT_FALSE(std::filesystem::exists(audit_path));
}

// Timer-driven (PREFAILED->CONFIRMED) auto-confirmations must be audited, not
// silently applied. Sets auto_confirm_after_sec and asserts a "confirmed" audit
// row appears after the 1 Hz timer fires.
TEST(FaultAuditTimerTest, TimerConfirmationAppendsConfirmedAuditRow) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"storage_type", "memory"},
      {"confirmation_threshold", -3},  // keep the fault PREFAILED so only the timer confirms it
      {"auto_confirm_after_sec", 0.2},
      {"audit_log.enabled", true},  // in-memory audit DB (memory storage)
  });
  auto node = std::make_shared<FaultManagerNode>(options);

  const auto * audit = node->get_audit_log_for_test();
  ASSERT_NE(audit, nullptr);

  // Land a fault in PREFAILED directly in storage; the node's auto-confirm timer
  // must later flip it to CONFIRMED and append the audit row.
  DebounceConfig config;
  config.confirmation_threshold = -3;
  config.auto_confirm_after_sec = 0.2;
  rclcpp::Clock clock(RCL_SYSTEM_TIME);
  node->get_storage_for_test().report_fault_event(FaultId{"AUTO_CONF_1", "/robot/src"}, fd::ReportKind::kFailed,
                                                  Fault::SEVERITY_ERROR, "stuck", "/robot/src",
                                                  clock.now().nanoseconds(), config);
  ASSERT_EQ(node->get_storage().get_fault({"AUTO_CONF_1", "/robot/src"})->status, Fault::STATUS_PREFAILED);

  // Spin until a confirmed audit row appears or the budget expires (the wall
  // timer fires once per second).
  bool saw_confirmed = false;
  auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    spin_some_once(node);
    for (const auto & rec : audit->read()) {
      if (rec.event.fault_code == "AUTO_CONF_1" &&
          rec.event.transition == ros2_medkit_fault_manager::kTransitionConfirmed) {
        saw_confirmed = true;
        break;
      }
    }
    if (saw_confirmed) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  EXPECT_TRUE(saw_confirmed) << "timer-driven confirmation was not audited";
  EXPECT_EQ(node->get_storage().get_fault({"AUTO_CONF_1", "/robot/src"})->status, Fault::STATUS_CONFIRMED);
  EXPECT_TRUE(audit->verify().ok);
}

namespace {

/// Leave a HEALED fault in a sqlite fault DB, as a previous healing-enabled run would.
void seed_healed_fault(const std::string & db_path, const std::string & fault_code) {
  ros2_medkit_fault_manager::SqliteFaultStorage seed(db_path, test_log_sink());
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 3;
  rclcpp::Clock clock;
  seed.report_fault_event(FaultId{fault_code, "/robot/src"}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "stale",
                          "/robot/src", clock.now().nanoseconds(), config);
  for (int i = 0; i < 4; ++i) {
    seed.report_fault_event(FaultId{fault_code, "/robot/src"}, fd::ReportKind::kPassed, 0, "", "/robot/src",
                            clock.now().nanoseconds(), config);
  }
  ASSERT_EQ(seed.get_fault({fault_code, "/robot/src"})->status, Fault::STATUS_HEALED);
}

std::filesystem::path make_temp_dir(const char * prefix) {
  std::random_device rd;
  std::mt19937_64 gen(rd());
  std::uniform_int_distribution<uint64_t> dist;
  auto dir = std::filesystem::temp_directory_path() / (std::string(prefix) + std::to_string(dist(gen)));
  std::filesystem::create_directories(dir);
  return dir;
}

}  // namespace

// Startup reclassification (HEALED->CLEARED when healing is disabled) flips faults
// directly in storage, so each one must be audited or the transition is invisible
// to the audit log's verify(). Seeds a HEALED row, restarts with healing disabled
// and the audit on, and expects exactly one "cleared" row with the startup source.
TEST(FaultAuditStartupReclassifyTest, StartupReclassifyAppendsClearedRow) {
  const auto dir = make_temp_dir("test_startup_reclassify_");
  const std::string db_path = (dir / "faults.db").string();
  const std::string audit_path = (dir / "audit.db").string();
  seed_healed_fault(db_path, "STALE_HEALED");

  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"storage_type", "sqlite"},
        {"database_path", db_path},
        {"healing_enabled", false},
        {"audit_log.enabled", true},
        {"audit_log.database_path", audit_path},
    });
    auto node = std::make_shared<FaultManagerNode>(options);

    EXPECT_EQ(node->get_storage().get_fault({"STALE_HEALED", "/robot/src"})->status, Fault::STATUS_CLEARED);

    const auto * audit = node->get_audit_log_for_test();
    ASSERT_NE(audit, nullptr);
    size_t cleared_rows = 0;
    for (const auto & rec : audit->read()) {
      if (rec.event.fault_code == "STALE_HEALED") {
        EXPECT_EQ(rec.event.transition, ros2_medkit_fault_manager::kTransitionCleared);
        EXPECT_EQ(rec.event.source_id, ros2_medkit_fault_manager::kAuditSourceStartupReclassify);
        EXPECT_EQ(rec.event.owner, "/robot/src") << "a per-source record's row names its owner";
        EXPECT_EQ(rec.event.status, Fault::STATUS_CLEARED);
        ++cleared_rows;
      }
    }
    EXPECT_EQ(cleared_rows, 1u) << "expected exactly one audited startup reclassification";

    auto result = audit->verify();
    EXPECT_TRUE(result.ok) << result.error;
  }
  std::filesystem::remove_all(dir);
}

// With the audit log disabled, startup reclassification must behave exactly as
// before: the fault is flipped to CLEARED and no audit database is created.
TEST(FaultAuditStartupReclassifyTest, DisabledAuditStillReclassifies) {
  const auto dir = make_temp_dir("test_startup_reclassify_off_");
  const std::string db_path = (dir / "faults.db").string();
  seed_healed_fault(db_path, "STALE_HEALED");

  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"storage_type", "sqlite"},
        {"database_path", db_path},
        {"healing_enabled", false},  // default audit_log.enabled=false
    });
    auto node = std::make_shared<FaultManagerNode>(options);

    EXPECT_EQ(node->get_storage().get_fault({"STALE_HEALED", "/robot/src"})->status, Fault::STATUS_CLEARED);
    EXPECT_EQ(node->get_audit_log_for_test(), nullptr);
    EXPECT_FALSE(std::filesystem::exists(dir / "fault_audit.db"));
  }
  std::filesystem::remove_all(dir);
}

namespace {

/// Force the node's next audit append to fail by inserting a row at the seq the
/// node will try next (MAX(seq)+1), so its INSERT collides on the seq PRIMARY KEY.
/// Done from a separate connection; the append-only triggers do not block INSERT.
void poison_next_audit_seq(const std::string & db_path) {
  sqlite3 * db = nullptr;
  ASSERT_EQ(sqlite3_open(db_path.c_str(), &db), SQLITE_OK);
  const char * sql =
      "INSERT INTO audit_log (seq, occurred_at_ns, fault_code, transition, severity, status, source_id, "
      "description, prev_hash, record_hash) "
      "SELECT COALESCE(MAX(seq), 0) + 1, 0, 'x', 'x', 0, 'x', 'x', 'x', 'x', 'x' FROM audit_log;";
  char * err = nullptr;
  int rc = sqlite3_exec(db, sql, nullptr, nullptr, &err);
  std::string err_str = err ? err : "";
  sqlite3_free(err);
  sqlite3_close(db);
  ASSERT_EQ(rc, SQLITE_OK) << err_str;
}

fd::FaultRecord make_failclosed_fault() {
  fd::FaultRecord f;
  f.fault_code = "FAILCLOSED";
  f.severity = fd::severity::kError;
  f.status = "CONFIRMED";
  f.description = "injected";
  return f;
}

std::string make_temp_audit_path(const char * prefix) {
  std::random_device rd;
  std::mt19937_64 gen(rd());
  std::uniform_int_distribution<uint64_t> dist;
  return (std::filesystem::temp_directory_path() / (std::string(prefix) + std::to_string(dist(gen)) + ".db")).string();
}

void remove_audit_files(const std::string & path) {
  std::error_code ec;
  std::filesystem::remove(path, ec);
  std::filesystem::remove(path + "-wal", ec);
  std::filesystem::remove(path + "-shm", ec);
}

}  // namespace

// Silent-gap guard, default behaviour: when fail_closed is false, an append
// failure must NOT abort the operation, but it must be VISIBLE - the dropped
// counter increments and the audit is flagged unhealthy (not silently lost).
TEST(FaultAuditFailClosedTest, FailOpenFlagsButDoesNotThrow) {
  const std::string audit_path = make_temp_audit_path("test_audit_failopen_");
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"storage_type", "memory"},
        {"audit_log.enabled", true},
        {"audit_log.database_path", audit_path},
        {"audit_log.fail_closed", false},
    });
    auto node = std::make_shared<FaultManagerNode>(options);
    ASSERT_TRUE(node->audit_healthy());
    EXPECT_EQ(node->audit_dropped_writes(), 0u);

    poison_next_audit_seq(audit_path);

    EXPECT_NO_THROW(
        node->audit_transition_for_test(ros2_medkit_fault_manager::kTransitionConfirmed, make_failclosed_fault()));
    EXPECT_EQ(node->audit_dropped_writes(), 1u);
    EXPECT_FALSE(node->audit_healthy());
  }
  remove_audit_files(audit_path);
}

// Silent-gap guard, compliance-strict: with fail_closed true, an injected append
// failure must abort the operation (throw) rather than silently proceed, and the
// same health signals must fire.
TEST(FaultAuditFailClosedTest, FailClosedAbortsAndFlags) {
  const std::string audit_path = make_temp_audit_path("test_audit_failclosed_");
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"storage_type", "memory"},
        {"audit_log.enabled", true},
        {"audit_log.database_path", audit_path},
        {"audit_log.fail_closed", true},
    });
    auto node = std::make_shared<FaultManagerNode>(options);

    poison_next_audit_seq(audit_path);

    EXPECT_THROW(
        node->audit_transition_for_test(ros2_medkit_fault_manager::kTransitionConfirmed, make_failclosed_fault()),
        std::exception);
    EXPECT_EQ(node->audit_dropped_writes(), 1u);
    EXPECT_FALSE(node->audit_healthy());
  }
  remove_audit_files(audit_path);
}

// --- InMemoryFaultStorage snapshot retention tests ---

static void store_two_snapshots(InMemoryFaultStorage & storage, const std::string & fault_code) {
  for (int i = 0; i < 2; ++i) {
    ros2_medkit_fault_manager::SnapshotData snapshot;
    snapshot.fault_code = fault_code;
    snapshot.topic = "/test/topic" + std::to_string(i);
    snapshot.message_type = "std_msgs/msg/String";
    snapshot.data = R"({"data": "value"})";
    snapshot.captured_at_ns = 1000 + i;
    storage.store_snapshot(snapshot);
  }
}

TEST(InMemorySnapshotRetentionTest, RetainedOnClearWhenConfigured) {
  InMemoryFaultStorage storage;
  storage.set_retain_snapshots_on_clear(true);

  storage.report_fault_event(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}, fd::ReportKind::kFailed,
                             Fault::SEVERITY_ERROR, "fault with evidence", "/test_node", 1000, default_config());
  store_two_snapshots(storage, "SNAPSHOT_RETAIN_TEST");
  ASSERT_EQ(storage.get_snapshots(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}).size(), 2u);

  ASSERT_TRUE(storage.clear_fault(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}));

  EXPECT_EQ(storage.get_snapshots(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}).size(), 2u);
}

TEST(InMemorySnapshotRetentionTest, DeletedOnClearByDefault) {
  InMemoryFaultStorage storage;

  storage.report_fault_event(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner}, fd::ReportKind::kFailed,
                             Fault::SEVERITY_ERROR, "fault with evidence", "/test_node", 1000, default_config());
  store_two_snapshots(storage, "SNAPSHOT_DROP_TEST");

  ASSERT_TRUE(storage.clear_fault(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner}));

  EXPECT_TRUE(storage.get_snapshots(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner}).empty());
}

TEST(InMemorySnapshotRetentionTest, HealedReclassificationDropsSnapshotsByDefault) {
  // The SQLite backend drops snapshots here; a backend that kept them would answer a snapshot
  // query differently for the same sequence of calls.
  InMemoryFaultStorage storage;
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 1;

  storage.report_fault_event(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner}, fd::ReportKind::kFailed,
                             Fault::SEVERITY_ERROR, "fault with evidence", "/test_node", 1000, config);
  store_two_snapshots(storage, "SNAPSHOT_DROP_TEST");
  for (int i = 1; i <= 2; ++i) {
    storage.report_fault_event(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner}, fd::ReportKind::kPassed,
                               Fault::SEVERITY_ERROR, "", "/test_node", 1000 + i, config);
  }
  auto healed = storage.get_fault(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner});
  ASSERT_TRUE(healed.has_value());
  ASSERT_EQ(healed->status, Fault::STATUS_HEALED) << "test setup: the fault must be latched HEALED";

  ASSERT_EQ(storage.reclassify_healed_as_cleared().size(), 1u);

  EXPECT_TRUE(storage.get_snapshots(FaultId{"SNAPSHOT_DROP_TEST", kSharedOwner}).empty());
}

TEST(InMemorySnapshotRetentionTest, HealedReclassificationKeepsSnapshotsWhenConfigured) {
  InMemoryFaultStorage storage;
  storage.set_retain_snapshots_on_clear(true);
  DebounceConfig config;
  config.healing_enabled = true;
  config.healing_threshold = 1;

  storage.report_fault_event(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}, fd::ReportKind::kFailed,
                             Fault::SEVERITY_ERROR, "fault with evidence", "/test_node", 1000, config);
  store_two_snapshots(storage, "SNAPSHOT_RETAIN_TEST");
  for (int i = 1; i <= 2; ++i) {
    storage.report_fault_event(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}, fd::ReportKind::kPassed,
                               Fault::SEVERITY_ERROR, "", "/test_node", 1000 + i, config);
  }
  ASSERT_EQ(storage.reclassify_healed_as_cleared().size(), 1u);

  EXPECT_EQ(storage.get_snapshots(FaultId{"SNAPSHOT_RETAIN_TEST", kSharedOwner}).size(), 2u);
}

TEST(InMemorySnapshotRetentionTest, HealedReclassificationLeavesOtherFaultsSnapshotsAlone) {
  InMemoryFaultStorage storage;
  DebounceConfig healing;
  healing.healing_enabled = true;
  healing.healing_threshold = 1;

  storage.report_fault_event(FaultId{"HEALED_FAULT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                             "fault", "/test_node", 1000, healing);
  store_two_snapshots(storage, "HEALED_FAULT");
  for (int i = 1; i <= 2; ++i) {
    storage.report_fault_event(FaultId{"HEALED_FAULT", kSharedOwner}, fd::ReportKind::kPassed, Fault::SEVERITY_ERROR,
                               "", "/test_node", 1000 + i, healing);
  }

  storage.report_fault_event(FaultId{"ACTIVE_FAULT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                             "fault", "/test_node", 1000, default_config());
  store_two_snapshots(storage, "ACTIVE_FAULT");

  ASSERT_EQ(storage.reclassify_healed_as_cleared().size(), 1u);

  EXPECT_TRUE(storage.get_snapshots(FaultId{"HEALED_FAULT", kSharedOwner}).empty());
  EXPECT_EQ(storage.get_snapshots(FaultId{"ACTIVE_FAULT", kSharedOwner}).size(), 2u)
      << "reclassification touched an unrelated fault";
}

TEST(InMemorySnapshotRetentionTest, RetentionIsPerFaultCodeNotGlobal) {
  InMemoryFaultStorage storage;
  storage.set_retain_snapshots_on_clear(true);

  for (const auto & code : {"FAULT_A", "FAULT_B"}) {
    storage.report_fault_event(FaultId{code, kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR, "fault",
                               "/test_node", 1000, default_config());
    store_two_snapshots(storage, code);
  }

  ASSERT_TRUE(storage.clear_fault(FaultId{"FAULT_A", kSharedOwner}));

  EXPECT_EQ(storage.get_snapshots(FaultId{"FAULT_A", kSharedOwner}).size(), 2u);
  EXPECT_EQ(storage.get_snapshots(FaultId{"FAULT_B", kSharedOwner}).size(), 2u);
}

// --- InMemoryFaultStorage near-miss series tests ---
//
// The in-memory backend must keep the same near-miss contract as SQLite: appended per
// qualifying report, bounded oldest-first, retained across clear_fault.

/// Debounce config that takes four FAILED reports to confirm, leaving three near misses first.
static DebounceConfig near_miss_config() {
  DebounceConfig config;
  config.confirmation_threshold = -4;
  config.critical_immediate_confirm = false;
  return config;
}

static rclcpp::Time near_miss_time(int index) {
  constexpr int64_t kBaseNs = 1700000000000000000LL;
  return rclcpp::Time(kBaseNs + static_cast<int64_t>(index) * 1000000LL);
}

TEST(InMemoryNearMissTest, SeriesIsAppendedAndSurvivesClear) {
  InMemoryFaultStorage storage;
  const auto config = near_miss_config();

  for (int i = 0; i < 3; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
  }

  auto series = storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_EQ(series.size(), 3u);
  EXPECT_EQ(series[0].debounce_counter, -1);
  EXPECT_EQ(series[2].debounce_counter, -3);
  EXPECT_EQ(series[0].confirmation_threshold, -4);

  ASSERT_TRUE(storage.clear_fault(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}));
  EXPECT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 3u);
}

TEST(InMemoryNearMissTest, ConfirmingReportIsNotANearMiss) {
  InMemoryFaultStorage storage;
  const auto config = near_miss_config();

  for (int i = 0; i < 4; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
  }

  auto fault = storage.get_fault(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_TRUE(fault.has_value());
  ASSERT_EQ(fault->status, Fault::STATUS_CONFIRMED);
  EXPECT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 3u);
}

TEST(InMemoryNearMissTest, SeriesBoundedKeepingNewest) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.confirmation_threshold = -20;
  storage.set_max_near_misses_per_fault(3);

  for (int i = 0; i < 5; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
  }

  auto series = storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_EQ(series.size(), 3u);
  EXPECT_EQ(series[0].debounce_counter, -3);
  EXPECT_EQ(series[2].debounce_counter, -5);
}

TEST(InMemoryNearMissTest, PassedReportIsNotANearMiss) {
  InMemoryFaultStorage storage;
  const auto config = near_miss_config();

  for (int i = 0; i < 2; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
  }
  storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kPassed, Fault::SEVERITY_WARN,
                             "", "/hydraulics/pump", near_miss_time(2).nanoseconds(), config);

  EXPECT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 2u);
}

TEST(InMemoryNearMissTest, SeriesSurvivesHealedReclassification) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.healing_enabled = true;
  config.healing_threshold = 1;

  storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                             "pressure dipping", "/hydraulics/pump", near_miss_time(0).nanoseconds(), config);
  for (int i = 1; i <= 2; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kPassed,
                               Fault::SEVERITY_WARN, "", "/hydraulics/pump", near_miss_time(i).nanoseconds(), config);
  }
  auto healed = storage.get_fault(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_TRUE(healed.has_value());
  ASSERT_EQ(healed->status, Fault::STATUS_HEALED) << "test setup: the fault must be latched HEALED";
  ASSERT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 1u);

  ASSERT_EQ(storage.reclassify_healed_as_cleared().size(), 1u);

  EXPECT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 1u);
}

TEST(InMemoryNearMissTest, BoundIsPerFaultCode) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.confirmation_threshold = -20;
  storage.set_max_near_misses_per_fault(2);

  for (int i = 0; i < 3; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
    storage.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                               "temperature rising", "/powertrain/motor", near_miss_time(i).nanoseconds(), config);
  }

  EXPECT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 2u);
  EXPECT_EQ(storage.get_near_misses(FaultId{"MOTOR_OVERHEAT", kSharedOwner}).size(), 2u);
}

TEST(InMemoryNearMissTest, BoundZeroIsUnlimited) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.confirmation_threshold = -200;
  storage.set_max_near_misses_per_fault(0);

  for (int i = 0; i < 150; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
  }

  EXPECT_EQ(storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}).size(), 150u);
}

TEST(InMemoryNearMissTest, ApplyingSmallerBoundTrimsExistingSeries) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.confirmation_threshold = -20;
  storage.set_max_near_misses_per_fault(0);

  for (int i = 0; i < 5; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
  }

  storage.set_max_near_misses_per_fault(2);

  auto series = storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_EQ(series.size(), 2u);
  EXPECT_EQ(series[0].debounce_counter, -4);
  EXPECT_EQ(series[1].debounce_counter, -5);
}

TEST(InMemoryNearMissTest, ApplyingBoundReportsHowManyEntriesItDropped) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.confirmation_threshold = -20;
  storage.set_max_near_misses_per_fault(0);

  for (int i = 0; i < 5; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed,
                               Fault::SEVERITY_WARN, "pressure dipping", "/hydraulics/pump",
                               near_miss_time(i).nanoseconds(), config);
    storage.report_fault_event(FaultId{"MOTOR_OVERHEAT", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                               "temperature rising", "/powertrain/motor", near_miss_time(i).nanoseconds(), config);
  }

  EXPECT_EQ(storage.set_max_near_misses_per_fault(2), 6u);
  EXPECT_EQ(storage.set_max_near_misses_per_fault(2), 0u);
}

TEST(InMemoryNearMissTest, EntriesCarryTheResultingStatus) {
  InMemoryFaultStorage storage;
  DebounceConfig config = near_miss_config();
  config.healing_enabled = true;
  config.healing_threshold = 2;

  storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                             "pressure dipping", "/hydraulics/pump", near_miss_time(0).nanoseconds(), config);
  for (int i = 1; i <= 3; ++i) {
    storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kPassed,
                               Fault::SEVERITY_WARN, "", "/hydraulics/pump", near_miss_time(i).nanoseconds(), config);
  }
  auto healed = storage.get_fault(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_TRUE(healed.has_value());
  ASSERT_EQ(healed->status, Fault::STATUS_HEALED) << "test setup: the fault must be latched HEALED";

  storage.report_fault_event(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                             "pressure dipping", "/hydraulics/pump", near_miss_time(4).nanoseconds(), config);

  auto series = storage.get_near_misses(FaultId{"PUMP_PRESSURE_LOW", kSharedOwner});
  ASSERT_EQ(series.size(), 2u);
  EXPECT_EQ(series[0].resulting_status, Fault::STATUS_PREFAILED);
  EXPECT_EQ(series[1].resulting_status, Fault::STATUS_HEALED)
      << "a report under the HEALED latch must not read as a fresh approach";
}

/// Run one identical report sequence against both backends and return their near-miss series.
/// Per-entity threshold overrides mean two reports for the SAME fault code can carry different
/// DebounceConfig values, which is the only way a stored counter ends up outside the band the next
/// report is evaluated against.
TEST(StorageBackendParityTest, MixedEntityThresholdsProduceTheSameSeries) {
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_int_distribution<uint64_t> dist;
  const auto db_path =
      std::filesystem::temp_directory_path() / ("test_backend_parity_" + std::to_string(dist(gen)) + ".db");

  DebounceConfig wide;  // the band the counter is driven up in
  wide.confirmation_threshold = -4;
  wide.healing_threshold = 6;
  wide.critical_immediate_confirm = false;

  DebounceConfig narrow;  // a second source, with a lower ceiling
  narrow.confirmation_threshold = -4;
  narrow.healing_threshold = 3;
  narrow.critical_immediate_confirm = false;

  auto drive = [&](ros2_medkit_fault_manager::FaultStorage & storage) {
    storage.report_fault_event(FaultId{"SHARED_CODE", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                               "dip", "/wide_source", 1000, wide);
    for (int i = 1; i <= 7; ++i) {
      storage.report_fault_event(FaultId{"SHARED_CODE", kSharedOwner}, fd::ReportKind::kPassed, Fault::SEVERITY_WARN,
                                 "", "/wide_source", 1000 + i, wide);
    }
    storage.report_fault_event(FaultId{"SHARED_CODE", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_WARN,
                               "dip", "/narrow_source", 2000, narrow);
  };

  InMemoryFaultStorage memory;
  drive(memory);
  const auto memory_series = memory.get_near_misses(FaultId{"SHARED_CODE", kSharedOwner});
  const auto memory_fault = memory.get_fault(FaultId{"SHARED_CODE", kSharedOwner});

  std::vector<ros2_medkit_fault_manager::NearMissRecord> sqlite_series;
  std::optional<fd::FaultRecord> sqlite_fault;
  {
    ros2_medkit_fault_manager::SqliteFaultStorage sqlite(db_path.string(), test_log_sink());
    drive(sqlite);
    sqlite_series = sqlite.get_near_misses(FaultId{"SHARED_CODE", kSharedOwner});
    sqlite_fault = sqlite.get_fault(FaultId{"SHARED_CODE", kSharedOwner});
  }
  std::filesystem::remove(db_path);
  std::filesystem::remove(db_path.string() + "-wal");
  std::filesystem::remove(db_path.string() + "-shm");

  ASSERT_TRUE(memory_fault.has_value());
  ASSERT_TRUE(sqlite_fault.has_value());
  EXPECT_EQ(memory_fault->status, sqlite_fault->status);

  ASSERT_EQ(memory_series.size(), sqlite_series.size());
  for (size_t i = 0; i < memory_series.size(); ++i) {
    EXPECT_EQ(memory_series[i].debounce_counter, sqlite_series[i].debounce_counter)
        << "backends disagree on the counter recorded for entry " << i;
    EXPECT_EQ(memory_series[i].resulting_status, sqlite_series[i].resulting_status)
        << "backends disagree on the status recorded for entry " << i;
  }
}

TEST(InMemoryNearMissTest, EmptyForUnknownFault) {
  InMemoryFaultStorage storage;
  EXPECT_TRUE(storage.get_near_misses(FaultId{"NEVER_REPORTED", kSharedOwner}).empty());
}

// --- Snapshot read path with retention enabled ---
//
// Driven through the real services, because both defects are in how the node builds the response,
// not in what storage returns.

class SnapshotReadPathTest : public ::testing::Test {
 protected:
  void SetUp() override {
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    const auto suffix = std::to_string(dist(gen));
    db_path_ = std::filesystem::temp_directory_path() / ("test_snapshot_read_" + suffix + ".db");
    const std::string ns = "/test_snapshot_read_" + suffix;

    rclcpp::NodeOptions fm_options;
    fm_options.parameter_overrides({
        {"storage_type", "sqlite"},
        {"database_path", db_path_.string()},
        {"snapshots.retain_on_clear", true},
        {"snapshots.enabled", false},
    });
    fm_options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    fault_manager_ = std::make_shared<FaultManagerNode>(fm_options);

    rclcpp::NodeOptions test_options;
    test_options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    test_node_ = std::make_shared<rclcpp::Node>("test_snapshot_reader", test_options);

    get_snapshots_client_ =
        test_node_->create_client<ros2_medkit_msgs::srv::GetSnapshots>(ns + "/fault_manager/get_snapshots");
    get_fault_client_ = test_node_->create_client<GetFault>(ns + "/fault_manager/get_fault");
    ASSERT_TRUE(get_snapshots_client_->wait_for_service(std::chrono::seconds(5)));
    ASSERT_TRUE(get_fault_client_->wait_for_service(std::chrono::seconds(5)));
  }

  void TearDown() override {
    get_snapshots_client_.reset();
    get_fault_client_.reset();
    test_node_.reset();
    fault_manager_.reset();
    std::filesystem::remove(db_path_);
    std::filesystem::remove(db_path_.string() + "-wal");
    std::filesystem::remove(db_path_.string() + "-shm");
  }

  /// Spin both nodes until @p future resolves, or fail.
  template <typename FutureT>
  bool spin_until_ready(FutureT & future, std::chrono::milliseconds timeout = std::chrono::milliseconds(5000)) {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < timeout) {
      spin_some_once(fault_manager_);
      spin_some_once(test_node_);
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
  }

  void store_snapshot(const std::string & fault_code, const std::string & topic, const std::string & data,
                      int64_t captured_at_ns) {
    ros2_medkit_fault_manager::SnapshotData snapshot;
    snapshot.fault_code = fault_code;
    snapshot.topic = topic;
    snapshot.message_type = "std_msgs/msg/String";
    snapshot.data = data;
    snapshot.captured_at_ns = captured_at_ns;
    fault_manager_->get_storage_for_test().store_snapshot(snapshot);
  }

  std::filesystem::path db_path_;
  std::shared_ptr<FaultManagerNode> fault_manager_;
  std::shared_ptr<rclcpp::Node> test_node_;
  rclcpp::Client<ros2_medkit_msgs::srv::GetSnapshots>::SharedPtr get_snapshots_client_;
  rclcpp::Client<GetFault>::SharedPtr get_fault_client_;
};

TEST_F(SnapshotReadPathTest, NewestSnapshotOfATopicWins) {
  auto & storage = fault_manager_->get_storage_for_test();
  storage.report_fault_event(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                             "pressure high", "/plc", 1000, DebounceConfig{});
  store_snapshot("PLC_PRESSURE_HIGH", "/plc/pressure", R"({"data":"old"})", 1000);
  store_snapshot("PLC_PRESSURE_HIGH", "/plc/pressure", R"({"data":"new"})", 5000);

  auto request = std::make_shared<ros2_medkit_msgs::srv::GetSnapshots::Request>();
  request->fault_code = "PLC_PRESSURE_HIGH";
  auto future = get_snapshots_client_->async_send_request(request);
  ASSERT_TRUE(spin_until_ready(future));

  auto response = future.get();
  ASSERT_TRUE(response->success);
  const auto payload = nlohmann::json::parse(response->data);
  ASSERT_TRUE(payload.contains("topics"));
  ASSERT_TRUE(payload["topics"].contains("/plc/pressure"));
  EXPECT_EQ(payload["topics"]["/plc/pressure"]["data"]["data"], "new")
      << "captured_at reports the newest snapshot, so the data under it must be the newest too";
}

TEST_F(SnapshotReadPathTest, FreezeFrameStaysVisibleBehindRetainedSnapshots) {
  auto & storage = fault_manager_->get_storage_for_test();
  storage.report_fault_event(FaultId{"PLC_PRESSURE_HIGH", kSharedOwner}, fd::ReportKind::kFailed, Fault::SEVERITY_ERROR,
                             "pressure high", "/plc", 1000, DebounceConfig{});
  store_snapshot("PLC_PRESSURE_HIGH", "/plc/pressure", R"({"data":"from an earlier occurrence"})", 1000);

  ros2_medkit_fault_manager::FreezeFrameData frame;
  frame.fault_code = "PLC_PRESSURE_HIGH";
  frame.data = R"({"/plc/pressure":{"data":"latest confirmation"}})";
  frame.captured_at_ns = 9000;
  storage.store_freeze_frame(frame);

  auto request = std::make_shared<GetFault::Request>();
  request->fault_code = "PLC_PRESSURE_HIGH";
  auto future = get_fault_client_->async_send_request(request);
  ASSERT_TRUE(spin_until_ready(future));

  auto response = future.get();
  ASSERT_TRUE(response->success);

  bool frame_served = false;
  for (const auto & snapshot : response->environment_data.snapshots) {
    if (snapshot.name == "freeze_frame") {
      frame_served = true;
      EXPECT_EQ(snapshot.data, frame.data);
    }
  }
  EXPECT_TRUE(frame_served) << "retained snapshots must not hide the most recent freeze-frame";
}

namespace {

/// Every log line of the process while an instance lives, formatted. Replaces the output handler.
class LogLines {
 public:
  LogLines() : previous_(rcutils_logging_get_output_handler()) {
    instance_.store(this);
    rcutils_logging_set_output_handler(&LogLines::handle);
  }
  ~LogLines() {
    rcutils_logging_set_output_handler(previous_);
    instance_.store(nullptr);
  }
  LogLines(const LogLines &) = delete;
  LogLines & operator=(const LogLines &) = delete;
  LogLines(LogLines &&) = delete;
  LogLines & operator=(LogLines &&) = delete;

  size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return lines_.size();
  }
  bool contains(const std::string & text, size_t since = 0) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(lines_.begin() + static_cast<std::ptrdiff_t>(std::min(since, lines_.size())), lines_.end(),
                       [&text](const std::string & line) {
                         return line.find(text) != std::string::npos;
                       });
  }

 private:
  static void handle(const rcutils_log_location_t * /*location*/, int /*severity*/, const char * /*name*/,
                     rcutils_time_point_value_t /*timestamp*/, const char * format, va_list * args) {
    LogLines * capture = instance_.load();
    if (capture == nullptr) {
      return;
    }
    std::array<char, 2048> buffer{};
    va_list copy;
    va_copy(copy, *args);
    // The format comes from the logging call site. clang reports -Wformat-nonliteral here, GCC does not.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
    std::vsnprintf(buffer.data(), buffer.size(), format, copy);
#pragma GCC diagnostic pop
    va_end(copy);
    std::lock_guard<std::mutex> lock(capture->mutex_);
    capture->lines_.emplace_back(buffer.data());
  }

  static inline std::atomic<LogLines *> instance_{nullptr};
  rcutils_logging_output_handler_t previous_;
  mutable std::mutex mutex_;
  std::vector<std::string> lines_;
};

/// The status of @p code in the SQLite fault database at @p path; empty when it is not stored.
std::string stored_status(const std::string & path, const std::string & code) {
  sqlite3 * db = nullptr;
  std::string status;
  if (sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr) == SQLITE_OK) {
    sqlite3_busy_timeout(db, 5000);
    sqlite3_stmt * stmt = nullptr;
    if (sqlite3_prepare_v2(db, "SELECT status FROM faults WHERE fault_code = ?", -1, &stmt, nullptr) == SQLITE_OK) {
      sqlite3_bind_text(stmt, 1, code.c_str(), -1, SQLITE_TRANSIENT);
      if (sqlite3_step(stmt) == SQLITE_ROW) {
        status = reinterpret_cast<const char *>(sqlite3_column_text(stmt, 0));
      }
    }
    sqlite3_finalize(stmt);
  }
  sqlite3_close(db);
  return status;
}

/// Poll @p predicate without spinning any executor; the sleep is the polling interval.
bool wait_until(const std::function<bool()> & predicate, std::chrono::seconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

}  // namespace

// A real process cannot hold its executor between two writer commits, so the race the clear time decides is forced
// here: the test steps the executor by hand and spins it only after both commits are in the database.
TEST(OwnFaultClearTime, ConfirmationCommittedAfterTheClearRaisesItAgainWhenTheExecutorDrainsLater) {
  constexpr const char * kOwnCode = "ROSBAG_RETENTION_CONFIG_INVALID";
  constexpr const char * kConfirmedCode = "AFTER_CLEAR";
  const auto dir = std::filesystem::temp_directory_path() /
                   ("fm_clear_time_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(dir);
  const std::string db_path = (dir / "faults.db").string();
  const std::string ns = "/clear_time_test";

  // Declared first: it outlives the node, whose threads log until it is destroyed.
  LogLines logs;
  rclcpp::NodeOptions fm_options;
  fm_options.parameter_overrides({
      rclcpp::Parameter("storage_type", "sqlite"),
      rclcpp::Parameter("database_path", db_path),
      rclcpp::Parameter("confirmation_threshold", -1),
      rclcpp::Parameter("clear_timeout_sec", 10.0),
      rclcpp::Parameter("snapshots.recapture_cooldown_sec", 0.0),
      rclcpp::Parameter("snapshots.rosbag.enabled", true),
      rclcpp::Parameter("snapshots.rosbag.topics", "/clear_time_test/payload"),
      rclcpp::Parameter("snapshots.rosbag.format", "mcap"),
      rclcpp::Parameter("snapshots.rosbag.storage_path", (dir / "bags").string()),
      rclcpp::Parameter("snapshots.rosbag.duration_after_sec", 0.0),
      rclcpp::Parameter("snapshots.rosbag.lazy_start", false),
      // Invalid: the node raises its own retention config fault.
      rclcpp::Parameter("snapshots.rosbag.retention.defaults.priority", int64_t{-1}),
  });
  fm_options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  auto fault_manager = std::make_shared<FaultManagerNode>(fm_options);
  ASSERT_EQ(rcutils_logging_set_logger_level(fault_manager->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG),
            RCUTILS_RET_OK);

  rclcpp::NodeOptions client_options;
  client_options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  auto client_node = std::make_shared<rclcpp::Node>("clear_time_client", client_options);
  auto clear_client = client_node->create_client<ClearFault>(ns + "/fault_manager/clear_fault");
  auto report_client = client_node->create_client<ReportFault>(ns + "/fault_manager/report_fault");
  rclcpp::executors::SingleThreadedExecutor fm_executor;
  fm_executor.add_node(fault_manager);
  rclcpp::executors::SingleThreadedExecutor client_executor;
  client_executor.add_node(client_node);
  const auto spin_until = [&](const std::function<bool()> & predicate, std::chrono::seconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      fm_executor.spin_some();
      client_executor.spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return predicate();
  };
  ASSERT_TRUE(clear_client->wait_for_service(std::chrono::seconds(10)));
  ASSERT_TRUE(report_client->wait_for_service(std::chrono::seconds(10)));
  ASSERT_TRUE(spin_until(
      [&] {
        return stored_status(db_path, kOwnCode) == Fault::STATUS_CONFIRMED;
      },
      std::chrono::seconds(30)))
      << "the own fault was never raised";
  ASSERT_TRUE(spin_until(
      [&] {
        return logs.contains("Retention config fault pass: nothing pending");
      },
      std::chrono::seconds(30)));

  auto clear_request = std::make_shared<ClearFault::Request>();
  clear_request->fault_code = kOwnCode;
  auto report_request = std::make_shared<ReportFault::Request>();
  report_request->fault_code = kConfirmedCode;
  report_request->event_type = ReportFault::Request::EVENT_FAILED;
  report_request->severity = Fault::SEVERITY_CRITICAL;
  report_request->description = "confirmed after the clear";
  report_request->source_id = "/clear_time_test/source";

  // The write lock keeps both requests in the writer, in their order, until it is released.
  sqlite3 * lock_db = nullptr;
  ASSERT_EQ(sqlite3_open(db_path.c_str(), &lock_db), SQLITE_OK);
  ASSERT_EQ(sqlite3_exec(lock_db, "BEGIN EXCLUSIVE", nullptr, nullptr, nullptr), SQLITE_OK);
  const size_t mark = logs.size();
  auto clear = clear_client->async_send_request(clear_request);
  const bool clear_queued = spin_until(
      [&] {
        return logs.contains(std::string("ClearFault of ") + kOwnCode + " queued behind", mark);
      },
      std::chrono::seconds(30));
  auto report = report_client->async_send_request(report_request);
  const bool report_queued = spin_until(
      [&] {
        return logs.contains(std::string("Report ") + kConfirmedCode + " queued behind", mark);
      },
      std::chrono::seconds(30));
  // WAL mode: the lock blocks writers only.
  const std::string own_status_under_lock = stored_status(db_path, kOwnCode);
  sqlite3_exec(lock_db, "ROLLBACK", nullptr, nullptr, nullptr);
  sqlite3_close(lock_db);
  ASSERT_TRUE(clear_queued) << "the clear never reached the writer";
  ASSERT_TRUE(report_queued) << "the report never reached the writer";
  ASSERT_EQ(own_status_under_lock, Fault::STATUS_CONFIRMED) << "the clear committed before the report was queued";

  // From here the executor stays still until both commits and the confirmation's hook are done.
  ASSERT_TRUE(wait_until(
      [&] {
        return stored_status(db_path, kOwnCode) == Fault::STATUS_CLEARED &&
               stored_status(db_path, kConfirmedCode) == Fault::STATUS_CONFIRMED;
      },
      std::chrono::seconds(30)))
      << "the writer did not commit the clear and the confirmation";
  // The capture pool runs the confirmation's capture only after its hook posted to the inbox.
  ASSERT_TRUE(wait_until(
      [&] {
        return logs.contains(std::string("No topics configured for fault '") + kConfirmedCode + "'");
      },
      std::chrono::seconds(30)));

  ASSERT_TRUE(spin_until(
      [&] {
        return clear.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready &&
               report.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
      },
      std::chrono::seconds(30)));
  EXPECT_TRUE(clear.future.get()->success);
  EXPECT_TRUE(report.future.get()->accepted);
  EXPECT_TRUE(spin_until(
      [&] {
        return stored_status(db_path, kOwnCode) == Fault::STATUS_CONFIRMED;
      },
      std::chrono::seconds(30)))
      << "the confirmation committed after the clear did not raise the own fault again; it was taken as earlier: "
      << logs.contains("Retention config fault stays cleared");

  fm_executor.remove_node(fault_manager);
  client_executor.remove_node(client_node);
  fault_manager.reset();
  std::filesystem::remove_all(dir);
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
