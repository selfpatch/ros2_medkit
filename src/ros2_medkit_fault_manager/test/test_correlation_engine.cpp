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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "ros2_medkit_fault_manager/correlation/config_parser.hpp"
#include "ros2_medkit_fault_manager/correlation/correlation_engine.hpp"

using namespace ros2_medkit_fault_manager::correlation;
using namespace std::chrono_literals;

using ros2_medkit_fault_manager::FaultId;

namespace {

// The engine relates fault RECORDS. Rules match by code whoever owns the record, so most
// of this suite reports everything from one owner; the tests that name a second owner
// check that a relation crosses owners.
constexpr const char * kOwner = "/reporter_a";
constexpr const char * kOtherOwner = "/reporter_b";

FaultId rec(const std::string & code) {
  return FaultId{code, kOwner};
}

FaultId other(const std::string & code) {
  return FaultId{code, kOtherOwner};
}

}  // namespace

class CorrelationEngineTest : public ::testing::Test {
 protected:
  void SetUp() override {
  }

  CorrelationConfig create_hierarchical_config() {
    const std::string yaml = R"(
correlation:
  enabled: true
  default_window_ms: 500
  patterns:
    motor_errors:
      codes: ["MOTOR_COMM_*", "MOTOR_TIMEOUT_*"]
    drive_faults:
      codes: ["DRIVE_*"]
  rules:
    - id: estop_cascade
      name: "E-Stop Cascade"
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - pattern: motor_errors
        - pattern: drive_faults
      window_ms: 1000
      mute_symptoms: true
      auto_clear_with_root: true
)";
    return parse_config_string(yaml);
  }

  CorrelationConfig create_auto_cluster_config() {
    const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    comm_errors:
      codes: ["*_COMM_*", "*_TIMEOUT"]
  rules:
    - id: comm_storm
      name: "Communication Storm"
      mode: auto_cluster
      match:
        - pattern: comm_errors
      min_count: 3
      window_ms: 500
      show_as_single: true
      representative: highest_severity
)";
    return parse_config_string(yaml);
  }

  CorrelationConfig create_mixed_config() {
    const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    motor_errors:
      codes: ["MOTOR_*"]
    sensor_errors:
      codes: ["SENSOR_*"]
  rules:
    - id: estop_rule
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - pattern: motor_errors
      window_ms: 500
      mute_symptoms: true
      auto_clear_with_root: true
    - id: sensor_cluster
      mode: auto_cluster
      match:
        - pattern: sensor_errors
      min_count: 2
      window_ms: 500
      representative: first
)";
    return parse_config_string(yaml);
  }
};

// ============================================================================
// Hierarchical correlation tests
// ============================================================================

TEST_F(CorrelationEngineTest, RootCauseRecognized) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  auto result = engine.process_fault(rec("ESTOP_001"), "CRITICAL");

  EXPECT_FALSE(result.should_mute);
  EXPECT_TRUE(result.is_root_cause);
  EXPECT_EQ("estop_cascade", result.rule_id);
}

TEST_F(CorrelationEngineTest, SymptomMuted) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  // First, report root cause
  auto root_result = engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  EXPECT_TRUE(root_result.is_root_cause);

  // Then report symptom
  auto symptom_result = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");

  EXPECT_TRUE(symptom_result.should_mute);
  EXPECT_FALSE(symptom_result.is_root_cause);
  EXPECT_EQ("ESTOP_001", symptom_result.root_cause_code);
  EXPECT_EQ("estop_cascade", symptom_result.rule_id);
  // delay_ms can be 0 if faults are processed in quick succession
  EXPECT_GE(symptom_result.delay_ms, 0u);

  // Check muted faults
  EXPECT_EQ(1u, engine.get_muted_count());
  auto muted = engine.get_muted_faults();
  ASSERT_EQ(1u, muted.size());
  EXPECT_EQ("MOTOR_COMM_FL", muted[0].fault_code);
  EXPECT_EQ("ESTOP_001", muted[0].root_cause_code);
}

TEST_F(CorrelationEngineTest, MultipleSymptomsMuted) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  engine.process_fault(rec("MOTOR_COMM_FR"), "ERROR");
  engine.process_fault(rec("DRIVE_FAULT"), "ERROR");

  EXPECT_EQ(3u, engine.get_muted_count());
}

TEST_F(CorrelationEngineTest, SymptomBeforeRootCauseNotCorrelated) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  // Report symptom BEFORE root cause
  auto symptom_result = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");

  // Should NOT be muted (no root cause yet)
  EXPECT_FALSE(symptom_result.should_mute);
  EXPECT_FALSE(symptom_result.is_root_cause);
  EXPECT_EQ(0u, engine.get_muted_count());
}

TEST_F(CorrelationEngineTest, SymptomAfterWindowNotCorrelated) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  auto start = std::chrono::steady_clock::now();
  engine.process_fault(rec("ESTOP_001"), "CRITICAL", start);

  // Report symptom AFTER window (window is 1000ms)
  auto after_window = start + 1500ms;
  auto symptom_result = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", after_window);

  // Should NOT be muted (outside window)
  EXPECT_FALSE(symptom_result.should_mute);
  EXPECT_EQ(0u, engine.get_muted_count());
}

TEST_F(CorrelationEngineTest, ClearRootCauseClearsSymptoms) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  engine.process_fault(rec("MOTOR_COMM_FR"), "ERROR");

  EXPECT_EQ(2u, engine.get_muted_count());

  // Clear root cause
  auto clear_result = engine.process_clear(rec("ESTOP_001"));

  EXPECT_EQ(2u, clear_result.auto_cleared_symptoms.size());
  const auto & symptoms = clear_result.auto_cleared_symptoms;
  EXPECT_NE(std::find(symptoms.begin(), symptoms.end(), rec("MOTOR_COMM_FL")), symptoms.end());
  EXPECT_NE(std::find(symptoms.begin(), symptoms.end(), rec("MOTOR_COMM_FR")), symptoms.end());

  // Muted records should be cleared
  EXPECT_EQ(0u, engine.get_muted_count());
}

// Rules match by code across owners; the relation then holds the exact records.
TEST_F(CorrelationEngineTest, RootCauseMutesMatchingSymptomsOfAnyOwner) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");

  const auto same_owner = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  const auto other_owner = engine.process_fault(other("MOTOR_COMM_FL"), "ERROR");

  EXPECT_TRUE(same_owner.should_mute);
  EXPECT_TRUE(other_owner.should_mute);
  EXPECT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));
  EXPECT_TRUE(engine.is_muted(other("MOTOR_COMM_FL")));
  EXPECT_EQ(2u, engine.get_muted_count());
}

// The cascade acts on exactly the records the root cause muted.
TEST_F(CorrelationEngineTest, ClearRootCauseCascadesToTheRecordsItMuted) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  engine.process_fault(other("MOTOR_COMM_FL"), "ERROR");
  engine.process_fault(rec("MOTOR_COMM_FR"), "ERROR");

  const auto clear_result = engine.process_clear(rec("ESTOP_001"));

  const auto & symptoms = clear_result.auto_cleared_symptoms;
  ASSERT_EQ(2u, symptoms.size());
  EXPECT_NE(std::find(symptoms.begin(), symptoms.end(), other("MOTOR_COMM_FL")), symptoms.end());
  EXPECT_NE(std::find(symptoms.begin(), symptoms.end(), rec("MOTOR_COMM_FR")), symptoms.end());
  EXPECT_EQ(0u, engine.get_muted_count());
}

// A record of a symptom code is muted only when it is reported inside the window: its
// sibling of another owner, reported before the root cause, stays visible.
TEST_F(CorrelationEngineTest, MutingOneRecordLeavesItsSiblingOfTheSameCodeVisible) {
  CorrelationEngine engine(create_hierarchical_config());

  engine.process_fault(other("MOTOR_COMM_FL"), "ERROR");
  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");

  EXPECT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));
  EXPECT_FALSE(engine.is_muted(other("MOTOR_COMM_FL")));
  EXPECT_EQ(1u, engine.get_muted_count());
}

// Two records of one root code both hold the symptom. Clearing one neither clears nor
// unmutes it, and the mute reason moves to the record that still holds it.
TEST_F(CorrelationEngineTest, SymptomStaysMutedUntilTheLastRootRecordClears) {
  CorrelationEngine engine(create_hierarchical_config());
  const auto start = std::chrono::steady_clock::now();

  engine.process_fault(rec("ESTOP_001"), "CRITICAL", start);
  engine.process_fault(other("ESTOP_001"), "CRITICAL", start + 100ms);
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", start + 200ms);
  ASSERT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));

  const auto first_clear = engine.process_clear(rec("ESTOP_001"));
  EXPECT_TRUE(first_clear.auto_cleared_symptoms.empty());
  EXPECT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));
  const auto muted = engine.get_muted_faults();
  ASSERT_EQ(1u, muted.size());
  EXPECT_EQ("ESTOP_001", muted[0].root_cause_code);
  EXPECT_EQ(kOtherOwner, muted[0].root_cause_owner);
  EXPECT_EQ(100u, muted[0].delay_ms);

  const auto last_clear = engine.process_clear(other("ESTOP_001"));
  ASSERT_EQ(1u, last_clear.auto_cleared_symptoms.size());
  EXPECT_EQ(rec("MOTOR_COMM_FL"), last_clear.auto_cleared_symptoms[0]);
  EXPECT_EQ(0u, engine.get_muted_count());
}

// Two rules list one root code. The root binds to the first (no auto-clear); the second
// (auto-clear) did not make the relation, so it must not clear the symptom.
TEST_F(CorrelationEngineTest, OnlyTheRuleThatMadeTheRelationDecidesTheAutoClear) {
  const std::string yaml = R"(
correlation:
  enabled: true
  rules:
    - id: keep_symptoms
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - codes: ["MOTOR_*"]
      window_ms: 1000
      mute_symptoms: true
      auto_clear_with_root: false
    - id: clear_symptoms
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - codes: ["MOTOR_*"]
      window_ms: 1000
      mute_symptoms: true
      auto_clear_with_root: true
)";
  CorrelationEngine engine(parse_config_string(yaml));
  const auto start = std::chrono::steady_clock::now();
  engine.process_fault(rec("ESTOP_001"), "CRITICAL", start);
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", start + 10ms);
  ASSERT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));

  const auto cleared = engine.process_clear(rec("ESTOP_001"));
  EXPECT_TRUE(cleared.auto_cleared_symptoms.empty());
  EXPECT_FALSE(engine.is_muted(rec("MOTOR_COMM_FL")));
}

// A non-muting root first, a muting root second: the symptom's report and the muted entry
// agree from the start, and clearing the non-muting root changes neither.
TEST_F(CorrelationEngineTest, AMutingRootMutesTheSymptomEvenWhenANonMutingRootCameFirst) {
  const std::string yaml = R"(
correlation:
  enabled: true
  rules:
    - id: watch_only
      mode: hierarchical
      root_cause:
        codes: ["POWER_LOW"]
      symptoms:
        - codes: ["MOTOR_*"]
      window_ms: 1000
      mute_symptoms: false
    - id: estop
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - codes: ["MOTOR_*"]
      window_ms: 1000
      mute_symptoms: true
)";
  CorrelationEngine engine(parse_config_string(yaml));
  const auto start = std::chrono::steady_clock::now();
  engine.process_fault(rec("POWER_LOW"), "ERROR", start);
  engine.process_fault(rec("ESTOP_001"), "CRITICAL", start + 10ms);
  const auto symptom = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", start + 30ms);
  EXPECT_TRUE(symptom.should_mute);
  EXPECT_EQ("ESTOP_001", symptom.root_cause_code);
  EXPECT_EQ("estop", symptom.rule_id);
  EXPECT_EQ(20u, symptom.delay_ms);
  ASSERT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));

  engine.process_clear(rec("POWER_LOW"));
  const auto muted = engine.get_muted_faults();
  ASSERT_EQ(1u, muted.size());
  EXPECT_EQ("ESTOP_001", muted[0].root_cause_code);
  EXPECT_EQ(20u, muted[0].delay_ms);
}

// A root reported twice has two pending entries. The relation's delay is behind the root's
// latest report, and the report, the muted entry and the entry rebuilt after another clear agree.
TEST_F(CorrelationEngineTest, AReReportedRootKeepsOneDelayForItsRelation) {
  CorrelationEngine engine(create_hierarchical_config());
  const auto start = std::chrono::steady_clock::now();
  engine.process_fault(rec("ESTOP_001"), "CRITICAL", start);
  engine.process_fault(rec("ESTOP_001"), "CRITICAL", start + 50ms);
  engine.process_fault(other("ESTOP_001"), "CRITICAL", start + 50ms);
  const auto symptom = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", start + 51ms);
  EXPECT_EQ(1u, symptom.delay_ms);
  ASSERT_EQ(1u, engine.get_muted_faults().size());
  EXPECT_EQ(1u, engine.get_muted_faults()[0].delay_ms);

  EXPECT_EQ(kOtherOwner, engine.get_muted_faults()[0].root_cause_owner);

  engine.process_clear(other("ESTOP_001"));
  const auto muted = engine.get_muted_faults();
  ASSERT_EQ(1u, muted.size());
  EXPECT_EQ(kOwner, muted[0].root_cause_owner);
  EXPECT_EQ(1u, muted[0].delay_ms);
}

// The symptom pattern matches the root cause too. Reported again, the root used to become its own symptom:
// muted, and listed among the symptoms to clear with it.
TEST_F(CorrelationEngineTest, ARootThatMatchesItsOwnSymptomPatternIsNotItsSymptom) {
  CorrelationEngine engine(parse_config_string(R"(
correlation:
  enabled: true
  patterns:
    drive_faults:
      codes: ["DRIVE_*"]
  rules:
    - id: drive_power
      mode: hierarchical
      root_cause:
        codes: ["DRIVE_POWER_LOST"]
      symptoms:
        - pattern: drive_faults
      window_ms: 1000
      mute_symptoms: true
      auto_clear_with_root: true
)"));

  const auto now = std::chrono::steady_clock::now();
  EXPECT_TRUE(engine.process_fault(rec("DRIVE_POWER_LOST"), "CRITICAL", now).is_root_cause);
  EXPECT_TRUE(engine.process_fault(rec("DRIVE_FL"), "ERROR", now + 10ms).should_mute);

  const auto again = engine.process_fault(rec("DRIVE_POWER_LOST"), "CRITICAL", now + 20ms);
  EXPECT_TRUE(again.is_root_cause);
  EXPECT_FALSE(again.should_mute);
  EXPECT_FALSE(engine.is_muted(rec("DRIVE_POWER_LOST")));
  EXPECT_TRUE(engine.is_muted(rec("DRIVE_FL")));

  EXPECT_EQ(engine.process_clear(rec("DRIVE_POWER_LOST")).auto_cleared_symptoms, std::vector<FaultId>{rec("DRIVE_FL")});
}

// Two root causes of one rule that its symptom pattern matches: two codes, or one code reported by two
// sources. Each used to become a symptom of the other, and both were muted.
TEST_F(CorrelationEngineTest, TwoRootsOfOneRuleDoNotMuteEachOther) {
  const auto config = parse_config_string(R"(
correlation:
  enabled: true
  rules:
    - id: drive_power
      mode: hierarchical
      root_cause:
        codes: ["DRIVE_POWER_LOST", "DRIVE_BUS_OFF"]
      symptoms:
        - codes: ["DRIVE_*"]
      window_ms: 1000
      mute_symptoms: true
)");

  const FaultId first = rec("DRIVE_POWER_LOST");
  for (const FaultId & second : {rec("DRIVE_BUS_OFF"), other("DRIVE_POWER_LOST")}) {
    SCOPED_TRACE(second.fault_code + " of " + second.owner);
    CorrelationEngine engine(config);
    const auto now = std::chrono::steady_clock::now();
    EXPECT_TRUE(engine.process_fault(first, "CRITICAL", now).is_root_cause);
    EXPECT_TRUE(engine.process_fault(second, "CRITICAL", now + 10ms).is_root_cause);

    // After the window, in the other order.
    EXPECT_TRUE(engine.process_fault(second, "CRITICAL", now + 2000ms).is_root_cause);
    EXPECT_TRUE(engine.process_fault(first, "CRITICAL", now + 2010ms).is_root_cause);
    EXPECT_FALSE(engine.is_muted(first));
    EXPECT_FALSE(engine.is_muted(second));

    // Another fault that matches the pattern is still muted.
    EXPECT_TRUE(engine.process_fault(rec("DRIVE_FL"), "ERROR", now + 2020ms).should_mute);
  }
}

TEST_F(CorrelationEngineTest, UnrelatedFaultNotCorrelated) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  auto result = engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR");

  // SENSOR_TIMEOUT doesn't match motor_errors or drive_faults patterns
  EXPECT_FALSE(result.should_mute);
  EXPECT_EQ(0u, engine.get_muted_count());
}

TEST_F(CorrelationEngineTest, InlineSymptomCodesMuted) {
  // Config with inline codes instead of pattern references
  const std::string yaml = R"(
correlation:
  enabled: true
  rules:
    - id: estop_inline
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - codes: ["MOTOR_*", "DRIVE_*"]
      window_ms: 1000
      mute_symptoms: true
)";
  auto config = parse_config_string(yaml);
  CorrelationEngine engine(config);

  // Report root cause
  auto root_result = engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  EXPECT_TRUE(root_result.is_root_cause);

  // Report symptoms matching inline codes
  auto motor_result = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  EXPECT_TRUE(motor_result.should_mute);
  EXPECT_EQ("ESTOP_001", motor_result.root_cause_code);

  auto drive_result = engine.process_fault(rec("DRIVE_FAULT"), "ERROR");
  EXPECT_TRUE(drive_result.should_mute);

  // Unrelated fault should not be muted
  auto sensor_result = engine.process_fault(rec("SENSOR_ERROR"), "ERROR");
  EXPECT_FALSE(sensor_result.should_mute);

  EXPECT_EQ(2u, engine.get_muted_count());
}

TEST_F(CorrelationEngineTest, MixedPatternAndInlineSymptoms) {
  // Config with both pattern references and inline codes
  const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    sensor_errors:
      codes: ["SENSOR_*"]
  rules:
    - id: estop_mixed
      mode: hierarchical
      root_cause:
        codes: ["ESTOP_001"]
      symptoms:
        - pattern: sensor_errors
        - codes: ["MOTOR_*"]
      window_ms: 1000
      mute_symptoms: true
)";
  auto config = parse_config_string(yaml);
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");

  // Both pattern-matched and inline-matched faults should be muted
  auto sensor_result = engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR");
  EXPECT_TRUE(sensor_result.should_mute);

  auto motor_result = engine.process_fault(rec("MOTOR_FAULT"), "ERROR");
  EXPECT_TRUE(motor_result.should_mute);

  EXPECT_EQ(2u, engine.get_muted_count());
}

// ============================================================================
// Auto-cluster tests
// ============================================================================

TEST_F(CorrelationEngineTest, AutoClusterTriggersAtMinCount) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  // Report faults - need 3 for cluster
  auto r1 = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  EXPECT_FALSE(r1.should_mute);
  EXPECT_EQ(0u, engine.get_cluster_count());

  auto r2 = engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR");
  EXPECT_FALSE(r2.should_mute);
  EXPECT_EQ(0u, engine.get_cluster_count());

  // Third fault triggers cluster
  auto r3 = engine.process_fault(rec("DRIVE_COMM_ERROR"), "WARNING");
  // Third fault should be muted (show_as_single=true)
  EXPECT_TRUE(r3.should_mute);
  EXPECT_EQ(1u, engine.get_cluster_count());
}

TEST_F(CorrelationEngineTest, AutoClusterNotTriggeredBelowMinCount) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR");

  // Only 2 faults, need 3
  EXPECT_EQ(0u, engine.get_cluster_count());
}

TEST_F(CorrelationEngineTest, AutoClusterHighestSeverityRepresentative) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING");
  engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL");  // Higher severity
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR");

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("SENSOR_TIMEOUT", clusters[0].representative_code);
  EXPECT_EQ("CRITICAL", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, AutoClusterFirstRepresentative) {
  const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    errors:
      codes: ["*_ERROR"]
  rules:
    - id: test_cluster
      mode: auto_cluster
      match:
        - pattern: errors
      min_count: 2
      representative: first
)";
  auto config = parse_config_string(yaml);
  CorrelationEngine engine(config);

  engine.process_fault(rec("FIRST_ERROR"), "WARNING");
  engine.process_fault(rec("SECOND_ERROR"), "CRITICAL");

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("FIRST_ERROR", clusters[0].representative_code);
}

TEST_F(CorrelationEngineTest, AutoClusterWindowExpires) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  auto start = std::chrono::steady_clock::now();

  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", start);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", start + 100ms);

  // Third fault after window (500ms)
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", start + 600ms);

  // Cluster should have been reset, so still not at min_count
  // Actually the third fault starts a new pending cluster
  EXPECT_EQ(0u, engine.get_cluster_count());
}

TEST_F(CorrelationEngineTest, CleanupExpiredRemovesPendingRootCauses) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  // Use a fixed timestamp in the past (beyond window_ms=1000ms)
  auto past = std::chrono::steady_clock::now() - std::chrono::milliseconds(2000);

  // Report root cause with old timestamp
  engine.process_fault(rec("ESTOP_001"), "CRITICAL", past);

  // Symptom reported NOW should NOT be correlated (root cause expired)
  auto result = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  EXPECT_FALSE(result.should_mute);  // Not muted - root cause window expired
  EXPECT_EQ(0u, engine.get_muted_count());

  // Call cleanup to explicitly remove expired entries
  engine.cleanup_expired();

  // Another symptom should also not be correlated
  auto result2 = engine.process_fault(rec("MOTOR_TIMEOUT_RR"), "ERROR");
  EXPECT_FALSE(result2.should_mute);
  EXPECT_EQ(0u, engine.get_muted_count());
}

TEST_F(CorrelationEngineTest, CleanupExpiredRemovesPendingClusters) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  // Create pending cluster with old timestamp
  auto past = std::chrono::steady_clock::now() - std::chrono::milliseconds(1000);
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", past);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", past + 10ms);

  // Cluster should not be active (only 2 faults, need 3)
  EXPECT_EQ(0u, engine.get_cluster_count());

  // Cleanup should remove expired pending cluster
  engine.cleanup_expired();

  // New fault should start fresh pending cluster, not join expired one
  auto result = engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR");
  EXPECT_FALSE(result.should_mute);           // First in new cluster
  EXPECT_EQ(0u, engine.get_cluster_count());  // Still not enough
}

TEST_F(CorrelationEngineTest, CleanupExpiredDoesNotBreakActiveCluster) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  // Create an active cluster with old timestamps (past the 500ms window)
  auto past = std::chrono::steady_clock::now() - std::chrono::milliseconds(1000);
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", past);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", past + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "WARNING", past + 20ms);

  // Cluster should be active (3 faults >= min_count=3)
  EXPECT_EQ(1u, engine.get_cluster_count());

  // Cleanup expires the pending cluster but must NOT wipe fault_to_cluster_
  // entries that the active cluster still needs
  engine.cleanup_expired();

  // Active cluster should still exist
  EXPECT_EQ(1u, engine.get_cluster_count());

  // process_clear must still find the active cluster via fault_to_cluster_
  engine.process_clear(rec("MOTOR_COMM_FL"));

  // Cluster should still exist with 2 remaining fault codes and updated representative
  EXPECT_EQ(1u, engine.get_cluster_count());
  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ(2u, clusters[0].fault_codes.size());
  EXPECT_EQ("SENSOR_TIMEOUT", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

// ============================================================================
// Mixed mode tests
// ============================================================================

TEST_F(CorrelationEngineTest, HierarchicalAndClusterCoexist) {
  auto config = create_mixed_config();
  CorrelationEngine engine(config);

  // Hierarchical: ESTOP_001 -> MOTOR_*
  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  auto motor_result = engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  EXPECT_TRUE(motor_result.should_mute);
  EXPECT_EQ(1u, engine.get_muted_count());

  // Auto-cluster: SENSOR_* (need 2)
  engine.process_fault(rec("SENSOR_LIDAR"), "ERROR");
  engine.process_fault(rec("SENSOR_IMU"), "ERROR");
  EXPECT_EQ(1u, engine.get_cluster_count());

  // Both should coexist: the symptom and the cluster member that is not the representative are muted
  EXPECT_EQ(2u, engine.get_muted_count());
  EXPECT_TRUE(engine.is_muted(rec("MOTOR_COMM_FL")));
  EXPECT_EQ(1u, engine.get_cluster_count());  // SENSOR cluster
}

// ============================================================================
// Edge cases
// ============================================================================

TEST_F(CorrelationEngineTest, DuplicateFaultCode) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  engine.process_fault(rec("ESTOP_001"), "CRITICAL");
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR");  // Duplicate

  // Should still only have 1 muted fault (no duplicate)
  // Note: current implementation allows duplicates in symptoms list
  // This test documents current behavior
  EXPECT_GE(engine.get_muted_count(), 1u);
}

TEST_F(CorrelationEngineTest, EmptyEngineQueries) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  // No faults processed
  EXPECT_EQ(0u, engine.get_muted_count());
  EXPECT_EQ(0u, engine.get_cluster_count());
  EXPECT_TRUE(engine.get_muted_faults().empty());
  EXPECT_TRUE(engine.get_clusters().empty());
}

TEST_F(CorrelationEngineTest, ClearNonExistentFault) {
  auto config = create_hierarchical_config();
  CorrelationEngine engine(config);

  // Clear fault that was never reported
  auto result = engine.process_clear(rec("NONEXISTENT"));

  EXPECT_TRUE(result.auto_cleared_symptoms.empty());
}

TEST_F(CorrelationEngineTest, AutoClusterRetroactiveMuting) {
  // Create config with FIRST representative policy to have predictable representative
  const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    sensor_errors:
      codes: ["SENSOR_*"]
  rules:
    - id: sensor_cluster
      mode: auto_cluster
      match:
        - pattern: sensor_errors
      min_count: 3
      window_ms: 500
      show_as_single: true
      representative: first
)";
  auto config = parse_config_string(yaml);
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Fault #1 - representative (FIRST policy)
  auto result1 = engine.process_fault(rec("SENSOR_001"), "ERROR", t0);
  EXPECT_FALSE(result1.should_mute);  // First fault is representative
  EXPECT_FALSE(result1.cluster_id.empty());
  EXPECT_TRUE(result1.retroactive_mute_ids.empty());  // Cluster not active yet

  // Fault #2 - not muted because cluster not active
  auto result2 = engine.process_fault(rec("SENSOR_002"), "ERROR", t0 + std::chrono::milliseconds(10));
  EXPECT_FALSE(result2.should_mute);  // Cluster still not active
  EXPECT_TRUE(result2.retroactive_mute_ids.empty());

  // Fault #3 - triggers cluster activation (min_count=3)
  auto result3 = engine.process_fault(rec("SENSOR_003"), "ERROR", t0 + std::chrono::milliseconds(20));
  EXPECT_TRUE(result3.should_mute);                    // #3 is muted (not representative)
  EXPECT_EQ(1u, result3.retroactive_mute_ids.size());  // #2 should be retroactively muted
  EXPECT_EQ(rec("SENSOR_002"), result3.retroactive_mute_ids[0]);

  // Cluster should be active with 3 faults
  EXPECT_EQ(1u, engine.get_cluster_count());
  auto clusters = engine.get_clusters();
  EXPECT_EQ(3u, clusters[0].fault_codes.size());
  EXPECT_EQ("SENSOR_001", clusters[0].representative_code);  // FIRST policy
}

// ============================================================================
// Pending cluster cleanup on clear (#127)
// ============================================================================

TEST_F(CorrelationEngineTest, ClearFaultRemovesFromPendingCluster) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Add 2 faults (below min_count=3), creating a pending cluster
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", t0 + 10ms);
  EXPECT_EQ(0u, engine.get_cluster_count());  // Still pending

  // Clear one of the faults
  engine.process_clear(rec("MOTOR_COMM_FL"));

  // Now add a third fault - should NOT activate the cluster because
  // the cleared fault was removed from pending, so only 2 faults total
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", t0 + 20ms);
  EXPECT_EQ(0u, engine.get_cluster_count());  // Still not enough
}

TEST_F(CorrelationEngineTest, ClearRepresentativeReassignsPendingCluster) {
  const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    errors:
      codes: ["*_ERROR"]
  rules:
    - id: test_cluster
      mode: auto_cluster
      match:
        - pattern: errors
      min_count: 3
      window_ms: 500
      show_as_single: true
      representative: first
)";
  auto config = parse_config_string(yaml);
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Add 2 faults, creating a pending cluster
  engine.process_fault(rec("FIRST_ERROR"), "CRITICAL", t0);
  engine.process_fault(rec("SECOND_ERROR"), "ERROR", t0 + 10ms);

  // Clear the representative (first fault)
  engine.process_clear(rec("FIRST_ERROR"));

  // Add 2 more faults to reach min_count (SECOND_ERROR + 2 new = 3)
  engine.process_fault(rec("THIRD_ERROR"), "ERROR", t0 + 20ms);
  engine.process_fault(rec("FOURTH_ERROR"), "ERROR", t0 + 30ms);

  EXPECT_EQ(1u, engine.get_cluster_count());
  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  // SECOND_ERROR should be the new representative (first remaining after clear)
  EXPECT_EQ("SECOND_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, ClearAllFaultsRemovesPendingCluster) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Add 2 faults
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", t0 + 10ms);

  // Clear both
  engine.process_clear(rec("MOTOR_COMM_FL"));
  engine.process_clear(rec("SENSOR_TIMEOUT"));

  // Adding 2 new faults should start a fresh pending cluster, not join old one
  engine.process_fault(rec("DRIVE_COMM_NEW"), "ERROR", t0 + 100ms);
  engine.process_fault(rec("MOTOR_COMM_NEW"), "ERROR", t0 + 110ms);
  EXPECT_EQ(0u, engine.get_cluster_count());  // Still 2 faults, below min_count=3
}

// ============================================================================
// MOST_RECENT reassignment on clear
// ============================================================================

TEST_F(CorrelationEngineTest, ClearMostRecentRepresentativeReassignsActiveCluster) {
  const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    errors:
      codes: ["*_ERROR"]
  rules:
    - id: test_cluster
      mode: auto_cluster
      match:
        - pattern: errors
      min_count: 3
      window_ms: 500
      show_as_single: true
      representative: most_recent
)";
  auto config = parse_config_string(yaml);
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  engine.process_fault(rec("FIRST_ERROR"), "WARNING", t0);
  engine.process_fault(rec("SECOND_ERROR"), "ERROR", t0 + 10ms);
  engine.process_fault(rec("THIRD_ERROR"), "CRITICAL", t0 + 20ms);

  EXPECT_EQ(1u, engine.get_cluster_count());
  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("THIRD_ERROR", clusters[0].representative_code);
  EXPECT_EQ("CRITICAL", clusters[0].representative_severity);

  engine.process_clear(rec("THIRD_ERROR"));

  clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("SECOND_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

// ============================================================================
// HIGHEST_SEVERITY reassignment on clear (#213)
// ============================================================================

TEST_F(CorrelationEngineTest, ClearHighestSeverityRepresentativeReassigns) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // WARNING, CRITICAL (rep), ERROR
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", t0 + 20ms);

  // SENSOR_TIMEOUT is representative (highest severity)
  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("SENSOR_TIMEOUT", clusters[0].representative_code);

  // Clear the representative
  engine.process_clear(rec("SENSOR_TIMEOUT"));

  // Remaining: WARNING, ERROR -> ERROR should become new representative
  clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("DRIVE_COMM_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

// ============================================================================
// cleanup_expired removes stale fault_to_cluster_ entries (#214)
// ============================================================================

TEST_F(CorrelationEngineTest, CleanupExpiredRemovesFaultToClusterEntries) {
  auto config = create_auto_cluster_config();
  CorrelationEngine engine(config);

  // Create pending cluster with old timestamp
  auto past = std::chrono::steady_clock::now() - std::chrono::milliseconds(1000);
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", past);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", past + 10ms);
  EXPECT_EQ(0u, engine.get_cluster_count());

  // Cleanup removes expired pending cluster
  engine.cleanup_expired();

  // Faults from expired cluster should be able to start fresh.
  // If fault_to_cluster_ was NOT cleaned, these would try to join
  // a non-existent cluster instead of creating a new one.
  auto t1 = std::chrono::steady_clock::now();
  engine.process_fault(rec("MOTOR_COMM_FL"), "ERROR", t1);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", t1 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", t1 + 20ms);

  // Should form a NEW cluster with all 3 faults
  EXPECT_EQ(1u, engine.get_cluster_count());
  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ(3u, clusters[0].fault_codes.size());
}

TEST_F(CorrelationEngineTest, ClearRepresentativeAfterNewWindowReplacesPendingReassignsActiveCluster) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3, window_ms=500
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Activate first cluster: SENSOR_TIMEOUT (CRITICAL) is representative
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", t0 + 20ms);
  ASSERT_EQ(1u, engine.get_cluster_count());

  // After window_ms (500ms), a new fault starts a fresh pending cluster for the same rule,
  // replacing pending_clusters_["comm_storm"]
  engine.process_fault(rec("OTHER_COMM_ERROR"), "WARNING", t0 + 600ms);

  // Clearing the representative of the first active cluster must still reassign
  // its representative to the next-highest remaining fault (DRIVE_COMM_ERROR)
  engine.process_clear(rec("SENSOR_TIMEOUT"));

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ(2u, clusters[0].fault_codes.size());
  EXPECT_EQ("DRIVE_COMM_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, ReReportRepresentativeAfterWindowAndClearReassignsActiveCluster) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3, window_ms=500
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Activate cluster: SENSOR_TIMEOUT (CRITICAL) is representative
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", t0 + 20ms);
  ASSERT_EQ(1u, engine.get_cluster_count());
  const auto active_id = engine.get_clusters()[0].cluster_id;

  // Re-report the representative after window_ms (500ms); it must stay in the active cluster
  // rather than starting a new pending cluster and overwriting fault_to_cluster_
  auto rereport = engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL", t0 + 600ms);
  EXPECT_EQ(active_id, rereport.cluster_id);
  EXPECT_FALSE(rereport.should_mute);

  // Clearing the representative must still update the active cluster
  engine.process_clear(rec("SENSOR_TIMEOUT"));

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ(2u, clusters[0].fault_codes.size());
  EXPECT_EQ("DRIVE_COMM_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, ClearBelowMinCountInWindowThenNewFaultJoinsUpdatesActiveCluster) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3, window_ms=500
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();

  // Activate cluster with 3 faults: SENSOR_TIMEOUT (CRITICAL) is representative
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "WARNING", t0 + 20ms);
  ASSERT_EQ(1u, engine.get_cluster_count());

  // Clear 2 members inside the window so the cluster holds only 1 code (< min_count)
  engine.process_clear(rec("MOTOR_COMM_FL"));
  engine.process_clear(rec("DRIVE_COMM_ERROR"));
  ASSERT_EQ(1u, engine.get_cluster_count());

  // A new code joins inside the window while cluster size (2) is still below min_count (3)
  auto join_res = engine.process_fault(rec("NEW_COMM_ERROR"), "ERROR", t0 + 50ms);
  EXPECT_TRUE(join_res.should_mute);

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ(2u, clusters[0].fault_codes.size());

  // Clearing the original representative must reassign to the newly joined code
  engine.process_clear(rec("SENSOR_TIMEOUT"));

  clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ(1u, clusters[0].fault_codes.size());
  EXPECT_EQ("NEW_COMM_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, ReReportActiveMemberWithHigherSeverityInWindowBecomesRepresentative) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3, window_ms=500
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "WARNING", t0 + 20ms);
  ASSERT_EQ(1u, engine.get_cluster_count());

  auto res = engine.process_fault(rec("MOTOR_COMM_FL"), "CRITICAL", t0 + 30ms);
  EXPECT_FALSE(res.should_mute);

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("MOTOR_COMM_FL", clusters[0].representative_code);
  EXPECT_EQ("CRITICAL", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, ReReportActiveMemberWithHigherSeverityAfterWindowBecomesRepresentative) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3, window_ms=500
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "ERROR", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "WARNING", t0 + 20ms);
  ASSERT_EQ(1u, engine.get_cluster_count());

  auto res = engine.process_fault(rec("MOTOR_COMM_FL"), "CRITICAL", t0 + 600ms);
  EXPECT_FALSE(res.should_mute);

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("MOTOR_COMM_FL", clusters[0].representative_code);
  EXPECT_EQ("CRITICAL", clusters[0].representative_severity);
}

TEST_F(CorrelationEngineTest, ReReportRepresentativeWithLowerSeverityHandsOverRepresentative) {
  auto config = create_auto_cluster_config();  // highest_severity, min_count=3, window_ms=500
  CorrelationEngine engine(config);

  auto t0 = std::chrono::steady_clock::now();
  engine.process_fault(rec("MOTOR_COMM_FL"), "WARNING", t0);
  engine.process_fault(rec("SENSOR_TIMEOUT"), "CRITICAL", t0 + 10ms);
  engine.process_fault(rec("DRIVE_COMM_ERROR"), "ERROR", t0 + 20ms);
  ASSERT_EQ(1u, engine.get_cluster_count());

  auto res = engine.process_fault(rec("SENSOR_TIMEOUT"), "WARNING", t0 + 600ms);
  EXPECT_TRUE(res.should_mute);

  auto clusters = engine.get_clusters();
  ASSERT_EQ(1u, clusters.size());
  EXPECT_EQ("DRIVE_COMM_ERROR", clusters[0].representative_code);
  EXPECT_EQ("ERROR", clusters[0].representative_severity);
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

// The end of a show_as_single representative (a clear or a heal; both reach the engine as
// process_clear) hands the cluster over: the other members stay muted under the new one.
TEST_F(CorrelationEngineTest, ClearedRepresentativeKeepsTheOtherMembersMutedUnderTheNewOne) {
  const std::string yaml = R"(
correlation:
  enabled: true
  patterns:
    comm_errors:
      codes: ["*_COMM_*"]
  rules:
    - id: comm_storm
      mode: auto_cluster
      match:
        - pattern: comm_errors
      min_count: 3
      window_ms: 500
      show_as_single: true
      representative: highest_severity
)";
  CorrelationEngine engine(parse_config_string(yaml));

  engine.process_fault(rec("A_COMM_1"), "ERROR");
  engine.process_fault(other("B_COMM_1"), "CRITICAL");
  engine.process_fault(rec("C_COMM_1"), "WARNING");
  ASSERT_EQ(2u, engine.get_muted_count());

  engine.process_clear(other("B_COMM_1"));

  EXPECT_FALSE(engine.is_muted(rec("A_COMM_1")));
  EXPECT_TRUE(engine.is_muted(rec("C_COMM_1")));
  const auto muted = engine.get_muted_faults();
  ASSERT_EQ(1u, muted.size());
  EXPECT_EQ("A_COMM_1", muted[0].root_cause_code);
  EXPECT_EQ(kOwner, muted[0].root_cause_owner);
}
