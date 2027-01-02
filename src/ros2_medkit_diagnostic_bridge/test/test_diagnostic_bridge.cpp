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
#include <medkit_test/wait_until.hpp>

#include <chrono>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "ros2_medkit_diagnostic_bridge/diagnostic_bridge_node.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"

using DiagStatus = diagnostic_msgs::msg::DiagnosticStatus;
using Fault = ros2_medkit_msgs::msg::Fault;
using FaultEvent = ros2_medkit_msgs::msg::FaultEvent;
using ros2_medkit_diagnostic_bridge::DiagnosticBridgeNode;

class DiagnosticBridgeTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
  }

  void TearDown() override {
    rclcpp::shutdown();
  }
};

namespace {
diagnostic_msgs::msg::DiagnosticStatus diagnostic_status(const std::string & name, uint8_t level = 0,
                                                         const std::string & message = "",
                                                         std::vector<std::pair<std::string, std::string>> values = {}) {
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = name;
  status.level = level;
  status.message = message;
  for (const auto & [key, value] : values) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    status.values.push_back(kv);
  }
  return status;
}

std::shared_ptr<DiagnosticBridgeNode> make_node_with_keyvalue_codes(std::vector<std::string> keyvalue_codes) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("keyvalue_codes", keyvalue_codes);
  return std::make_shared<DiagnosticBridgeNode>(options);
}

FaultEvent fault_event(const std::string & event_type, const std::string & fault_code,
                       std::vector<std::string> reporting_sources, const std::string & status = Fault::STATUS_HEALED) {
  FaultEvent event;
  event.event_type = event_type;
  event.fault.fault_code = fault_code;
  event.fault.status = status;
  event.fault.reporting_sources = std::move(reporting_sources);
  return event;
}
}  // namespace

// Test severity mapping
TEST_F(DiagnosticBridgeTest, MapToSeverity_Warn) {
  auto result = DiagnosticBridgeNode::map_to_severity(DiagStatus::WARN);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, Fault::SEVERITY_WARN);
}

TEST_F(DiagnosticBridgeTest, MapToSeverity_Error) {
  auto result = DiagnosticBridgeNode::map_to_severity(DiagStatus::ERROR);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, Fault::SEVERITY_ERROR);
}

TEST_F(DiagnosticBridgeTest, MapToSeverity_Stale) {
  auto result = DiagnosticBridgeNode::map_to_severity(DiagStatus::STALE);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, Fault::SEVERITY_CRITICAL);
}

TEST_F(DiagnosticBridgeTest, MapToSeverity_Ok) {
  // OK should return nullopt (use is_ok_level and send PASSED instead)
  auto result = DiagnosticBridgeNode::map_to_severity(DiagStatus::OK);
  EXPECT_FALSE(result.has_value());
}

TEST_F(DiagnosticBridgeTest, MapToSeverity_Unknown) {
  // Unknown level defaults to ERROR
  auto result = DiagnosticBridgeNode::map_to_severity(99);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, Fault::SEVERITY_ERROR);
}

// Test is_ok_level
TEST_F(DiagnosticBridgeTest, IsOkLevel_True) {
  EXPECT_TRUE(DiagnosticBridgeNode::is_ok_level(DiagStatus::OK));
}

TEST_F(DiagnosticBridgeTest, IsOkLevel_False) {
  EXPECT_FALSE(DiagnosticBridgeNode::is_ok_level(DiagStatus::WARN));
  EXPECT_FALSE(DiagnosticBridgeNode::is_ok_level(DiagStatus::ERROR));
  EXPECT_FALSE(DiagnosticBridgeNode::is_ok_level(DiagStatus::STALE));
}

// Node creation test
TEST_F(DiagnosticBridgeTest, NodeCreation) {
  auto node = std::make_shared<DiagnosticBridgeNode>();
  EXPECT_NE(node, nullptr);
  EXPECT_STREQ(node->get_name(), "diagnostic_bridge");
}

TEST_F(DiagnosticBridgeTest, SourceId_DefaultsToBridgeFqn) {
  auto node = std::make_shared<DiagnosticBridgeNode>();
  auto status = diagnostic_status("sensor", DiagStatus::ERROR);
  status.hardware_id = "/sensor_node";

  EXPECT_EQ(node->source_id_for(status), "/diagnostic_bridge");
}

TEST_F(DiagnosticBridgeTest, SourceId_UsesSlashContainingHardwareIdWhenEnabled) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_hardware_id_as_source_id", true);
  auto node = std::make_shared<DiagnosticBridgeNode>(options);
  auto status = diagnostic_status("sensor", DiagStatus::ERROR);
  status.hardware_id = "/sensor_node";

  EXPECT_EQ(node->source_id_for(status), "/sensor_node");
}

TEST_F(DiagnosticBridgeTest, SourceId_NonSlashHardwareIdFallsBackToBridgeFqn) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("use_hardware_id_as_source_id", true);
  auto node = std::make_shared<DiagnosticBridgeNode>(options);
  auto status = diagnostic_status("sensor", DiagStatus::ERROR);
  status.hardware_id = "SERIAL123";

  EXPECT_EQ(node->source_id_for(status), "/diagnostic_bridge");
}

TEST_F(DiagnosticBridgeTest, ReporterCache_IsBounded) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("max_tracked_sources", 2);
  auto node = std::make_shared<DiagnosticBridgeNode>(options);

  ASSERT_EQ(node->tracked_reporter_count(), 0u);
  ASSERT_NE(node->reporter_for("/source_a"), nullptr);
  ASSERT_NE(node->reporter_for("/source_b"), nullptr);
  EXPECT_EQ(node->tracked_reporter_count(), 2u);
  ASSERT_NE(node->reporter_for("/source_c"), nullptr);
  EXPECT_EQ(node->tracked_reporter_count(), 2u);
}

// Test fault code mapping with auto-generate
TEST_F(DiagnosticBridgeTest, MapToFaultCode_AutoGenerate) {
  auto node = std::make_shared<DiagnosticBridgeNode>();

  // Auto-generated codes
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor temp")), "MOTOR_TEMP");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor_temperature")), "MOTOR_TEMPERATURE");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor: Status")), "MOTOR_STATUS");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/robot/sensor")), "ROBOT_SENSOR");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_SpecialCharacters) {
  auto node = std::make_shared<DiagnosticBridgeNode>();

  // Multiple separators collapse to single underscore
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor::temp")), "MOTOR_TEMP");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor  temp")), "MOTOR_TEMP");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor - temp")), "MOTOR_TEMP");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_LeadingTrailing) {
  auto node = std::make_shared<DiagnosticBridgeNode>();

  // Leading/trailing separators are removed
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/motor")), "MOTOR");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("motor/")), "MOTOR");
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("  motor  ")), "MOTOR");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_FromAttribute) {
  auto node = make_node_with_keyvalue_codes({"code"});

  // Configured attribute key should take precedence over auto-generated codes.
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/motor", 1, "", {{"code", "MOTOR_FAULT"}})), "MOTOR_FAULT");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_KeyConfiguredButMissing_FallsBackToAutoGenerate) {
  auto node = make_node_with_keyvalue_codes({"fault_code", "error_id"});

  // No configured key exists in values, so mapping should fall back to auto-generated code.
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/motor", 1, "", {{"code", "MOTOR_FAULT"}})), "MOTOR");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_KeyConfiguredButMissing_AutoGenerateDisabledReturnsEmpty) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("keyvalue_codes", std::vector<std::string>{"fault_code", "error_id"});
  options.append_parameter_override("auto_generate_codes", false);
  auto node = std::make_shared<DiagnosticBridgeNode>(options);

  // No configured key exists in values and auto-generate is disabled.
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/motor", 1, "", {{"code", "MOTOR_FAULT"}})), "");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_MultipleConfiguredKeys_UsesConfiguredKeyOrder) {
  auto node = make_node_with_keyvalue_codes({"primary_code", "secondary_code", "tertiary_code"});

  auto status = diagnostic_status(
      "/motor", 1, "", {{"secondary_code", "SECOND"}, {"primary_code", "PRIMARY"}, {"tertiary_code", "TERTIARY"}});

  // Key precedence should follow configured keyvalue_codes order.
  EXPECT_EQ(node->map_to_fault_code(status), "PRIMARY");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_MultipleConfiguredKeys_ReorderedAttributesStillUsesConfiguredOrder) {
  auto node = make_node_with_keyvalue_codes({"primary_code", "secondary_code", "tertiary_code"});

  auto status = diagnostic_status(
      "/motor", 1, "", {{"tertiary_code", "TERTIARY"}, {"primary_code", "PRIMARY"}, {"secondary_code", "SECOND"}});

  // Reordering attributes should not change precedence when the same keys are present.
  EXPECT_EQ(node->map_to_fault_code(status), "PRIMARY");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_KeyValueCodes_EmptyConfiguredKeysAreIgnored) {
  auto node = make_node_with_keyvalue_codes({"", "", "code"});

  // Empty configured keys are filtered during parameter loading.
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/motor", 1, "", {{"code", "MOTOR_FAULT"}})), "MOTOR_FAULT");
}

TEST_F(DiagnosticBridgeTest, MapToFaultCode_NameToCodeOverride_PrecedesKeyValueCodes) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("keyvalue_codes", std::vector<std::string>{"code"});
  options.append_parameter_override("name_to_code./motor", "OVERRIDE_CODE");
  auto node = std::make_shared<DiagnosticBridgeNode>(options);

  // Custom mapping has highest precedence even when keyvalue code is present.
  EXPECT_EQ(node->map_to_fault_code(diagnostic_status("/motor", 1, "", {{"code", "FROM_ATTRIBUTE"}})), "OVERRIDE_CODE");
}

TEST_F(DiagnosticBridgeTest, CodesToPass_OkWithoutKeyPassesCodesItsDiagnosticReported) {
  auto node = make_node_with_keyvalue_codes({"code"});
  const auto ok = diagnostic_status("/motor", DiagStatus::OK);
  node->remember_failed_code(ok, "E42");
  node->remember_failed_code(ok, "E43");

  const std::vector<std::string> expected{"MOTOR", "E42", "E43"};
  EXPECT_EQ(node->codes_to_pass(ok, "MOTOR"), expected);
  // Healing can take several PASSED events, so the next OK passes them again.
  EXPECT_EQ(node->codes_to_pass(ok, "MOTOR"), expected);
  // No code of its own: auto-generate disabled, or a key with an empty value.
  EXPECT_EQ(node->codes_to_pass(ok, ""), (std::vector<std::string>{"E42", "E43"}));
  // An OK that carries the code passes it once.
  EXPECT_EQ(node->codes_to_pass(ok, "E42"), (std::vector<std::string>{"E42", "E43"}));
}

TEST_F(DiagnosticBridgeTest, CodesToPass_OkOfAnotherHardwareIdPassesOnlyItsOwnCode) {
  auto node = make_node_with_keyvalue_codes({"code"});
  auto left = diagnostic_status("/motor");
  left.hardware_id = "left";
  auto right = diagnostic_status("/motor");
  right.hardware_id = "right";
  node->remember_failed_code(left, "E42");

  EXPECT_EQ(node->codes_to_pass(right, "MOTOR"), (std::vector<std::string>{"MOTOR"}));
  EXPECT_EQ(node->codes_to_pass(left, "MOTOR"), (std::vector<std::string>{"MOTOR", "E42"}));
}

TEST_F(DiagnosticBridgeTest, CodesToPass_CodeStillReportedByAnotherDiagnosticIsLeftOut) {
  auto node = make_node_with_keyvalue_codes({"code"});
  auto left = diagnostic_status("/left");
  left.hardware_id = "/left_node";
  auto right = diagnostic_status("/right");
  right.hardware_id = "/right_node";
  node->remember_failed_code(left, "E42");
  node->remember_failed_code(right, "E42");

  EXPECT_EQ(node->codes_to_pass(left, "LEFT"), (std::vector<std::string>{"LEFT"}));
  // The right one now fails with another code, so nobody reports E42 any more.
  node->remember_failed_code(right, "E43");
  EXPECT_EQ(node->codes_to_pass(left, "LEFT"), (std::vector<std::string>{"LEFT", "E42"}));
}

TEST_F(DiagnosticBridgeTest, CodesToPass_RememberedCodesAreBounded) {
  auto node = make_node_with_keyvalue_codes({"code"});
  const auto status = diagnostic_status("/motor");
  for (size_t i = 0; i <= DiagnosticBridgeNode::kMaxFailedCodes; ++i) {
    node->remember_failed_code(status, "E" + std::to_string(i));
  }

  const auto codes = node->codes_to_pass(status, "");
  ASSERT_EQ(codes.size(), DiagnosticBridgeNode::kMaxFailedCodes);
  EXPECT_EQ(codes.front(), "E1");
}

TEST_F(DiagnosticBridgeTest, CodesToPass_WithoutKeyValueCodesPassesOnlyTheMappedCode) {
  auto node = std::make_shared<DiagnosticBridgeNode>();
  const auto status = diagnostic_status("/motor");
  node->remember_failed_code(status, "E42");

  EXPECT_EQ(node->codes_to_pass(status, "MOTOR"), (std::vector<std::string>{"MOTOR"}));
  EXPECT_TRUE(node->codes_to_pass(status, "").empty());
}

TEST_F(DiagnosticBridgeTest, HandleFaultEvent_RemovesClearedCodeForMatchingSource) {
  auto node = make_node_with_keyvalue_codes({"code"});
  const auto status = diagnostic_status("/motor");
  node->remember_failed_code(status, "E42");
  node->remember_failed_code(status, "E43");

  EXPECT_EQ(node->codes_to_pass(status, "MOTOR"), (std::vector<std::string>{"MOTOR", "E42", "E43"}));

  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E42", {"/diagnostic_bridge"}, Fault::STATUS_HEALED));
  EXPECT_EQ(node->codes_to_pass(status, "MOTOR"), (std::vector<std::string>{"MOTOR", "E43"}));

  node->handle_fault_event(
      fault_event(FaultEvent::EVENT_CLEARED, "E43", {"/diagnostic_bridge"}, Fault::STATUS_CLEARED));
  EXPECT_EQ(node->codes_to_pass(status, "MOTOR"), (std::vector<std::string>{"MOTOR"}));
  EXPECT_TRUE(node->codes_to_pass(status, "").empty());

  // Re-reporting a previously removed code remembers it again.
  node->remember_failed_code(status, "E42");
  EXPECT_EQ(node->codes_to_pass(status, "MOTOR"), (std::vector<std::string>{"MOTOR", "E42"}));
}

TEST_F(DiagnosticBridgeTest, HandleFaultEvent_KeepsEntriesStillFailing) {
  auto node = make_node_with_keyvalue_codes({"code"});
  const auto status = diagnostic_status("/motor");
  node->remember_failed_code(status, "E42");
  node->remember_failed_code(status, "E43");
  // E42 is no longer the active code (failing=false); E43 is still failing (failing=true).

  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E42", {"/diagnostic_bridge"}));
  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E43", {"/diagnostic_bridge"}));

  EXPECT_EQ(node->codes_to_pass(status, "MOTOR"), (std::vector<std::string>{"MOTOR", "E43"}));
}

TEST_F(DiagnosticBridgeTest, HandleFaultEvent_RemovesOnlyMatchingSources) {
  rclcpp::NodeOptions options;
  options.append_parameter_override("keyvalue_codes", std::vector<std::string>{"code"});
  options.append_parameter_override("use_hardware_id_as_source_id", true);
  auto node = std::make_shared<DiagnosticBridgeNode>(options);

  auto left = diagnostic_status("/motor");
  left.hardware_id = "/left_node";
  auto right = diagnostic_status("/motor");
  right.hardware_id = "/right_node";
  node->remember_failed_code(left, "E42");
  node->remember_failed_code(right, "E42");
  // Both recover so neither entry has failing set.
  EXPECT_EQ(node->codes_to_pass(left, "MOTOR"), (std::vector<std::string>{"MOTOR"}));
  EXPECT_EQ(node->codes_to_pass(right, "MOTOR"), (std::vector<std::string>{"MOTOR", "E42"}));

  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E42", {"/left_node"}));
  EXPECT_EQ(node->codes_to_pass(left, "MOTOR"), (std::vector<std::string>{"MOTOR"}));
  EXPECT_EQ(node->codes_to_pass(right, "MOTOR"), (std::vector<std::string>{"MOTOR", "E42"}));

  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E42", {"/right_node"}));
  EXPECT_EQ(node->codes_to_pass(right, "MOTOR"), (std::vector<std::string>{"MOTOR"}));
}

TEST_F(DiagnosticBridgeTest, HandleFaultEvent_IgnoresNonClearedAndUnmatchedEvents) {
  auto node = make_node_with_keyvalue_codes({"code"});
  const auto status = diagnostic_status("/motor");
  node->remember_failed_code(status, "E42");
  EXPECT_EQ(node->codes_to_pass(status, ""), (std::vector<std::string>{"E42"}));

  node->handle_fault_event(
      fault_event(FaultEvent::EVENT_CONFIRMED, "E42", {"/diagnostic_bridge"}, Fault::STATUS_CONFIRMED));
  node->handle_fault_event(
      fault_event(FaultEvent::EVENT_UPDATED, "E42", {"/diagnostic_bridge"}, Fault::STATUS_CONFIRMED));
  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "", {"/diagnostic_bridge"}));
  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E42", {}));
  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E99", {"/diagnostic_bridge"}));
  node->handle_fault_event(fault_event(FaultEvent::EVENT_CLEARED, "E42", {"/other_node"}));

  EXPECT_EQ(node->codes_to_pass(status, ""), (std::vector<std::string>{"E42"}));
}

TEST_F(DiagnosticBridgeTest, FaultEventsSubscription_RemovesClearedCodeOverTopic) {
  auto node_without_kv = std::make_shared<DiagnosticBridgeNode>();
  EXPECT_EQ(node_without_kv->count_subscribers("/fault_manager/events"), 0u);
  node_without_kv.reset();

  auto node = make_node_with_keyvalue_codes({"code"});
  auto pub_node = std::make_shared<rclcpp::Node>("test_fault_event_publisher");
  auto pub = pub_node->create_publisher<FaultEvent>("/fault_manager/events", rclcpp::QoS(100).reliable());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(pub_node);

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor.spin_some();
        return pub->get_subscription_count() >= 1u;
      },
      std::chrono::seconds{5}));

  const auto status = diagnostic_status("/motor");
  node->remember_failed_code(status, "E_TOPIC_42");
  ASSERT_EQ(node->codes_to_pass(status, ""), (std::vector<std::string>{"E_TOPIC_42"}));

  pub->publish(fault_event(FaultEvent::EVENT_CLEARED, "E_TOPIC_42", {"/diagnostic_bridge"}));

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor.spin_some();
        return node->codes_to_pass(status, "").empty();
      },
      std::chrono::seconds{5}));
}

int main(int argc, char ** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
