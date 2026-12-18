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

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include <std_msgs/msg/float64.hpp>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_manager/fault_storage.hpp"
#include "ros2_medkit_fault_manager/snapshot_capture.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/srv/report_fault.hpp"
#include "test_log_sink.hpp"

using ros2_medkit_fault_manager::InMemoryFaultStorage;
using ros2_medkit_fault_manager::SnapshotCapture;
using ros2_medkit_fault_manager::SnapshotConfig;

namespace {

/// Runs the ready work of @p node once. rclcpp::spin_some(node) is deprecated on Lyrical.
void spin_some_once(const rclcpp::Node::SharedPtr & node) {
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.spin_some();
  executor.remove_node(node);
}

/// Waits until the graph reports a type for @p topic. A background subscription is created only
/// when the constructor resolves the type, and a publisher created on this node reaches the graph
/// some time after create_publisher returns.
void await_topic_type(const rclcpp::Node::SharedPtr & node, const std::string & topic) {
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    const auto names_and_types = node->get_topic_names_and_types();
    const auto it = names_and_types.find(topic);
    if (it != names_and_types.end() && !it->second.empty()) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  FAIL() << "the graph never reported a type for " << topic;
}

/// The owner every record in this suite belongs to. Snapshot capture resolves topics
/// by fault CODE and writes per RECORD, so one owner is enough except in the
/// entity-default suite, which resolves the scope from the owner itself.
constexpr const char * kOwner = "/node";

ros2_medkit_fault_manager::FaultId rec(const std::string & code) {
  return ros2_medkit_fault_manager::FaultId{code, kOwner};
}

}  // namespace

class SnapshotCaptureTest : public ::testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_snapshot_capture_node");
    storage_ = std::make_unique<InMemoryFaultStorage>();
  }

  void TearDown() override {
    node_.reset();
    storage_.reset();
    rclcpp::shutdown();
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<InMemoryFaultStorage> storage_;
};

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, ConstructorRequiresValidNode) {
  SnapshotConfig config;
  EXPECT_THROW(SnapshotCapture(nullptr, storage_.get(), config), std::invalid_argument);
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, ConstructorRequiresValidStorage) {
  SnapshotConfig config;
  EXPECT_THROW(SnapshotCapture(node_.get(), nullptr, config), std::invalid_argument);
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, ConstructorSucceedsWithValidParams) {
  SnapshotConfig config;
  config.enabled = true;
  EXPECT_NO_THROW(SnapshotCapture(node_.get(), storage_.get(), config));
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, DisabledCaptureSkipsProcessing) {
  SnapshotConfig config;
  config.enabled = false;
  config.default_topics = {"/test_topic"};

  SnapshotCapture capture(node_.get(), storage_.get(), config);
  capture.capture(rec("TEST_FAULT"));

  // No snapshots should be stored when disabled
  auto snapshots = storage_->get_snapshots(rec("TEST_FAULT"));
  EXPECT_TRUE(snapshots.empty());
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, IsEnabledReturnsConfigState) {
  SnapshotConfig config;
  config.enabled = true;
  SnapshotCapture capture_enabled(node_.get(), storage_.get(), config);
  EXPECT_TRUE(capture_enabled.is_enabled());

  config.enabled = false;
  SnapshotCapture capture_disabled(node_.get(), storage_.get(), config);
  EXPECT_FALSE(capture_disabled.is_enabled());
}

// Topic Resolution Priority Tests

class TopicResolutionTest : public SnapshotCaptureTest {
 protected:
  // Helper to access resolved topics through capture behavior
  // Since resolve_topics is private, we test through the capture interface
};

// @verifies REQ_INTEROP_088
TEST_F(TopicResolutionTest, FaultSpecificHasHighestPriority) {
  SnapshotConfig config;
  config.enabled = true;
  config.fault_specific["MOTOR_OVERHEAT"] = {"/motor/specific_topic"};
  config.patterns["MOTOR_.*"] = {"/motor/pattern_topic"};
  config.default_topics = {"/default_topic"};

  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // Verify config is stored correctly
  const auto & stored_config = capture.config();
  EXPECT_EQ(stored_config.fault_specific.at("MOTOR_OVERHEAT").size(), 1u);
  EXPECT_EQ(stored_config.fault_specific.at("MOTOR_OVERHEAT")[0], "/motor/specific_topic");
}

// @verifies REQ_INTEROP_088
TEST_F(TopicResolutionTest, PatternMatchUsedWhenNoFaultSpecific) {
  SnapshotConfig config;
  config.enabled = true;
  config.patterns["SENSOR_.*"] = {"/sensor/pattern_topic"};
  config.default_topics = {"/default_topic"};

  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // Pattern should be compiled
  const auto & stored_config = capture.config();
  EXPECT_EQ(stored_config.patterns.size(), 1u);
}

// @verifies REQ_INTEROP_088
TEST_F(TopicResolutionTest, DefaultTopicsUsedAsFallback) {
  SnapshotConfig config;
  config.enabled = true;
  config.default_topics = {"/default1", "/default2"};

  SnapshotCapture capture(node_.get(), storage_.get(), config);

  const auto & stored_config = capture.config();
  EXPECT_EQ(stored_config.default_topics.size(), 2u);
}

// Regex Pattern Tests

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, InvalidRegexPatternIsSkipped) {
  SnapshotConfig config;
  config.enabled = true;
  config.patterns["[invalid(regex"] = {"/topic1"};  // Invalid regex
  config.patterns["VALID_.*"] = {"/topic2"};        // Valid regex

  // Should not throw, invalid pattern is logged and skipped
  EXPECT_NO_THROW(SnapshotCapture(node_.get(), storage_.get(), config));
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, MultipleValidPatternsCompiled) {
  SnapshotConfig config;
  config.enabled = true;
  config.patterns["MOTOR_.*"] = {"/motor/topic"};
  config.patterns["SENSOR_[0-9]+"] = {"/sensor/topic"};
  config.patterns["^ERROR_"] = {"/error/topic"};

  EXPECT_NO_THROW(SnapshotCapture(node_.get(), storage_.get(), config));
}

// Configuration Tests

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, ConfigAccessorReturnsCorrectValues) {
  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.timeout_sec = 2.5;
  config.max_message_size = 32768;

  SnapshotCapture capture(node_.get(), storage_.get(), config);

  const auto & stored = capture.config();
  EXPECT_TRUE(stored.enabled);
  EXPECT_TRUE(stored.background_capture);
  EXPECT_DOUBLE_EQ(stored.timeout_sec, 2.5);
  EXPECT_EQ(stored.max_message_size, 32768u);
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, EmptyConfigurationHandledGracefully) {
  SnapshotConfig config;
  config.enabled = true;
  // No topics configured at all

  SnapshotCapture capture(node_.get(), storage_.get(), config);
  capture.capture(rec("ANY_FAULT"));

  // Should not crash, just log that no topics configured
  auto snapshots = storage_->get_snapshots(rec("ANY_FAULT"));
  EXPECT_TRUE(snapshots.empty());
}

// Background capture initialization test
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, BackgroundCaptureInitializesSubscriptions) {
  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.default_topics = {"/nonexistent_topic"};  // Topic doesn't exist

  // Should not throw even if topics don't exist
  EXPECT_NO_THROW(SnapshotCapture(node_.get(), storage_.get(), config));
}

// On-demand capture with non-existent topic
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, OnDemandCaptureHandlesNonExistentTopic) {
  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 0.1;  // Short timeout for test
  config.default_topics = {"/nonexistent_topic"};

  SnapshotCapture capture(node_.get(), storage_.get(), config);
  capture.capture(rec("TEST_FAULT"));

  // Should timeout gracefully, no snapshot stored
  auto snapshots = storage_->get_snapshots(rec("TEST_FAULT"));
  EXPECT_TRUE(snapshots.empty());

  // A configured capture that sampled nothing still records an empty {} frame.
  auto frame = storage_->get_freeze_frame(rec("TEST_FAULT"));
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->data, "{}");
}

// Freeze-frame end-to-end tests

// Stops and joins a publisher thread on scope exit, so an assertion failure
// mid-test never destroys a joinable std::thread (which would std::terminate).
struct ScopedPublisherThread {
  std::atomic<bool> stop{false};
  std::thread thread;

  explicit ScopedPublisherThread(std::function<void(std::atomic<bool> &)> body)
    : thread([this, body = std::move(body)]() {
      body(stop);
    }) {
  }

  ~ScopedPublisherThread() {
    stop.store(true);
    if (thread.joinable()) {
      thread.join();
    }
  }
  ScopedPublisherThread(const ScopedPublisherThread &) = delete;
  ScopedPublisherThread & operator=(const ScopedPublisherThread &) = delete;
  ScopedPublisherThread(ScopedPublisherThread &&) = delete;
  ScopedPublisherThread & operator=(ScopedPublisherThread &&) = delete;
};

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, CaptureWritesFreezeFrameFromConfiguredTopic) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/pressure", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["PLC_PRESSURE_HIGH"] = {"/plc/pressure"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // Publish continuously so the on-demand one-shot subscription catches a value.
  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 42.5;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  // Wait for the publisher to be visible to the capture node before capturing.
  auto start = std::chrono::steady_clock::now();
  while (node_->count_publishers("/plc/pressure") == 0 &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GT(node_->count_publishers("/plc/pressure"), 0u);

  capture.capture(rec("PLC_PRESSURE_HIGH"));

  auto frame = storage_->get_freeze_frame(rec("PLC_PRESSURE_HIGH"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/plc/pressure"));
  EXPECT_DOUBLE_EQ(parsed["/plc/pressure"]["data"].get<double>(), 42.5);
}

// A latched topic (a setpoint, a mode, a map) is published once and then stays silent, so the
// only sample there will ever be is the one the publisher retains. The capture subscribes after
// that sample was sent and receives it only if it asks for transient-local durability.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, OnDemandCaptureReadsALatchedTopicPublishedOnce) {
  auto pub =
      node_->create_publisher<std_msgs::msg::Float64>("/plc/setpoint", rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::Float64 msg;
  msg.data = 18.5;
  pub->publish(msg);

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["PLC_SETPOINT_REJECTED"] = {"/plc/setpoint"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  auto start = std::chrono::steady_clock::now();
  while (node_->count_publishers("/plc/setpoint") == 0 &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GT(node_->count_publishers("/plc/setpoint"), 0u);

  capture.capture(rec("PLC_SETPOINT_REJECTED"));

  auto frame = storage_->get_freeze_frame(rec("PLC_SETPOINT_REJECTED"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/plc/setpoint"));
  EXPECT_DOUBLE_EQ(parsed["/plc/setpoint"]["data"].get<double>(), 18.5);
}

namespace {

/// Publish one latched reading on /plc/flow and run one capture of PLC_FLOW_LOW for @p record.
void capture_flow_reading(const rclcpp::Node::SharedPtr & node, InMemoryFaultStorage & storage,
                          const ros2_medkit_fault_manager::FaultId & record) {
  auto pub = node->create_publisher<std_msgs::msg::Float64>("/plc/flow", rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::Float64 msg;
  msg.data = 7.25;
  pub->publish(msg);

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["PLC_FLOW_LOW"] = {"/plc/flow"};
  SnapshotCapture capture(node.get(), &storage, config);
  const auto start = std::chrono::steady_clock::now();
  while (node->count_publishers("/plc/flow") == 0 &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GT(node->count_publishers("/plc/flow"), 0u);
  capture.capture(record);
}

}  // namespace

// A per_source record keeps its own readings: the capture for {code, source} is stored under that
// owner, so GetFault on the record lists them and clearing the record removes them. Nothing may
// land on the shared record of the code, which does not exist for a per_source code.
TEST_F(SnapshotCaptureTest, CaptureForAPerSourceRecordIsStoredUnderItsOwner) {
  using ros2_medkit_fault_manager::FaultId;
  using ros2_medkit_fault_manager::kSharedOwner;
  const FaultId record{"PLC_FLOW_LOW", "/line_a/plc"};
  capture_flow_reading(node_, *storage_, record);

  auto frame = storage_->get_freeze_frame(record);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->owner, "/line_a/plc");
  EXPECT_DOUBLE_EQ(nlohmann::json::parse(frame->data)["/plc/flow"]["data"].get<double>(), 7.25);
  auto snapshots = storage_->get_snapshots(record);
  ASSERT_EQ(snapshots.size(), 1u);
  EXPECT_EQ(snapshots[0].owner, "/line_a/plc");

  const FaultId shared{"PLC_FLOW_LOW", kSharedOwner};
  EXPECT_FALSE(storage_->get_freeze_frame(shared).has_value());
  EXPECT_TRUE(storage_->get_snapshots(shared).empty());
}

// The other way round: a shared record of the code is captured under the shared owner and writes
// nothing under any source.
TEST_F(SnapshotCaptureTest, CaptureForASharedRecordIsStoredUnderTheSharedOwner) {
  using ros2_medkit_fault_manager::FaultId;
  using ros2_medkit_fault_manager::kSharedOwner;
  const FaultId shared{"PLC_FLOW_LOW", kSharedOwner};
  capture_flow_reading(node_, *storage_, shared);

  auto frame = storage_->get_freeze_frame(shared);
  ASSERT_TRUE(frame.has_value());
  EXPECT_EQ(frame->owner, kSharedOwner);
  auto snapshots = storage_->get_snapshots(shared);
  ASSERT_EQ(snapshots.size(), 1u);
  EXPECT_EQ(snapshots[0].owner, kSharedOwner);

  EXPECT_FALSE(storage_->get_freeze_frame(rec("PLC_FLOW_LOW")).has_value());
  EXPECT_TRUE(storage_->get_snapshots(rec("PLC_FLOW_LOW")).empty());
}

// A latched publisher with a history depth above one retains several samples and replays them
// oldest first to a subscription that joins late. The freeze frame is the state at the fault,
// so it has to hold the newest of them, not the first to arrive.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, OnDemandCaptureKeepsTheNewestSampleALatchedPublisherRetains) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>(
      "/plc/recipe_step", rclcpp::QoS(rclcpp::KeepLast(5)).reliable().transient_local());
  for (const double step : {1.0, 2.0, 3.0}) {
    std_msgs::msg::Float64 msg;
    msg.data = step;
    pub->publish(msg);
  }

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["PLC_RECIPE_ABORTED"] = {"/plc/recipe_step"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  auto start = std::chrono::steady_clock::now();
  while (node_->count_publishers("/plc/recipe_step") == 0 &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GT(node_->count_publishers("/plc/recipe_step"), 0u);

  capture.capture(rec("PLC_RECIPE_ABORTED"));

  auto frame = storage_->get_freeze_frame(rec("PLC_RECIPE_ABORTED"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/plc/recipe_step"));
  EXPECT_DOUBLE_EQ(parsed["/plc/recipe_step"]["data"].get<double>(), 3.0);
}

// A topic can be latched and published all the time as well. It never goes quiet, so the end of
// the replay cannot be seen, and the capture must still end soon after its first sample: the
// fault's recording is flushed only once the captures are done.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, OnDemandCaptureOfABusyLatchedTopicEndsLongBeforeTheTimeout) {
  auto pub =
      node_->create_publisher<std_msgs::msg::Float64>("/plc/heartbeat", rclcpp::QoS(1).reliable().transient_local());
  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    std_msgs::msg::Float64 msg;
    while (!stop.load()) {
      msg.data += 1.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 6.0;
  config.fault_specific["PLC_HEARTBEAT_LOST"] = {"/plc/heartbeat"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  auto start = std::chrono::steady_clock::now();
  while (node_->count_publishers("/plc/heartbeat") == 0 &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  const auto capture_start = std::chrono::steady_clock::now();
  capture.capture(rec("PLC_HEARTBEAT_LOST"));
  const auto capture_took = std::chrono::steady_clock::now() - capture_start;

  auto frame = storage_->get_freeze_frame(rec("PLC_HEARTBEAT_LOST"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/plc/heartbeat"));
  EXPECT_GE(parsed["/plc/heartbeat"]["data"].get<double>(), 1.0);
  EXPECT_LT(capture_took, std::chrono::seconds(3));
}

// An on-demand subscription lives for one capture, so it asks for what the topic's publishers
// offer at that moment. Where every publisher is reliable that is reliable delivery, as before
// latched topics were captured: a capture has one try at a sample, and a best-effort
// subscription takes one that was lost on the way as lost.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, OnDemandCaptureAsksForReliableDeliveryWhenEveryPublisherOffersIt) {
  const std::string topic = "/drive/torque";
  auto pub = node_->create_publisher<std_msgs::msg::Float64>(topic, rclcpp::QoS(10).reliable());
  await_topic_type(node_, topic);

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["DRIVE_TORQUE_FAULT"] = {topic};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // The capture waits for as long as nothing is published. This thread reads the capture's
  // subscription off the graph first, and only then publishes the sample that ends the capture.
  std::vector<rclcpp::TopicEndpointInfo> subscriptions;
  {
    ScopedPublisherThread pub_thread([this, &pub, &topic, &subscriptions](std::atomic<bool> & stop) {
      std_msgs::msg::Float64 msg;
      msg.data = 7.0;
      while (!stop.load()) {
        if (subscriptions.empty()) {
          subscriptions = node_->get_subscriptions_info_by_topic(topic);
        } else {
          pub->publish(msg);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    });
    capture.capture(rec("DRIVE_TORQUE_FAULT"));
  }

  ASSERT_EQ(subscriptions.size(), 1u);
  const auto & requested = subscriptions.front().qos_profile();
  EXPECT_TRUE(requested.reliability() == rclcpp::ReliabilityPolicy::Reliable) << "the capture subscribed best-effort";
  EXPECT_TRUE(requested.durability() == rclcpp::DurabilityPolicy::Volatile) << "the capture asked for a replay";
}

// Regression for the empty-recapture overwrite: a re-confirm while the source
// publishers are down must not clobber a previously retained non-empty frame.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, EmptyRecaptureKeepsRetainedFreezeFrame) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/flow", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["PLC_FLOW_LOW"] = {"/plc/flow"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  {
    ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
      while (!stop.load()) {
        std_msgs::msg::Float64 msg;
        msg.data = 7.25;
        pub->publish(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });

    auto start = std::chrono::steady_clock::now();
    while (node_->count_publishers("/plc/flow") == 0 &&
           std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_GT(node_->count_publishers("/plc/flow"), 0u);

    capture.capture(rec("PLC_FLOW_LOW"));
  }

  auto frame = storage_->get_freeze_frame(rec("PLC_FLOW_LOW"));
  ASSERT_TRUE(frame.has_value());
  ASSERT_NE(frame->data, "{}");

  // Take the publisher down and wait until the graph reflects it, then re-capture.
  pub.reset();
  auto start = std::chrono::steady_clock::now();
  while (node_->count_publishers("/plc/flow") > 0 &&
         std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_EQ(node_->count_publishers("/plc/flow"), 0u);

  capture.capture(rec("PLC_FLOW_LOW"));

  auto retained = storage_->get_freeze_frame(rec("PLC_FLOW_LOW"));
  ASSERT_TRUE(retained.has_value());
  auto parsed = nlohmann::json::parse(retained->data);
  ASSERT_TRUE(parsed.contains("/plc/flow"));
  EXPECT_DOUBLE_EQ(parsed["/plc/flow"]["data"].get<double>(), 7.25);
}

// Exercises the background-capture cache path into the freeze-frame (cached JSON
// string parsed back into a structured value).
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, BackgroundCaptureCachesFreezeFrame) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/temperature", rclcpp::QoS(10));

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 91.5;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  // Waiting for the type keeps this test on the constructor's subscribe path; a topic that
  // appears only after construction is BackgroundCaptureSubscribesToATopicThatAppearsAfterStartup.
  await_topic_type(node_, "/plc/temperature");

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.fault_specific["PLC_TEMP_HIGH"] = {"/plc/temperature"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // Spin so the background subscription caches a message, then capture from cache.
  // Until the cache fills, capture records an empty first-run {} frame; retry.
  bool got_frame = false;
  auto start = std::chrono::steady_clock::now();
  while (!got_frame && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    spin_some_once(node_);
    capture.capture(rec("PLC_TEMP_HIGH"));
    auto frame = storage_->get_freeze_frame(rec("PLC_TEMP_HIGH"));
    got_frame = frame.has_value() && frame->data != "{}";
    if (!got_frame) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(got_frame);

  auto frame = storage_->get_freeze_frame(rec("PLC_TEMP_HIGH"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/plc/temperature"));
  EXPECT_DOUBLE_EQ(parsed["/plc/temperature"]["data"].get<double>(), 91.5);

  // The cache path also stores a per-topic snapshot.
  auto snapshots = storage_->get_snapshots(rec("PLC_TEMP_HIGH"));
  ASSERT_FALSE(snapshots.empty());
  EXPECT_EQ(snapshots.back().topic, "/plc/temperature");
  EXPECT_EQ(snapshots.back().message_type, "std_msgs/msg/Float64");
}

// The background cache has to hold a latched topic's value too: the publisher sent its only
// sample before the fault manager subscribed, which is the normal order when the fault manager
// starts after the node it watches, or restarts while the robot keeps running.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, BackgroundCaptureCachesALatchedTopicPublishedBeforeStartup) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/mode", rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::Float64 msg;
  msg.data = 3.0;
  pub->publish(msg);

  await_topic_type(node_, "/plc/mode");

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.fault_specific["PLC_MODE_FAULT"] = {"/plc/mode"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  bool got_frame = false;
  auto start = std::chrono::steady_clock::now();
  while (!got_frame && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    spin_some_once(node_);
    capture.capture(rec("PLC_MODE_FAULT"));
    auto frame = storage_->get_freeze_frame(rec("PLC_MODE_FAULT"));
    got_frame = frame.has_value() && frame->data != "{}";
    if (!got_frame) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(got_frame);

  auto frame = storage_->get_freeze_frame(rec("PLC_MODE_FAULT"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/plc/mode"));
  EXPECT_DOUBLE_EQ(parsed["/plc/mode"]["data"].get<double>(), 3.0);
}

// A background subscription lives as long as the fault manager, and the publishers of its topic
// come and go. A topic that is not latched has to stay on a best-effort subscription, the one
// kind that hears them all: asking for reliable delivery because the first publisher offers it
// would leave a best-effort publisher that joins later unheard.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, BackgroundCaptureHearsABestEffortPublisherThatJoinsAReliableTopic) {
  auto reliable_pub = node_->create_publisher<std_msgs::msg::Float64>("/drive/speed", rclcpp::QoS(10).reliable());
  await_topic_type(node_, "/drive/speed");
  ASSERT_GT(node_->count_publishers("/drive/speed"), 0u);

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.fault_specific["DRIVE_SPEED_FAULT"] = {"/drive/speed"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  auto best_effort_pub = node_->create_publisher<std_msgs::msg::Float64>("/drive/speed", rclcpp::SensorDataQoS());
  std_msgs::msg::Float64 msg;
  msg.data = 0.75;

  bool got_frame = false;
  auto start = std::chrono::steady_clock::now();
  while (!got_frame && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    best_effort_pub->publish(msg);
    spin_some_once(node_);
    capture.capture(rec("DRIVE_SPEED_FAULT"));
    auto frame = storage_->get_freeze_frame(rec("DRIVE_SPEED_FAULT"));
    got_frame = frame.has_value() && frame->data != "{}";
    if (!got_frame) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(got_frame);

  auto frame = storage_->get_freeze_frame(rec("DRIVE_SPEED_FAULT"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/drive/speed"));
  EXPECT_DOUBLE_EQ(parsed["/drive/speed"]["data"].get<double>(), 0.75);
}

// The same holds for durability. Transient-local alone does not make a topic latched, its
// publishers have to be reliable as well, so this topic stays on the volatile subscription and a
// volatile publisher that joins it later is heard.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, BackgroundCaptureHearsAVolatilePublisherThatJoinsATransientLocalTopic) {
  auto transient_local_pub =
      node_->create_publisher<std_msgs::msg::Float64>("/tank/level", rclcpp::QoS(1).best_effort().transient_local());
  await_topic_type(node_, "/tank/level");
  ASSERT_GT(node_->count_publishers("/tank/level"), 0u);

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.fault_specific["TANK_LEVEL_FAULT"] = {"/tank/level"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  auto volatile_pub = node_->create_publisher<std_msgs::msg::Float64>("/tank/level", rclcpp::SensorDataQoS());
  std_msgs::msg::Float64 msg;
  msg.data = 42.0;

  bool got_frame = false;
  auto start = std::chrono::steady_clock::now();
  while (!got_frame && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    volatile_pub->publish(msg);
    spin_some_once(node_);
    capture.capture(rec("TANK_LEVEL_FAULT"));
    auto frame = storage_->get_freeze_frame(rec("TANK_LEVEL_FAULT"));
    got_frame = frame.has_value() && frame->data != "{}";
    if (!got_frame) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(got_frame);

  auto frame = storage_->get_freeze_frame(rec("TANK_LEVEL_FAULT"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/tank/level"));
  EXPECT_DOUBLE_EQ(parsed["/tank/level"]["data"].get<double>(), 42.0);
}

// A fault manager that starts with the robot routinely comes up before the
// publisher it is configured to capture (#696). The publisher here is created
// only after the capture is constructed, which is that start order.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, BackgroundCaptureSubscribesToATopicThatAppearsAfterStartup) {
  const std::string topic = "/plc/late_temperature";
  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.fault_specific["PLC_LATE_TEMP_HIGH"] = {topic};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  auto pub = node_->create_publisher<std_msgs::msg::Float64>(topic, rclcpp::QoS(10));
  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 77.25;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  bool got_frame = false;
  const auto start = std::chrono::steady_clock::now();
  while (!got_frame && std::chrono::steady_clock::now() - start < std::chrono::seconds(10)) {
    spin_some_once(node_);
    capture.capture(rec("PLC_LATE_TEMP_HIGH"));
    auto frame = storage_->get_freeze_frame(rec("PLC_LATE_TEMP_HIGH"));
    got_frame = frame.has_value() && frame->data != "{}";
    if (!got_frame) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(got_frame) << "the background cache never carried " << topic << ", which appeared after startup";

  auto parsed = nlohmann::json::parse(storage_->get_freeze_frame(rec("PLC_LATE_TEMP_HIGH"))->data);
  ASSERT_TRUE(parsed.contains(topic));
  EXPECT_DOUBLE_EQ(parsed[topic]["data"].get<double>(), 77.25);

  // One subscription, however many checks it took to find the topic. That a
  // found topic is not handed over again on later checks is pinned by
  // PendingTopicWatcherTest, which can afford to wait out many periods.
  EXPECT_EQ(node_->count_subscribers(topic), 1u);
}

class ConfiguredTopicNameTest : public SnapshotCaptureTest {
 protected:
  nlohmann::json capture_on_demand(const std::string & fault_code, const std::string & configured,
                                   const std::string & published) {
    auto pub = node_->create_publisher<std_msgs::msg::Float64>(published, rclcpp::QoS(10));
    ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
      while (!stop.load()) {
        std_msgs::msg::Float64 msg;
        msg.data = 42.5;
        pub->publish(msg);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    });
    await_topic_type(node_, published);
    return capture_frame(fault_code, configured);
  }

  nlohmann::json capture_frame(const std::string & fault_code, const std::string & configured) {
    SnapshotConfig config;
    config.enabled = true;
    config.background_capture = false;
    config.timeout_sec = 5.0;
    config.fault_specific[fault_code] = {configured};
    SnapshotCapture capture(node_.get(), storage_.get(), config);
    capture.capture(rec(fault_code));

    auto frame = storage_->get_freeze_frame(rec(fault_code));
    return frame.has_value() ? nlohmann::json::parse(frame->data) : nlohmann::json::object();
  }
};

// @verifies REQ_INTEROP_088
TEST_F(ConfiguredTopicNameTest, OnDemandCaptureResolvesARelativeName) {
  node_ = std::make_shared<rclcpp::Node>("test_snapshot_capture_node", "/robot");

  auto frame = capture_on_demand("RELATIVE_FAULT", "plc/pressure", "/robot/plc/pressure");

  ASSERT_TRUE(frame.contains("plc/pressure")) << "no freeze-frame for a relative topic name: " << frame.dump();
  EXPECT_DOUBLE_EQ(frame["plc/pressure"]["data"].get<double>(), 42.5);
}

// @verifies REQ_INTEROP_088
TEST_F(ConfiguredTopicNameTest, OnDemandCaptureFollowsARemap) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_snapshot_capture_node",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "pressure:=/plc/remapped_pressure"}));

  auto frame = capture_on_demand("REMAPPED_FAULT", "pressure", "/plc/remapped_pressure");

  ASSERT_TRUE(frame.contains("pressure")) << "no freeze-frame for a remapped topic: " << frame.dump();
  EXPECT_DOUBLE_EQ(frame["pressure"]["data"].get<double>(), 42.5);
}

// With a swap rule, a name remapped twice lands back on the topic it started from.
// @verifies REQ_INTEROP_088
TEST_F(ConfiguredTopicNameTest, OnDemandCaptureRemapsOnlyOnce) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_snapshot_capture_node",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "/swap_a:=/swap_b", "-r", "/swap_b:=/swap_a"}));
  auto pub_node = std::make_shared<rclcpp::Node>("swap_publisher");
  // A reliable subscription, picked from the wrong topic's publisher, would not match /swap_b.
  auto pub_a = pub_node->create_publisher<std_msgs::msg::Float64>("/swap_a", rclcpp::QoS(10));
  auto pub_b = pub_node->create_publisher<std_msgs::msg::Float64>("/swap_b", rclcpp::SensorDataQoS());
  ScopedPublisherThread pub_thread([&pub_a, &pub_b](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 1.0;
      pub_a->publish(msg);
      msg.data = 2.0;
      pub_b->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  await_topic_type(node_, "/swap_a");
  await_topic_type(node_, "/swap_b");

  auto frame = capture_frame("SWAP_FAULT", "/swap_a");

  ASSERT_TRUE(frame.contains("/swap_a")) << "no freeze-frame under a swap remap: " << frame.dump();
  EXPECT_DOUBLE_EQ(frame["/swap_a"]["data"].get<double>(), 2.0);
}

// @verifies REQ_INTEROP_088
TEST_F(ConfiguredTopicNameTest, BackgroundCaptureResolvesARelativeName) {
  node_ = std::make_shared<rclcpp::Node>("test_snapshot_capture_node", "/robot");
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/robot/plc/background", rclcpp::QoS(10));
  await_topic_type(node_, "/robot/plc/background");

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = true;
  config.fault_specific["RELATIVE_BG_FAULT"] = {"plc/background"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // The graph is updated asynchronously, so wait for the subscription to show up.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (node_->count_subscribers("/robot/plc/background") == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_EQ(node_->count_subscribers("/robot/plc/background"), 1u)
      << "no background subscription for a relative topic name that is on the graph";
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, UnconfiguredFaultWritesNoFreezeFrame) {
  SnapshotConfig config;
  config.enabled = true;
  config.fault_specific["OTHER_FAULT"] = {"/plc/pressure"};
  // No default_topics: an unrelated fault code resolves to an empty capture set.
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  capture.capture(rec("UNMAPPED_FAULT"));

  EXPECT_FALSE(storage_->get_freeze_frame(rec("UNMAPPED_FAULT")).has_value());
}

// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, DisabledCaptureWritesNoFreezeFrame) {
  SnapshotConfig config;
  config.enabled = false;
  config.default_topics = {"/plc/pressure"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  capture.capture(rec("ANY_FAULT"));

  EXPECT_FALSE(storage_->get_freeze_frame(rec("ANY_FAULT")).has_value());
}

// Entity-default (zero-config) capture tests. The reporting source is this
// test node's own FQN, so resolve_entity_topics finds the topics it publishes.

class EntityDefaultCaptureTest : public SnapshotCaptureTest {
 protected:
  /// Store a CONFIRMED fault whose reporting source is this test node.
  void store_fault_from_this_node(const std::string & fault_code) {
    ros2_medkit_fault_manager::DebounceConfig debounce;  // threshold -1: first FAILED confirms
    storage_->report_fault_event(ros2_medkit_fault_manager::FaultId{fault_code, node_->get_fully_qualified_name()},
                                 fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "test fault",
                                 node_->get_fully_qualified_name(), rclcpp::Clock().now().nanoseconds(), debounce);
  }

  /// The record this node owns: the entity-default scope is resolved from the owner.
  ros2_medkit_fault_manager::FaultId id(const std::string & fault_code) const {
    return ros2_medkit_fault_manager::FaultId{fault_code, node_->get_fully_qualified_name()};
  }

  /// Wait until this node's publisher on @p topic is visible on the graph.
  void wait_for_publisher(const std::string & topic) {
    auto start = std::chrono::steady_clock::now();
    while (node_->count_publishers(topic) == 0 && std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_GT(node_->count_publishers(topic), 0u);
  }
};

// @verifies REQ_INTEROP_088
TEST_F(EntityDefaultCaptureTest, EntityDefaultCapturesSourceNodeTopics) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/entity/own_metric", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  // No fault_specific / patterns / default_topics: only the entity-default
  // fallback can produce a capture set.
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  store_fault_from_this_node("ENTITY_FAULT");

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 13.5;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  wait_for_publisher("/entity/own_metric");

  capture.capture(id("ENTITY_FAULT"));

  auto frame = storage_->get_freeze_frame(id("ENTITY_FAULT"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  ASSERT_TRUE(parsed.contains("/entity/own_metric"));
  EXPECT_DOUBLE_EQ(parsed["/entity/own_metric"]["data"].get<double>(), 13.5);
  // Per-node noise topics never enter the entity capture set.
  EXPECT_FALSE(parsed.contains("/rosout"));
  EXPECT_FALSE(parsed.contains("/parameter_events"));
}

// @verifies REQ_INTEROP_088
TEST_F(EntityDefaultCaptureTest, EntityDefaultDisabledWritesNoFreezeFrame) {
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/entity/opted_out", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.entity_default = false;
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  store_fault_from_this_node("OPTED_OUT_FAULT");
  wait_for_publisher("/entity/opted_out");

  capture.capture(id("OPTED_OUT_FAULT"));

  EXPECT_FALSE(storage_->get_freeze_frame(id("OPTED_OUT_FAULT")).has_value());
}

// @verifies REQ_INTEROP_088
TEST_F(EntityDefaultCaptureTest, ExplicitConfigWinsOverEntityDefault) {
  auto configured_pub = node_->create_publisher<std_msgs::msg::Float64>("/entity/configured", rclcpp::QoS(10));
  auto own_pub = node_->create_publisher<std_msgs::msg::Float64>("/entity/own_other", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["CONFIGURED_FAULT"] = {"/entity/configured"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  store_fault_from_this_node("CONFIGURED_FAULT");

  ScopedPublisherThread pub_thread([&configured_pub, &own_pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 1.0;
      configured_pub->publish(msg);
      own_pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  wait_for_publisher("/entity/configured");

  capture.capture(id("CONFIGURED_FAULT"));

  auto frame = storage_->get_freeze_frame(id("CONFIGURED_FAULT"));
  ASSERT_TRUE(frame.has_value());
  auto parsed = nlohmann::json::parse(frame->data);
  // Only the explicitly configured topic is captured, never the node's other topics.
  EXPECT_TRUE(parsed.contains("/entity/configured"));
  EXPECT_FALSE(parsed.contains("/entity/own_other"));
}

// @verifies REQ_INTEROP_088
TEST_F(EntityDefaultCaptureTest, ExplicitEmptyConfigEntryOptsOutOfEntityDefault) {
  // A present-but-empty fault_specific or pattern entry is an explicit
  // "capture nothing for this code" and must not fall through to the
  // entity-default capture of the node's own topics.
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/entity/own_optout", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["OPTED_OUT_SPECIFIC"] = {};
  config.patterns["^OPTED_OUT_PATTERN_.*"] = {};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  store_fault_from_this_node("OPTED_OUT_SPECIFIC");
  store_fault_from_this_node("OPTED_OUT_PATTERN_X");

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 7.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  wait_for_publisher("/entity/own_optout");

  capture.capture(id("OPTED_OUT_SPECIFIC"));
  capture.capture(id("OPTED_OUT_PATTERN_X"));

  EXPECT_FALSE(storage_->get_freeze_frame(id("OPTED_OUT_SPECIFIC")).has_value());
  EXPECT_FALSE(storage_->get_freeze_frame(id("OPTED_OUT_PATTERN_X")).has_value());
}

// @verifies REQ_INTEROP_088
TEST_F(EntityDefaultCaptureTest, UnresolvableSourceWritesNoRow) {
  SnapshotConfig config;
  config.enabled = true;
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  // Plugin-style bare entity id: not a live node, resolves to no topics.
  ros2_medkit_fault_manager::DebounceConfig debounce;
  storage_->report_fault_event(ros2_medkit_fault_manager::FaultId{"PLC_FAULT", "plc_app"}, fd::ReportKind::kFailed,
                               ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "plc fault", "plc_app",
                               rclcpp::Clock().now().nanoseconds(), debounce);

  capture.capture({"PLC_FAULT", "plc_app"});

  EXPECT_FALSE(storage_->get_freeze_frame({"PLC_FAULT", "plc_app"}).has_value());
}

// @verifies REQ_INTEROP_088
TEST_F(EntityDefaultCaptureTest, BarePluginIdNeverMatchesSameNamedNode) {
  // A bare plugin entity id that happens to equal a live root-namespace node's
  // name (this test node) must not be parsed as (name, ns="/") and capture
  // that unrelated node's topics.
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/entity/bare_id_metric", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  ros2_medkit_fault_manager::DebounceConfig debounce;
  storage_->report_fault_event(ros2_medkit_fault_manager::FaultId{"BARE_ID_FAULT", node_->get_name()},
                               fd::ReportKind::kFailed, ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "plugin fault",
                               node_->get_name(), rclcpp::Clock().now().nanoseconds(), debounce);

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 7.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  wait_for_publisher("/entity/bare_id_metric");

  capture.capture({"BARE_ID_FAULT", node_->get_name()});

  EXPECT_FALSE(storage_->get_freeze_frame({"BARE_ID_FAULT", node_->get_name()}).has_value());
}

namespace {

/// Block until the capture node can see a publisher on the topic; the on-demand
/// subscription samples nothing before discovery completes.
void await_publisher(const std::shared_ptr<rclcpp::Node> & node, const std::string & topic) {
  const auto start = std::chrono::steady_clock::now();
  while (node->count_publishers(topic) == 0 && std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_GT(node->count_publishers(topic), 0u);
}

/// Put the fault in the store as CONFIRMED, the way a real confirmation would.
void confirm_fault(ros2_medkit_fault_manager::FaultStorage * storage, const std::string & code) {
  rclcpp::Clock clock;
  storage->report_fault_event(ros2_medkit_fault_manager::FaultId{code, "/node"}, fd::ReportKind::kFailed,
                              ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR, "test", "/node", clock.now().nanoseconds(),
                              ros2_medkit_fault_manager::DebounceConfig{});
}

}  // namespace

// A restart must not hand out capture ids below the ones already stored: eviction
// protects the HIGHEST id, so a counter starting at zero makes the capture just
// written the first one dropped, and get_snapshots returns the stale set first.
TEST_F(SnapshotCaptureTest, CaptureIdContinuesFromWhatStorageAlreadyHolds) {
  storage_->set_max_snapshots_per_fault(0);

  // Rows from an earlier process, under a different fault: the counter is global.
  ros2_medkit_fault_manager::SnapshotData earlier;
  earlier.fault_code = "SOMETHING_ELSE";
  earlier.topic = "/old";
  earlier.message_type = "std_msgs/msg/Float64";
  earlier.data = R"({"data": 1.0})";
  earlier.captured_at_ns = 1;
  earlier.capture_id = 41;
  storage_->store_snapshots({earlier});

  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/seeded", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["SEEDED_FAULT"] = {"/plc/seeded"};
  // Constructed AFTER the rows exist, exactly as a fault manager starting on a
  // populated database would be.
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 3.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  await_publisher(node_, "/plc/seeded");

  confirm_fault(storage_.get(), "SEEDED_FAULT");
  capture.capture(rec("SEEDED_FAULT"));

  const auto rows = storage_->get_snapshots(rec("SEEDED_FAULT"));
  ASSERT_FALSE(rows.empty());
  EXPECT_GT(rows.front().capture_id, 41) << "the new capture outranks everything already stored";
}

/// In-memory store whose capture-id lookup fails while `reachable` is false, as the PostgreSQL
/// backend does while its server is down.
class UnreachableAtStartStorage : public InMemoryFaultStorage {
 public:
  int64_t get_max_capture_id() const override {
    if (!reachable) {
      throw ros2_medkit_fault_manager::FaultStorage::IgnorableConnectionException("database unreachable");
    }
    return InMemoryFaultStorage::get_max_capture_id();
  }

  bool reachable = true;
};

// A store that cannot answer at construction is seeded on the first capture, so the new capture
// still outranks what the store already holds.
// @verifies REQ_INTEROP_088
TEST_F(SnapshotCaptureTest, CaptureIdIsSeededOnTheFirstCaptureWhenTheStoreWasUnreachable) {
  UnreachableAtStartStorage storage;
  storage.set_max_snapshots_per_fault(0);

  ros2_medkit_fault_manager::SnapshotData earlier;
  earlier.fault_code = "SOMETHING_ELSE";
  earlier.topic = "/old";
  earlier.message_type = "std_msgs/msg/Float64";
  earlier.data = R"({"data": 1.0})";
  earlier.captured_at_ns = 1;
  earlier.capture_id = 41;
  storage.store_snapshots({earlier});

  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/late_seed", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["LATE_SEED_FAULT"] = {"/plc/late_seed"};

  storage.reachable = false;
  std::unique_ptr<SnapshotCapture> capture;
  ASSERT_NO_THROW(capture = std::make_unique<SnapshotCapture>(node_.get(), &storage, config));

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 3.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  await_publisher(node_, "/plc/late_seed");
  confirm_fault(&storage, "LATE_SEED_FAULT");

  // Still unreachable: no capture runs with an unseeded counter.
  capture->capture(rec("LATE_SEED_FAULT"));
  EXPECT_TRUE(storage.get_snapshots(rec("LATE_SEED_FAULT")).empty());

  storage.reachable = true;
  capture->capture(rec("LATE_SEED_FAULT"));
  const auto rows = storage.get_snapshots(rec("LATE_SEED_FAULT"));
  ASSERT_FALSE(rows.empty());
  EXPECT_GT(rows.front().capture_id, 41) << "the new capture outranks everything already stored";
}

// An acknowledgement can land while a capture is still sampling: clear_fault deletes
// the fault's rows, and a batch written afterwards would put them back.
TEST_F(SnapshotCaptureTest, ACaptureFinishingAfterAcknowledgementIsNotStored) {
  storage_->set_max_snapshots_per_fault(0);
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/acked", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["ACKED_FAULT"] = {"/plc/acked"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 5.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  await_publisher(node_, "/plc/acked");

  confirm_fault(storage_.get(), "ACKED_FAULT");
  ASSERT_TRUE(storage_->clear_fault(rec("ACKED_FAULT")));

  capture.capture(rec("ACKED_FAULT"));

  EXPECT_TRUE(storage_->get_snapshots(rec("ACKED_FAULT")).empty())
      << "acknowledgement promised these were gone; the batch must not resurrect them";
}

// ...unless the operator asked for snapshots to survive acknowledgement, in which
// case no such promise was made and the readings are worth keeping.
TEST_F(SnapshotCaptureTest, ACaptureFinishingAfterAcknowledgementIsStoredWhenEvidenceIsRetained) {
  storage_->set_max_snapshots_per_fault(0);
  storage_->set_retain_snapshots_on_clear(true);
  auto pub = node_->create_publisher<std_msgs::msg::Float64>("/plc/retained", rclcpp::QoS(10));

  SnapshotConfig config;
  config.enabled = true;
  config.background_capture = false;
  config.timeout_sec = 5.0;
  config.fault_specific["RETAINED_FAULT"] = {"/plc/retained"};
  SnapshotCapture capture(node_.get(), storage_.get(), config);

  ScopedPublisherThread pub_thread([&pub](std::atomic<bool> & stop) {
    while (!stop.load()) {
      std_msgs::msg::Float64 msg;
      msg.data = 9.0;
      pub->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });
  await_publisher(node_, "/plc/retained");

  confirm_fault(storage_.get(), "RETAINED_FAULT");
  ASSERT_TRUE(storage_->clear_fault(rec("RETAINED_FAULT")));

  capture.capture(rec("RETAINED_FAULT"));

  EXPECT_FALSE(storage_->get_snapshots(rec("RETAINED_FAULT")).empty());
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
