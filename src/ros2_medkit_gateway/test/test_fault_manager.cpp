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
#include <cstdint>
#include <cstdlib>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>

#include "helpers/fault_event_publisher_process.hpp"
#include "ros2_medkit_gateway/core/faults/fault_event_replay_deduplicator.hpp"
#include "ros2_medkit_gateway/core/managers/fault_manager.hpp"
#include "ros2_medkit_gateway/core/managers/trigger_manager.hpp"
#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"
#include "ros2_medkit_gateway/core/sqlite_trigger_store.hpp"
#include "ros2_medkit_gateway/core/trigger_host.hpp"
#include "ros2_medkit_gateway/fault_manager_paths.hpp"
#include "ros2_medkit_gateway/ros2/ros2_fault_event_source.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_fault_service_transport.hpp"
#include "ros2_medkit_gateway/trigger_fault_subscriber.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"
#include "ros2_medkit_msgs/srv/clear_fault.hpp"
#include "ros2_medkit_msgs/srv/get_fault.hpp"
#include "ros2_medkit_msgs/srv/get_rosbag.hpp"
#include "ros2_medkit_msgs/srv/get_snapshots.hpp"
#include "ros2_medkit_msgs/srv/list_faults.hpp"

using namespace std::chrono_literals;
using ros2_medkit_gateway::FaultFailure;
using ros2_medkit_gateway::FaultManager;
using ros2_medkit_gateway::ResourceChange;
using ros2_medkit_gateway::ResourceChangeNotifier;
using ros2_medkit_gateway::SovdEntityType;
using ros2_medkit_gateway::TriggerFaultSubscriber;
using ros2_medkit_msgs::srv::ClearFault;
using ros2_medkit_msgs::srv::GetFault;
using ros2_medkit_msgs::srv::GetRosbag;
using ros2_medkit_msgs::srv::GetSnapshots;
using ros2_medkit_msgs::srv::ListFaults;

class FaultManagerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    // ROS_DOMAIN_ID is injected per test by CMake (medkit_set_test_domain in
    // CMakeLists.txt), which keeps this suite's mock /fault_manager services
    // isolated from the real fault_manager_node that ros2_medkit_fault_manager
    // launches in its own tests. Do not override the injected domain here.
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    // Use unique node names to avoid DDS participant name collisions between tests.
    // On Humble (CycloneDDS), reusing the same node name across sequential tests
    // causes stale discovery state that can corrupt service responses.
    std::string node_name = "test_fault_manager_node_" + std::to_string(test_counter_++);
    node_ = std::make_shared<rclcpp::Node>(
        node_name, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
                       {"fault_manager.service_timeout_sec", 3.0},
                   }));

    // Create executor for spinning
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
  }

  void TearDown() override {
    if (spin_thread_.joinable()) {
      executor_->cancel();
      spin_thread_.join();
    }
    executor_.reset();
    node_.reset();
  }

  void start_spinning() {
    spin_thread_ = std::thread([this]() {
      executor_->spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!executor_->is_spinning()) {
      std::this_thread::yield();
    }
  }

  void stop_spinning() {
    if (spin_thread_.joinable()) {
      executor_->cancel();
      spin_thread_.join();
    }
  }

  bool wait_for_subscription_count(const std::string & topic_name, size_t expected_count,
                                   std::chrono::milliseconds timeout = 1s) {
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some();
      if (node_->count_subscribers(topic_name) == expected_count) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return node_->count_subscribers(topic_name) == expected_count;
  }

  static inline int test_counter_ = 0;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
};

TEST(FaultManagerPathsTest, BuildPathsFromNamespaceString) {
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_base_path(""), "/fault_manager");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_base_path("/"), "/fault_manager");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_base_path("///"), "/fault_manager");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_base_path("robot1"), "/robot1/fault_manager");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_base_path("/robot1/"), "/robot1/fault_manager");

  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_topic(""), "/fault_manager/events");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_topic("///"), "/fault_manager/events");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_topic("robot1"), "/robot1/fault_manager/events");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_topic("/robot1/"), "/robot1/fault_manager/events");

  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_history_topic(""), "/fault_manager/events_history");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_history_topic("///"), "/fault_manager/events_history");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_history_topic("robot1"),
            "/robot1/fault_manager/events_history");
  EXPECT_EQ(ros2_medkit_gateway::build_fault_manager_events_history_topic("/robot1/"),
            "/robot1/fault_manager/events_history");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsServiceNotAvailable) {
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  // Don't create a service, so it will timeout
  auto result = fault_manager.get_snapshots("TEST_FAULT", "/cell_a/sensor");

  EXPECT_FALSE(result.success);
  // On Humble, wait_for_service may report ready before DDS confirms absence,
  // so the call proceeds to async_send_request which then times out.
  EXPECT_TRUE(result.error_message == "GetSnapshots service not available" ||
              result.error_message == "GetSnapshots service call timed out");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsSuccessWithValidJson) {
  // Create mock service
  auto service = node_->create_service<GetSnapshots>(
      "/fault_manager/get_snapshots", [](const std::shared_ptr<GetSnapshots::Request> & request,
                                         const std::shared_ptr<GetSnapshots::Response> & response) {
        response->success = true;
        nlohmann::json snapshot_data;
        snapshot_data["fault_code"] = request->fault_code;
        snapshot_data["captured_at"] = 1735830000.123;
        snapshot_data["topics"] = nlohmann::json::object();
        snapshot_data["topics"]["/joint_states"] = {{"message_type", "sensor_msgs/msg/JointState"},
                                                    {"data", {{"position", {1.0, 2.0}}}}};
        response->data = snapshot_data.dump();
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_snapshots("MOTOR_OVERHEAT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  EXPECT_TRUE(result.error_message.empty());
  EXPECT_TRUE(result.data.contains("fault_code"));
  EXPECT_EQ(result.data["fault_code"], "MOTOR_OVERHEAT");
  EXPECT_TRUE(result.data.contains("topics"));
  EXPECT_TRUE(result.data["topics"].contains("/joint_states"));
}

// Regression guard: Ros2FaultServiceTransport must drive its service clients
// on its own private executor. The transport's host node (node_) is left
// unspun here - the mock service runs on a separate node with its own spin
// thread - so the RPC can only complete if the transport spins its private
// client node itself.
TEST_F(FaultManagerTest, GetSnapshotsDrivesPrivateClientWithoutSpinningHostNode) {
  auto service_node = std::make_shared<rclcpp::Node>("mock_fault_service_node_" + std::to_string(test_counter_++));
  auto service = service_node->create_service<GetSnapshots>(
      "/fault_manager/get_snapshots", [](const std::shared_ptr<GetSnapshots::Request> & request,
                                         const std::shared_ptr<GetSnapshots::Response> & response) {
        response->success = true;
        nlohmann::json snapshot_data;
        snapshot_data["fault_code"] = request->fault_code;
        response->data = snapshot_data.dump();
      });

  rclcpp::executors::SingleThreadedExecutor service_executor;
  service_executor.add_node(service_node);
  std::thread service_thread([&service_executor]() {
    service_executor.spin();
  });
  // A cancel() that lands before spin() starts is lost, and join() would block.
  while (!service_executor.is_spinning()) {
    std::this_thread::yield();
  }

  // node_ is deliberately never spun by this test.
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));
  auto result = fault_manager.get_snapshots("SELF_DRIVEN_FAULT", "/cell_a/sensor");

  service_executor.cancel();
  service_thread.join();

  EXPECT_TRUE(result.success);
  EXPECT_TRUE(result.error_message.empty());
  EXPECT_EQ(result.data["fault_code"], "SELF_DRIVEN_FAULT");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsUsesConfiguredFaultManagerNamespace) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_fault_manager_node_namespaced_snapshots",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
          {"fault_manager.namespace", "robot1"},
      }));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  auto service = node_->create_service<GetSnapshots>(
      "/robot1/fault_manager/get_snapshots", [](const std::shared_ptr<GetSnapshots::Request> & request,
                                                const std::shared_ptr<GetSnapshots::Response> & response) {
        response->success = true;
        nlohmann::json snapshot_data;
        snapshot_data["fault_code"] = request->fault_code;
        snapshot_data["service_path"] = "/robot1/fault_manager/get_snapshots";
        response->data = snapshot_data.dump();
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_snapshots("NAMESPACED_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.data["fault_code"], "NAMESPACED_FAULT");
  EXPECT_EQ(result.data["service_path"], "/robot1/fault_manager/get_snapshots");
}

TEST_F(FaultManagerTest, InvalidFaultManagerNamespaceFallsBackToRootServicePath) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_fault_manager_node_invalid_namespace",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
          {"fault_manager.namespace", "robot 1"},
      }));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  auto service = node_->create_service<GetSnapshots>("/fault_manager/get_snapshots",
                                                     [](const std::shared_ptr<GetSnapshots::Request> & request,
                                                        const std::shared_ptr<GetSnapshots::Response> & response) {
                                                       response->success = true;
                                                       nlohmann::json snapshot_data;
                                                       snapshot_data["fault_code"] = request->fault_code;
                                                       snapshot_data["service_path"] = "/fault_manager/get_snapshots";
                                                       response->data = snapshot_data.dump();
                                                     });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_snapshots("INVALID_NAMESPACE_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.data["service_path"], "/fault_manager/get_snapshots");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsSuccessWithTopicFilter) {
  // Create mock service that verifies topic filter is passed
  std::string received_topic;
  auto service = node_->create_service<GetSnapshots>(
      "/fault_manager/get_snapshots", [&received_topic](const std::shared_ptr<GetSnapshots::Request> & request,
                                                        const std::shared_ptr<GetSnapshots::Response> & response) {
        received_topic = request->topic;
        response->success = true;
        response->data = "{}";
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  fault_manager.get_snapshots("TEST_FAULT", "/cell_a/sensor", "/specific_topic");
  stop_spinning();

  EXPECT_EQ(received_topic, "/specific_topic");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsErrorResponse) {
  auto service = node_->create_service<GetSnapshots>("/fault_manager/get_snapshots",
                                                     [](const std::shared_ptr<GetSnapshots::Request> & /*request*/,
                                                        const std::shared_ptr<GetSnapshots::Response> & response) {
                                                       response->success = false;
                                                       response->error_message = "Fault not found";
                                                     });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_snapshots("NONEXISTENT_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error_message, "Fault not found");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsInvalidJsonFallback) {
  auto service = node_->create_service<GetSnapshots>("/fault_manager/get_snapshots",
                                                     [](const std::shared_ptr<GetSnapshots::Request> & /*request*/,
                                                        const std::shared_ptr<GetSnapshots::Response> & response) {
                                                       response->success = true;
                                                       response->data = "not valid json {{{";
                                                     });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_snapshots("TEST_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  // When JSON parsing fails, raw_data should be returned
  EXPECT_TRUE(result.data.contains("raw_data"));
  EXPECT_EQ(result.data["raw_data"], "not valid json {{{");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsEmptyResponse) {
  auto service = node_->create_service<GetSnapshots>("/fault_manager/get_snapshots",
                                                     [](const std::shared_ptr<GetSnapshots::Request> & /*request*/,
                                                        const std::shared_ptr<GetSnapshots::Response> & response) {
                                                       response->success = true;
                                                       response->data = "{}";
                                                     });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_snapshots("TEST_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  EXPECT_TRUE(result.data.is_object());
  EXPECT_TRUE(result.data.empty());
}

// GetRosbag service client tests

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetRosbagServiceNotAvailable) {
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  // Don't create a service, so it will timeout
  auto result = fault_manager.get_rosbag("TEST_FAULT", "/cell_a/sensor");

  EXPECT_FALSE(result.success);
  // On Humble, wait_for_service may report ready before DDS confirms absence,
  // so the call proceeds to async_send_request which then times out.
  EXPECT_TRUE(result.error_message == "GetRosbag service not available" ||
              result.error_message == "GetRosbag service call timed out");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetRosbagSuccess) {
  auto service = node_->create_service<GetRosbag>(
      "/fault_manager/get_rosbag",
      [](const std::shared_ptr<GetRosbag::Request> & request, const std::shared_ptr<GetRosbag::Response> & response) {
        response->success = true;
        response->file_path = "/tmp/test_bag_" + request->fault_code;
        response->format = "sqlite3";
        response->duration_sec = 5.5;
        response->size_bytes = 12345;
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_rosbag("TEST_ROSBAG_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  EXPECT_TRUE(result.data.contains("file_path"));
  EXPECT_EQ(result.data["file_path"], "/tmp/test_bag_TEST_ROSBAG_FAULT");
  EXPECT_EQ(result.data["format"], "sqlite3");
  EXPECT_EQ(result.data["duration_sec"], 5.5);
  EXPECT_EQ(result.data["size_bytes"], 12345);
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetRosbagUsesConfiguredFaultManagerNamespace) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_fault_manager_node_namespaced_rosbag",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
          {"fault_manager.namespace", "/robot2"},
      }));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  auto service = node_->create_service<GetRosbag>(
      "/robot2/fault_manager/get_rosbag",
      [](const std::shared_ptr<GetRosbag::Request> & request, const std::shared_ptr<GetRosbag::Response> & response) {
        response->success = true;
        response->file_path = "/tmp/" + request->fault_code;
        response->format = "mcap";
        response->duration_sec = 2.0;
        response->size_bytes = 2048;
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_rosbag("NAMESPACED_ROSBAG", "/cell_a/sensor");
  stop_spinning();

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.data["file_path"], "/tmp/NAMESPACED_ROSBAG");
  EXPECT_EQ(result.data["format"], "mcap");
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberUsesConfiguredFaultManagerNamespace) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_trigger_fault_subscriber_namespaced",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
          {"fault_manager.namespace", "robot3"},
      }));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);
  auto publisher =
      node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/robot3/fault_manager/events", rclcpp::QoS(10));

  ASSERT_TRUE(wait_for_subscription_count("/robot3/fault_manager/events", 1u));
  EXPECT_EQ(node_->count_subscribers("/fault_manager/events"), 0u);
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberForwardsNamespacedFaultEvents) {
  node_ = std::make_shared<rclcpp::Node>(
      "test_trigger_fault_subscriber_forwarding",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
          {"fault_manager.namespace", "/robot4"},
      }));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);
  auto publisher =
      node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/robot4/fault_manager/events", rclcpp::QoS(10));

  std::promise<ResourceChange> change_promise;
  auto change_future = change_promise.get_future();
  auto subscription_id =
      notifier.subscribe({"faults", "", "/FAULT_1"}, [&change_promise](const ResourceChange & change) {
        change_promise.set_value(change);
      });

  ASSERT_TRUE(wait_for_subscription_count("/robot4/fault_manager/events", 1u));
  start_spinning();

  ros2_medkit_msgs::msg::FaultEvent event;
  event.event_type = "fault_confirmed";
  event.fault.fault_code = "FAULT_1";
  event.fault.reporting_sources.push_back("/pipeline/camera_node");
  event.fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  publisher->publish(event);

  auto status = change_future.wait_for(2s);
  ASSERT_EQ(status, std::future_status::ready);

  auto change = change_future.get();
  EXPECT_EQ(change.collection, "faults");
  // No owner resolver: the entity id stays empty, never the source's last segment.
  EXPECT_EQ(change.entity_id, "");
  EXPECT_EQ(change.resource_path, "/FAULT_1");
  EXPECT_EQ(change.value["reporting_sources"], nlohmann::json::array({"/pipeline/camera_node"}));
  EXPECT_EQ(change.change_type, ros2_medkit_gateway::ChangeType::CREATED);
  EXPECT_EQ(change.value["fault_code"], "FAULT_1");
  EXPECT_EQ(change.value["event_type"], "fault_confirmed");

  stop_spinning();
  notifier.unsubscribe(subscription_id);
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberOwnerResolverGetsTheRecordOwner) {
  // The owner resolver sees the record's owner and its answer is the change's entity id.
  node_ = std::make_shared<rclcpp::Node>("test_trigger_owner_resolver",
                                         rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);

  std::promise<std::string> owner_promise;
  auto owner_future = owner_promise.get_future();
  subscriber.set_fault_owner_resolver([&owner_promise](const std::string & owner) -> std::string {
    owner_promise.set_value(owner);
    return "detector-app";
  });

  auto publisher = node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/fault_manager/events", rclcpp::QoS(10));

  std::promise<ResourceChange> change_promise;
  auto change_future = change_promise.get_future();
  auto subscription_id =
      notifier.subscribe({"faults", "", "/OWNED_FAULT"}, [&change_promise](const ResourceChange & c) {
        change_promise.set_value(c);
      });

  ASSERT_TRUE(wait_for_subscription_count("/fault_manager/events", 1u));
  start_spinning();

  ros2_medkit_msgs::msg::FaultEvent event;
  event.event_type = "fault_updated";
  event.fault.fault_code = "OWNED_FAULT";
  event.fault.reporting_sources = {"/x/detector/goal_status"};
  event.fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  publisher->publish(event);

  ASSERT_EQ(change_future.wait_for(2s), std::future_status::ready);
  auto change = change_future.get();
  EXPECT_EQ(change.entity_id, "detector-app");
  EXPECT_EQ(change.change_type, ros2_medkit_gateway::ChangeType::UPDATED);
  ASSERT_EQ(owner_future.wait_for(0s), std::future_status::ready);
  EXPECT_EQ(owner_future.get(), "/x/detector/goal_status");

  stop_spinning();
  notifier.unsubscribe(subscription_id);
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberForwardsClearAndHealAsDeleted) {
  // A clear and a heal both reach the scope check, owner resolved, as DELETED.
  node_ = std::make_shared<rclcpp::Node>("test_trigger_cleared",
                                         rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);
  subscriber.set_fault_owner_resolver([](const std::string & /*owner*/) -> std::string {
    return "detector-app";
  });

  auto publisher = node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/fault_manager/events", rclcpp::QoS(10));

  std::mutex changes_mutex;
  std::vector<ResourceChange> changes;
  std::promise<void> both_promise;
  auto both_future = both_promise.get_future();
  auto subscription_id =
      notifier.subscribe({"faults", "", ""}, [&changes_mutex, &changes, &both_promise](const ResourceChange & c) {
        std::lock_guard<std::mutex> lock(changes_mutex);
        changes.push_back(c);
        if (changes.size() == 2) {
          both_promise.set_value();
        }
      });

  ASSERT_TRUE(wait_for_subscription_count("/fault_manager/events", 1u));
  start_spinning();

  for (const auto & [code, status] : {std::pair<std::string, std::string>{"CLEARED_FAULT", "CLEARED"},
                                      std::pair<std::string, std::string>{"HEALED_FAULT", "HEALED"}}) {
    ros2_medkit_msgs::msg::FaultEvent event;
    event.event_type = "fault_cleared";
    event.fault.fault_code = code;
    event.fault.status = status;
    event.fault.reporting_sources = {"/x/detector/diag"};
    event.fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
    publisher->publish(event);
  }

  ASSERT_EQ(both_future.wait_for(2s), std::future_status::ready);
  std::lock_guard<std::mutex> lock(changes_mutex);
  ASSERT_EQ(changes.size(), 2u);
  EXPECT_EQ(changes[0].resource_path, "/CLEARED_FAULT");
  EXPECT_EQ(changes[0].value.value("status", ""), "CLEARED");
  EXPECT_EQ(changes[1].resource_path, "/HEALED_FAULT");
  EXPECT_EQ(changes[1].value.value("status", ""), "HEALED");
  for (const auto & change : changes) {
    EXPECT_EQ(change.entity_id, "detector-app");
    EXPECT_EQ(change.change_type, ros2_medkit_gateway::ChangeType::DELETED);
    EXPECT_EQ(change.value.value("event_type", ""), "fault_cleared");
  }

  stop_spinning();
  notifier.unsubscribe(subscription_id);
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberForwardsFaultNoAppOwns) {
  // A record no app owns can still be listed by an external component, so it
  // is forwarded with an empty entity id instead of being dropped.
  node_ = std::make_shared<rclcpp::Node>("test_trigger_no_owner",
                                         rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);
  subscriber.set_fault_owner_resolver([](const std::string & /*owner*/) -> std::string {
    return "";
  });

  auto publisher = node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/fault_manager/events", rclcpp::QoS(10));

  std::promise<ResourceChange> change_promise;
  auto change_future = change_promise.get_future();
  auto subscription_id = notifier.subscribe({"faults", "", "/RACK_FAULT"}, [&change_promise](const ResourceChange & c) {
    change_promise.set_value(c);
  });

  ASSERT_TRUE(wait_for_subscription_count("/fault_manager/events", 1u));
  start_spinning();

  ros2_medkit_msgs::msg::FaultEvent event;
  event.event_type = "fault_confirmed";
  event.fault.fault_code = "RACK_FAULT";
  event.fault.reporting_sources = {"plc-rack/slot_1"};
  event.fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  publisher->publish(event);

  ASSERT_EQ(change_future.wait_for(2s), std::future_status::ready);
  auto change = change_future.get();
  EXPECT_EQ(change.entity_id, "");
  EXPECT_EQ(change.change_type, ros2_medkit_gateway::ChangeType::CREATED);

  stop_spinning();
  notifier.unsubscribe(subscription_id);
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberSendsFaultUnderSharedIdAsOneChangeOfItsHolders) {
  // An owner no app owns that is an entity id: one change listing the types
  // that hold it, so each holder's plugin filter gets the fault.
  node_ = std::make_shared<rclcpp::Node>("test_trigger_shared_owner",
                                         rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);
  subscriber.set_fault_owner_resolver([](const std::string & /*owner*/) -> std::string {
    return "";
  });
  subscriber.set_entity_types_resolver([](const std::string & id) {
    return id == "temp_sensor" ? std::vector<SovdEntityType>{SovdEntityType::COMPONENT, SovdEntityType::APP}
                               : std::vector<SovdEntityType>{};
  });

  auto publisher = node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/fault_manager/events", rclcpp::QoS(10));

  std::promise<ResourceChange> change_promise;
  auto change_future = change_promise.get_future();
  auto subscription_id =
      notifier.subscribe({"faults", "", "/SHARED_FAULT"}, [&change_promise](const ResourceChange & c) {
        change_promise.set_value(c);
      });

  ASSERT_TRUE(wait_for_subscription_count("/fault_manager/events", 1u));
  start_spinning();

  ros2_medkit_msgs::msg::FaultEvent event;
  event.event_type = "fault_confirmed";
  event.fault.fault_code = "SHARED_FAULT";
  event.fault.reporting_sources = {"temp_sensor"};
  event.fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  publisher->publish(event);

  ASSERT_EQ(change_future.wait_for(2s), std::future_status::ready);
  auto change = change_future.get();
  EXPECT_EQ(change.entity_id, "temp_sensor");
  EXPECT_EQ(change.entity_type, SovdEntityType::UNKNOWN);
  EXPECT_EQ(change.entity_types, (std::vector<SovdEntityType>{SovdEntityType::COMPONENT, SovdEntityType::APP}));

  stop_spinning();
  notifier.unsubscribe(subscription_id);
}

TEST_F(FaultManagerTest, TriggerFaultSubscriberSkipsFaultWithoutReportingSources) {
  // No reporting source means no entity lists the fault.
  node_ = std::make_shared<rclcpp::Node>("test_trigger_no_sources",
                                         rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  ResourceChangeNotifier notifier;
  TriggerFaultSubscriber subscriber(node_.get(), notifier);

  auto publisher = node_->create_publisher<ros2_medkit_msgs::msg::FaultEvent>("/fault_manager/events", rclcpp::QoS(10));

  std::mutex codes_mutex;
  std::vector<std::string> codes;
  std::promise<void> probe_promise;
  auto probe_future = probe_promise.get_future();
  auto subscription_id =
      notifier.subscribe({"faults", "", ""}, [&codes_mutex, &codes, &probe_promise](const ResourceChange & c) {
        std::lock_guard<std::mutex> lock(codes_mutex);
        codes.push_back(c.resource_path);
        if (c.resource_path == "/PROBE") {
          probe_promise.set_value();
        }
      });

  ASSERT_TRUE(wait_for_subscription_count("/fault_manager/events", 1u));
  start_spinning();

  ros2_medkit_msgs::msg::FaultEvent orphan;
  orphan.event_type = "fault_confirmed";
  orphan.fault.fault_code = "ORPHAN";
  publisher->publish(orphan);

  // Delivered in order after the orphan, so its arrival means the orphan was judged.
  ros2_medkit_msgs::msg::FaultEvent probe;
  probe.event_type = "fault_confirmed";
  probe.fault.fault_code = "PROBE";
  probe.fault.reporting_sources = {"/sensors/camera_proc"};
  publisher->publish(probe);

  ASSERT_EQ(probe_future.wait_for(2s), std::future_status::ready);
  {
    std::lock_guard<std::mutex> lock(codes_mutex);
    EXPECT_EQ(codes, std::vector<std::string>{"/PROBE"});
  }

  stop_spinning();
  notifier.unsubscribe(subscription_id);
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetRosbagNotFound) {
  auto service = node_->create_service<GetRosbag>("/fault_manager/get_rosbag",
                                                  [](const std::shared_ptr<GetRosbag::Request> & /*request*/,
                                                     const std::shared_ptr<GetRosbag::Response> & response) {
                                                    response->success = false;
                                                    response->error_message = "No rosbag file available for fault";
                                                  });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_rosbag("NONEXISTENT_FAULT", "/cell_a/sensor");
  stop_spinning();

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.error_message, "No rosbag file available for fault");
}

// =============================================================================
// FaultFailure - which layer failed, as the transport reports it
// =============================================================================
//
// The handler's 404-vs-503 split reads this flag, so the transport is the one
// place that decides which of the two a caller sees. These pin both readings
// against the live transport, because a mapping that is only tested against a
// hand-set flag would not notice the transport ceasing to set it.

// No fault manager on the graph: no answer was obtained, so this is the one
// case that is genuinely the server's failure and must stay 503-worthy.
// @verifies REQ_INTEROP_013
TEST_F(FaultManagerTest, GetFaultWithNoServiceReportsUnavailable) {
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  // No service is created, so the call cannot obtain a response.
  auto result = fault_manager.get_fault_with_env("TEST_FAULT");

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure, FaultFailure::Unavailable)
      << "a fault manager that never answered must not be reported as a client error: " << result.error_message;
}

// The fault manager answered and declined. It is reachable and healthy, so
// this is a condition of the request however the refusal is worded - the
// wording used here is its own `fault_code` validation message, which no
// substring match for "not found" would have caught.
// @verifies REQ_INTEROP_013
TEST_F(FaultManagerTest, GetFaultRefusedByTheStoreReportsDeclined) {
  auto service = node_->create_service<GetFault>(
      "/fault_manager/get_fault",
      [](const std::shared_ptr<GetFault::Request> & /*request*/, const std::shared_ptr<GetFault::Response> & response) {
        response->success = false;
        response->error_message = "fault_code contains invalid character '~'";
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_fault_with_env("F~F");
  stop_spinning();

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure, FaultFailure::Declined)
      << "a refusal from a reachable fault manager must not be reported as a server failure";
  EXPECT_EQ(result.error_message, "fault_code contains invalid character '~'");
}

// ============================================================================
// The owning source reaches the wire
//
// A fault record is the pair (fault_code, owning reporting source), so every
// service that acts on one record carries the owner in its request. The
// gateway used to filter the answer instead, which meant asking the fault
// manager for an arbitrary record of that code and hoping it was the right
// one. These tests read the field off the request the service actually
// received, which is the only place that claim can be checked.
// ============================================================================

// @verifies REQ_INTEROP_013
TEST_F(FaultManagerTest, GetFaultSendsTheOwningSourceInTheRequest) {
  std::string received_source;
  auto service = node_->create_service<GetFault>(
      "/fault_manager/get_fault", [&received_source](const std::shared_ptr<GetFault::Request> & request,
                                                     const std::shared_ptr<GetFault::Response> & response) {
        received_source = request->source_id;
        response->success = true;
        response->fault.fault_code = request->fault_code;
        response->fault.reporting_sources = {request->source_id};
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.get_fault_with_env("SHARED_CODE", "app_b");
  stop_spinning();

  EXPECT_EQ(received_source, "app_b");
  ASSERT_TRUE(result.success) << result.error_message;
  EXPECT_EQ(result.data["fault"]["reporting_sources"], nlohmann::json::array({"app_b"}));
}

// @verifies REQ_INTEROP_015
TEST_F(FaultManagerTest, ClearFaultSendsTheOwningSourceInTheRequest) {
  std::string received_source;
  std::string received_code;
  auto service = node_->create_service<ClearFault>(
      "/fault_manager/clear_fault",
      [&received_source, &received_code](const std::shared_ptr<ClearFault::Request> & request,
                                         const std::shared_ptr<ClearFault::Response> & response) {
        received_code = request->fault_code;
        received_source = request->source_id;
        response->success = true;
        response->message = "cleared";
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.clear_fault("SHARED_CODE", "app_a", /*skip_correlation_auto_clear=*/true);
  stop_spinning();

  EXPECT_TRUE(result.success) << result.error_message;
  EXPECT_EQ(received_code, "SHARED_CODE");
  EXPECT_EQ(received_source, "app_a");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetSnapshotsSendsTheOwningSourceInTheRequest) {
  std::string received_source;
  auto service = node_->create_service<GetSnapshots>(
      "/fault_manager/get_snapshots", [&received_source](const std::shared_ptr<GetSnapshots::Request> & request,
                                                         const std::shared_ptr<GetSnapshots::Response> & response) {
        received_source = request->source_id;
        response->success = true;
        response->data = "{}";
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  fault_manager.get_snapshots("SHARED_CODE", "app_b", "/joint_states");
  stop_spinning();

  EXPECT_EQ(received_source, "app_b");
}

// @verifies REQ_INTEROP_088
TEST_F(FaultManagerTest, GetRosbagSendsTheOwningSourceInTheRequest) {
  std::string received_source;
  auto service = node_->create_service<GetRosbag>(
      "/fault_manager/get_rosbag", [&received_source](const std::shared_ptr<GetRosbag::Request> & request,
                                                      const std::shared_ptr<GetRosbag::Response> & response) {
        received_source = request->source_id;
        response->success = true;
        response->file_path = "/tmp/bag";
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  fault_manager.get_rosbag("SHARED_CODE", "app_b");
  stop_spinning();

  EXPECT_EQ(received_source, "app_b");
}

// A muted entry describes one record, so it has to name the owner. Without it
// the correlation view hands a client a bare fault_code, which addresses as many
// records as there are sources reporting it - the ambiguity the per-record
// identity exists to remove, reintroduced one layer up.
TEST_F(FaultManagerTest, MutedFaultEntriesNameTheRecordTheyDescribe) {
  auto service = node_->create_service<ListFaults>(
      "/fault_manager/list_faults",
      [](const std::shared_ptr<ListFaults::Request> & /*request*/, const std::shared_ptr<ListFaults::Response> & res) {
        ros2_medkit_msgs::msg::MutedFaultInfo muted;
        muted.fault_code = "SHARED_SYMPTOM";
        muted.root_cause_code = "ROOT";
        muted.root_cause_source_id = "app_a";
        muted.rule_id = "cascade";
        muted.delay_ms = 150;
        muted.source_id = "app_b";
        res->muted_faults.push_back(muted);
        res->muted_count = 1;
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));

  auto result = fault_manager.list_faults("", /*include_prefailed=*/true, /*include_confirmed=*/true,
                                          /*include_cleared=*/false, /*include_healed=*/false,
                                          /*include_muted=*/true, /*include_clusters=*/false);
  stop_spinning();

  ASSERT_TRUE(result.success) << result.error_message;
  ASSERT_TRUE(result.data.contains("muted_faults"));
  ASSERT_EQ(result.data["muted_faults"].size(), 1u);
  const auto & entry = result.data["muted_faults"][0];
  EXPECT_EQ(entry["fault_code"], "SHARED_SYMPTOM");
  EXPECT_EQ(entry["root_cause_code"], "ROOT");
  ASSERT_TRUE(entry.contains("root_cause_source_id")) << "the root cause is a record too";
  EXPECT_EQ(entry["root_cause_source_id"], "app_a");
  ASSERT_TRUE(entry.contains("source_id")) << "a muted entry must name the record's owner";
  EXPECT_EQ(entry["source_id"], "app_b");
}

// A cluster of a per_source code lists one entry per record, so its codes repeat: the owners say
// which record each entry is, and which record represents the cluster.
TEST_F(FaultManagerTest, ClusterEntriesNameTheirRecords) {
  auto service = node_->create_service<ListFaults>(
      "/fault_manager/list_faults",
      [](const std::shared_ptr<ListFaults::Request> & /*request*/, const std::shared_ptr<ListFaults::Response> & res) {
        ros2_medkit_msgs::msg::ClusterInfo cluster;
        cluster.cluster_id = "storm_1";
        cluster.rule_id = "storm";
        cluster.representative_code = "CLP_STORM";
        cluster.representative_owner = "/b";
        cluster.fault_codes = {"CLP_STORM", "CLP_STORM"};
        cluster.fault_owners = {"/a", "/b"};
        cluster.count = 2;
        res->clusters.push_back(cluster);
        res->cluster_count = 1;
      });

  start_spinning();
  FaultManager fault_manager(std::make_shared<ros2_medkit_gateway::ros2::Ros2FaultServiceTransport>(node_.get()));
  auto result = fault_manager.list_faults("", /*include_prefailed=*/true, /*include_confirmed=*/true,
                                          /*include_cleared=*/false, /*include_healed=*/false,
                                          /*include_muted=*/false, /*include_clusters=*/true);
  stop_spinning();

  ASSERT_TRUE(result.success) << result.error_message;
  ASSERT_EQ(result.data["clusters"].size(), 1u);
  const auto & entry = result.data["clusters"][0];
  EXPECT_EQ(entry["fault_codes"], nlohmann::json::array({"CLP_STORM", "CLP_STORM"}));
  EXPECT_EQ(entry["fault_owners"], nlohmann::json::array({"/a", "/b"}));
  EXPECT_EQ(entry["representative_owner"], "/b");
}

// ============================================================================
// FaultEventReplayDeduplicator (ROS-free replay dedup on DDS rematch)
// ============================================================================

namespace {

ros2_medkit::fault_detection::FaultEventRecord make_dedup_record(const std::string & code, uint32_t occurrence = 1u,
                                                                 int64_t ts_ns = 1'700'000'000'000'000'000LL) {
  ros2_medkit::fault_detection::FaultEventRecord record;
  record.event_type = ros2_medkit::fault_detection::fault_event_type::kConfirmed;
  record.timestamp_ns = ts_ns;
  record.fault.fault_code = code;
  record.fault.severity = ros2_medkit::fault_detection::severity::kError;
  record.fault.description = "Synthetic fault";
  record.fault.first_occurred_ns = ts_ns;
  record.fault.last_occurred_ns = ts_ns;
  record.fault.occurrence_count = occurrence;
  record.fault.status = ros2_medkit::fault_detection::fault_status::kConfirmed;
  record.fault.reporting_sources = {"/sensors/temp"};
  record.fault.owner = "*";
  return record;
}

ros2_medkit_gateway::FaultEventReplayDeduplicator::PublisherGid make_gid(uint8_t fill) {
  ros2_medkit_gateway::FaultEventReplayDeduplicator::PublisherGid gid{};
  gid.fill(fill);
  return gid;
}

}  // namespace

TEST(FaultEventReplayDeduplicatorTest, PubSeqModeDropsReplaysAndTracksPerPublisherGid) {
  ros2_medkit_gateway::FaultEventReplayDeduplicator dedup(/*max_entries=*/16, /*max_gids=*/2);
  const auto gid_a = make_gid(0x01);
  const auto gid_b = make_gid(0x02);
  const auto gid_c = make_gid(0x03);
  const auto ev = make_dedup_record("MOTOR_OVERHEAT");

  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_a, /*has_pub_seq=*/true, 1u, 100, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_a, /*has_pub_seq=*/true, 2u, 200, ev));
  // Replayed sequence numbers <= last seen for the same publisher GID are dropped.
  EXPECT_TRUE(dedup.is_duplicate_and_record(gid_a, /*has_pub_seq=*/true, 1u, 100, ev));
  EXPECT_TRUE(dedup.is_duplicate_and_record(gid_a, /*has_pub_seq=*/true, 2u, 200, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_a, /*has_pub_seq=*/true, 3u, 300, ev));

  // A restarted fault manager has a new publisher GID and starts again at pub_seq=1.
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_b, /*has_pub_seq=*/true, 1u, 400, ev));
  EXPECT_TRUE(dedup.is_duplicate_and_record(gid_b, /*has_pub_seq=*/true, 1u, 400, ev));

  // Inserting a 3rd GID evicts the least-recently-used GID (gid_a) under max_gids=2.
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_c, /*has_pub_seq=*/true, 1u, 500, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_a, /*has_pub_seq=*/true, 1u, 600, ev));
}

TEST(FaultEventReplayDeduplicatorTest, FallbackModeDropsExactReplayAcrossChangedGidWithoutClockOrdering) {
  ros2_medkit_gateway::FaultEventReplayDeduplicator dedup(/*max_entries=*/128, /*max_gids=*/8);
  const auto gid_before_rematch = make_gid(0x11);
  const auto gid_after_rematch = make_gid(0x22);
  const auto ev1 = make_dedup_record("BRAKE_FAULT", 1u, 1'700'000'005'000'000'000LL);
  constexpr int64_t kSourceTs1 = 1'700'000'005'123'456'789LL;

  // First delivery is accepted; exact replay with a different publisher GID (CycloneDDS
  // rotates GID across lease-expiry rematch) is dropped.
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_before_rematch, /*has_pub_seq=*/false, 0u, kSourceTs1, ev1));
  EXPECT_TRUE(dedup.is_duplicate_and_record(gid_after_rematch, /*has_pub_seq=*/false, 0u, kSourceTs1, ev1));

  // Backward NTP step (earlier source_timestamp_ns) must NOT be dropped: membership is exact.
  const auto ev_after_ntp_step = make_dedup_record("POST_NTP_STEP", 1u, 1'699'999'000'000'000'000LL);
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_after_rematch, /*has_pub_seq=*/false, 0u, kSourceTs1 - 5'000'000'000LL,
                                             ev_after_ntp_step));

  // Same source_timestamp_ns with a different payload field is not a duplicate.
  auto ev1_diff_occ = ev1;
  ev1_diff_occ.fault.occurrence_count = 2u;
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid_after_rematch, /*has_pub_seq=*/false, 0u, kSourceTs1, ev1_diff_occ));

  // 100 back-to-back identical payloads with distinct source_timestamps are all delivered.
  for (int64_t i = 1; i <= 100; ++i) {
    EXPECT_FALSE(dedup.is_duplicate_and_record(gid_before_rematch, /*has_pub_seq=*/false, 0u, kSourceTs1 + i, ev1))
        << "iteration " << i;
  }

  // Non-positive source_timestamp_ns fails open (never drops even on repeated payload).
  for (const int64_t invalid_ts : {int64_t{0}, int64_t{-1}, int64_t{-2}}) {
    EXPECT_FALSE(dedup.is_duplicate_and_record(gid_before_rematch, /*has_pub_seq=*/false, 0u, invalid_ts, ev1));
    EXPECT_FALSE(dedup.is_duplicate_and_record(gid_after_rematch, /*has_pub_seq=*/false, 0u, invalid_ts, ev1));
  }
}

TEST(FaultEventReplayDeduplicatorTest, FallbackModeEvictsOldestEntriesPastWindowSize) {
  ros2_medkit_gateway::FaultEventReplayDeduplicator dedup(/*max_entries=*/3, /*max_gids=*/4);
  const auto gid = make_gid(0xAA);
  const auto ev = make_dedup_record("WINDOW_TEST");

  EXPECT_FALSE(dedup.is_duplicate_and_record(gid, false, 0u, 1001, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid, false, 0u, 1002, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid, false, 0u, 1003, ev));
  EXPECT_TRUE(dedup.is_duplicate_and_record(gid, false, 0u, 1001, ev));

  // Inserting a 4th distinct entry evicts 1001 from the 3-entry FIFO window.
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid, false, 0u, 1004, ev));
  EXPECT_TRUE(dedup.is_duplicate_and_record(gid, false, 0u, 1002, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(gid, false, 0u, 1001, ev));
}

TEST(FaultEventReplayDeduplicatorTest, AllZeroGidFallsBackToExactMembership) {
  ros2_medkit_gateway::FaultEventReplayDeduplicator dedup(/*max_entries=*/16, /*max_gids=*/4);
  const auto zero_gid = make_gid(0x00);
  const auto ev = make_dedup_record("ZERO_GID_FAULT");

  EXPECT_FALSE(dedup.is_duplicate_and_record(zero_gid, /*has_pub_seq=*/true, 1u, 1000, ev));
  EXPECT_FALSE(dedup.is_duplicate_and_record(zero_gid, /*has_pub_seq=*/true, 2u, 2000, ev));
  // Exact replay of (source_timestamp_ns, record) is deduplicated.
  EXPECT_TRUE(dedup.is_duplicate_and_record(zero_gid, /*has_pub_seq=*/true, 1u, 1000, ev));
  // A restarted publisher emitting pub_seq=1 again with a newer source_timestamp_ns is NOT dropped.
  EXPECT_FALSE(dedup.is_duplicate_and_record(zero_gid, /*has_pub_seq=*/true, 1u, 3000, ev));
}

// ============================================================================
// Cross-process replay isolation (~/events volatile vs ~/events_history TL)
// ============================================================================

TEST_F(FaultManagerTest, TriggerFaultSubscriberSkipsStaleReplayAlongsideTransientLocalReader) {
  using ros2_medkit_gateway::Ros2FaultEventSource;
  using ros2_medkit_gateway::test_helpers::FaultEventPublisherProcess;

  const std::string ns = "trigger_sibling_replay_" + std::to_string(test_counter_++);
  const std::string events_topic = "/" + ns + "/fault_manager/events";
  const std::string history_topic = "/" + ns + "/fault_manager/events_history";
  node_ = std::make_shared<rclcpp::Node>(
      "test_trigger_sibling_replay_" + std::to_string(test_counter_++),
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides({
          {"fault_manager.namespace", ns},
      }));
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  // Publish from a separate process so CycloneDDS takes the inter-process
  // transient_local replay path (in-process writers do not leak to volatile
  // readers in CycloneDDS 0.10.x).
  FaultEventPublisherProcess pub(TEST_FAULT_EVENT_PUBLISHER_BIN, events_topic, history_topic);
  ASSERT_TRUE(pub.publish("STALE_BEFORE_TRIGGER_SUB", "/sensors/stale"));

  // Sibling transient_local reader on ~/events_history (matches GatewayNode's SSE source).
  Ros2FaultEventSource sibling_tl(*node_, history_topic, rclcpp::QoS(100).reliable().transient_local());
  std::mutex tl_mutex;
  std::vector<std::string> tl_codes;
  auto tl_sub = sibling_tl.subscribe([&](const ros2_medkit::fault_detection::FaultEventRecord & ev) {
    std::lock_guard<std::mutex> lock(tl_mutex);
    tl_codes.push_back(ev.fault.fault_code);
  });

  // Start TriggerFaultSubscriber (volatile on ~/events) in the same process.
  std::mutex trig_mutex;
  std::vector<std::string> trigger_paths;
  ResourceChangeNotifier notifier;
  auto notifier_sub = notifier.subscribe({"faults", "", ""}, [&](const ResourceChange & change) {
    std::lock_guard<std::mutex> lock(trig_mutex);
    trigger_paths.push_back(change.resource_path);
  });
  TriggerFaultSubscriber subscriber(node_.get(), notifier);

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor_->spin_some();
        const auto [ev_subs, hist_subs] = pub.subscription_counts();
        std::lock_guard<std::mutex> lock(tl_mutex);
        return ev_subs >= 1u && hist_subs >= 1u && !tl_codes.empty();
      },
      10s));

  // Publish a live event with a far-past timestamp (sec=10) to prove delivery
  // does not depend on publisher/gateway wall-clock agreement.
  ASSERT_TRUE(pub.publish("LIVE_AFTER_TRIGGER_SUB", "/sensors/live", "*", 10));

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor_->spin_some();
        std::lock_guard<std::mutex> tl_lock(tl_mutex);
        std::lock_guard<std::mutex> trig_lock(trig_mutex);
        return tl_codes.size() >= 2u && !trigger_paths.empty();
      },
      10s));

  {
    std::lock_guard<std::mutex> lock(tl_mutex);
    EXPECT_EQ(tl_codes, (std::vector<std::string>{"STALE_BEFORE_TRIGGER_SUB", "LIVE_AFTER_TRIGGER_SUB"}));
  }
  {
    std::lock_guard<std::mutex> lock(trig_mutex);
    EXPECT_EQ(trigger_paths, (std::vector<std::string>{"/LIVE_AFTER_TRIGGER_SUB"}));
  }

  notifier.unsubscribe(notifier_sub);
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
