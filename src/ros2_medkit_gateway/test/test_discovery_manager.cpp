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

#include <cstdio>
#include <fstream>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "ros2_medkit_serialization/json_serializer.hpp"

#include "ros2_medkit_gateway/data/ros2_topic_data_provider.hpp"
#include "ros2_medkit_gateway/discovery/discovery_manager.hpp"
#include "ros2_medkit_gateway/ros2_common/ros2_subscription_executor.hpp"

using ros2_medkit_gateway::DiscoveryManager;
using ros2_medkit_gateway::Ros2TopicDataProvider;
using ros2_medkit_gateway::ros2_common::Ros2SubscriptionExecutor;

// =============================================================================
// DiscoveryManager tests
// =============================================================================

class DiscoveryManagerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    node_ = std::make_shared<rclcpp::Node>("test_discovery_node");
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this] {
      executor_->spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!executor_->is_spinning()) {
      std::this_thread::yield();
    }
    sub_exec_ = std::make_shared<Ros2SubscriptionExecutor>(node_);
    serializer_ = std::make_shared<ros2_medkit_serialization::JsonSerializer>();
    topic_provider_ = std::make_unique<Ros2TopicDataProvider>(sub_exec_, serializer_);
    discovery_manager_ = std::make_unique<DiscoveryManager>(node_.get());
    discovery_manager_->set_topic_data_provider(topic_provider_.get());
  }

  void TearDown() override {
    // Cancel + join the main executor BEFORE dropping sub_exec / provider so
    // ~Ros2SubscriptionExecutor does not race the spin thread on the
    // subscription node's rcl internals (TSan flags rcutils_array_list_fini
    // concurrently read from both threads otherwise).
    executor_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    discovery_manager_.reset();
    topic_provider_.reset();
    sub_exec_.reset();
    executor_.reset();
    node_.reset();
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::shared_ptr<Ros2SubscriptionExecutor> sub_exec_;
  std::shared_ptr<ros2_medkit_serialization::JsonSerializer> serializer_;
  std::unique_ptr<Ros2TopicDataProvider> topic_provider_;
  std::unique_ptr<DiscoveryManager> discovery_manager_;
};

// @verifies REQ_INTEROP_018
TEST_F(DiscoveryManagerTest, SetTopicDataProviderNullptrIsAcceptedAfterAttach) {
  // The discovery manager has a provider attached in SetUp (line 57). The
  // teardown sequence in main() (commit ab558e0d) calls
  // GatewayNode::set_topic_data_provider(nullptr), which propagates through
  // the discovery manager. Confirm that path does not throw and that
  // subsequent discovery calls still work (no provider just means topic-map
  // enrichment is skipped).
  discovery_manager_->set_topic_data_provider(nullptr);
  EXPECT_NO_THROW({
    auto components = discovery_manager_->discover_components();
    (void)components;
  });
  // Re-attach must work too.
  discovery_manager_->set_topic_data_provider(topic_provider_.get());
  EXPECT_NO_THROW({
    auto components = discovery_manager_->discover_components();
    (void)components;
  });
}

TEST_F(DiscoveryManagerTest, DiscoverComponents_RuntimeOnlyReturnsHostComponent) {
  // With default config (host info provider enabled), should return single host component
  ros2_medkit_gateway::DiscoveryConfig config;
  config.runtime.default_component_enabled = true;
  discovery_manager_->initialize(config);

  auto components = discovery_manager_->discover_components();
  EXPECT_EQ(components.size(), 1u) << "Should return exactly one host-derived component";
  if (!components.empty()) {
    EXPECT_EQ(components[0].source, "runtime") << "Component should come from HostInfoProvider with source='runtime'";
  }
}

TEST_F(DiscoveryManagerTest, DiscoverComponents_EmptyWhenHostInfoDisabled) {
  // With host info provider disabled, no components in runtime mode
  ros2_medkit_gateway::DiscoveryConfig config;
  config.runtime.default_component_enabled = false;
  discovery_manager_->initialize(config);

  auto components = discovery_manager_->discover_components();
  EXPECT_TRUE(components.empty()) << "Components should be empty when host info provider is disabled";
}

TEST_F(DiscoveryManagerTest, DiscoverAreas_AlwaysEmptyInRuntimeMode) {
  auto areas = discovery_manager_->discover_areas();
  EXPECT_TRUE(areas.empty()) << "Areas should always be empty in runtime mode - Areas come from manifest only";
}

TEST_F(DiscoveryManagerTest, DiscoverFunctions_CreatedFromNamespaces) {
  // Default config has create_functions_from_namespaces=true
  auto functions = discovery_manager_->discover_functions();
  // Should find at least "root" function from the discovery node's namespace
  bool found_root = false;
  for (const auto & func : functions) {
    if (func.id == "root") {
      found_root = true;
      EXPECT_EQ(func.source, "runtime");
    }
  }
  EXPECT_TRUE(found_root) << "Should discover 'root' function from namespace grouping";
}

// =============================================================================
// Apps declared with a ros_binding
// =============================================================================

namespace {

// None of these nodes runs, so a bound_fqn can only come from the declaration.
constexpr const char * kBindingManifest = R"(
manifest_version: "1.0"
components:
  - id: ecu
    name: ECU
apps:
  - id: exact
    name: Exact namespace
    is_located_on: ecu
    ros_binding:
      node_name: planner
      namespace: /declared
  - id: root_ns
    name: Root namespace
    is_located_on: ecu
    ros_binding:
      node_name: declared_root_node
      namespace: /
  - id: wildcard
    name: Wildcard namespace
    is_located_on: ecu
    ros_binding:
      node_name: planner
      namespace: "*"
  - id: default_ns
    name: No namespace key
    is_located_on: ecu
    ros_binding:
      node_name: mapper
  - id: by_topic
    name: Topic namespace only
    is_located_on: ecu
    ros_binding:
      topic_namespace: /declared/topics
  - id: external_app
    name: External app with a stray binding
    is_located_on: ecu
    external: true
    ros_binding:
      node_name: stray
      namespace: /declared
  - id: no_binding
    name: No binding
    is_located_on: ecu
)";

}  // namespace

class DeclaredBindingTest : public DiscoveryManagerTest {
 protected:
  void SetUp() override {
    DiscoveryManagerTest::SetUp();
    char path[] = "/tmp/ros2_medkit_discovery_manager_XXXXXX.yaml";
    const int fd = mkstemps(path, 5);
    ASSERT_GE(fd, 0);
    close(fd);
    manifest_path_ = path;
    std::ofstream(manifest_path_) << kBindingManifest;
  }

  void TearDown() override {
    if (!manifest_path_.empty()) {
      std::remove(manifest_path_.c_str());
    }
    DiscoveryManagerTest::TearDown();
  }

  bool initialize(ros2_medkit_gateway::DiscoveryMode mode) {
    ros2_medkit_gateway::DiscoveryConfig config;
    config.mode = mode;
    config.manifest_path = manifest_path_;
    config.manifest_strict_validation = false;
    return discovery_manager_->initialize(config);
  }

  std::optional<std::string> bound_fqn(const std::string & app_id) {
    const auto app = discovery_manager_->get_app(app_id);
    if (!app) {
      ADD_FAILURE() << "App '" << app_id << "' is not served";
      return std::nullopt;
    }
    return app->bound_fqn;
  }

  std::string manifest_path_;
};

TEST_F(DeclaredBindingTest, ManifestOnlyBindsAnAppToItsDeclaredNode) {
  ASSERT_TRUE(initialize(ros2_medkit_gateway::DiscoveryMode::MANIFEST_ONLY));

  EXPECT_EQ(bound_fqn("exact"), "/declared/planner");
  EXPECT_EQ(bound_fqn("root_ns"), "/declared_root_node");
}

TEST_F(DeclaredBindingTest, ManifestOnlyLeavesAnAppUnboundWhenNoSingleNodeIsDeclared) {
  ASSERT_TRUE(initialize(ros2_medkit_gateway::DiscoveryMode::MANIFEST_ONLY));

  for (const char * id : {"wildcard", "default_ns", "by_topic", "external_app", "no_binding"}) {
    EXPECT_EQ(bound_fqn(id), std::nullopt) << id;
  }
}

TEST_F(DeclaredBindingTest, ManifestOnlyServesTheSameBindingOnEveryPath) {
  ASSERT_TRUE(initialize(ros2_medkit_gateway::DiscoveryMode::MANIFEST_ONLY));

  const auto all = discovery_manager_->discover_apps();
  const auto on_ecu = discovery_manager_->get_apps_for_component("ecu");
  ASSERT_EQ(all.size(), 7u);
  ASSERT_EQ(on_ecu.size(), all.size());
  for (const auto & app : all) {
    EXPECT_EQ(app.bound_fqn, bound_fqn(app.id)) << app.id;
  }
  for (const auto & app : on_ecu) {
    EXPECT_EQ(app.bound_fqn, bound_fqn(app.id)) << app.id;
  }
}

// The declared node says nothing about whether the node runs.
TEST_F(DeclaredBindingTest, ManifestOnlyDoesNotReportADeclaredNodeAsOnline) {
  ASSERT_TRUE(initialize(ros2_medkit_gateway::DiscoveryMode::MANIFEST_ONLY));

  for (const auto & app : discovery_manager_->discover_apps()) {
    EXPECT_FALSE(app.is_online) << app.id;
  }
}

// In hybrid mode bound_fqn means that the linker found the node.
TEST_F(DeclaredBindingTest, HybridLeavesAnAppUnboundWhileItsNodeIsNotRunning) {
  ASSERT_TRUE(initialize(ros2_medkit_gateway::DiscoveryMode::HYBRID));

  EXPECT_EQ(bound_fqn("exact"), std::nullopt);
  EXPECT_EQ(bound_fqn("root_ns"), std::nullopt);
}
