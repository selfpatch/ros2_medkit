// Copyright 2026 sewon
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

#include <example_interfaces/action/fibonacci.hpp>
#include <httplib.h>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <regex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "null_gateway_services.hpp"
#include "ros2_medkit_gateway/core/discovery/models/area.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/handlers/data_handlers.hpp"
#include "ros2_medkit_gateway/core/http/handlers/operation_handlers.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/operation_provider.hpp"
#include "ros2_medkit_gateway/dto/json_writer.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_support.hpp"
#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

using json = nlohmann::json;
using ros2_medkit_gateway::ActionGoalInfo;
using ros2_medkit_gateway::ActionGoalStatus;
using ros2_medkit_gateway::ActionInfo;
using ros2_medkit_gateway::Area;
using ros2_medkit_gateway::AuthConfig;
using ros2_medkit_gateway::Component;
using ros2_medkit_gateway::CorsConfig;
using ros2_medkit_gateway::GatewayNode;
using ros2_medkit_gateway::ServiceInfo;
using ros2_medkit_gateway::SovdEntityType;
using ros2_medkit_gateway::ThreadSafeEntityCache;
using ros2_medkit_gateway::TlsConfig;
using ros2_medkit_gateway::handlers::HandlerContext;
using ros2_medkit_gateway::handlers::OperationHandlers;
namespace dto = ros2_medkit_gateway::dto;
namespace http = ros2_medkit_gateway::http;

namespace {

using namespace std::chrono_literals;

httplib::Request make_request_with_match(const std::string & path, const std::string & pattern) {
  httplib::Request req;
  req.path = path;
  std::regex re(pattern);
  std::regex_match(req.path, req.matches, re);
  return req;
}

class TestLongCalibrationActionServer : public rclcpp::Node {
 public:
  using Fibonacci = example_interfaces::action::Fibonacci;
  using GoalHandleFibonacci = rclcpp_action::ServerGoalHandle<Fibonacci>;

  TestLongCalibrationActionServer() : rclcpp::Node("test_long_calibration_action", "/powertrain/engine") {
    action_server_ = rclcpp_action::create_server<Fibonacci>(
        this, "long_calibration",
        [this](const rclcpp_action::GoalUUID & uuid, const std::shared_ptr<const Fibonacci::Goal> & goal) {
          return handle_goal(uuid, goal);
        },
        [this](const std::shared_ptr<GoalHandleFibonacci> & goal_handle) {
          return handle_cancel(goal_handle);
        },
        [this](const std::shared_ptr<GoalHandleFibonacci> & goal_handle) {
          handle_accepted(goal_handle);
        });
  }

  void prepare_shutdown() {
    shutdown_.store(true);
    if (execution_thread_.joinable()) {
      execution_thread_.join();
    }
    action_server_.reset();
  }

 private:
  rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & /*uuid*/,
                                          const std::shared_ptr<const Fibonacci::Goal> & goal) {
    if (goal->order > 50) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFibonacci> & /*goal_handle*/) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleFibonacci> & goal_handle) {
    if (execution_thread_.joinable()) {
      execution_thread_.join();
    }
    execution_thread_ = std::thread(&TestLongCalibrationActionServer::execute, this, goal_handle);
  }

  void execute(const std::shared_ptr<GoalHandleFibonacci> & goal_handle) {
    auto feedback = std::make_shared<Fibonacci::Feedback>();
    auto result = std::make_shared<Fibonacci::Result>();
    const auto goal = goal_handle->get_goal();
    const size_t target_length = static_cast<size_t>(std::max<int32_t>(goal->order, 2));
    feedback->sequence = {0, 1};

    rclcpp::Rate loop_rate(10);

    while (rclcpp::ok() && !shutdown_.load()) {
      if (goal_handle->is_canceling()) {
        result->sequence = feedback->sequence;
        goal_handle->canceled(result);
        return;
      }

      feedback->sequence.push_back(static_cast<int32_t>(feedback->sequence.size()));
      goal_handle->publish_feedback(feedback);

      if (feedback->sequence.size() >= target_length) {
        result->sequence = feedback->sequence;
        goal_handle->succeed(result);
        return;
      }

      loop_rate.sleep();
    }

    // Exited loop without succeed/cancel (shutdown or !rclcpp::ok()).
    // Must abort the goal to prevent "terminate called without an active
    // exception" when goal_handle is destroyed with unfinished state.
    try {
      auto abort_result = std::make_shared<Fibonacci::Result>();
      goal_handle->abort(abort_result);
    } catch (...) {
      // Ignore errors during shutdown abort
    }
  }

  rclcpp_action::Server<Fibonacci>::SharedPtr action_server_;
  std::thread execution_thread_;
  std::atomic<bool> shutdown_{false};
};

}  // namespace

// =============================================================================
// Validation-only tests (no GatewayNode). These cover the path_param("1")
// short-circuit at the top of each typed handler. Default-constructed
// TypedRequest carries no captures, so the handler returns ERR_INVALID_REQUEST
// (400) before touching the cache.
// =============================================================================

class OperationHandlersValidationTest : public ::testing::Test {
 protected:
  CorsConfig cors_{};
  AuthConfig auth_{};
  TlsConfig tls_{};
  HandlerContext ctx_{ros2_medkit_gateway::test_support::null_services(), cors_, auth_, tls_, nullptr};
  OperationHandlers handlers_{ctx_};
};

TEST_F(OperationHandlersValidationTest, ListOperationsMissingMatchesReturns400) {
  httplib::Request raw_req;
  raw_req.path = "/api/v1/components/engine/operations";
  http::TypedRequest req(raw_req);

  auto result = handlers_.list_operations(req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_INVALID_REQUEST);
}

TEST_F(OperationHandlersValidationTest, ListOperationsInvalidEntityReturns400) {
  auto raw_req =
      make_request_with_match("/api/v1/components/engine!/operations", R"(/api/v1/components/([^/]+)/operations)");
  http::TypedRequest req(raw_req);

  auto result = handlers_.list_operations(req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_INVALID_PARAMETER);
}

// A plugin owning one entity and one operation. An operation a plugin serves is
// synchronous - execute_operation returns the result - so the entity has an
// executions collection that is empty, and an id the plugin does not know is
// still a miss. Nothing else in this workspace pairs an OperationProvider with
// a live GatewayNode, so without this the plugin branch could not be driven.
class MockOperationPlugin : public ros2_medkit_gateway::GatewayPlugin, public ros2_medkit_gateway::OperationProvider {
 public:
  static constexpr const char * kName = "mock_operation_plugin";
  static constexpr const char * kEntityId = "plugin_ecu";
  static constexpr const char * kOperationId = "plugin_op";

  std::string name() const override {
    return kName;
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<ros2_medkit_gateway::dto::Collection<ros2_medkit_gateway::dto::OperationItem>,
               ros2_medkit_gateway::OperationProviderErrorInfo>
  list_operations(const std::string & entity_id) override {
    ros2_medkit_gateway::dto::Collection<ros2_medkit_gateway::dto::OperationItem> coll;
    ros2_medkit_gateway::dto::OperationItem item;
    item.id = kOperationId;
    item.name = kOperationId;
    ros2_medkit_gateway::dto::XMedkitOperationItem xm;
    xm.entity_id = entity_id;
    item.x_medkit = xm;
    coll.items.push_back(std::move(item));
    return coll;
  }

  tl::expected<ros2_medkit_gateway::dto::OperationExecutionResult, ros2_medkit_gateway::OperationProviderErrorInfo>
  execute_operation(const std::string & /*entity_id*/, const std::string & op, const json & /*params*/) override {
    return ros2_medkit_gateway::dto::OperationExecutionResult{json{{"executed", op}}};
  }
};

// =============================================================================
// Fixture-based tests against a live GatewayNode + ROS 2 graph.
// =============================================================================

class OperationHandlersFixtureTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    std::vector<std::string> args = {"test_operation_handlers", "--ros-args", "-p", "server.port:=0", "-p",
                                     "refresh_interval_ms:=60000", "-p",
                                     // Pin the graph-event refresh debounce at its 60s maximum so the
                                     // single startup refresh_cache() that reconciles the test nodes is
                                     // the only one for the test's lifetime. Without this, a refresh
                                     // fired by the goal's client/subscription graph churn could wipe the
                                     // manually seeded component between the seed and list_executions.
                                     "discovery.refresh_debounce_ms:=60000", "-p", "service_call_timeout_sec:=1"};

    std::vector<char *> argv;
    argv.reserve(args.size());
    for (auto & arg : args) {
      argv.push_back(arg.data());
    }

    rclcpp::init(static_cast<int>(argv.size()), argv.data());
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {
    gateway_node_ = std::make_shared<GatewayNode>();
    ASSERT_NE(gateway_node_, nullptr);

    // Cache generation right after construction: only the gateway's own graph is
    // discovered at this point. The first graph-event-driven refresh_cache()
    // after the test nodes join advances it, which is the signal we wait on
    // before seeding.
    const uint64_t base_generation = gateway_node_->get_thread_safe_cache().generation();

    service_node_ = std::make_shared<rclcpp::Node>("test_calibrate_service", "/powertrain/engine");
    trigger_service_ = service_node_->create_service<std_srvs::srv::Trigger>(
        "calibrate", [](const std::shared_ptr<std_srvs::srv::Trigger::Request> & /*request*/,
                        const std::shared_ptr<std_srvs::srv::Trigger::Response> & response) {
          response->success = true;
          response->message = "calibration complete";
        });

    action_server_node_ = std::make_shared<TestLongCalibrationActionServer>();

    // Before the executor spins. `PluginManager::add_plugin` writes `plugins_`
    // without taking the lock its readers hold, because it is documented as
    // init-only - and once a thread is spinning, the log-observer read of that
    // same vector races the write.
    seed_plugin_entity();

    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(gateway_node_);
    executor_->add_node(service_node_);
    executor_->add_node(action_server_node_);
    spin_thread_ = std::thread([this]() {
      executor_->spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!executor_->is_spinning()) {
      std::this_thread::yield();
    }

    ctx_ = std::make_unique<HandlerContext>(*gateway_node_, cors_, auth_, tls_, nullptr);
    handlers_ = std::make_unique<OperationHandlers>(*ctx_);

    // Deterministic readiness, replacing a fixed discovery sleep. Two signals
    // must hold before we seed and drive operations:
    //   1. The action's send_goal service and the trigger service are visible
    //      on the gateway participant, so create_execution's send_goal
    //      (wait_for_service) resolves instead of racing DDS discovery.
    //   2. The cache generation advanced past construction, proving the single
    //      graph-event-driven refresh_cache() that reconciles these nodes has
    //      already run. With discovery.refresh_debounce_ms pinned at 60s, that
    //      first refresh is the only one for the test's lifetime, so seeding
    //      afterwards is the final cache write and cannot be clobbered by a
    //      concurrent refresh mid-test (the race that made ListExecutions flake
    //      under load).
    ASSERT_TRUE(wait_for_discovery_settled(base_generation))
        << "action/service discovery did not settle before seeding";
    seed_component_cache();
  }

  void TearDown() override {
    if (executor_ != nullptr) {
      executor_->cancel();
    }

    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }

    if (action_server_node_ != nullptr) {
      action_server_node_->prepare_shutdown();
    }

    handlers_.reset();
    ctx_.reset();
    trigger_service_.reset();

    executor_.reset();

    action_server_node_.reset();
    service_node_.reset();
    gateway_node_.reset();
  }

  /// Block until DDS discovery has surfaced the action's send_goal service and
  /// the trigger service on the gateway participant AND the gateway has run its
  /// first post-startup refresh_cache() (cache generation advanced past
  /// `base_generation`). Returns false if either signal is missing at the
  /// deadline. This is a real readiness gate, not a fixed sleep.
  bool wait_for_discovery_settled(uint64_t base_generation, std::chrono::seconds timeout = std::chrono::seconds(15)) {
    const std::string send_goal_srv = "/powertrain/engine/long_calibration/_action/send_goal";
    const std::string calibrate_srv = "/powertrain/engine/calibrate";
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    bool graph_ready = false;
    bool refresh_ran = false;
    while (std::chrono::steady_clock::now() < deadline) {
      if (!graph_ready) {
        const auto services = gateway_node_->get_service_names_and_types();
        graph_ready = services.count(send_goal_srv) > 0 && services.count(calibrate_srv) > 0;
      }
      if (!refresh_ran) {
        refresh_ran = gateway_node_->get_thread_safe_cache().generation() > base_generation;
      }
      if (graph_ready && refresh_ran) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  void seed_component_cache() {
    Component component;
    component.id = "engine";
    component.name = "Engine";
    component.namespace_path = "/powertrain/engine";
    component.fqn = "/powertrain/engine";
    component.area = "powertrain";
    component.source = "manifest";
    component.services = {
        ServiceInfo{"calibrate", "/powertrain/engine/calibrate", "std_srvs/srv/Trigger", std::nullopt}};
    component.actions = {ActionInfo{"long_calibration", "/powertrain/engine/long_calibration",
                                    "example_interfaces/action/Fibonacci", std::nullopt}};

    // A second member of the same area exposing `calibrate` at a different ROS
    // path. Deduplication keys on the full path, so both survive the area-level
    // walk and the short name - which is the wire id - stops naming one of
    // them. That is the ambiguity the qualified form exists for, and it needs
    // two members to exist at all.
    Component gearbox;
    gearbox.id = "gearbox";
    gearbox.name = "Gearbox";
    gearbox.namespace_path = "/powertrain/gearbox";
    gearbox.fqn = "/powertrain/gearbox";
    gearbox.area = "powertrain";
    gearbox.source = "manifest";
    gearbox.services = {
        ServiceInfo{"calibrate", "/powertrain/gearbox/calibrate", "std_srvs/srv/Trigger", std::nullopt}};

    // The area the component sits in. The operation routes are registered for
    // all four entity types and create_execution rejects a collection /
    // entity-type mismatch, so exercising a non-component collection needs a
    // real entity of that type; an area aggregates its components' operations.
    Area area;
    area.id = "powertrain";
    area.name = "Powertrain";
    area.namespace_path = "/powertrain";
    area.source = "manifest";

    // A second aggregate that does NOT contain `engine`, and that has an
    // operation of its own so `resolve_entity_operations` succeeds for it. An
    // empty area would 404 for want of operations and would prove nothing
    // about who may address whose execution.
    Component brakes;
    brakes.id = "brakes";
    brakes.name = "Brakes";
    brakes.namespace_path = "/chassis/brakes";
    brakes.fqn = "/chassis/brakes";
    brakes.area = "chassis";
    brakes.source = "manifest";
    brakes.actions = {ActionInfo{"long_calibration", "/chassis/brakes/long_calibration",
                                 "example_interfaces/action/Fibonacci", std::nullopt}};

    Area chassis;
    chassis.id = "chassis";
    chassis.name = "Chassis";
    chassis.namespace_path = "/chassis";
    chassis.source = "manifest";

    Component plugin_ecu;
    plugin_ecu.id = MockOperationPlugin::kEntityId;
    plugin_ecu.name = "Plugin ECU";
    plugin_ecu.namespace_path = "/external";
    plugin_ecu.fqn = "/external";
    plugin_ecu.source = "plugin";

    auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
    cache.update_all({area, chassis}, {component, gearbox, brakes, plugin_ecu}, {}, {});
  }

  /// Give the plugin ECU an owner, so the handlers route it to the provider.
  void seed_plugin_entity() {
    auto * pmgr = gateway_node_->get_plugin_manager();
    ASSERT_NE(pmgr, nullptr);
    pmgr->add_plugin(std::make_unique<MockOperationPlugin>());
    pmgr->register_entity_ownership(MockOperationPlugin::kName,
                                    {{SovdEntityType::COMPONENT, MockOperationPlugin::kEntityId}});
  }

  /// Drive `create_execution` and assert the typed response carries the async
  /// (202) branch. Returns the goal UUID.
  std::string create_action_execution(int order = 6) {
    auto raw_req = make_request_with_match("/api/v1/components/engine/operations/long_calibration/executions",
                                           R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
    http::TypedRequest typed(raw_req);
    dto::ExecutionCreateRequest body;
    body.parameters = json{{"order", order}};

    auto result = handlers_->create_execution(typed, body);
    EXPECT_TRUE(result.has_value());
    if (!result.has_value()) {
      return {};
    }
    // 202 async branch.
    const auto * async_ptr = std::get_if<dto::ExecutionCreateAsync>(&result.value().first);
    EXPECT_NE(async_ptr, nullptr);
    if (async_ptr == nullptr) {
      return {};
    }
    EXPECT_FALSE(async_ptr->id.empty());

    // No re-seed needed: with the refresh debounce pinned at 60s, the goal's
    // client/subscription graph churn cannot trigger a refresh that wipes the
    // seed within the test's lifetime.
    return async_ptr->id;
  }

  // Returns the optional, so a missing goal reaches the caller as an empty
  // value and the caller's ASSERT stops the test with a message. A non-fatal
  // expectation followed by an unconditional `*goal_info` here would be
  // undefined behaviour.
  std::optional<ActionGoalInfo> get_tracked_goal_or_fail(const std::string & execution_id) {
    auto goal_info = gateway_node_->get_operation_manager()->get_tracked_goal(execution_id);
    EXPECT_TRUE(goal_info.has_value());
    return goal_info;
  }

  CorsConfig cors_{};
  AuthConfig auth_{};
  TlsConfig tls_{};
  std::shared_ptr<GatewayNode> gateway_node_;
  std::shared_ptr<rclcpp::Node> service_node_;
  std::shared_ptr<TestLongCalibrationActionServer> action_server_node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_service_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::unique_ptr<HandlerContext> ctx_;
  std::unique_ptr<OperationHandlers> handlers_;
};

TEST_F(OperationHandlersFixtureTest, ListOperationsReturnsServiceAndActionItems) {
  auto raw_req =
      make_request_with_match("/api/v1/components/engine/operations", R"(/api/v1/components/([^/]+)/operations)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_operations(typed);
  ASSERT_TRUE(result.has_value());
  const auto & collection = *result;
  ASSERT_EQ(collection.items.size(), 2u);

  std::set<std::string> ids;
  for (const auto & item : collection.items) {
    ids.insert(item.id);
  }
  EXPECT_EQ(ids, std::set<std::string>({"calibrate", "long_calibration"}));
}

TEST_F(OperationHandlersFixtureTest, MixedOwnersUseTheirOwnTypesAtTheSamePath) {
  using namespace ros2_medkit_gateway::handlers;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  ros2_medkit_gateway::App local;
  local.id = "local";
  local.source = "manifest";
  local.services = {ServiceInfo{"calibrate", "/powertrain/engine/calibrate", "std_srvs/srv/Trigger", std::nullopt}};
  local.topics.publishes = {"/reading"};
  auto peer = local;
  peer.id = "remote";
  peer.source = "peer:owner";
  peer.services.front().type = "absent_pkg/srv/Reset";
  local.topics.publishes.clear();
  local.topics.subscribes = {"/reading"};
  ros2_medkit_gateway::Function function;
  function.id = "measure";
  function.hosts = {local.id, peer.id};
  DataHandlers data(*ctx_);
  for (int order = 0; order < 2; ++order) {
    SCOPED_TRACE(function.hosts.front());
    cache.update_all({}, {}, {local, peer}, {function});
    cache.update_topic_types({{"/reading", "absent_pkg/msg/Reading"}});
    const auto caps = served_capabilities(SovdEntityType::FUNCTION, function.id, *ctx_);
    EXPECT_TRUE(has_capability(caps, "data"));
    auto list_req = make_request_with_match("/api/v1/functions/measure/data", R"(/api/v1/functions/([^/]+)/data)");
    auto list = data.list_data(http::TypedRequest(list_req));
    ASSERT_TRUE(list.has_value());
    const auto & items = list->content.at("items");
    EXPECT_EQ(items.size(), 1u);
    if (!items.empty()) {
      EXPECT_EQ(items.at(0).at("id"), "remote:/reading");
      EXPECT_EQ(items.at(0).at("x-medkit").at("ros2").at("direction"), "publish");
    }
    auto ops_req =
        make_request_with_match("/api/v1/functions/measure/operations", R"(/api/v1/functions/([^/]+)/operations)");
    auto ops = handlers_->list_operations(http::TypedRequest(ops_req));
    ASSERT_TRUE(ops.has_value());
    EXPECT_EQ(ops->items.size(), 2u);
    for (const auto & app : {local, peer}) {
      auto req = make_request_with_match("/api/v1/functions/measure/operations/" + app.id + ":calibrate",
                                         R"(/api/v1/functions/([^/]+)/operations/([^/]+))");
      auto detail = handlers_->get_operation(http::TypedRequest(req));
      EXPECT_TRUE(detail.has_value()) << detail.error().code;
      if (detail) {
        EXPECT_EQ(detail->item.x_medkit->ros2->type, app.services.front().type);
      }
    }
    auto run_req = make_request_with_match("/api/v1/functions/measure/operations/local:calibrate/executions",
                                           R"(/api/v1/functions/([^/]+)/operations/([^/]+)/executions)");
    auto run = handlers_->create_execution(http::TypedRequest(run_req), {});
    EXPECT_TRUE(run.has_value()) << run.error().code;
    std::reverse(function.hosts.begin(), function.hosts.end());
  }
}

TEST_F(OperationHandlersFixtureTest, LiveMemberVisibilityAppliesOnlyToTheObservedGroupingAndMerge) {
  using namespace ros2_medkit_gateway;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  App app;
  app.id = "controller";
  app.source = "peer:owner";
  app.services = {ServiceInfo{"reset", "/supported/reset", "std_srvs/srv/Trigger", std::nullopt}};
  app.topics.publishes = {"/alarm"};
  auto other = app;
  other.id = "second";
  other.services.front().full_path = "/other/reset";
  other.topics.publishes.clear();
  Function group;
  group.id = "monitor";
  group.hosts = {app.id, other.id};
  auto sibling = group;
  sibling.id = "sibling";
  const auto merge = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {app, other}, {group, sibling}, {}, merge);
  const MemberRef owner{SovdEntityType::APP, app.id};
  const MemberRef target{SovdEntityType::FUNCTION, group.id};
  auto addresses = PeerCollectionChanges::begin();
  addresses.qualified[owner].insert("/supported/reset");
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", addresses}});
  const auto generation = cache.generation();
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", addresses}});
  EXPECT_EQ(generation, cache.generation());
  EXPECT_FALSE(cache.get_function_operations(sibling.id).peer_requires_path(owner, "/supported/reset"));
  auto request = make_request_with_match("/api/v1/functions/monitor/operations/reset",
                                         R"(/api/v1/functions/([^/]+)/operations/(.+))");
  auto result = handlers_->get_operation(http::TypedRequest(request));
  ASSERT_FALSE(result.has_value());
  ASSERT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().params.at("operation_ids"), json::array({"controller:supported/reset", "second:reset"}));
  auto missing = PeerCollectionChanges::begin();
  missing.withdrawn[owner].insert("/supported/reset");
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", missing}});
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", addresses}});
  result = handlers_->get_operation(http::TypedRequest(request));
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().params.at("operation_ids"), json::array({"second:reset"}));
  auto withdrawn = make_request_with_match("/api/v1/functions/monitor/operations/controller:reset",
                                           R"(/api/v1/functions/([^/]+)/operations/(.+))");
  auto detail = handlers_->get_operation(http::TypedRequest(withdrawn));
  ASSERT_FALSE(detail.has_value());
  EXPECT_EQ(detail.error().http_status, 404);
  auto topics = PeerCollectionChanges::begin();
  topics.withdrawn[owner].insert("/alarm");
  cache.observe_peer_collection(merge, target, PeerCollection::Data, {{"owner", topics}});
  const auto snapshot = cache.snapshot();
  EXPECT_TRUE(handlers::topic_owners(snapshot->get_function_data(group.id), "/alarm").peers.empty());
  EXPECT_TRUE(snapshot->get_function_operations(group.id).peer_changes.excludes(owner, "/supported/reset"));
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", PeerCollectionChanges::begin()}});
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", missing}});
  EXPECT_FALSE(cache.get_function_operations(group.id).peer_changes.excludes(owner, "/supported/reset"));
  cache.update_all({}, {}, {app, other}, {group, sibling}, {}, std::make_shared<PeerIdIndex>());
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", addresses}});
  const auto ops = cache.get_function_operations(group.id);
  EXPECT_FALSE(ops.peer_requires_path(owner, "/supported/reset"));
  EXPECT_FALSE(ops.peer_changes.excludes(owner, "/supported/reset"));
  EXPECT_EQ(handlers::topic_owners(cache.get_function_data(group.id), "/alarm").peers.size(), 1u);

  // The owner filtered a collision when discovery took this snapshot.
  app.peer_operation_paths.insert("/supported/reset");
  auto updated = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {app, other}, {group, sibling}, {}, updated);
  ASSERT_TRUE(cache.get_function_operations(group.id).peer_requires_path(owner, "/supported/reset"));
  auto release = PeerCollectionChanges::begin();
  release.unqualified[owner].insert("/supported/reset");
  cache.observe_peer_collection(updated, target, PeerCollection::Operations, {{"owner", release}});
  EXPECT_FALSE(cache.get_function_operations(group.id).peer_requires_path(owner, "/supported/reset"));
  EXPECT_TRUE(cache.get_function_operations(sibling.id).peer_requires_path(owner, "/supported/reset"));
}

TEST_F(OperationHandlersFixtureTest, PartialRepliesCannotUndoACompleteObservationOnAnotherRequest) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  auto merge = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {}, {}, {}, merge);
  const MemberRef target{SovdEntityType::AREA, "vehicle"};
  const MemberRef first{SovdEntityType::APP, "first"};
  const MemberRef second{SovdEntityType::APP, "second"};
  const auto operations = PeerCollection::Operations;
  for (bool reverse : {false, true}) {
    merge = std::make_shared<PeerIdIndex>();
    cache.update_all({}, {}, {}, {}, {}, merge);
    auto earlier = cache.begin_peer_collection(merge);
    earlier.qualified[first].insert("/old/reset");
    earlier.withdrawn[first].insert("/old/start");
    auto later = cache.begin_peer_collection(merge);
    later.unqualified[second].insert("/other/reset");
    const PeerObservations a{{"one", earlier}};
    const PeerObservations b{{"two", later}};
    cache.observe_peer_collection(merge, target, operations, reverse ? b : a);
    cache.observe_peer_collection(merge, target, operations, reverse ? a : b);
    const auto generation = cache.generation();
    cache.observe_peer_collection(merge, target, operations, {});
    EXPECT_EQ(generation, cache.generation());
    const auto retained = cache.retained_peer_changes(merge, target, operations, {});
    EXPECT_TRUE(retained.excludes(first, "/old/start"));
    EXPECT_EQ(retained.qualified.at(first).count("/old/reset"), 1u);
    EXPECT_EQ(retained.unqualified.at(second).count("/other/reset"), 1u);
    EXPECT_FALSE(cache.retained_peer_changes(merge, target, operations, {"one"}).excludes(first, "/old/start"));
    cache.observe_peer_collection(merge, target, operations, {{"one", PeerCollectionChanges::begin()}});
    cache.observe_peer_collection(merge, target, operations, a);
    const auto current = cache.retained_peer_changes(merge, target, operations, {});
    EXPECT_TRUE(current.qualified.empty());
    EXPECT_TRUE(current.withdrawn.empty());
    EXPECT_EQ(current.unqualified.at(second).count("/other/reset"), 1u);
  }
}

TEST_F(OperationHandlersFixtureTest, NewPeerOperationIdsFollowCompleteListsWithoutChangingDiscoveredDetails) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  auto merge = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {}, {}, {}, merge);
  const auto generation = cache.generation();
  const MemberRef target{SovdEntityType::AREA, "vehicle"};
  const auto operations = PeerCollection::Operations;
  auto visible = PeerCollectionChanges::begin();
  visible.additional_operations["observer"]["/old/reset"] = "reset";
  cache.observe_peer_collection(merge, target, operations, {{"owner", visible}});
  const auto recovered = cache.retained_peer_changes(merge, target, operations, {});
  EXPECT_EQ(recovered.additional_operations.at("observer").at("/old/reset"), "reset");
  AggregatedOperations filtered;
  filtered.peer_filtered_operations = true;
  EXPECT_TRUE(filtered.hidden_by_owner());
  filtered.peer_changes = recovered;
  EXPECT_FALSE(filtered.hidden_by_owner());
  cache.observe_peer_collection(merge, target, operations, {{"owner", PeerCollectionChanges::begin()}});
  cache.observe_peer_collection(merge, target, operations, {{"owner", visible}});
  const auto withdrawn = cache.retained_peer_changes(merge, target, operations, {});
  EXPECT_EQ(withdrawn.confirmed_peers.count("owner"), 1u);
  EXPECT_TRUE(withdrawn.additional_operations.empty());
  EXPECT_EQ(cache.generation(), generation);
}

TEST_F(OperationHandlersFixtureTest, RecoveredPeerOperationQualifiesTheLocalCopyBeforeDiscovery) {
  using namespace ros2_medkit_gateway;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  App local;
  local.id = "controller";
  local.services = {ServiceInfo{"reset", "/local/reset", "std_srvs/srv/Trigger", std::nullopt}};
  App peer;
  peer.id = "observer";
  peer.source = "peer:owner";
  Function group;
  group.id = "monitor";
  group.hosts = {local.id, peer.id};
  auto merge = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {local, peer}, {group}, {}, merge);
  const MemberRef target{SovdEntityType::FUNCTION, group.id};
  // The complete empty reply orders outstanding requests, but is no
  // longer authoritative after a fresh, identical discovery snapshot.
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", PeerCollectionChanges::begin()}});
  cache.update_all({}, {}, {local, peer}, {group}, {}, merge);
  const auto generation = cache.generation();
  auto live = PeerCollectionChanges::begin();
  live.positive_only = true;
  live.additional_operations["observer"]["/old/reset"] = "reset";
  live.shared_operations["reset"]["observer:reset"] = "/old/reset";
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", live}});
  EXPECT_GT(cache.generation(), generation);
  EXPECT_TRUE(cache.get_function_operations(group.id).peer_changes.confirmed_peers.empty());
  auto get = make_request_with_match("/api/v1/functions/monitor/operations/reset",
                                     R"(/api/v1/functions/([^/]+)/operations/(.+))");
  auto post = make_request_with_match("/api/v1/functions/monitor/operations/reset/executions",
                                      R"(/api/v1/functions/([^/]+)/operations/(.+)/executions)");
  auto detail = handlers_->get_operation(http::TypedRequest(get));
  ASSERT_FALSE(detail.has_value());
  EXPECT_EQ(detail.error().http_status, 400);
  EXPECT_EQ(detail.error().params.at("operation_ids"), json::array({"controller:reset", "observer:reset"}));
  auto start = handlers_->create_execution(http::TypedRequest(post), {});
  ASSERT_FALSE(start.has_value());
  EXPECT_EQ(start.error().http_status, 400);
  EXPECT_EQ(start.error().params.at("operation_ids"), detail.error().params.at("operation_ids"));
  auto executions = handlers_->list_executions(http::TypedRequest(post));
  ASSERT_FALSE(executions.has_value());
  EXPECT_EQ(executions.error().http_status, 400);
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", PeerCollectionChanges::begin()}});
  live.request = PeerCollectionChanges::begin().request;
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", live}});
  EXPECT_TRUE(handlers_->get_operation(http::TypedRequest(get)).has_value());
}

TEST(PeerCollectionTest, AreaUsesTheServingComponentsOperations) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  Area area;
  area.id = "vehicle";
  Component unit;
  unit.id = "ecu";
  unit.area = area.id;
  unit.source = "manifest";
  unit.services = {ServiceInfo{"reset", "/local/reset", "std_srvs/srv/Trigger", std::nullopt}};
  unit.routed_to = "owner";
  unit.peer_serves_operations = false;
  const MemberRef member{SovdEntityType::COMPONENT, unit.id};
  cache.update_all({area}, {unit}, {}, {});
  EXPECT_EQ(handlers::peer_source_of_member(cache, member), "peer:owner");
  EXPECT_TRUE(cache.get_area_operations(area.id).hidden_by_owner());

  // An empty discovery inventory cannot rule out a direct operation or
  // topic at another peer component. Its area list supplies those paths.
  unit.peer_serves_data = false;
  Component other = unit;
  other.id = "sibling";
  other.routed_to = "second";
  for (const auto visible : {std::optional<bool>{true}, std::optional<bool>{}, std::optional<bool>{false}}) {
    other.peer_serves_operations = visible;
    other.peer_serves_data = visible;
    cache.update_all({area}, {unit, other}, {}, {});
    EXPECT_EQ(cache.get_area_operations(area.id).hidden_by_owner(), visible == false);
    EXPECT_EQ(cache.get_area_data(area.id).hidden_by_owner(), visible == false);
  }

  App app;
  app.id = "controller";
  app.component_id = unit.id;
  app.source = "peer:owner";
  app.routed_to = "owner";
  app.services = {ServiceInfo{"reset", "/peer/reset", "std_srvs/srv/Trigger", std::nullopt}};
  unit.peer_serves_operations = true;
  cache.update_all({area}, {unit}, {app}, {});
  const auto remote = cache.get_area_operations(area.id);
  ASSERT_EQ(remote.services.size(), 1u);
  EXPECT_EQ(remote.services.front().full_path, "/peer/reset");
  EXPECT_EQ(remote.area_component_peers.at(unit.id), "owner");
  EXPECT_EQ(remote.expected_peer({SovdEntityType::APP, app.id}), "owner");

  // An App has its own route, independent of the leaf's direct operations.
  app.source = "manifest";
  app.routed_to.clear();
  app.services.front().full_path = "/app/reset";
  unit.peer_serves_operations = false;
  cache.update_all({area}, {unit}, {app}, {});
  EXPECT_TRUE(cache.get_component_operations(unit.id).empty());
  const auto independent = cache.get_area_operations(area.id);
  ASSERT_EQ(independent.services.size(), 1u);
  EXPECT_EQ(independent.services.front().full_path, "/app/reset");
  EXPECT_EQ(independent.expected_peer({SovdEntityType::APP, app.id}), "");
  EXPECT_EQ(remote.expected_peer({SovdEntityType::APP, app.id}), "owner");

  // The merge serves a parent here even if a peer also declared it.
  unit.routed_to.clear();
  unit.peer_serves_operations = false;
  cache.update_all({area}, {unit}, {}, {});
  EXPECT_TRUE(handlers::peer_source_of_member(cache, member).empty());
  const auto local = cache.get_area_operations(area.id);
  ASSERT_EQ(local.services.size(), 1u);
  EXPECT_EQ(local.services.front().full_path, "/local/reset");
}

TEST_F(OperationHandlersFixtureTest, AResolvedPeerTopicCannotFallBackToALocalMember) {
  using namespace ros2_medkit_gateway;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  App local;
  local.id = "sensor";
  local.source = "manifest";
  local.topics.subscribes = {"/alarm"};
  cache.update_all({}, {}, {local}, {});
  const MemberRef member{SovdEntityType::APP, local.id};
  auto request = make_request_with_match("/api/v1/apps/sensor/data/alarm", R"(/api/v1/apps/([^/]+)/data/(.+))");
  auto dispatch = ctx_->dispatch_to_member(http::TypedRequest(request), member, "data/alarm", json::object(), nullptr,
                                           std::string{"owner"});
  ASSERT_FALSE(dispatch.has_value());
  EXPECT_EQ(dispatch.error().http_status, 404);
}

TEST_F(OperationHandlersFixtureTest, AreaAttributesDirectTopicsToTheirComponentWithoutAnApp) {
  using namespace ros2_medkit_gateway;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  Area area;
  area.id = "vehicle";
  Component direct;
  direct.id = "brake";
  direct.area = area.id;
  direct.topics.publishes = {"/alarm"};
  direct.topics.subscribes = {"/alarm"};
  cache.update_all({area}, {direct}, {}, {});
  cache.update_topic_types({{"/alarm", "std_msgs/msg/String"}});
  handlers::DataHandlers data(*ctx_);
  auto request = make_request_with_match("/api/v1/areas/vehicle/data", R"(/api/v1/areas/([^/]+)/data)");
  auto response = data.list_data(http::TypedRequest(request));
  ASSERT_TRUE(response.has_value());
  const auto & items = response->content.at("items");
  ASSERT_EQ(items.size(), 1u);
  EXPECT_EQ(items.at(0).at("x-medkit").at("member_ids"), json::array({"brake"}));
  EXPECT_EQ(items.at(0).at("x-medkit").at("ros2").at("direction"), "both");

  Area unrelated_area;
  unrelated_area.id = "elsewhere";
  Component host;
  host.id = "engine";
  host.area = unrelated_area.id;
  App colliding;
  colliding.id = direct.id;
  colliding.component_id = host.id;
  cache.update_all({area, unrelated_area}, {direct, host}, {colliding}, {});
  const auto with_collision = cache.get_area_data(area.id);
  EXPECT_EQ(with_collision.area_component_topics.at("/alarm"), (std::vector<std::string>{direct.id}));
  EXPECT_EQ(with_collision.member_directions.at(direct.id).at("/alarm"), "both");
  auto same_list = data.list_data(http::TypedRequest(request));
  ASSERT_TRUE(same_list.has_value());
  EXPECT_EQ(same_list->content.at("items").at(0).at("x-medkit").at("member_ids"), json::array({"brake"}));

  App sensor;
  sensor.id = "sensor";
  sensor.component_id = direct.id;
  sensor.topics.publishes = {"/alarm"};
  direct.topics.publishes.clear();
  cache.update_all({area}, {direct}, {sensor}, {});
  request.headers.emplace("X-Medkit-No-Fan-Out", "1");
  auto combined = data.list_data(http::TypedRequest(request));
  ASSERT_TRUE(combined.has_value());
  const auto & ext = combined->content.at("items").at(0).at("x-medkit");
  EXPECT_EQ(ext.at("member_ids"), json::array({"sensor", "brake"}));
  EXPECT_EQ(ext.at("member_directions"), json::array({"publish", "subscribe"}));
  EXPECT_EQ(ext.at("ros2").at("direction"), "both");

  direct.routed_to = "one";
  sensor.source = "peer:one";
  cache.update_all({area}, {direct}, {sensor}, {});
  const auto routed = cache.get_area_data(area.id);
  EXPECT_FALSE(handlers::topic_owners(routed, "/alarm").local);
  ASSERT_EQ(routed.topics.size(), 1u);
  EXPECT_EQ(routed.topics.front().direction, "publish");
  EXPECT_EQ(routed.area_component_peers.at(direct.id), "one");

  // The receiving gateway discovers the component but not its direct
  // topics. Refreshing that same declaration must not lose the area route.
  direct.topics = {};
  direct.source = "peer:one";
  direct.routed_to = "one";
  area.contributors = {"peer:one"};
  const MemberRef group{SovdEntityType::AREA, area.id};
  auto merge = std::make_shared<PeerIdIndex>();
  merge->peers["one"].areas.admitted.insert(area.id);
  merge->peers["one"].components.admitted.insert(direct.id);
  merge->peers["one"].apps.admitted.insert(sensor.id);
  sensor.source = "peer:one";
  cache.update_all({area}, {direct}, {sensor}, {}, {}, merge);
  auto mixed = PeerCollectionChanges::begin();
  mixed.additional_topics[direct.id]["/alarm"] = "subscribe";
  mixed.bare_topics["/alarm"] = {"both", {sensor.id, direct.id}, true};
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", mixed}});
  merge = std::make_shared<PeerIdIndex>(*merge);
  cache.update_all({area}, {direct}, {sensor}, {}, {}, merge);
  const auto shared = cache.get_area_data(area.id);
  ASSERT_EQ(shared.topics.size(), 1u);
  EXPECT_EQ(shared.bare_direction(shared.topics.front()), "both");
  EXPECT_EQ(shared.peer_changes.bare_topics.at("/alarm").members, (std::vector<std::string>{sensor.id, direct.id}));
  EXPECT_EQ(shared.member_directions.at(sensor.id).at("/alarm"), "publish");
  EXPECT_EQ(shared.peer_changes.additional_topics.at(direct.id).at("/alarm"), "subscribe");
  EXPECT_TRUE(shared.peer_changes.listed_in_bare_topic("/alarm", direct.id));
  EXPECT_FALSE(shared.peer_changes.listed_in_bare_topic("/alarm", "second"));
  Component unrelated;
  unrelated.id = "unrelated";
  auto added_peer = std::make_shared<PeerIdIndex>(*merge);
  added_peer->peers["one"].components.admitted.insert(unrelated.id);
  cache.update_all({area}, {direct, unrelated}, {sensor}, {}, {}, added_peer);
  const auto after_addition = cache.get_area_data(area.id);
  ASSERT_EQ(after_addition.topics.size(), 1u);
  EXPECT_EQ(after_addition.bare_direction(after_addition.topics.front()), "both");
  EXPECT_EQ(after_addition.peer_changes.bare_topics, mixed.bare_topics);
  cache.update_all({area}, {direct}, {sensor}, {}, {}, merge);
  // The same graph can also expose a shared topic before its App copy
  // has entered discovery, or a legacy topic with no member declaration.
  auto area_routes = PeerCollectionChanges::begin();
  area_routes.bare_topics["/legacy"] = {"subscribe", {}, false, "one"};
  area_routes.bare_topics["/new"] = {"both", {sensor.id, direct.id}, true, "one"};
  area_routes.additional_topics[sensor.id]["/new"] = "publish";
  area_routes.additional_topics[direct.id]["/new"] = "subscribe";
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", area_routes}});
  const auto routes_generation = cache.generation();
  merge = std::make_shared<PeerIdIndex>(*merge);
  cache.update_all({area}, {direct}, {sensor}, {}, {}, merge);
  const auto routes = cache.get_area_data(area.id).peer_changes;
  EXPECT_EQ(routes.bare_topics, area_routes.bare_topics);
  EXPECT_EQ(routes.additional_topics, area_routes.additional_topics);
  EXPECT_EQ(routes_generation, cache.generation());
  auto pending = cache.begin_peer_collection(merge);
  pending.bare_topics["/pending"] = {"subscribe", {}, false, "one"};
  auto updated = std::make_shared<PeerIdIndex>(*merge);
  cache.update_all({area}, {direct, unrelated}, {sensor}, {}, {}, updated);
  EXPECT_EQ(cache.get_area_data(area.id).peer_changes.bare_topics, area_routes.bare_topics);
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", pending}});
  EXPECT_EQ(cache.get_area_data(area.id).peer_changes.bare_topics, pending.bare_topics);
  unrelated.area = area.id;
  unrelated.topics.publishes = {"/pending"};
  cache.update_all({area}, {direct, unrelated}, {sensor}, {}, {}, updated);
  EXPECT_TRUE(cache.get_area_data(area.id).peer_changes.bare_topics.empty());
  merge = updated;
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", PeerCollectionChanges::begin()}});
  EXPECT_TRUE(cache.get_area_data(area.id).peer_changes.bare_topics.empty());
  cache.update_all({area}, {direct}, {}, {}, {}, merge);
  auto live = PeerCollectionChanges::begin();
  live.additional_topics[direct.id]["/alarm"] = "both";
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", live}});
  const auto generation = cache.generation();
  merge = std::make_shared<PeerIdIndex>(*merge);
  cache.update_all({area}, {direct}, {}, {}, {}, merge);
  const auto refreshed = cache.get_area_data(area.id);
  EXPECT_EQ(refreshed.peer_changes.additional_topics.at(direct.id).at("/alarm"), "both");
  EXPECT_TRUE(refreshed.peer_changes.confirmed_peers.empty());
  EXPECT_EQ(generation, cache.generation());
  auto in_flight = cache.begin_peer_collection(merge);
  in_flight.additional_topics[direct.id]["/alarm"] = "publish";
  auto added = std::make_shared<PeerIdIndex>(*merge);
  added->peers["one"].components.admitted.insert("other");
  Component other;
  other.id = "other";
  cache.update_all({area}, {direct, other}, {}, {}, {}, added);
  EXPECT_EQ(cache.get_area_data(area.id).peer_changes.additional_topics.at(direct.id).at("/alarm"), "both");
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", in_flight}});
  EXPECT_EQ(cache.get_area_data(area.id).peer_changes.additional_topics.at(direct.id).at("/alarm"), "publish");
  merge = added;
  auto stale_reply = cache.begin_peer_collection(merge);
  stale_reply.additional_topics = live.additional_topics;
  direct.peer_serves_data = false;
  auto next = std::make_shared<PeerIdIndex>(*merge);
  cache.update_all({area}, {direct}, {}, {}, {}, next);
  EXPECT_TRUE(cache.get_area_data(area.id).hidden_by_owner());
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", stale_reply}});
  EXPECT_TRUE(cache.get_area_data(area.id).hidden_by_owner());
  direct.peer_serves_data = true;
  merge = std::make_shared<PeerIdIndex>(*next);
  cache.update_all({area}, {direct}, {}, {}, {}, merge);
  EXPECT_FALSE(cache.get_area_data(area.id).hidden_by_owner());
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", PeerCollectionChanges::begin()}});
  EXPECT_TRUE(cache.get_area_data(area.id).peer_changes.additional_topics.empty());
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", live}});
  EXPECT_TRUE(cache.get_area_data(area.id).peer_changes.additional_topics.empty());
  auto delayed = cache.begin_peer_collection(merge);
  delayed.additional_topics = live.additional_topics;
  direct.routed_to = "two";
  cache.update_all({area}, {direct}, {}, {}, {}, std::make_shared<PeerIdIndex>(*merge));
  cache.observe_peer_collection(merge, group, PeerCollection::Data, {{"one", delayed}});
  EXPECT_TRUE(cache.get_area_data(area.id).peer_changes.additional_topics.empty());
}

TEST_F(OperationHandlersFixtureTest, InFlightOperationsSurviveOnlyEquivalentRefreshesInRequestOrder) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  auto index = std::make_shared<PeerIdIndex>();
  const MemberRef group{SovdEntityType::AREA, "vehicle"};
  const MemberRef member{SovdEntityType::APP, "brake"};
  const auto operations = PeerCollection::Operations;
  cache.update_all({}, {}, {}, {}, {}, index);
  auto earlier = cache.begin_peer_collection(index);
  earlier.qualified[member].insert("/old/reset");
  auto later = cache.begin_peer_collection(index);
  later.withdrawn[member].insert("/old/reset");
  auto next = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {}, {}, {}, next);
  cache.observe_peer_collection(index, group, operations, {{"owner", later}});
  const auto retained = cache.retained_peer_changes(next, group, operations, {});
  EXPECT_TRUE(retained.excludes(member, "/old/reset"));
  auto pending = cache.begin_peer_collection(next);
  pending.qualified = earlier.qualified;
  auto refreshed = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {}, {}, {}, {}, refreshed);
  cache.observe_peer_collection(index, group, operations, {{"owner", earlier}});
  EXPECT_TRUE(cache.retained_peer_changes(refreshed, group, operations, {}).qualified.empty());
  auto dropped = std::make_shared<PeerIdIndex>();
  dropped->peers["owner"].apps.dropped.insert("brake");
  cache.update_all({}, {}, {}, {}, {}, dropped);
  cache.observe_peer_collection(next, group, operations, {{"owner", pending}});
  EXPECT_TRUE(cache.retained_peer_changes(dropped, group, operations, {}).qualified.empty());
}

TEST_F(OperationHandlersFixtureTest, LocalPublisherDoesNotInheritTheRemoteSubscriberDirection) {
  using namespace ros2_medkit_gateway;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  App local;
  local.id = "speaker";
  local.topics.publishes = {"/alarm"};
  App peer;
  peer.id = "listener";
  peer.source = "peer:one";
  peer.topics.subscribes = {"/alarm"};
  Function group;
  group.id = "monitor";
  group.hosts = {local.id, peer.id};
  cache.update_all({}, {}, {local, peer}, {group});
  cache.update_topic_types({{"/alarm", "std_msgs/msg/String"}});
  handlers::DataHandlers data(*ctx_);
  auto request = make_request_with_match("/api/v1/functions/monitor/data", R"(/api/v1/functions/([^/]+)/data)");
  auto response = data.list_data(http::TypedRequest(request));
  ASSERT_TRUE(response.has_value());
  const auto & items = response->content.at("items");
  ASSERT_EQ(items.size(), 2u);
  EXPECT_EQ(items.at(0).at("id"), "/alarm");
  EXPECT_EQ(items.at(0).at("x-medkit").at("member_ids"), json::array({"speaker"}));
  EXPECT_EQ(items.at(0).at("x-medkit").at("ros2").at("direction"), "publish");
  EXPECT_EQ(items.at(1).at("id"), "listener:/alarm");
  EXPECT_EQ(items.at(1).at("x-medkit").at("ros2").at("direction"), "subscribe");
}

TEST_F(OperationHandlersFixtureTest, SameTopicOnSeparateGraphsKeepsEachMemberAddressable) {
  using namespace ros2_medkit_gateway;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  App left;
  left.id = "left";
  left.source = "peer:one";
  left.topics.subscribes = {"/alarm"};
  auto right = left;
  right.id = "right";
  Function group;
  group.id = "monitor";
  group.hosts = {left.id, right.id};
  handlers::DataHandlers data(*ctx_);
  auto request = make_request_with_match("/api/v1/functions/monitor/data", R"(/api/v1/functions/([^/]+)/data)");
  cache.update_all({}, {}, {left, right}, {group});
  auto same = data.list_data(http::TypedRequest(request));
  ASSERT_TRUE(same.has_value());
  ASSERT_EQ(same->content.at("items").size(), 1u);
  EXPECT_EQ(same->content.at("items").at(0).at("id"), "/alarm");
  right.source = "peer:two";
  cache.update_all({}, {}, {left, right}, {group});
  auto separate = data.list_data(http::TypedRequest(request));
  ASSERT_TRUE(separate.has_value());
  ASSERT_EQ(separate->content.at("items").size(), 2u);
  EXPECT_EQ(separate->content.at("items").at(0).at("id"), "left:/alarm");
  EXPECT_EQ(separate->content.at("items").at(1).at("id"), "right:/alarm");
}

TEST_F(OperationHandlersFixtureTest, HiddenSiblingKeepsRootPathAddressableWithoutSuggestingUnavailableIds) {
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  ros2_medkit_gateway::App app;
  app.id = "controller";
  app.services = {ServiceInfo{"reset", "/reset", "std_srvs/srv/Trigger", std::nullopt},
                  ServiceInfo{"reset", "/legacy/reset", "absent_pkg/srv/Reset", std::nullopt}};
  cache.update_all({}, {}, {app}, {});
  const std::string base = "/api/v1/apps/controller/operations";
  auto req = make_request_with_match(base, R"(/api/v1/apps/([^/]+)/operations)");
  auto list = handlers_->list_operations(http::TypedRequest(req));
  ASSERT_TRUE(list.has_value());
  ASSERT_EQ(list->items.size(), 1u);
  EXPECT_EQ(list->items.front().id, "/reset");
  auto exact = make_request_with_match(base + "//reset", R"(/api/v1/apps/([^/]+)/operations/(.+))");
  EXPECT_TRUE(handlers_->get_operation(http::TypedRequest(exact)).has_value());
  auto bare = make_request_with_match(base + "/reset", R"(/api/v1/apps/([^/]+)/operations/(.+))");
  auto ambiguous = handlers_->get_operation(http::TypedRequest(bare));
  ASSERT_FALSE(ambiguous.has_value());
  EXPECT_EQ(ambiguous.error().http_status, 400);
  EXPECT_EQ(ambiguous.error().params.at("operation_ids"), json::array({"/reset"}));
  EXPECT_EQ(ambiguous.error().params.at("ros2_paths"), json::array({"/reset"}));

  // Only the visible operation reached discovery, already addressed by path.
  app.source = "peer:owner";
  app.services.pop_back();
  app.peer_operation_paths.insert("/reset");
  ros2_medkit_gateway::Function function;
  function.id = "monitor";
  function.hosts = {app.id};
  cache.update_all({}, {}, {app}, {function});
  auto group =
      make_request_with_match("/api/v1/functions/monitor/operations", R"(/api/v1/functions/([^/]+)/operations)");
  auto grouped = handlers_->list_operations(http::TypedRequest(group));
  ASSERT_TRUE(grouped.has_value());
  ASSERT_EQ(grouped->items.size(), 1u);
  EXPECT_EQ(grouped->items.front().id, "controller:/reset");
  for (const auto & id : {std::string{"reset"}, std::string{"controller:reset"}}) {
    const auto path = "/api/v1/functions/monitor/operations/" + id;
    auto get_req = make_request_with_match(path, R"(/api/v1/functions/([^/]+)/operations/(.+))");
    auto get = handlers_->get_operation(http::TypedRequest(get_req));
    ASSERT_FALSE(get.has_value());
    EXPECT_EQ(get.error().http_status, 400);
    EXPECT_EQ(get.error().params.at("operation_ids"), json::array({"controller:/reset"}));
    auto post_req =
        make_request_with_match(path + "/executions", R"(/api/v1/functions/([^/]+)/operations/(.+)/executions)");
    auto post = handlers_->create_execution(http::TypedRequest(post_req), {});
    ASSERT_FALSE(post.has_value());
    EXPECT_EQ(post.error().http_status, 400);
    EXPECT_EQ(post.error().params.at("operation_ids"), get.error().params.at("operation_ids"));
  }
  auto usable = make_request_with_match("/api/v1/functions/monitor/operations/controller:/reset",
                                        R"(/api/v1/functions/([^/]+)/operations/(.+))");
  EXPECT_TRUE(handlers_->get_operation(http::TypedRequest(usable)).has_value());
}

TEST_F(OperationHandlersFixtureTest, StandaloneComponentPublishesOnlyUsableUnprefixedPaths) {
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  Component component;
  component.id = "ecu";
  component.services = {ServiceInfo{"calibrate", "/powertrain/engine/calibrate", "std_srvs/srv/Trigger", std::nullopt},
                        ServiceInfo{"calibrate", "/legacy/calibrate", "absent_pkg/srv/Calibrate", std::nullopt},
                        ServiceInfo{"start", "/engine/start", "std_srvs/srv/Trigger", std::nullopt}};
  component.actions = {ActionInfo{"start", "/engine/start", "absent_pkg/action/Start", std::nullopt}};
  cache.update_all({}, {component}, {}, {});
  const std::string base = "/api/v1/components/ecu/operations";
  auto req = make_request_with_match(base, R"(/api/v1/components/([^/]+)/operations)");
  auto list = handlers_->list_operations(http::TypedRequest(req));
  ASSERT_TRUE(list.has_value());
  ASSERT_EQ(list->items.size(), 1u);
  const auto & id = list->items.front().id;
  EXPECT_EQ(id, "powertrain/engine/calibrate");
  auto read = make_request_with_match(base + "/" + id, R"(/api/v1/components/([^/]+)/operations/(.+))");
  EXPECT_TRUE(handlers_->get_operation(http::TypedRequest(read)).has_value());
  auto run = make_request_with_match(base + "/" + id + "/executions",
                                     R"(/api/v1/components/([^/]+)/operations/(.+)/executions)");
  EXPECT_TRUE(handlers_->create_execution(http::TypedRequest(run), {}).has_value());
  for (const std::string name : {"calibrate", "start"}) {
    auto bare = make_request_with_match(base + "/" + name, R"(/api/v1/components/([^/]+)/operations/(.+))");
    auto ambiguous = handlers_->get_operation(http::TypedRequest(bare));
    ASSERT_FALSE(ambiguous.has_value());
    EXPECT_EQ(ambiguous.error().http_status, 400);
    EXPECT_EQ(ambiguous.error().params.at("operation_ids"), name == "start" ? json::array() : json::array({id}));
  }
}

TEST_F(OperationHandlersFixtureTest, SamePathServiceAndActionHaveNoUsableIdAfterTypeFiltering) {
  using namespace ros2_medkit_gateway::handlers;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  ros2_medkit_gateway::App app;
  app.id = "controller";
  for (bool supported_service : {true, false}) {
    const auto srv = supported_service ? "std_srvs/srv/Trigger" : "absent_pkg/srv/Start";
    const auto action = supported_service ? "absent_pkg/action/Start" : "example_interfaces/action/Fibonacci";
    app.services = {ServiceInfo{"start", "/engine/start", srv, std::nullopt}};
    app.actions = {ActionInfo{"start", "/engine/start", action, std::nullopt}};
    cache.update_all({}, {}, {app}, {});
    EXPECT_FALSE(has_capability(served_capabilities(SovdEntityType::APP, app.id, *ctx_), "operations"));
    const std::string base = "/api/v1/apps/controller/operations";
    auto req = make_request_with_match(base, R"(/api/v1/apps/([^/]+)/operations)");
    auto list = handlers_->list_operations(http::TypedRequest(req));
    ASSERT_TRUE(list.has_value());
    EXPECT_TRUE(list->items.empty());
    auto get_req = make_request_with_match(base + "/engine/start", R"(/api/v1/apps/([^/]+)/operations/(.+))");
    auto get = handlers_->get_operation(http::TypedRequest(get_req));
    ASSERT_FALSE(get.has_value());
    EXPECT_EQ(get.error().http_status, 400);
    EXPECT_TRUE(get.error().params.at("operation_ids").empty());
    EXPECT_TRUE(get.error().params.at("ros2_paths").empty());
  }
}

TEST_F(OperationHandlersFixtureTest, MissingLocalTypesAreNotAdvertisedButKeepTheirOwnError) {
  using namespace ros2_medkit_gateway::handlers;
  auto & cache = const_cast<ThreadSafeEntityCache &>(gateway_node_->get_thread_safe_cache());
  Component ecu;
  ecu.id = "ecu";
  ecu.name = "ECU";
  ecu.source = "manifest";
  ecu.services = {ServiceInfo{"reset", "/reset", "absent_pkg/srv/Reset", std::nullopt}};
  ecu.actions = {ActionInfo{"move", "/move", "example_interfaces/action/Absent", std::nullopt}};
  ecu.topics.publishes = {"/reading"};
  cache.update_all({}, {ecu}, {}, {});
  cache.update_topic_types({{"/reading", "absent_pkg/msg/Reading"}});

  const auto caps = served_capabilities(SovdEntityType::COMPONENT, ecu.id, *ctx_);
  EXPECT_FALSE(has_capability(caps, "operations"));
  EXPECT_FALSE(has_capability(caps, "data"));
  auto ops_req =
      make_request_with_match("/api/v1/components/ecu/operations", R"(/api/v1/components/([^/]+)/operations)");
  auto ops = handlers_->list_operations(http::TypedRequest(ops_req));
  ASSERT_TRUE(ops.has_value());
  EXPECT_TRUE(ops->items.empty());
  for (const auto & id : {std::string{"reset"}, std::string{"move"}}) {
    const auto path = "/api/v1/components/ecu/operations/" + id;
    auto detail_req = make_request_with_match(path, R"(/api/v1/components/([^/]+)/operations/([^/]+))");
    auto detail = handlers_->get_operation(http::TypedRequest(detail_req));
    ASSERT_FALSE(detail.has_value());
    EXPECT_EQ(detail.error().http_status, 404);
    EXPECT_EQ(detail.error().code, ros2_medkit_gateway::ERR_X_MEDKIT_ROS2_TYPE_INTROSPECTION_FAILED);

    auto exec_req =
        make_request_with_match(path + "/executions", R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
    auto execution = handlers_->create_execution(http::TypedRequest(exec_req), {});
    ASSERT_FALSE(execution.has_value());
    EXPECT_EQ(execution.error().http_status, 404);
    EXPECT_EQ(execution.error().code, detail.error().code);
    EXPECT_EQ(execution.error().params.at("type"),
              id == "reset" ? ecu.services.front().type : ecu.actions.front().type);
  }

  DataHandlers data(*ctx_);
  auto read_req =
      make_request_with_match("/api/v1/components/ecu/data/reading", R"(/api/v1/components/([^/]+)/data/(.+))");
  auto read = data.get_data_item(http::TypedRequest(read_req));
  ASSERT_FALSE(read.has_value());
  // This fixture has no sampling provider. Its 503 must win over the
  // cached type. The HTTP test exercises reads with a live provider.
  EXPECT_EQ(read.error().http_status, 503);
  EXPECT_EQ(read.error().code, ros2_medkit_gateway::ERR_SERVICE_UNAVAILABLE);

  // A single usable item brings back the link.
  ecu.services.push_back(ServiceInfo{"ping", "/ping", "std_srvs/srv/Trigger", std::nullopt});
  ecu.topics.publishes.push_back("/idle");
  cache.update_all({}, {ecu}, {}, {});
  cache.update_topic_types({{"/reading", "absent_pkg/msg/Reading"}, {"/idle", "std_msgs/msg/String"}});
  const auto mixed = served_capabilities(SovdEntityType::COMPONENT, ecu.id, *ctx_);
  EXPECT_TRUE(has_capability(mixed, "operations"));
  EXPECT_TRUE(has_capability(mixed, "data"));
  auto available = handlers_->list_operations(http::TypedRequest(ops_req));
  ASSERT_TRUE(available.has_value());
  ASSERT_EQ(available->items.size(), 1u);
  EXPECT_EQ(available->items.front().id, "ping");
  auto list_req = make_request_with_match("/api/v1/components/ecu/data", R"(/api/v1/components/([^/]+)/data)");
  auto list = data.list_data(http::TypedRequest(list_req));
  ASSERT_TRUE(list.has_value());
  ASSERT_EQ(list->content.at("items").size(), 1u);
  EXPECT_EQ(list->content.at("items").at(0).at("id"), "/idle");
}

TEST_F(OperationHandlersFixtureTest, ListOperationsUnknownEntityReturns404) {
  auto raw_req =
      make_request_with_match("/api/v1/components/unknown/operations", R"(/api/v1/components/([^/]+)/operations)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_operations(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_ENTITY_NOT_FOUND);
}

TEST_F(OperationHandlersFixtureTest, GetOperationReturnsActionMetadata) {
  auto raw_req = make_request_with_match("/api/v1/components/engine/operations/long_calibration",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_operation(typed);
  ASSERT_TRUE(result.has_value());
  const auto & detail = *result;
  EXPECT_EQ(detail.item.id, "long_calibration");
  EXPECT_TRUE(detail.item.asynchronous_execution);
  ASSERT_TRUE(detail.item.x_medkit.has_value());
  ASSERT_TRUE(detail.item.x_medkit->ros2.has_value());
  EXPECT_EQ(detail.item.x_medkit->ros2->kind, "action");
  EXPECT_EQ(detail.item.x_medkit->ros2->action, "/powertrain/engine/long_calibration");
}

TEST_F(OperationHandlersFixtureTest, GetOperationUnknownOperationReturns404) {
  auto raw_req = make_request_with_match("/api/v1/components/engine/operations/does_not_exist",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_operation(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_OPERATION_NOT_FOUND);
}

TEST_F(OperationHandlersFixtureTest, CreateExecutionOnServiceReturnsSynchronousResponse) {
  auto raw_req = make_request_with_match("/api/v1/components/engine/operations/calibrate/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);
  dto::ExecutionCreateRequest body;
  body.parameters = json::object();

  auto result = handlers_->create_execution(typed, body);
  ASSERT_TRUE(result.has_value());
  // Synchronous service -> OperationExecutionResult branch (200).
  const auto * sync_ptr = std::get_if<dto::OperationExecutionResult>(&result.value().first);
  ASSERT_NE(sync_ptr, nullptr);
  ASSERT_TRUE(sync_ptr->content.contains("parameters"));
  EXPECT_TRUE(sync_ptr->content["parameters"]["success"].get<bool>());
  EXPECT_EQ(sync_ptr->content["parameters"]["message"], "calibration complete");
}

TEST_F(OperationHandlersFixtureTest, ListExecutionsReturnsTrackedActionGoal) {
  const auto execution_id = create_action_execution();
  ASSERT_FALSE(execution_id.empty());

  auto raw_req = make_request_with_match("/api/v1/components/engine/operations/long_calibration/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_TRUE(result.has_value());
  const auto & collection = *result;
  ASSERT_EQ(collection.items.size(), 1u);
  EXPECT_EQ(collection.items[0].id, execution_id);
}

// The executions of an operation are addressed by the id that addresses the
// operation, so a member half has to select among same-named copies here just
// as it does on the execution itself.
TEST_F(OperationHandlersFixtureTest, ListExecutionsResolvesAQualifiedIdToItsMember) {
  const auto execution_id = create_action_execution();
  ASSERT_FALSE(execution_id.empty());

  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/engine:long_calibration/executions",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_TRUE(result.has_value()) << result.error().code << ": " << result.error().message;
  ASSERT_EQ(result->items.size(), 1u);
  EXPECT_EQ(result->items[0].id, execution_id);
}

// A collection that hands out an id its own item routes reject is worse than
// one that hides the execution: the client did everything right and still gets
// "not found". Reading the collection and following what it returned is the
// only way to catch that, so this asserts on the id the previous case listed
// rather than on one the test built itself.
// Parsing a member half proves only that the ADDRESSED entity aggregates. It
// does not prove the member named is one of ITS members, and an execution is
// not a global handle: reachable through the entity that started it, and
// through an aggregate that actually contains that entity, and nowhere else.
// Without the membership gate any aggregate could name someone else's owner
// and read, stop or cancel their execution from an unrelated URI.
TEST_F(OperationHandlersFixtureTest, AnUnrelatedAggregateCannotReachAnExecutionByNamingItsOwner) {
  const auto execution_id = create_action_execution();
  ASSERT_FALSE(execution_id.empty());

  // `chassis` aggregates `brakes`, never `engine`, but it does aggregate - so
  // the member half parses and only membership can refuse this.
  const std::string intruder = "/api/v1/areas/chassis/operations/engine:long_calibration/executions/" + execution_id;
  const char * pattern = R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions/([^/]+))";

  auto get_req = make_request_with_match(intruder, pattern);
  http::TypedRequest get_typed(get_req);
  auto fetched = handlers_->get_execution(get_typed);
  ASSERT_FALSE(fetched.has_value()) << "an unrelated aggregate read someone else's execution";
  EXPECT_EQ(fetched.error().http_status, 404);

  auto del_req = make_request_with_match(intruder, pattern);
  http::TypedRequest del_typed(del_req);
  auto cancelled = handlers_->cancel_execution(del_typed);
  ASSERT_FALSE(cancelled.has_value()) << "an unrelated aggregate cancelled someone else's execution";
  EXPECT_EQ(cancelled.error().http_status, 404);

  // And the execution is untouched: the refusal must not be a side effect of
  // having already killed it.
  auto owner_req =
      make_request_with_match("/api/v1/components/engine/operations/long_calibration/executions/" + execution_id,
                              R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions/([^/]+))");
  http::TypedRequest owner_typed(owner_req);
  EXPECT_TRUE(handlers_->get_execution(owner_typed).has_value()) << "the owner lost its own execution";
}

TEST_F(OperationHandlersFixtureTest, AQualifiedIdListedByTheCollectionAlsoResolvesOnTheItemRoutes) {
  const auto execution_id = create_action_execution();
  ASSERT_FALSE(execution_id.empty());

  auto list_req = make_request_with_match("/api/v1/areas/powertrain/operations/engine:long_calibration/executions",
                                          R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest list_typed(list_req);
  auto listed = handlers_->list_executions(list_typed);
  ASSERT_TRUE(listed.has_value()) << listed.error().code << ": " << listed.error().message;
  ASSERT_EQ(listed->items.size(), 1u);
  const std::string advertised_id = listed->items[0].id;

  auto item_req =
      make_request_with_match("/api/v1/areas/powertrain/operations/engine:long_calibration/executions/" + advertised_id,
                              R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions/([^/]+))");
  http::TypedRequest item_typed(item_req);

  auto fetched = handlers_->get_execution(item_typed);
  ASSERT_TRUE(fetched.has_value()) << "the collection advertised " << advertised_id << " but GET answered "
                                   << fetched.error().code << ": " << fetched.error().message;
  // `id` is only populated by the PUT response; the identity a GET carries is
  // the tracked goal, so that is what has to be the execution we followed.
  ASSERT_TRUE(fetched->x_medkit.has_value());
  EXPECT_EQ(fetched->x_medkit->goal_id, advertised_id);
}

// A service answers inside its own call, so it never leaves an execution
// behind. The collection is present and empty, which is the answer an id
// naming no operation must NOT get.
TEST_F(OperationHandlersFixtureTest, ListExecutionsOfAServiceIsAnEmptyCollection) {
  auto raw_req = make_request_with_match("/api/v1/components/engine/operations/calibrate/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_TRUE(result.has_value()) << result.error().code << ": " << result.error().message;
  EXPECT_TRUE(result->items.empty());
}

TEST_F(OperationHandlersFixtureTest, ListExecutionsUnknownOperationIsOperationNotFound) {
  auto raw_req = make_request_with_match("/api/v1/components/engine/operations/does_not_exist/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_OPERATION_NOT_FOUND);
}

TEST_F(OperationHandlersFixtureTest, ListExecutionsUnknownEntityIsEntityNotFound) {
  auto raw_req = make_request_with_match("/api/v1/components/no_such_entity/operations/calibrate/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_ENTITY_NOT_FOUND);
}

// The bare id names two operations, so it names neither collection of goals.
TEST_F(OperationHandlersFixtureTest, ListExecutionsRefusesAnAmbiguousBareId) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/calibrate/executions",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_INVALID_REQUEST);
  ASSERT_TRUE(result.error().params.contains("operation_ids"));
}

// A read that resolved this id would describe one of two operations and never
// say which, while running the same id is a 400. One id, one answer.
TEST_F(OperationHandlersFixtureTest, GetOperationRefusesAnAmbiguousBareId) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/calibrate",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_operation(typed);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_INVALID_REQUEST);
  ASSERT_TRUE(result.error().params.contains("operation_ids"));
  std::set<std::string> offered;
  for (const auto & id : result.error().params["operation_ids"]) {
    offered.insert(id.get<std::string>());
  }
  EXPECT_EQ(offered, (std::set<std::string>{"engine:calibrate", "gearbox:calibrate"}));
}

// The other half of the same rule, and the one every existing client depends
// on: an id its own provider carries once still reads.
TEST_F(OperationHandlersFixtureTest, GetOperationStillResolvesAnUnambiguousBareId) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/long_calibration",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_operation(typed);

  ASSERT_TRUE(result.has_value()) << result.error().code << ": " << result.error().message;
  EXPECT_EQ(result->item.id, "long_calibration");
  ASSERT_TRUE(result->item.x_medkit.has_value());
  ASSERT_TRUE(result->item.x_medkit->ros2.has_value());
  EXPECT_EQ(result->item.x_medkit->ros2->action, "/powertrain/engine/long_calibration");
}

TEST_F(OperationHandlersFixtureTest, ListExecutionsOnAPluginEntityIsAnEmptyCollection) {
  auto raw_req = make_request_with_match(std::string("/api/v1/components/") + MockOperationPlugin::kEntityId +
                                             "/operations/" + MockOperationPlugin::kOperationId + "/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_TRUE(result.has_value()) << result.error().code << ": " << result.error().message;
  EXPECT_TRUE(result->items.empty());
}

TEST_F(OperationHandlersFixtureTest, ListExecutionsOnAPluginEntityRefusesAnUnknownOperation) {
  auto raw_req = make_request_with_match(std::string("/api/v1/components/") + MockOperationPlugin::kEntityId +
                                             "/operations/does_not_exist/executions",
                                         R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_executions(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  // The plugin decided this, and the same code the plugin read route answers
  // with, so a caller cannot tell the two routes apart by the error alone.
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_PLUGIN_ERROR);
}

TEST_F(OperationHandlersFixtureTest, GetExecutionContainsStatusFields) {
  const auto execution_id = create_action_execution();
  ASSERT_FALSE(execution_id.empty());
  gateway_node_->get_operation_manager()->update_goal_feedback(execution_id, json{{"progress", 50}});

  auto raw_req =
      make_request_with_match("/api/v1/components/engine/operations/long_calibration/executions/" + execution_id,
                              R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_execution(typed);
  ASSERT_TRUE(result.has_value());
  const auto & exec = *result;
  EXPECT_EQ(exec.status, "running");
  ASSERT_TRUE(exec.capability.has_value());
  EXPECT_EQ(*exec.capability, "execute");
  ASSERT_TRUE(exec.parameters.has_value());
  EXPECT_EQ((*exec.parameters)["progress"], 50);
  ASSERT_TRUE(exec.x_medkit.has_value());
  EXPECT_EQ(exec.x_medkit->goal_id, execution_id);
  ASSERT_TRUE(exec.x_medkit->ros2.has_value());
  EXPECT_EQ(exec.x_medkit->ros2->action, "/powertrain/engine/long_calibration");
}

TEST_F(OperationHandlersFixtureTest, CancelExecutionUnknownIdReturns404) {
  auto raw_req = make_request_with_match(
      "/api/v1/components/engine/operations/long_calibration/executions/0123456789abcdef0123456789abcdef",
      R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->cancel_execution(typed);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_RESOURCE_NOT_FOUND);
}

// The POST executions route is registered for apps, components, areas and
// functions alike (rest_server.cpp entity-type loop), so a Location built
// from a hardcoded apps/components pair sends an areas or functions client
// into the components collection - and bypasses api_path() while doing it.
// Driven through the areas collection: create_execution validates that the
// route's entity type matches the resolved entity, so the request has to
// target a genuine non-component entity that owns the action.
// The created execution is a sub-resource of whatever collection the client
// POSTed to, so the Location must extend the request path.
TEST_F(OperationHandlersFixtureTest, CreateExecutionLocationExtendsTheRequestedCollectionPath) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/long_calibration/executions",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);
  const std::string & requested_path = typed.path();
  dto::ExecutionCreateRequest body;
  body.parameters = json{{"order", 6}};

  auto result = handlers_->create_execution(typed, body);

  ASSERT_TRUE(result.has_value()) << result.error().code << ": " << result.error().message;
  const auto * async_ptr = std::get_if<dto::ExecutionCreateAsync>(&result.value().first);
  ASSERT_NE(async_ptr, nullptr);

  const auto & headers = result.value().second.headers;
  auto location = std::find_if(headers.begin(), headers.end(), [](const auto & kv) {
    return kv.first == "Location";
  });
  ASSERT_NE(location, headers.end()) << "202 must carry a Location header";
  EXPECT_EQ(location->second, requested_path + "/" + async_ptr->id);
}

// Qualification follows ambiguity, so one collection must show both halves at
// once: the id two members share is qualified, the id only one member has is
// not. Asserting only the qualified half would pass a rule that renamed
// everything, which is what breaks every client sending the bare short name.
TEST_F(OperationHandlersFixtureTest, OnlyAnAmbiguousOperationIdIsQualified) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations", R"(/api/v1/areas/([^/]+)/operations)");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->list_operations(typed);
  ASSERT_TRUE(result.has_value());

  std::multiset<std::string> ids;
  for (const auto & item : result->items) {
    ids.insert(item.id);
  }
  EXPECT_EQ(ids.count("engine:calibrate"), 1u);
  EXPECT_EQ(ids.count("gearbox:calibrate"), 1u);
  EXPECT_EQ(ids.count("calibrate"), 0u) << "a bare id survived alongside the qualified ones";
  EXPECT_EQ(ids.count("long_calibration"), 1u) << "a single-provider id was qualified";
  EXPECT_EQ(ids.count("engine:long_calibration"), 0u);
}

// The bare id names two operations, so executing it would run whichever member
// was walked first and never say which.
TEST_F(OperationHandlersFixtureTest, CreateExecutionRefusesAnAmbiguousBareId) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/calibrate/executions",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);
  dto::ExecutionCreateRequest body;
  body.parameters = json::object();

  auto result = handlers_->create_execution(typed, body);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_INVALID_REQUEST);
  EXPECT_NE(result.error().message.find("member"), std::string::npos);
  ASSERT_TRUE(result.error().params.contains("member_ids"));
  EXPECT_EQ(result.error().params["member_ids"].size(), 2u);
}

// An id that names nothing is a miss, not an invitation to qualify a typo.
TEST_F(OperationHandlersFixtureTest, CreateExecutionUnknownBareIdIsNotFound) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/does_not_exist/executions",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+)/executions)");
  http::TypedRequest typed(raw_req);
  dto::ExecutionCreateRequest body;
  body.parameters = json::object();

  auto result = handlers_->create_execution(typed, body);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_OPERATION_NOT_FOUND);
}

// The member half has to name a member of THIS entity; a leaf that exists
// elsewhere in the tree is a miss, not a fallback to the first match.
TEST_F(OperationHandlersFixtureTest, GetOperationRejectsAnIdNamingAForeignMember) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/chassis:calibrate",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_operation(typed);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_RESOURCE_NOT_FOUND);
}

// A qualified id selects among the same-named copies, and the response echoes
// the id that was asked for so a caller can keep using it.
TEST_F(OperationHandlersFixtureTest, GetOperationResolvesAQualifiedIdToItsMember) {
  auto raw_req = make_request_with_match("/api/v1/areas/powertrain/operations/gearbox:calibrate",
                                         R"(/api/v1/areas/([^/]+)/operations/([^/]+))");
  http::TypedRequest typed(raw_req);

  auto result = handlers_->get_operation(typed);

  ASSERT_TRUE(result.has_value()) << result.error().code << ": " << result.error().message;
  EXPECT_EQ(result->item.id, "gearbox:calibrate");
  EXPECT_EQ(result->item.name, "calibrate");
  ASSERT_TRUE(result->item.x_medkit.has_value());
  ASSERT_TRUE(result->item.x_medkit->ros2.has_value());
  EXPECT_EQ(result->item.x_medkit->ros2->service, "/powertrain/gearbox/calibrate");
}

TEST_F(OperationHandlersFixtureTest, UpdateExecutionStopReturnsAcceptedAndLocation) {
  // The fixture server pushes one sequence element per 100 ms tick and succeeds
  // at the requested length, so the order sets how long the goal stays
  // cancellable: 20 finishes on its own in under two seconds, which a loaded or
  // instrumented runner can spend on the create plus the cancel round trip, and
  // the goal is then SUCCEEDED with nothing left to stop. 50 is the largest
  // order handle_goal accepts and buys about five seconds, which is the whole
  // point of asking for it - the assertions below are about an accepted stop,
  // not about how fast the machine is.
  const auto execution_id = create_action_execution(50);
  ASSERT_FALSE(execution_id.empty());

  auto raw_req =
      make_request_with_match("/api/v1/components/engine/operations/long_calibration/executions/" + execution_id,
                              R"(/api/v1/components/([^/]+)/operations/([^/]+)/executions/([^/]+))");
  http::TypedRequest typed(raw_req);
  dto::ExecutionUpdateRequest body;
  body.capability = "stop";

  auto result = handlers_->update_execution(typed, body);
  auto tracked = get_tracked_goal_or_fail(execution_id);
  ASSERT_TRUE(tracked.has_value());
  const auto & goal_info = *tracked;

  if (result.has_value()) {
    const auto & exec = result.value().first.value;
    const auto & att = result.value().second;
    // 202 is declared by the Accepted<> return type, not by a runtime override.
    EXPECT_EQ(http::dto_alternate_status<decltype(result.value().first)>::value, 202);
    EXPECT_FALSE(att.status_override.has_value());
    bool has_location = false;
    for (const auto & [k, v] : att.headers) {
      if (k == "Location") {
        EXPECT_EQ(v, "/api/v1/components/engine/operations/long_calibration/executions/" + execution_id);
        has_location = true;
      }
    }
    EXPECT_TRUE(has_location);
    ASSERT_TRUE(exec.id.has_value());
    EXPECT_EQ(*exec.id, execution_id);

    // An accepted stop promises the goal is on its way out: CANCELING while
    // the server winds down, CANCELED once it has. It never promises which of
    // the two the caller observes, and a server that cancels within the
    // round trip lands on CANCELED directly. What it does rule out is a goal
    // that is still running (ACCEPTED, EXECUTING) or one that completed
    // anyway (SUCCEEDED): those mean the stop did not take.
    EXPECT_TRUE(goal_info.status == ActionGoalStatus::CANCELING || goal_info.status == ActionGoalStatus::CANCELED)
        << "tracked status after an accepted stop: " << ros2_medkit_gateway::action_status_to_string(goal_info.status);

    // The body renders the status the handler read, which is at or before the
    // one read above - a goal only moves CANCELING -> CANCELED, never back. So
    // a goal still CANCELING here cannot have been CANCELED when the handler
    // looked, which pins the body exactly; a goal already CANCELED admits
    // either rendering.
    if (goal_info.status == ActionGoalStatus::CANCELING) {
      EXPECT_EQ(exec.status, "running");
    } else {
      EXPECT_TRUE(exec.status == "running" || exec.status == "failed") << "execution status in body: " << exec.status;
    }
  } else {
    // The fixture's action server always ACCEPTS cancels, so the only
    // realistic failure here is a lost/late CancelGoal response whose
    // timeout could not be reconciled against the status stream: 504 +
    // standard `not-responding` (issue #576). The old expectation asserted
    // ERR_VENDOR_ERROR, which the handler never produced - that constant
    // only ever existed on the wire after the renderer's remap.
    EXPECT_EQ(result.error().http_status, 504);
    EXPECT_EQ(result.error().code, ros2_medkit_gateway::ERR_NOT_RESPONDING);
  }
}

TEST(PeerCollectionTest, LocalOnlyReplyCannotWithdrawForwardedMembers) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  App app;
  app.id = "sensor";
  app.source = "peer:middle";
  app.declared_source = "peer:leaf";
  Component component;
  component.id = app.id;
  component.source = app.source;
  component.declared_source = "manifest";
  PeerObservations complete{{"middle", PeerCollectionChanges::begin()}};
  cache.update_all({}, {component}, {app}, {});
  const MemberRef sensor{SovdEntityType::APP, app.id};
  const MemberRef unit{SovdEntityType::COMPONENT, component.id};
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete), nullptr);
  EXPECT_EQ(handlers::owner_observation(cache, unit, complete), &complete.at("middle"));
  std::swap(app.declared_source, component.declared_source);
  cache.update_all({}, {component}, {app}, {});
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete), &complete.at("middle"));
  EXPECT_EQ(handlers::owner_observation(cache, unit, complete), nullptr);
}

TEST(PeerCollectionTest, MergedGroupingCannotWithdrawMembersOutsideThePeersGrouping) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  App app;
  app.id = "sensor";
  app.source = "peer:owner";
  app.peer_areas = {"child", "root"};
  app.peer_functions = {"status"};
  Area root;
  root.id = "root";
  Area other;
  other.id = "other";
  Function function;
  function.id = "status";
  cache.update_all({root, other}, {}, {app}, {function});
  PeerObservations complete{{"owner", PeerCollectionChanges::begin()}};
  const MemberRef sensor{SovdEntityType::APP, app.id};
  const MemberRef area{SovdEntityType::AREA, root.id};
  const MemberRef outside{SovdEntityType::AREA, other.id};
  const MemberRef check{SovdEntityType::FUNCTION, function.id};
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete, outside), nullptr);
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete, area), &complete.at("owner"));
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete, area, PeerCollection::Operations), nullptr);
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete, check), &complete.at("owner"));
  app.peer_functions.clear();
  cache.update_all({root, other}, {}, {app}, {function});
  EXPECT_EQ(handlers::owner_observation(cache, sensor, complete, check), nullptr);
}

TEST_F(OperationHandlersFixtureTest, UpdateExecutionMissingCapabilityReturns400AtFrameworkLevel) {
  // The framework's typed `put<TBody>` overload parses the body via
  // JsonReader<ExecutionUpdateRequest> before the handler is invoked; a body
  // missing the required `capability` field never reaches the handler. We
  // exercise that contract by trying to read the body directly and asserting
  // the read fails (same wire effect: 400 ERR_INVALID_REQUEST).
  json bad_body = json{{"parameters", {{"order", 8}}}};
  auto parsed = dto::JsonReader<dto::ExecutionUpdateRequest>::read(bad_body);
  EXPECT_FALSE(parsed.has_value());
}
