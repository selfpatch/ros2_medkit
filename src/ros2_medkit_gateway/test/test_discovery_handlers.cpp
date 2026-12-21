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

#include <httplib.h>
#include <nlohmann/json.hpp>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <regex>
#include <string>
#include <unistd.h>
#include <vector>

#include "null_gateway_services.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/handlers/discovery_handlers.hpp"
#include "ros2_medkit_gateway/dto/entities.hpp"
#include "ros2_medkit_gateway/dto/json_writer.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"
#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"
#include "typed_test_fixture.hpp"

using json = nlohmann::json;
using ros2_medkit_gateway::AuthConfig;
using ros2_medkit_gateway::CorsConfig;
using ros2_medkit_gateway::DiscoveryConfig;
using ros2_medkit_gateway::DiscoveryMode;
using ros2_medkit_gateway::ERR_ENTITY_NOT_FOUND;
using ros2_medkit_gateway::ERR_INVALID_PARAMETER;
using ros2_medkit_gateway::ERR_INVALID_REQUEST;
using ros2_medkit_gateway::GatewayNode;
using ros2_medkit_gateway::ThreadSafeEntityCache;
using ros2_medkit_gateway::TlsConfig;
using ros2_medkit_gateway::dto::JsonWriter;
using ros2_medkit_gateway::handlers::DiscoveryHandlers;
using ros2_medkit_gateway::handlers::HandlerContext;
using ros2_medkit_gateway::http::TypedRequest;

namespace dto = ros2_medkit_gateway::dto;

namespace {

const char * kManifestYaml = R"(
manifest_version: "1.0"
metadata:
  name: "discovery-handlers-test"
  version: "1.0.0"
areas:
  - id: "vehicle"
    name: "Vehicle"
  - id: "sensors"
    name: "Sensors"
    parent_area: "vehicle"
components:
  - id: "main_ecu"
    name: "Main ECU"
    namespace: "/vehicle"
    area: "vehicle"
    description: "Vehicle control unit"
    tags: ["compute", "control"]
    depends_on: ["lidar_unit", "ghost_component"]
    identity:
      manufacturer: "Acme Robotics"
      model: "ECU-9000"
      serial_number: "SN-MAIN-001"
      role: "controller"
      extra:
        slot: "1"
  - id: "lidar_unit"
    name: "Lidar Unit"
    namespace: "/sensors"
    area: "sensors"
    parent_component_id: "main_ecu"
    description: "Lidar aggregation"
    tags: ["sensor"]
  - id: ext_plc
    name: "External PLC"
    external: true
    identity:
      manufacturer: "Siemens"
      serial_number: "SN-1"
  - id: ext_sensor
    name: "External Sensor"
    parent_component_id: "main_ecu"
    external: true
    identity:
      manufacturer: "Bosch"
apps:
  - id: "planner"
    name: "Planner"
    is_located_on: "main_ecu"
    description: "Path planning"
  - id: "mapper"
    name: "Mapper"
    is_located_on: "lidar_unit"
    depends_on: ["planner", "ghost_app"]
  - id: "standalone"
    name: "Standalone"
    description: "Standalone app without a hosting component"
  - id: ext_app
    name: "External App"
    external: true
    is_located_on: ext_plc
functions:
  - id: "navigation"
    name: "Navigation"
    hosts: ["planner"]
  - id: "perception"
    name: "Perception"
    hosts: ["mapper"]
)";

// PR-403 commit 17: typed handlers take TypedRequest, which wraps an
// httplib::Request. The request's `matches` array is populated by
// std::regex_match before the wrapper is built so the typed handler's
// `path_param("1")` can return the first capture group exactly the way the
// production routing layer does. The shared helper lives in
// typed_test_fixture.hpp so other handler tests don't have to redefine it.
using ros2_medkit_gateway::test::make_typed_request;

std::string write_temp_manifest(const std::string & contents) {
  char path_template[] = "/tmp/ros2_medkit_discovery_handlers_XXXXXX.yaml";
  int fd = mkstemps(path_template, 5);
  if (fd < 0) {
    ADD_FAILURE() << "Failed to create temp manifest file: " << std::strerror(errno);
    return {};
  }
  close(fd);

  std::ofstream out(path_template);
  if (!out) {
    ADD_FAILURE() << "Failed to open temp manifest file for writing: " << path_template;
    std::remove(path_template);
    return {};
  }
  out << contents;
  if (!out.good()) {
    ADD_FAILURE() << "Failed to write manifest contents to: " << path_template;
    out.close();
    std::remove(path_template);
    return {};
  }
  out.close();
  return path_template;
}

// Convert a successful typed handler result to the JSON body the wire would
// see. Tests assert on the same json shape they did pre-migration via this
// helper instead of inspecting httplib::Response::body directly.
template <class T>
json body_json(const ros2_medkit_gateway::http::Result<T> & result) {
  EXPECT_TRUE(result.has_value());
  return JsonWriter<T>::write(result.value());
}

}  // namespace

class DiscoveryHandlersValidationTest : public ::testing::Test {
 protected:
  CorsConfig cors_{};
  AuthConfig auth_{};
  TlsConfig tls_{};
  HandlerContext ctx_{ros2_medkit_gateway::test_support::null_services(), cors_, auth_, tls_, nullptr};
  DiscoveryHandlers handlers_{ctx_};
};

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersValidationTest, GetAreaMissingMatchesReturns400) {
  // No path supplied -> regex_match runs over an empty path with no captures.
  // path_param("1") yields ERR_INVALID_REQUEST/400 (the legacy `req.matches.size() < 2`
  // branch). The new typed handler signals that via tl::unexpected with
  // status 400.
  httplib::Request req;
  TypedRequest typed_req(req);

  auto result = handlers_.get_area(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

class DiscoveryHandlersFixtureTest : public ::testing::Test {
 protected:
  static inline std::shared_ptr<GatewayNode> suite_node_;

  static void SetUpTestSuite() {
    std::vector<std::string> args = {"test_discovery_handlers", "--ros-args", "-p",
                                     "server.port:=0",          "-p",         "refresh_interval_ms:=60000"};
    std::vector<char *> argv;
    argv.reserve(args.size());
    for (auto & arg : args) {
      argv.push_back(arg.data());
    }

    rclcpp::init(static_cast<int>(argv.size()), argv.data());
    suite_node_ = std::make_shared<GatewayNode>();
    ASSERT_NE(suite_node_, nullptr);
  }

  static void TearDownTestSuite() {
    suite_node_.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {
    manifest_path_ = write_temp_manifest(kManifestYaml);
    ASSERT_FALSE(manifest_path_.empty());
    ASSERT_NE(suite_node_, nullptr);

    DiscoveryConfig config;
    config.mode = DiscoveryMode::MANIFEST_ONLY;
    config.manifest_path = manifest_path_;
    config.manifest_strict_validation = false;

    ASSERT_TRUE(suite_node_->get_discovery_manager()->initialize(config));

    auto areas = suite_node_->get_discovery_manager()->discover_areas();
    auto components = suite_node_->get_discovery_manager()->discover_components();
    auto apps = suite_node_->get_discovery_manager()->discover_apps();
    auto functions = suite_node_->get_discovery_manager()->discover_functions();

    ASSERT_EQ(apps.size(), 4u);
    apps[0].is_online = true;
    apps[0].bound_fqn = "/vehicle/main_ecu/planner";
    apps[1].bound_fqn = "/sensors/lidar_unit/mapper";

    auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
    cache.update_all(areas, components, apps, functions);

    ctx_ = std::make_unique<HandlerContext>(*suite_node_, cors_, auth_, tls_, nullptr);
    handlers_ = std::make_unique<DiscoveryHandlers>(*ctx_);
  }

  void TearDown() override {
    handlers_.reset();
    ctx_.reset();

    if (!manifest_path_.empty()) {
      std::remove(manifest_path_.c_str());
    }
  }

  CorsConfig cors_{};
  AuthConfig auth_{};
  TlsConfig tls_{};
  std::unique_ptr<HandlerContext> ctx_;
  std::unique_ptr<DiscoveryHandlers> handlers_;
  std::string manifest_path_;
};

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, ListAreasReturnsSeededItems) {
  httplib::Request req;
  TypedRequest typed_req(req);

  auto result = handlers_->get_areas(typed_req);
  ASSERT_TRUE(result.has_value());
  // "sensors" has parent_area "vehicle", so it's filtered from top-level list
  ASSERT_EQ(result->items.size(), 1u);
  EXPECT_EQ(result->items[0].id, "vehicle");
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersValidationTest, GetAreaInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/bad@id", R"(/api/v1/areas/([^/]+))");

  auto result = handlers_.get_area(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetAreaUnknownIdReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/unknown", R"(/api/v1/areas/([^/]+))");

  auto result = handlers_->get_area(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetAreaReturnsCapabilitiesAndLinks) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/vehicle", R"(/api/v1/areas/([^/]+))");

  auto result = handlers_->get_area(typed_req);
  auto body = body_json(result);
  EXPECT_EQ(body["components"], "/api/v1/areas/vehicle/components");
  EXPECT_EQ(body["contains"], "/api/v1/areas/vehicle/contains");
  EXPECT_EQ(body["_links"]["self"], "/api/v1/areas/vehicle");
  EXPECT_EQ(body["_links"]["collection"], "/api/v1/areas");
}

// @verifies REQ_INTEROP_006
TEST_F(DiscoveryHandlersFixtureTest, AreaComponentsReturnsMatchingComponentsOnly) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/sensors/components", R"(/api/v1/areas/([^/]+)/components)");

  auto result = handlers_->get_area_components(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "lidar_unit");
}

// @verifies REQ_INTEROP_006
TEST_F(DiscoveryHandlersValidationTest, AreaComponentsInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/bad@id/components", R"(/api/v1/areas/(.+)/components)");

  auto result = handlers_.get_area_components(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_006
TEST_F(DiscoveryHandlersFixtureTest, AreaComponentsUnknownAreaReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/unknown/components", R"(/api/v1/areas/([^/]+)/components)");

  auto result = handlers_->get_area_components(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_004
TEST_F(DiscoveryHandlersFixtureTest, GetSubareasReturnsChildAreas) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/vehicle/subareas", R"(/api/v1/areas/([^/]+)/subareas)");

  auto result = handlers_->get_subareas(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "sensors");
  EXPECT_EQ(body["_links"]["parent"], "/api/v1/areas/vehicle");
}

// @verifies REQ_INTEROP_004
TEST_F(DiscoveryHandlersValidationTest, GetSubareasInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/bad@id/subareas", R"(/api/v1/areas/(.+)/subareas)");

  auto result = handlers_.get_subareas(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_004
TEST_F(DiscoveryHandlersFixtureTest, GetSubareasUnknownAreaReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/unknown/subareas", R"(/api/v1/areas/([^/]+)/subareas)");

  auto result = handlers_->get_subareas(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_006
TEST_F(DiscoveryHandlersFixtureTest, GetContainsReturnsAreaComponents) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/vehicle/contains", R"(/api/v1/areas/([^/]+)/contains)");

  auto result = handlers_->get_area_contains(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 2u);
  EXPECT_EQ(body["items"][0]["id"], "main_ecu");
  EXPECT_EQ(body["items"][1]["id"], "lidar_unit");
  EXPECT_EQ(body["_links"]["area"], "/api/v1/areas/vehicle");
}

// @verifies REQ_INTEROP_006
TEST_F(DiscoveryHandlersValidationTest, GetContainsInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/bad@id/contains", R"(/api/v1/areas/(.+)/contains)");

  auto result = handlers_.get_area_contains(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_006
TEST_F(DiscoveryHandlersFixtureTest, GetContainsUnknownAreaReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/areas/unknown/contains", R"(/api/v1/areas/([^/]+)/contains)");

  auto result = handlers_->get_area_contains(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, ListComponentsReturnsMetadata) {
  httplib::Request req;
  TypedRequest typed_req(req);

  auto result = handlers_->get_components(typed_req);
  auto body = body_json(result);
  // lidar_unit has parent_component_id, so it's filtered from top-level list.
  ASSERT_EQ(body["items"].size(), 2u);
  // get_components() does not sort; find main_ecu by id rather than assuming order.
  const auto & items = body["items"];
  size_t main_ecu_idx = items.size();
  for (size_t i = 0; i < items.size(); ++i) {
    if (items[i]["id"] == "main_ecu") {
      main_ecu_idx = i;
      break;
    }
  }
  ASSERT_LT(main_ecu_idx, items.size()) << "main_ecu not found in /components list";
  const auto & main_ecu = items[main_ecu_idx];
  EXPECT_EQ(main_ecu["description"], "Vehicle control unit");
  EXPECT_EQ(main_ecu["x-medkit"]["source"], "manifest");
}

// @verifies REQ_INTEROP_003
// INV2: manifest-driven asset identity surfaces over SOVD with per-field
// provenance. The list handler emits x-medkit.identity for a component whose
// manifest declares an identity block.
TEST_F(DiscoveryHandlersFixtureTest, ListComponentsIncludesManifestIdentity) {
  httplib::Request req;
  TypedRequest typed_req(req);

  auto result = handlers_->get_components(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 2u);
  // get_components() does not sort; find main_ecu by id rather than assuming order.
  const auto & items = body["items"];
  size_t main_ecu_idx = items.size();
  for (size_t i = 0; i < items.size(); ++i) {
    if (items[i]["id"] == "main_ecu") {
      main_ecu_idx = i;
      break;
    }
  }
  ASSERT_LT(main_ecu_idx, items.size()) << "main_ecu not found in /components list";
  const auto & identity = items[main_ecu_idx]["x-medkit"]["identity"];
  // Typed fields serialize camelCase (AssetIdentity::to_json).
  EXPECT_EQ(identity["manufacturer"], "Acme Robotics");
  EXPECT_EQ(identity["model"], "ECU-9000");
  EXPECT_EQ(identity["serialNumber"], "SN-MAIN-001");
  EXPECT_EQ(identity["role"], "controller");
  EXPECT_EQ(identity["extra"]["slot"], "1");
  // Provenance keys use the internal snake_case field names.
  EXPECT_EQ(identity["_provenance"]["manufacturer"], "manifest");
  EXPECT_EQ(identity["_provenance"]["serial_number"], "manifest");
  EXPECT_EQ(identity["_provenance"]["extra.slot"], "manifest");
}

// @verifies REQ_INTEROP_003
// INV2: the same identity is present on the component detail endpoint.
TEST_F(DiscoveryHandlersFixtureTest, GetComponentIncludesManifestIdentity) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/main_ecu", R"(/api/v1/components/([^/]+))");

  auto result = handlers_->get_component(typed_req);
  auto body = body_json(result);
  const auto & identity = body["x-medkit"]["identity"];
  EXPECT_EQ(identity["manufacturer"], "Acme Robotics");
  EXPECT_EQ(identity["role"], "controller");
  EXPECT_EQ(identity["_provenance"]["model"], "manifest");
}

// @verifies REQ_INTEROP_003
// A component without a manifest identity block emits no x-medkit.identity.
TEST_F(DiscoveryHandlersFixtureTest, GetComponentWithoutIdentityOmitsField) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/lidar_unit", R"(/api/v1/components/([^/]+))");

  auto result = handlers_->get_component(typed_req);
  auto body = body_json(result);
  EXPECT_FALSE(body["x-medkit"].contains("identity"));
}

// @verifies REQ_INTEROP_003
// A manifest component explicitly marked `external: true` surfaces
// x-medkit.external on the wire (#516).
TEST_F(DiscoveryHandlersFixtureTest, GetComponentEmitsExternalOnWire) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/ext_plc", R"(/api/v1/components/([^/]+))");

  auto result = handlers_->get_component(typed_req);
  auto body = body_json(result);
  EXPECT_EQ(body["x-medkit"]["external"], true);
}

// @verifies REQ_INTEROP_003
// A ROS-native manifest component omits x-medkit.external entirely (absence
// means "not external", never emitted as an explicit `false`) (#516).
TEST_F(DiscoveryHandlersFixtureTest, GetComponentOmitsExternalForRosComponent) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/main_ecu", R"(/api/v1/components/([^/]+))");

  auto result = handlers_->get_component(typed_req);
  auto body = body_json(result);
  EXPECT_FALSE(body["x-medkit"].contains("external"));
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersValidationTest, GetComponentInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/bad/id", R"(/api/v1/components/(.+))");

  auto result = handlers_.get_component(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetComponentReturnsRelationshipsAndCapabilities) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/main_ecu", R"(/api/v1/components/([^/]+))");

  auto result = handlers_->get_component(typed_req);
  auto body = body_json(result);
  EXPECT_EQ(body["belongs-to"], "/api/v1/areas/vehicle");
  EXPECT_EQ(body["subcomponents"], "/api/v1/components/main_ecu/subcomponents");
  EXPECT_EQ(body["hosts"], "/api/v1/components/main_ecu/hosts");
  EXPECT_EQ(body["depends-on"], "/api/v1/components/main_ecu/depends-on");
  EXPECT_EQ(body["_links"]["area"], "/api/v1/areas/vehicle");
}

TEST_F(DiscoveryHandlersFixtureTest, PeerDirectionsBelongToTheAggregatedSnapshot) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  App local;
  local.id = "local";
  App peer;
  peer.id = "sensor";
  peer.source = "peer:owner";
  peer.topics.publishes = {"/p0"};
  for (int i = 0; i < 1000; ++i) {
    local.topics.publishes.push_back("/p" + std::to_string(i));
  }
  peer.topics.subscribes = local.topics.publishes;
  Function function;
  function.id = "monitor";
  function.hosts = {local.id, peer.id};
  cache.update_all({}, {}, {local, peer}, {function});
  const auto data = cache.get_entity_data(SovdEntityType::FUNCTION, function.id);
  cache.update_all({}, {}, {}, {});
  ASSERT_EQ(data.member_directions.size(), 2u);
  ASSERT_EQ(data.member_directions.at(peer.id).size(), 1000u);
  ASSERT_EQ(data.member_directions.at(local.id).size(), 1000u);
  for (const auto & topic : local.topics.publishes) {
    const auto owners = handlers::topic_owners(data, topic);
    EXPECT_TRUE(owners.local);
    EXPECT_EQ(owners.peers, std::vector<std::string>{peer.id});
    EXPECT_EQ(handlers::member_topic_direction(data, peer.id, topic), topic == "/p0" ? "both" : "subscribe");
  }
  EXPECT_TRUE(handlers::member_topic_direction(data, peer.id, "/missing").empty());
}

TEST_F(DiscoveryHandlersFixtureTest, SharedNextHopDoesNotMergeForwardedTopicsIntoThePeersGraph) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  App publisher;
  publisher.id = "sensor";
  publisher.source = "peer:middle";
  publisher.topics.publishes = {"/alarm"};
  App subscriber;
  subscriber.id = "monitor";
  subscriber.source = publisher.source;
  subscriber.declared_source = "peer:leaf";
  subscriber.topics.subscribes = {"/alarm", "/unique"};
  Function group;
  group.id = "status";
  group.hosts = {publisher.id, subscriber.id};
  cache.update_all({}, {}, {publisher, subscriber}, {group});
  const auto data = cache.get_function_data(group.id);
  const auto shared = handlers::topic_owners(data, "/alarm");
  EXPECT_FALSE(shared.local);
  EXPECT_TRUE(shared.multiple_peers);
  EXPECT_EQ(shared.peers.size(), 2u);
  EXPECT_EQ(handlers::member_topic_direction(data, publisher.id, "/alarm"), "publish");
  EXPECT_EQ(handlers::member_topic_direction(data, subscriber.id, "/alarm"), "subscribe");
  EXPECT_FALSE(handlers::topic_owners(data, "/unique").multiple_peers);

  publisher.declared_source = subscriber.declared_source;
  cache.update_all({}, {}, {publisher, subscriber}, {group});
  EXPECT_FALSE(handlers::topic_owners(cache.get_function_data(group.id), "/alarm").multiple_peers);
  subscriber.declared_source = "peer:another_leaf";
  cache.update_all({}, {}, {publisher, subscriber}, {group});
  EXPECT_TRUE(handlers::topic_owners(cache.get_function_data(group.id), "/alarm").multiple_peers);
  subscriber.declared_source = "manifest";
  publisher.declared_source = "runtime";
  cache.update_all({}, {}, {publisher, subscriber}, {group});
  EXPECT_FALSE(handlers::topic_owners(cache.get_function_data(group.id), "/alarm").multiple_peers);
}

TEST_F(DiscoveryHandlersFixtureTest, NewPeerTopicsDoNotFallThroughToTheLocalGraph) {
  using namespace ros2_medkit_gateway;
  AggregatedData data;
  data.peer_sources["sensor"] = "peer:first";
  data.area_component_peers["ecu"] = "second";
  data.peer_changes.additional_topics["sensor"]["/alarm"] = "publish";
  const auto single = handlers::topic_owners(data, "/alarm");
  EXPECT_FALSE(single.local);
  EXPECT_FALSE(single.multiple_peers);
  EXPECT_EQ(single.peers, std::vector<std::string>{"sensor"});
  data.peer_changes.additional_topics["ecu"]["/alarm"] = "subscribe";
  const auto shared = handlers::topic_owners(data, "/alarm");
  EXPECT_FALSE(shared.local);
  EXPECT_TRUE(shared.multiple_peers);
  EXPECT_EQ(shared.peers.size(), 2u);
  EXPECT_TRUE(handlers::topic_owners(data, "/unknown").local);
  data.owners_by_topic["/alarm"] = {"sensor"};
  data.peer_changes.additional_topics.erase("sensor");
  const auto staggered = handlers::topic_owners(data, "/alarm");
  EXPECT_FALSE(staggered.local);
  EXPECT_TRUE(staggered.multiple_peers);
  EXPECT_EQ(staggered.peers, (std::vector<std::string>{"sensor", "ecu"}));
}

TEST_F(DiscoveryHandlersFixtureTest, WithdrawingOnlyReaderRemovesWriteMethodFromSharedTopic) {
  using namespace ros2_medkit_gateway;
  AggregatedData data;
  const TopicData topic{"/alarm", "std_msgs/msg/Bool", "both"};
  data.record_member_direction("sensor", topic.name, "publish");
  data.record_member_direction("monitor", topic.name, "subscribe");
  data.record_member_direction("backup", topic.name, "publish");
  EXPECT_EQ(handlers::remaining_topic_direction(data, {"sensor", "monitor"}, topic.name), "both");
  EXPECT_EQ(handlers::remaining_topic_direction(data, {"sensor", "backup"}, topic.name), "publish");
  EXPECT_EQ(handlers::remaining_topic_direction(data, {"monitor"}, topic.name), "subscribe");
  data.peer_changes.additional_topics["backup"][topic.name] = "subscribe";
  EXPECT_EQ(handlers::remaining_topic_direction(data, {"sensor", "backup"}, topic.name), "both");
}

TEST_F(DiscoveryHandlersFixtureTest, JoinedPeerCannotGiveTheOriginalPublisherAWriteMethod) {
  using namespace ros2_medkit_gateway;
  AggregatedData data;
  const TopicData topic{"/alarm", "std_msgs/msg/Bool", "publish"};
  data.peer_sources["sensor"] = "peer:owner";
  data.member_directions["sensor"][topic.name] = topic.direction;
  data.owners_by_topic[topic.name] = {"sensor"};
  data.peer_changes.bare_topics[topic.name] = {"both", {"sensor", "monitor"}, true};

  const auto owners = handlers::topic_owners(data, topic.name);
  EXPECT_FALSE(owners.local);
  EXPECT_EQ(owners.peers, (std::vector<std::string>{"sensor", "monitor"}));
  EXPECT_EQ(data.bare_direction(topic), "both");
  EXPECT_EQ(handlers::member_topic_direction(data, "sensor", topic.name), "publish");
  EXPECT_TRUE(handlers::member_topic_direction(data, "monitor", topic.name).empty());
  // A peer can change one member's role while the merged role stays "both".
  data.member_directions["sensor"][topic.name] = "subscribe";
  data.peer_changes.additional_topics["sensor"][topic.name] = "publish";
  data.member_directions["monitor"][topic.name] = "subscribe";
  EXPECT_EQ(handlers::member_topic_direction(data, "sensor", topic.name), "publish");
  EXPECT_EQ(handlers::member_topic_direction(data, "monitor", topic.name), "subscribe");
  EXPECT_EQ(data.bare_direction(topic), "both");
}

TEST_F(DiscoveryHandlersFixtureTest, OnlyRoutedComponentsInheritPeerCollectionLinks) {
  using ros2_medkit_gateway::SovdEntityType;
  using ros2_medkit_gateway::handlers::has_capability;
  using ros2_medkit_gateway::handlers::served_capabilities;
  ThreadSafeEntityCache cache;
  ros2_medkit_gateway::Component comp;
  comp.id = "shared";
  comp.contributors = {"local", "peer:owner"};
  comp.routed_to = "owner";
  comp.topics.publishes = {"/reading"};
  comp.services = {ros2_medkit_gateway::ServiceInfo{"reset", "/reset", "absent_pkg/srv/Reset", std::nullopt}};
  const auto capabilities = [&]() {
    cache.update_all({}, {comp}, {}, {});
    cache.update_topic_types({{"/reading", "absent_pkg/msg/Reading"}});
    return served_capabilities(SovdEntityType::COMPONENT, comp.id, *ctx_, cache);
  };

  // An older peer may supply no capability list at all. The aggregator's
  // inability to load its own types says nothing about the owner's types.
  auto caps = capabilities();
  EXPECT_TRUE(has_capability(caps, "data"));
  EXPECT_TRUE(has_capability(caps, "operations"));

  comp.topics.publishes.clear();
  comp.peer_serves_data = false;
  comp.peer_serves_operations = true;
  caps = capabilities();
  EXPECT_FALSE(has_capability(caps, "data"));
  EXPECT_TRUE(has_capability(caps, "operations"));

  // OpenAPI has a more recent response from the serving gateway.
  const std::vector<std::string> live{"data"};
  caps = served_capabilities(SovdEntityType::COMPONENT, comp.id, *ctx_, cache, nullptr, {}, false, &live);
  EXPECT_TRUE(has_capability(caps, "data"));
  EXPECT_FALSE(has_capability(caps, "operations"));

  // Hierarchical parents are served here, regardless of the peer's links.
  comp.routed_to.clear();
  caps = capabilities();
  EXPECT_TRUE(has_capability(caps, "data"));
  EXPECT_FALSE(has_capability(caps, "operations"));
}

TEST_F(DiscoveryHandlersFixtureTest, LocallyServedPeerParentHonorsTheLastCompleteWithdrawal) {
  using namespace ros2_medkit_gateway;
  ThreadSafeEntityCache cache;
  Component parent;
  parent.id = "parent";
  parent.source = "peer:owner";
  Component child;
  child.id = "child";
  child.parent_component_id = parent.id;
  App app;
  app.source = parent.source;
  app.id = "sensor";
  app.component_id = parent.id;
  app.topics.publishes = {"/alarm"};
  app.services = {{"reset", "/reset", "peer_only/srv/Reset", std::nullopt}};
  const auto merge = std::make_shared<PeerIdIndex>();
  cache.update_all({}, {parent, child}, {app}, {}, {}, merge);
  const MemberRef target{SovdEntityType::COMPONENT, parent.id};
  const MemberRef owner{SovdEntityType::APP, app.id};
  const auto check = [&](bool expected) {
    auto caps = handlers::served_capabilities(target.type, target.id, *ctx_, cache);
    EXPECT_EQ(handlers::has_capability(caps, "data"), expected);
    EXPECT_EQ(handlers::has_capability(caps, "operations"), expected);
  };
  check(true);
  auto topics = PeerCollectionChanges::begin();
  topics.withdrawn[owner].insert("/alarm");
  auto operations = PeerCollectionChanges::begin();
  operations.withdrawn[owner].insert("/reset");
  cache.observe_peer_collection(merge, target, PeerCollection::Data, {{"owner", topics}});
  cache.observe_peer_collection(merge, target, PeerCollection::Operations, {{"owner", operations}});
  check(false);
  for (auto collection : {PeerCollection::Data, PeerCollection::Operations}) {
    cache.observe_peer_collection(merge, target, collection, {});
  }
  check(false);
  for (auto collection : {PeerCollection::Data, PeerCollection::Operations}) {
    cache.observe_peer_collection(merge, target, collection, {{"owner", PeerCollectionChanges::begin()}});
  }
  check(true);

  // A refresh can remove the filtered paths from discovery entirely.
  parent.contributors = {parent.source};
  parent.peer_serves_data = false;
  parent.peer_serves_operations = false;
  cache.update_all({}, {parent, child}, {}, {}, {}, std::make_shared<PeerIdIndex>());
  check(false);
  cache.update_all({}, {parent, child}, {app}, {}, {}, std::make_shared<PeerIdIndex>());
  check(true);
  parent.contributors.push_back("local");
  cache.update_all({}, {parent, child}, {}, {}, {}, std::make_shared<PeerIdIndex>());
  check(true);
  parent.contributors = {parent.source};
  parent.peer_serves_data.reset();
  parent.peer_serves_operations.reset();
  cache.update_all({}, {parent, child}, {}, {}, {}, std::make_shared<PeerIdIndex>());
  check(true);
}

// @verifies REQ_INTEROP_005
TEST_F(DiscoveryHandlersFixtureTest, GetSubcomponentsReturnsChildren) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/main_ecu/subcomponents",
                                      R"(/api/v1/components/([^/]+)/subcomponents)");

  auto result = handlers_->get_subcomponents(typed_req);
  auto body = body_json(result);
  // main_ecu has two subcomponents: lidar_unit (ROS) and ext_sensor (external).
  ASSERT_EQ(body["items"].size(), 2u);
  bool has_lidar = false;
  bool has_ext_sensor = false;
  for (const auto & item : body["items"]) {
    if (item["id"] == "lidar_unit") {
      has_lidar = true;
    }
    if (item["id"] == "ext_sensor") {
      has_ext_sensor = true;
    }
  }
  EXPECT_TRUE(has_lidar);
  EXPECT_TRUE(has_ext_sensor);
}

// A device Component browsed via a relationship/sub-collection route must still
// read as external (the "absence == not external" invariant), so the external
// subcomponent carries x-medkit.external while the plain ROS one does not.
TEST_F(DiscoveryHandlersFixtureTest, SubcomponentsEmitExternalForExternalChild) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/main_ecu/subcomponents",
                                      R"(/api/v1/components/([^/]+)/subcomponents)");

  auto result = handlers_->get_subcomponents(typed_req);
  auto body = body_json(result);
  const auto & items = body["items"];
  size_t ext_idx = items.size();
  size_t lidar_idx = items.size();
  for (size_t i = 0; i < items.size(); ++i) {
    if (items[i]["id"] == "ext_sensor") {
      ext_idx = i;
    }
    if (items[i]["id"] == "lidar_unit") {
      lidar_idx = i;
    }
  }
  ASSERT_LT(ext_idx, items.size()) << "ext_sensor not found in subcomponents";
  ASSERT_LT(lidar_idx, items.size()) << "lidar_unit not found in subcomponents";
  EXPECT_EQ(items[ext_idx]["x-medkit"]["external"], true);
  EXPECT_FALSE(items[lidar_idx]["x-medkit"].contains("external"));
}

// The hosts (App) projection must also carry x-medkit.external: ext_plc hosts
// the external app ext_app, so a consumer browsing hosts sees the classification.
TEST_F(DiscoveryHandlersFixtureTest, ComponentHostsEmitExternalForExternalApp) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/ext_plc/hosts", R"(/api/v1/components/([^/]+)/hosts)");

  auto result = handlers_->get_component_hosts(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "ext_app");
  EXPECT_EQ(body["items"][0]["x-medkit"]["external"], true);
}

// @verifies REQ_INTEROP_005
TEST_F(DiscoveryHandlersValidationTest, GetSubcomponentsInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/components/bad/id/subcomponents", R"(/api/v1/components/(.+)/subcomponents)");

  auto result = handlers_.get_subcomponents(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_005
TEST_F(DiscoveryHandlersFixtureTest, GetSubcomponentsUnknownComponentReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/unknown/subcomponents",
                                      R"(/api/v1/components/([^/]+)/subcomponents)");

  auto result = handlers_->get_subcomponents(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_007
TEST_F(DiscoveryHandlersFixtureTest, GetHostsReturnsHostedApps) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/main_ecu/hosts", R"(/api/v1/components/([^/]+)/hosts)");

  auto result = handlers_->get_component_hosts(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "planner");
  EXPECT_EQ(body["items"][0]["x-medkit"]["source"], "manifest");
  // Reads from cache where planner app has is_online=true (set in SetUp)
  EXPECT_EQ(body["items"][0]["x-medkit"]["is_online"], true);
}

// @verifies REQ_INTEROP_007
TEST_F(DiscoveryHandlersValidationTest, GetHostsInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/bad/id/hosts", R"(/api/v1/components/(.+)/hosts)");

  auto result = handlers_.get_component_hosts(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_007
TEST_F(DiscoveryHandlersFixtureTest, GetHostsUnknownComponentReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/components/unknown/hosts", R"(/api/v1/components/([^/]+)/hosts)");

  auto result = handlers_->get_component_hosts(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_008
TEST_F(DiscoveryHandlersFixtureTest, ComponentDependsOnReturnsResolvedAndMissingDependencies) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/components/main_ecu/depends-on", R"(/api/v1/components/([^/]+)/depends-on)");

  auto result = handlers_->get_component_depends_on(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 2u);
  EXPECT_EQ(body["items"][0]["id"], "lidar_unit");
  EXPECT_EQ(body["items"][1]["id"], "ghost_component");
  EXPECT_EQ(body["items"][1]["x-medkit"]["missing"], true);
}

// @verifies REQ_INTEROP_008
TEST_F(DiscoveryHandlersValidationTest, ComponentDependsOnInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/components/bad/id/depends-on", R"(/api/v1/components/(.+)/depends-on)");

  auto result = handlers_.get_component_depends_on(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_008
TEST_F(DiscoveryHandlersFixtureTest, ComponentDependsOnUnknownComponentReturns404) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/components/unknown/depends-on", R"(/api/v1/components/([^/]+)/depends-on)");

  auto result = handlers_->get_component_depends_on(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersValidationTest, GetAppInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/bad/id", R"(/api/v1/apps/(.+))");

  auto result = handlers_.get_app(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, ListAppsReturnsSeededMetadata) {
  httplib::Request req;
  TypedRequest typed_req(req);

  auto result = handlers_->get_apps(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 4u);
  EXPECT_EQ(body["items"][0]["id"], "planner");
  EXPECT_EQ(body["items"][0]["x-medkit"]["component_id"], "main_ecu");
  EXPECT_EQ(body["items"][0]["x-medkit"]["is_online"], true);
  EXPECT_EQ(body["items"][0]["x-medkit"]["ros2"]["node"], "/vehicle/main_ecu/planner");
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetAppUnknownIdReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/unknown", R"(/api/v1/apps/([^/]+))");

  auto result = handlers_->get_app(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_003
// A manifest app explicitly marked `external: true` surfaces
// x-medkit.external on the wire (#516).
TEST_F(DiscoveryHandlersFixtureTest, GetAppEmitsExternalOnWire) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/ext_app", R"(/api/v1/apps/([^/]+))");

  auto result = handlers_->get_app(typed_req);
  auto body = body_json(result);
  EXPECT_EQ(body["x-medkit"]["external"], true);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetAppReturnsLinksAndCapabilities) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/mapper", R"(/api/v1/apps/([^/]+))");

  auto result = handlers_->get_app(typed_req);
  auto body = body_json(result);
  EXPECT_EQ(body["is-located-on"], "/api/v1/components/lidar_unit");
  EXPECT_EQ(body["belongs-to"], "/api/v1/apps/mapper/belongs-to");
  EXPECT_EQ(body["depends-on"], "/api/v1/apps/mapper/depends-on");
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/mapper");
  EXPECT_EQ(body["_links"]["is-located-on"], "/api/v1/components/lidar_unit");
  EXPECT_EQ(body["_links"]["belongs-to"], "/api/v1/apps/mapper/belongs-to");
  EXPECT_EQ(body["_links"]["depends-on"][0], "/api/v1/apps/planner");
  EXPECT_EQ(body["_links"]["depends-on"][1], "/api/v1/apps/ghost_app");
  EXPECT_EQ(body["x-medkit"]["source"], "manifest");
  EXPECT_EQ(body["x-medkit"]["is_online"], false);
}

// @verifies REQ_INTEROP_105
TEST_F(DiscoveryHandlersFixtureTest, AppIsLocatedOnReturnsParentComponent) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/apps/mapper/is-located-on", R"(/api/v1/apps/([^/]+)/is-located-on)");

  auto result = handlers_->get_app_is_located_on(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "lidar_unit");
  EXPECT_EQ(body["items"][0]["name"], "Lidar Unit");
  EXPECT_EQ(body["items"][0]["href"], "/api/v1/components/lidar_unit");
  EXPECT_EQ(body["x-medkit"]["total_count"], 1u);
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/mapper/is-located-on");
  EXPECT_EQ(body["_links"]["app"], "/api/v1/apps/mapper");
}

// @verifies REQ_INTEROP_105
TEST_F(DiscoveryHandlersFixtureTest, AppIsLocatedOnReturnsEmptyWhenAppHasNoComponent) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/apps/standalone/is-located-on", R"(/api/v1/apps/([^/]+)/is-located-on)");

  auto result = handlers_->get_app_is_located_on(typed_req);
  auto body = body_json(result);
  ASSERT_TRUE(body["items"].empty());
  EXPECT_EQ(body["x-medkit"]["total_count"], 0u);
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/standalone/is-located-on");
  EXPECT_EQ(body["_links"]["app"], "/api/v1/apps/standalone");
}

// @verifies REQ_INTEROP_105
TEST_F(DiscoveryHandlersFixtureTest, AppIsLocatedOnReturnsMissingItemWhenHostComponentUnresolved) {
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  auto apps = cache.get_apps();
  ASSERT_FALSE(apps.empty());

  bool updated = false;
  for (auto & app : apps) {
    if (app.id == "mapper") {
      app.component_id = "ghost_component";
      updated = true;
      break;
    }
  }
  ASSERT_TRUE(updated);
  cache.update_apps(apps);

  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/apps/mapper/is-located-on", R"(/api/v1/apps/([^/]+)/is-located-on)");

  auto result = handlers_->get_app_is_located_on(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "ghost_component");
  EXPECT_EQ(body["items"][0]["name"], "ghost_component");
  EXPECT_EQ(body["items"][0]["href"], "/api/v1/components/ghost_component");
  EXPECT_EQ(body["items"][0]["x-medkit"]["missing"], true);
}

// @verifies REQ_INTEROP_105
TEST_F(DiscoveryHandlersValidationTest, AppIsLocatedOnInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/bad/id/is-located-on", R"(/api/v1/apps/(.+)/is-located-on)");

  auto result = handlers_.get_app_is_located_on(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_105
TEST_F(DiscoveryHandlersFixtureTest, AppIsLocatedOnUnknownAppReturns404) {
  httplib::Request req;
  auto typed_req =
      make_typed_request(req, "/api/v1/apps/unknown/is-located-on", R"(/api/v1/apps/([^/]+)/is-located-on)");

  auto result = handlers_->get_app_is_located_on(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersFixtureTest, AppBelongsToReturnsParentArea) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/mapper/belongs-to", R"(/api/v1/apps/([^/]+)/belongs-to)");

  auto result = handlers_->get_app_belongs_to(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "sensors");
  EXPECT_EQ(body["items"][0]["name"], "Sensors");
  EXPECT_EQ(body["items"][0]["href"], "/api/v1/areas/sensors");
  EXPECT_EQ(body["x-medkit"]["total_count"], 1u);
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/mapper/belongs-to");
  EXPECT_EQ(body["_links"]["app"], "/api/v1/apps/mapper");
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersFixtureTest, AppBelongsToReturnsEmptyWhenAppHasNoComponent) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/standalone/belongs-to", R"(/api/v1/apps/([^/]+)/belongs-to)");

  auto result = handlers_->get_app_belongs_to(typed_req);
  auto body = body_json(result);
  ASSERT_TRUE(body["items"].empty());
  EXPECT_EQ(body["x-medkit"]["total_count"], 0u);
  EXPECT_EQ(body["_links"]["self"], "/api/v1/apps/standalone/belongs-to");
  EXPECT_EQ(body["_links"]["app"], "/api/v1/apps/standalone");
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersFixtureTest, AppBelongsToReturnsMissingItemWhenParentComponentUnresolved) {
  // Mirror of AppIsLocatedOnReturnsMissingItemWhenHostComponentUnresolved: surface a broken
  // parent reference instead of silently returning items=[]. Lets HATEOAS clients tell
  // 'app has no parent area' from 'manifest broken, component gone'.
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  auto apps = cache.get_apps();
  ASSERT_FALSE(apps.empty());

  bool updated = false;
  for (auto & app : apps) {
    if (app.id == "mapper") {
      app.component_id = "ghost_component";
      updated = true;
      break;
    }
  }
  ASSERT_TRUE(updated);
  cache.update_apps(apps);

  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/mapper/belongs-to", R"(/api/v1/apps/([^/]+)/belongs-to)");

  auto result = handlers_->get_app_belongs_to(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["x-medkit"]["missing"], true);
  EXPECT_EQ(body["items"][0]["x-medkit"]["unresolved_component"], "ghost_component");
  EXPECT_EQ(body["items"][0]["href"], "");
  EXPECT_EQ(body["x-medkit"]["total_count"], 1u);
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersFixtureTest, AppBelongsToReturnsEmptyWhenComponentHasNoArea) {
  // Strip the parent component's area assignment so the chain App->Component->Area breaks.
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  auto components = cache.get_components();
  bool updated = false;
  for (auto & comp : components) {
    if (comp.id == "lidar_unit") {
      comp.area.clear();
      updated = true;
      break;
    }
  }
  ASSERT_TRUE(updated);
  cache.update_components(components);

  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/mapper/belongs-to", R"(/api/v1/apps/([^/]+)/belongs-to)");

  auto result = handlers_->get_app_belongs_to(typed_req);
  auto body = body_json(result);
  ASSERT_TRUE(body["items"].empty());
  EXPECT_EQ(body["x-medkit"]["total_count"], 0u);
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersFixtureTest, AppBelongsToReturnsMissingItemWhenAreaUnresolved) {
  // Reassign the parent component to an area id that does not exist in the catalogue.
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  auto components = cache.get_components();
  bool updated = false;
  for (auto & comp : components) {
    if (comp.id == "lidar_unit") {
      comp.area = "ghost_area";
      updated = true;
      break;
    }
  }
  ASSERT_TRUE(updated);
  cache.update_components(components);

  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/mapper/belongs-to", R"(/api/v1/apps/([^/]+)/belongs-to)");

  auto result = handlers_->get_app_belongs_to(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "ghost_area");
  EXPECT_EQ(body["items"][0]["name"], "ghost_area");
  EXPECT_EQ(body["items"][0]["href"], "/api/v1/areas/ghost_area");
  EXPECT_EQ(body["items"][0]["x-medkit"]["missing"], true);
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersValidationTest, AppBelongsToInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/bad/id/belongs-to", R"(/api/v1/apps/(.+)/belongs-to)");

  auto result = handlers_.get_app_belongs_to(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_106
TEST_F(DiscoveryHandlersFixtureTest, AppBelongsToUnknownAppReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/unknown/belongs-to", R"(/api/v1/apps/([^/]+)/belongs-to)");

  auto result = handlers_->get_app_belongs_to(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_009
TEST_F(DiscoveryHandlersFixtureTest, AppDependsOnReturnsResolvedAndMissingDependencies) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/mapper/depends-on", R"(/api/v1/apps/([^/]+)/depends-on)");

  auto result = handlers_->get_app_depends_on(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 2u);
  EXPECT_EQ(body["items"][0]["id"], "planner");
  EXPECT_EQ(body["items"][0]["x-medkit"]["source"], "manifest");
  // Reads from cache where planner app has is_online=true (set in SetUp)
  EXPECT_EQ(body["items"][0]["x-medkit"]["is_online"], true);
  EXPECT_EQ(body["items"][1]["id"], "ghost_app");
  EXPECT_EQ(body["items"][1]["x-medkit"]["missing"], true);
  EXPECT_EQ(body["_links"]["app"], "/api/v1/apps/mapper");
}

// @verifies REQ_INTEROP_009
TEST_F(DiscoveryHandlersValidationTest, AppDependsOnInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/bad/id/depends-on", R"(/api/v1/apps/(.+)/depends-on)");

  auto result = handlers_.get_app_depends_on(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_009
TEST_F(DiscoveryHandlersFixtureTest, AppDependsOnUnknownAppReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/apps/unknown/depends-on", R"(/api/v1/apps/([^/]+)/depends-on)");

  auto result = handlers_->get_app_depends_on(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersValidationTest, GetFunctionInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/functions/bad/id", R"(/api/v1/functions/(.+))");

  auto result = handlers_.get_function(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, ListFunctionsReturnsSeededFunctions) {
  httplib::Request req;
  TypedRequest typed_req(req);

  auto result = handlers_->get_functions(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 2u);
  EXPECT_EQ(body["items"][0]["id"], "navigation");
  EXPECT_EQ(body["items"][0]["x-medkit"]["source"], "manifest");
}

// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetFunctionUnknownIdReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/functions/unknown", R"(/api/v1/functions/([^/]+))");

  auto result = handlers_->get_function(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_003
// The `x-medkit-graph` link is emitted off the entity's capability list, and
// nothing in the gateway puts that capability there - only a plugin does. This
// fixture loads none, so the key must be absent: it used to be written
// unconditionally, which published a URI that answered 404 on every gateway
// running without the graph provider. The other half of the pair - the link
// present, and equal to the capability href, with the plugin loaded - is
// `test_graph_provider_plugin.test.py::test_01_function_detail_includes_graph_capability`,
// because registering a plugin capability needs a real loaded plugin.
//
// @verifies REQ_INTEROP_003
TEST_F(DiscoveryHandlersFixtureTest, GetFunctionOmitsGraphLinkWithoutAPlugin) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/functions/navigation", R"(/api/v1/functions/([^/]+))");

  auto result = handlers_->get_function(typed_req);
  auto body = body_json(result);
  EXPECT_EQ(body["hosts"], "/api/v1/functions/navigation/hosts");
  EXPECT_FALSE(body.contains("x-medkit-graph"));
  EXPECT_EQ(body["_links"]["self"], "/api/v1/functions/navigation");
  EXPECT_EQ(body["x-medkit"]["source"], "manifest");
}

// @verifies REQ_INTEROP_007
TEST_F(DiscoveryHandlersValidationTest, FunctionHostsInvalidIdReturns400) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/functions/bad/id/hosts", R"(/api/v1/functions/(.+)/hosts)");

  auto result = handlers_.get_function_hosts(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
}

// @verifies REQ_INTEROP_007
TEST_F(DiscoveryHandlersFixtureTest, FunctionHostsUnknownFunctionReturns404) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/functions/unknown/hosts", R"(/api/v1/functions/([^/]+)/hosts)");

  auto result = handlers_->get_function_hosts(typed_req);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
}

// @verifies REQ_INTEROP_007
TEST_F(DiscoveryHandlersFixtureTest, FunctionHostsReturnsHostingApps) {
  httplib::Request req;
  auto typed_req = make_typed_request(req, "/api/v1/functions/navigation/hosts", R"(/api/v1/functions/([^/]+)/hosts)");

  auto result = handlers_->get_function_hosts(typed_req);
  auto body = body_json(result);
  ASSERT_EQ(body["items"].size(), 1u);
  EXPECT_EQ(body["items"][0]["id"], "planner");
  EXPECT_EQ(body["items"][0]["x-medkit"]["source"], "manifest");
  // Reads from cache where planner app has is_online=true (set in SetUp)
  EXPECT_EQ(body["items"][0]["x-medkit"]["is_online"], true);
  EXPECT_EQ(body["_links"]["function"], "/api/v1/functions/navigation");
}

// An Area only a silent peer contributes is served from its retained
// declaration: its list item and its detail say it cannot be reached. A
// reachable Area carries no `available` field at all.
TEST_F(DiscoveryHandlersFixtureTest, RetainedAreaIsListedAndDescribedAsUnavailable) {
  ros2_medkit_gateway::Area retained;
  retained.id = "silent_zone";
  retained.name = "Silent Zone";
  retained.source = "peer:silent_peer";
  retained.available = false;
  ros2_medkit_gateway::Area reachable;
  reachable.id = "live_zone";
  reachable.name = "Live Zone";
  reachable.source = "manifest";
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  cache.update_all({retained, reachable}, {}, {}, {});

  httplib::Request list_req;
  auto list = body_json(handlers_->get_areas(TypedRequest(list_req)));
  ASSERT_EQ(list["items"].size(), 2u) << list.dump();
  for (const auto & item : list["items"]) {
    const auto x_medkit = item.value("x-medkit", json::object());
    if (item.value("id", "") == "silent_zone") {
      EXPECT_EQ(x_medkit.value("available", true), false) << item.dump();
    } else {
      EXPECT_FALSE(x_medkit.contains("available")) << item.dump();
    }
  }

  httplib::Request silent_req;
  auto silent = body_json(
      handlers_->get_area(make_typed_request(silent_req, "/api/v1/areas/silent_zone", R"(/api/v1/areas/([^/]+))")));
  EXPECT_EQ(silent["x-medkit"]["available"], false) << silent.dump();
  httplib::Request live_req;
  auto live = body_json(
      handlers_->get_area(make_typed_request(live_req, "/api/v1/areas/live_zone", R"(/api/v1/areas/([^/]+))")));
  EXPECT_FALSE(live["x-medkit"].contains("available")) << live.dump();
}

TEST_F(DiscoveryHandlersFixtureTest, PublicEntityDetailRespectsOperationsReadPolicy) {
  const std::string path = "/api/v1/apps/planner";
  auto config = ros2_medkit_gateway::AuthConfigBuilder()
                    .with_enabled(true)
                    .with_jwt_secret(std::string(48, 'x'))
                    .with_require_auth_for(ros2_medkit_gateway::AuthRequirement::ALL)
                    .with_public_routes({"GET " + path})
                    .build();
  ros2_medkit_gateway::AuthManager manager(config);
  ASSERT_FALSE(manager.requires_authentication("GET", path));
  ASSERT_TRUE(manager.requires_authentication("GET", path + "/operations"));
  HandlerContext ctx(*suite_node_, cors_, config, tls_, &manager);
  DiscoveryHandlers handlers(ctx);
  httplib::Request req;
  req.headers.emplace("X-Medkit-No-Fan-Out", "1");
  req.params.emplace("x-medkit-operation-docs", "true");
  req.params.emplace("x-medkit-operation-id", "reset");
  auto body = body_json(handlers.get_app(make_typed_request(req, path, R"(/api/v1/apps/([^/]+))")));
  const auto & ext = body.at("x-medkit");
  EXPECT_FALSE(ext.contains("operation_descriptions"));
  EXPECT_FALSE(ext.contains("operation_id_unavailable"));
  req.params.clear();
  req.params.emplace("x-medkit-data-docs", "true");
  req.params.emplace("x-medkit-data-id", "reading");
  auto detail = body_json(handlers.get_app(make_typed_request(req, path, R"(/api/v1/apps/([^/]+))")));
  EXPECT_FALSE(detail.at("x-medkit").contains("data_descriptions"));
  EXPECT_FALSE(detail.at("x-medkit").contains("data_id_unavailable"));
}

TEST_F(DiscoveryHandlersFixtureTest, PeerDataDocumentsDistinguishHiddenTopicsFromUnknownIds) {
  ros2_medkit_gateway::App app;
  app.id = "controller";
  app.topics.publishes = {"/unavailable", "/working"};
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  cache.update_apps({app});
  cache.update_topic_types({{"/unavailable", "absent_pkg/msg/Reading"}, {"/working", "std_msgs/msg/Bool"}});
  for (const std::string id : {"unavailable", "unknown", "working", ""}) {
    httplib::Request req;
    req.headers.emplace("X-Medkit-No-Fan-Out", "1");
    req.params.emplace("x-medkit-data-docs", "true");
    if (!id.empty()) {
      req.params.emplace("x-medkit-data-id", id);
    }
    const auto body =
        body_json(handlers_->get_app(make_typed_request(req, "/api/v1/apps/controller", R"(/api/v1/apps/([^/]+))")));
    const auto & ext = body.at("x-medkit");
    EXPECT_FALSE(ext.contains("operation_descriptions"));
    if (!id.empty()) {
      EXPECT_EQ(ext.at("data_id_unavailable"), id == "unavailable");
    }
    const auto & topics = ext.at("data_descriptions");
    if (id.empty() || id == "working") {
      ASSERT_EQ(topics.size(), 1u);
      EXPECT_EQ(topics.front().at("topic"), "/working");
      EXPECT_EQ(topics.front().at("direction"), "publish");
    } else {
      EXPECT_TRUE(topics.empty());
    }
  }
}

TEST_F(DiscoveryHandlersFixtureTest, PeerDataDocumentsUseTheNamedMembersDirection) {
  using namespace ros2_medkit_gateway;
  Component component;
  component.id = "ecu";
  App sensor;
  sensor.id = "sensor";
  sensor.component_id = component.id;
  sensor.topics.publishes = {"/reading"};
  App monitor;
  monitor.id = "monitor";
  monitor.component_id = component.id;
  monitor.topics.subscribes = {"/reading"};
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  cache.update_all({}, {component}, {sensor, monitor}, {});
  cache.update_topic_types({{"/reading", "std_msgs/msg/Bool"}});
  const auto describe = [&](const std::string & id) {
    httplib::Request req;
    req.headers.emplace("X-Medkit-No-Fan-Out", "1");
    req.params.emplace("x-medkit-data-docs", "true");
    req.params.emplace("x-medkit-data-id", id);
    const auto body = body_json(
        handlers_->get_component(make_typed_request(req, "/api/v1/components/ecu", R"(/api/v1/components/([^/]+))")));
    const auto & ext = body.at("x-medkit");
    EXPECT_EQ(ext.at("data_id_unavailable"), false);
    return ext.at("data_descriptions");
  };
  EXPECT_EQ(describe("sensor:/reading").at(0).at("direction"), "publish");
  EXPECT_EQ(describe("monitor:/reading").at(0).at("direction"), "subscribe");
  EXPECT_EQ(describe("reading").at(0).at("direction"), "both");
  EXPECT_TRUE(describe("unknown:/reading").empty());
}

TEST_F(DiscoveryHandlersFixtureTest, AreaAndFunctionReportHiddenOperationsOnlyForPeerDocs) {
  ros2_medkit_gateway::Area area;
  area.id = "zone";
  ros2_medkit_gateway::Component component;
  component.id = "ecu";
  component.area = area.id;
  ros2_medkit_gateway::App app;
  app.id = "controller";
  app.component_id = component.id;
  app.services = {{"reset", "/legacy/reset", "absent_pkg/srv/Reset", std::nullopt},
                  {"ping", "/ping", "std_srvs/srv/Trigger", std::nullopt}};
  ros2_medkit_gateway::Function function;
  function.id = "check";
  function.hosts = {app.id};
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  cache.update_all({area}, {component}, {app}, {function});

  for (const std::string id : {"reset", "unknown", "ping"}) {
    httplib::Request req;
    req.headers.emplace("X-Medkit-No-Fan-Out", "1");
    req.params.emplace("x-medkit-operation-docs", "true");
    req.params.emplace("x-medkit-operation-id", id);
    auto zone =
        body_json(handlers_->get_area(make_typed_request(req, "/api/v1/areas/zone", R"(/api/v1/areas/([^/]+))")));
    auto check = body_json(
        handlers_->get_function(make_typed_request(req, "/api/v1/functions/check", R"(/api/v1/functions/([^/]+))")));
    for (const auto & body : {zone, check}) {
      const auto & ext = body.at("x-medkit");
      EXPECT_EQ(ext.at("operation_id_unavailable"), id == "reset");
      EXPECT_EQ(ext.at("operation_descriptions").size(), id == "ping" ? 1u : 0u);
    }
  }
}

// The same for a Function only a silent peer contributes.
TEST_F(DiscoveryHandlersFixtureTest, RetainedFunctionIsListedAndDescribedAsUnavailable) {
  ros2_medkit_gateway::Function retained;
  retained.id = "silent_fn";
  retained.name = "Silent Function";
  retained.source = "peer:silent_peer";
  retained.available = false;
  ros2_medkit_gateway::Function reachable;
  reachable.id = "live_fn";
  reachable.name = "Live Function";
  reachable.source = "manifest";
  auto & cache = const_cast<ThreadSafeEntityCache &>(suite_node_->get_thread_safe_cache());
  cache.update_all({}, {}, {}, {retained, reachable});

  httplib::Request list_req;
  auto list = body_json(handlers_->get_functions(TypedRequest(list_req)));
  ASSERT_EQ(list["items"].size(), 2u) << list.dump();
  for (const auto & item : list["items"]) {
    const auto x_medkit = item.value("x-medkit", json::object());
    if (item.value("id", "") == "silent_fn") {
      EXPECT_EQ(x_medkit.value("available", true), false) << item.dump();
    } else {
      EXPECT_FALSE(x_medkit.contains("available")) << item.dump();
    }
  }

  httplib::Request silent_req;
  auto silent = body_json(handlers_->get_function(
      make_typed_request(silent_req, "/api/v1/functions/silent_fn", R"(/api/v1/functions/([^/]+))")));
  EXPECT_EQ(silent["x-medkit"]["available"], false) << silent.dump();
  httplib::Request live_req;
  auto live = body_json(handlers_->get_function(
      make_typed_request(live_req, "/api/v1/functions/live_fn", R"(/api/v1/functions/([^/]+))")));
  EXPECT_FALSE(live["x-medkit"].contains("available")) << live.dump();
}
