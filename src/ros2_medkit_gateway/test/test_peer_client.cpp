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
#include <poll.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/entity_merger.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_client.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_json.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_resolver.hpp"
#include "ros2_medkit_gateway/core/aggregation/peer_test_seams.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/test_support/refused_port.hpp"

using namespace ros2_medkit_gateway;

// URL of a port that refuses every connection. The port stays bound and never listens for the
// life of this test binary.
static const std::string & dead_url() {
  static const test_support::RefusedPort port;
  static const std::string url = port.http_url();
  return url;
}

// =============================================================================
// Construction and basic accessor tests
// =============================================================================

TEST(PeerClient, constructs_with_url_and_name) {
  PeerClient client("http://localhost:8081", "subsystem_b", 500);

  EXPECT_EQ(client.url(), "http://localhost:8081");
  EXPECT_EQ(client.name(), "subsystem_b");
}

TEST(PeerClient, initially_not_healthy) {
  PeerClient client(dead_url(), "dead_peer", 500);

  EXPECT_FALSE(client.is_healthy());
}

// =============================================================================
// Health check tests (connection refused path)
// =============================================================================

TEST(PeerClient, health_check_marks_unhealthy_on_connection_refused) {
  PeerClient client(dead_url(), "dead_peer", 200);

  // Should not throw, just mark unhealthy
  client.check_health();
  EXPECT_FALSE(client.is_healthy());
}

// =============================================================================
// Forward request tests (connection failure path)
// =============================================================================

// @verifies REQ_INTEROP_003
TEST(PeerClient, forward_sets_502_on_connection_error) {
  PeerClient client(dead_url(), "dead_peer", 200);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/components";
  httplib::Response res;

  client.forward_request(req, res);

  EXPECT_EQ(res.status, 502);

  auto body = nlohmann::json::parse(res.body, nullptr, false);
  ASSERT_FALSE(body.is_discarded());
  EXPECT_EQ(body["error_code"], "vendor-error");
  EXPECT_EQ(body["vendor_code"], "x-medkit-peer-unavailable");
  EXPECT_TRUE(body["message"].get<std::string>().find("dead_peer") != std::string::npos);
}

// =============================================================================
// classify_peer_error - the rule that separates a slow peer from a dead one
// =============================================================================

// cpp-httplib reports both "the read budget ran out" and "the connection broke
// mid-answer" as Error::Read, so the error alone cannot tell them apart. These
// pin the discriminator: the elapsed time against the budget.

TEST(ClassifyPeerError, a_read_that_consumed_its_budget_is_a_timeout) {
  EXPECT_EQ(classify_peer_error(httplib::Error::Read, std::chrono::milliseconds(2000), std::chrono::milliseconds(2000),
                                std::chrono::milliseconds(1)),
            PeerFailureKind::kTimeout);
}

TEST(ClassifyPeerError, a_read_that_broke_early_is_not_a_timeout) {
  // The peer died with the answer half sent. Telling an operator to wait for
  // it, or to raise a budget, points at the wrong box.
  EXPECT_EQ(classify_peer_error(httplib::Error::Read, std::chrono::milliseconds(120), std::chrono::milliseconds(2000),
                                std::chrono::milliseconds(1)),
            PeerFailureKind::kUnreachable);
}

TEST(ClassifyPeerError, a_write_is_measured_against_the_WRITE_budget) {
  // The write budget is its own and smaller than the read budget by default
  // (5000 against 15000). Measured against the read budget, a write that ran
  // out at its own limit looks like a peer that died, and the key whose whole
  // purpose is bounding a slow upload could never report its own expiry.
  EXPECT_EQ(classify_peer_error(httplib::Error::Write, std::chrono::milliseconds(5000),
                                /*read_budget=*/std::chrono::milliseconds(15000),
                                /*write_budget=*/std::chrono::milliseconds(5000)),
            PeerFailureKind::kTimeout);
  // Below its own budget it is still a broken connection, not a timeout.
  EXPECT_EQ(classify_peer_error(httplib::Error::Write, std::chrono::milliseconds(120), std::chrono::milliseconds(15000),
                                std::chrono::milliseconds(5000)),
            PeerFailureKind::kUnreachable);
}

TEST(PeerBudgetFor, each_timeout_names_the_budget_that_bounds_it) {
  // A connect timeout is bounded by the connect budget, not by the read budget
  // the call was hoping to spend. Naming the wrong one tells an operator to
  // raise a value that would not have changed the outcome.
  EXPECT_EQ(peer_budget_for(httplib::Error::ConnectionTimeout), PeerBudget::kConnect);
  EXPECT_EQ(peer_budget_for(httplib::Error::Read), PeerBudget::kRead);
  EXPECT_EQ(peer_budget_for(httplib::Error::Write), PeerBudget::kWrite);
  EXPECT_EQ(peer_budget_for(httplib::Error::Connection), PeerBudget::kNone);
}

TEST(ClassifyPeerError, a_connect_timeout_is_a_timeout_whatever_the_clock_says) {
  // The connect budget is its own, and it is not the budget passed here, so
  // the elapsed comparison must not get a vote.
  EXPECT_EQ(classify_peer_error(httplib::Error::ConnectionTimeout, std::chrono::milliseconds(1),
                                std::chrono::milliseconds(60000), std::chrono::milliseconds(1)),
            PeerFailureKind::kTimeout);
}

TEST(ClassifyPeerError, a_refused_connection_is_unreachable_however_long_it_took) {
  EXPECT_EQ(classify_peer_error(httplib::Error::Connection, std::chrono::milliseconds(9999),
                                std::chrono::milliseconds(1000), std::chrono::milliseconds(1)),
            PeerFailureKind::kUnreachable);
}

TEST(ClassifyPeerError, a_call_this_gateway_stopped_is_neither) {
  EXPECT_EQ(classify_peer_error(httplib::Error::Canceled, std::chrono::milliseconds(9999),
                                std::chrono::milliseconds(1000), std::chrono::milliseconds(1)),
            PeerFailureKind::kCanceled);
}

TEST(PeerFailureReason, every_kind_has_a_distinct_wire_token) {
  // The tokens are documented in docs/api/rest.rst and read by clients. Two
  // kinds sharing one token would put the defect back: a client could not tell
  // those two events apart, which is the whole of what this carries.
  const PeerFailureKind kinds[] = {PeerFailureKind::kNone,
                                   PeerFailureKind::kTimeout,
                                   PeerFailureKind::kUnreachable,
                                   PeerFailureKind::kCanceled,
                                   PeerFailureKind::kErrorStatus,
                                   PeerFailureKind::kTooLarge,
                                   PeerFailureKind::kInvalidResponse,
                                   PeerFailureKind::kEntityNotFound,
                                   PeerFailureKind::kResourceNotSupported};
  std::set<std::string> tokens;
  for (auto kind : kinds) {
    tokens.insert(peer_failure_reason(kind));
  }
  EXPECT_EQ(tokens.size(), sizeof(kinds) / sizeof(kinds[0]));
}

// =============================================================================
// forward_and_get_json tests (connection failure path)
// =============================================================================

TEST(PeerClient, forward_and_get_json_returns_error_on_connection_refused) {
  PeerClient client(dead_url(), "dead_peer", 200);

  auto result = client.forward_and_get_json("GET", "/api/v1/health");

  ASSERT_FALSE(result.has_value());
  EXPECT_TRUE(result.error().message.find("dead_peer") != std::string::npos);
  EXPECT_TRUE(result.error().message.find("Failed to reach peer") != std::string::npos);
  // A refused connection is not a budget that ran out. The two get different
  // HTTP statuses one layer up, so the kind carries as much as the text.
  EXPECT_EQ(result.error().kind, PeerFailureKind::kUnreachable);
}

// =============================================================================
// fetch_entities tests (connection failure path)
// =============================================================================

// @verifies REQ_INTEROP_003
TEST(PeerClient, fetch_entities_returns_error_on_connection_refused) {
  PeerClient client(dead_url(), "dead_peer", 200);

  auto result = client.fetch_entities();

  ASSERT_FALSE(result.has_value());
  EXPECT_TRUE(result.error().find("dead_peer") != std::string::npos);
}

// =============================================================================
// EntityInfo remote field tests
// =============================================================================

TEST(EntityInfoRemote, defaults_to_local) {
  EntityInfo info;
  EXPECT_FALSE(info.is_remote);
  EXPECT_TRUE(info.peer_url.empty());
  EXPECT_TRUE(info.peer_name.empty());
}

TEST(EntityInfoRemote, can_be_marked_remote) {
  EntityInfo info;
  info.is_remote = true;
  info.peer_url = "http://192.168.1.10:8081";
  info.peer_name = "subsystem_a";

  EXPECT_TRUE(info.is_remote);
  EXPECT_EQ(info.peer_url, "http://192.168.1.10:8081");
  EXPECT_EQ(info.peer_name, "subsystem_a");
}

// =============================================================================
// Mock server happy-path tests (local httplib::Server)
// =============================================================================

#include <thread>

TEST(PeerClientHappyPath, health_check_marks_healthy) {
  httplib::Server svr;
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  EXPECT_FALSE(client.is_healthy());

  client.check_health();
  EXPECT_TRUE(client.is_healthy());

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, health_check_unhealthy_on_500) {
  httplib::Server svr;
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.status = 500;
    res.set_content(R"({"status":"error"})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  client.check_health();
  EXPECT_FALSE(client.is_healthy());

  svr.stop();
  t.join();
}

// In process: a live peer whose health check fails cannot be forced on a real gateway.
TEST(PeerClientHappyPath, failed_health_check_keeps_the_learned_instance_id) {
  std::atomic<bool> answer_healthy{true};
  httplib::Server svr;
  svr.Get("/api/v1/health", [&answer_healthy](const httplib::Request &, httplib::Response & res) {
    if (answer_healthy.load()) {
      res.set_content(R"({"status":"healthy","x-medkit-instance-id":"peer-instance-1"})", "application/json");
    } else {
      res.status = 500;
      res.set_content(R"({"status":"error"})", "application/json");
    }
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  client.check_health();
  ASSERT_TRUE(client.is_healthy());
  ASSERT_EQ(client.instance_id(), "peer-instance-1");

  answer_healthy.store(false);
  client.check_health();
  EXPECT_FALSE(client.is_healthy());
  EXPECT_EQ(client.instance_id(), "peer-instance-1");

  svr.stop();
  t.join();
}

// @verifies REQ_INTEROP_003
TEST(PeerClientHappyPath, fetch_entities_parses_collections) {
  httplib::Server svr;
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"zone_a","name":"Zone A"}]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu_1","name":"ECU 1"}]})", "application/json");
  });
  // A peer that names a Component in its list describes it on the detail route.
  svr.Get(R"(/api/v1/components/ecu_1)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"ecu_1","name":"ECU 1"})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"nav","name":"Navigation"}]})", "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  auto result = client.fetch_entities();

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->areas.size(), 1u);
  EXPECT_EQ(result->areas[0].id, "zone_a");
  EXPECT_EQ(result->areas[0].name, "Zone A");
  EXPECT_EQ(result->areas[0].source, "peer:test_peer");
  EXPECT_EQ(result->components.size(), 1u);
  EXPECT_EQ(result->components[0].id, "ecu_1");
  EXPECT_EQ(result->components[0].source, "peer:test_peer");
  EXPECT_EQ(result->apps.size(), 1u);
  EXPECT_EQ(result->apps[0].id, "nav");
  EXPECT_EQ(result->apps[0].source, "peer:test_peer");
  EXPECT_EQ(result->functions.size(), 0u);

  svr.stop();
  t.join();
}

// @verifies REQ_INTEROP_003
TEST(PeerClientHappyPath, fetch_entities_parses_relationship_fields) {
  httplib::Server svr;

  // Areas: top-level only in list (subareas filtered)
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"vehicle","name":"Vehicle"}
        ]})",
        "application/json");
  });
  // Subareas endpoint for "vehicle"
  svr.Get(R"(/api/v1/areas/vehicle/subareas)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"sensors","name":"Sensors","x-medkit":{"namespace":"/sensors"}}
        ]})",
        "application/json");
  });

  // Components: top-level only in list (subcomponents filtered)
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"robot-alpha","name":"Robot Alpha","x-medkit":{"source":"manifest"}}
        ]})",
        "application/json");
  });
  // Component detail (for relationship data)
  svr.Get(R"(/api/v1/components/robot-alpha)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"robot-alpha","name":"Robot Alpha","x-medkit":{"source":"manifest"}})",
                    "application/json");
  });
  // Subcomponents endpoint for "robot-alpha"
  svr.Get(R"(/api/v1/components/robot-alpha/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"perception-ecu","name":"Perception ECU",
           "x-medkit":{"source":"manifest","namespace":"/perception"}}
        ]})",
        "application/json");
  });
  // Subcomponent detail
  svr.Get(R"(/api/v1/components/perception-ecu)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"id":"perception-ecu","name":"Perception ECU",
           "x-medkit":{"parentComponentId":"robot-alpha","dependsOn":["compute-unit"],
                       "source":"manifest","namespace":"/perception"}})",
        "application/json");
  });
  // No subcomponents for perception-ecu (leaf)
  svr.Get(R"(/api/v1/components/perception-ecu/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  // Apps response matches what real SOVD peers emit: is-located-on is the
  // standard app->component relationship (ISO 17978-3, §7.6), and the gateway
  // also emits x-medkit.component_id (snake_case) as a vendor extension.
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"lidar-driver","name":"Lidar Driver",
           "is-located-on":"/api/v1/components/perception-ecu",
           "x-medkit":{"component_id":"perception-ecu","source":"manifest","is_online":true}}
        ]})",
        "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"autonomous-navigation","name":"Autonomous Navigation","x-medkit":{"source":"manifest"}}
        ]})",
        "application/json");
  });
  // hosts are carried by the detail route only, which is where a real gateway
  // puts them.
  svr.Get(R"(/api/v1/functions/autonomous-navigation)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"id":"autonomous-navigation","name":"Autonomous Navigation",
            "x-medkit":{"hosts":["lidar-driver","path-planner"],"source":"manifest"}})",
        "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "peer_ecu", 5000);
  auto result = client.fetch_entities();

  ASSERT_TRUE(result.has_value());

  // Areas: top-level + subareas fetched
  ASSERT_EQ(result->areas.size(), 2u);
  EXPECT_EQ(result->areas[0].id, "vehicle");
  EXPECT_EQ(result->areas[1].id, "sensors");

  // Components: top-level + subcomponents fetched (robot-alpha + perception-ecu)
  ASSERT_EQ(result->components.size(), 2u);
  EXPECT_EQ(result->components[0].id, "robot-alpha");
  EXPECT_EQ(result->components[1].id, "perception-ecu");
  EXPECT_EQ(result->components[1].parent_component_id, "robot-alpha");
  ASSERT_EQ(result->components[1].depends_on.size(), 1u);
  EXPECT_EQ(result->components[1].depends_on[0], "compute-unit");

  // App: component_id parsed
  ASSERT_EQ(result->apps.size(), 1u);
  EXPECT_EQ(result->apps[0].component_id, "perception-ecu");

  // Function: hosts parsed
  ASSERT_EQ(result->functions.size(), 1u);
  EXPECT_EQ(result->functions[0].id, "autonomous-navigation");
  ASSERT_EQ(result->functions[0].hosts.size(), 2u);
  EXPECT_EQ(result->functions[0].hosts[0], "lidar-driver");
  EXPECT_EQ(result->functions[0].hosts[1], "path-planner");

  svr.stop();
  t.join();
}

// App->component binding via SOVD-standard is-located-on relationship only
// (no x-medkit vendor extension). Exercises the parse path used by peers
// implementing the ISO 17978-3 standard from other vendors.
// @verifies REQ_INTEROP_018
TEST(PeerClientHappyPath, fetch_entities_parses_is_located_on_without_vendor_extension) {
  httplib::Server svr;

  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu-a","name":"ECU A"}]})", "application/json");
  });
  svr.Get(R"(/api/v1/components/ecu-a)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"ecu-a","name":"ECU A"})", "application/json");
  });
  svr.Get(R"(/api/v1/components/ecu-a/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  // Exercises multiple URI forms: absolute URL, path-only _links (string),
  // HAL+JSON object-form _links, trailing slash, query string, and fragment.
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"app-standard","name":"Standard App",
           "is-located-on":"http://peer.local:8080/api/v1/components/ecu-a"},
          {"id":"app-hateoas","name":"HATEOAS App",
           "_links":{"is-located-on":"/api/v1/components/ecu-a"}},
          {"id":"app-hal-object","name":"HAL Object App",
           "_links":{"is-located-on":{"href":"/api/v1/components/ecu-a"}}},
          {"id":"app-trailing-slash","name":"Trailing Slash",
           "is-located-on":"/api/v1/components/ecu-a/"},
          {"id":"app-query","name":"Query Param",
           "is-located-on":"/api/v1/components/ecu-a?foo=bar"},
          {"id":"app-fragment","name":"Fragment",
           "is-located-on":"/api/v1/components/ecu-a#section"}
        ]})",
        "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "peer_sovd", 5000);
  auto result = client.fetch_entities();

  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->apps.size(), 6u);
  EXPECT_EQ(result->apps[0].id, "app-standard");
  EXPECT_EQ(result->apps[0].component_id, "ecu-a");
  EXPECT_EQ(result->apps[1].id, "app-hateoas");
  EXPECT_EQ(result->apps[1].component_id, "ecu-a");
  EXPECT_EQ(result->apps[2].id, "app-hal-object");
  EXPECT_EQ(result->apps[2].component_id, "ecu-a");
  EXPECT_EQ(result->apps[3].id, "app-trailing-slash");
  EXPECT_EQ(result->apps[3].component_id, "ecu-a");
  EXPECT_EQ(result->apps[4].id, "app-query");
  EXPECT_EQ(result->apps[4].component_id, "ecu-a");
  EXPECT_EQ(result->apps[5].id, "app-fragment");
  EXPECT_EQ(result->apps[5].component_id, "ecu-a");

  svr.stop();
  t.join();
}

// Malicious peer attempts to smuggle path traversal / percent-encoding /
// oversize IDs through the app->component binding. Both the SOVD-standard
// is-located-on parser and the x-medkit vendor fallback must reject these
// candidates (leaving App::component_id empty) so they cannot propagate into
// the aggregator's entity cache or response-side path construction.
// @verifies REQ_INTEROP_018
TEST(PeerClientHappyPath, fetch_entities_rejects_malicious_component_id_in_located_on) {
  httplib::Server svr;

  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"app-traversal","name":"A","is-located-on":"/api/v1/components/..%2Fetc%2Fpasswd"},
          {"id":"app-percent","name":"A","is-located-on":"/api/v1/components/bad%20id"},
          {"id":"app-vendor-slash","name":"A",
           "x-medkit":{"component_id":"bad/id","source":"manifest"}},
          {"id":"app-vendor-empty","name":"A",
           "x-medkit":{"component_id":"","source":"manifest"}}
        ]})",
        "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "peer_hostile", 5000);
  auto result = client.fetch_entities();

  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->apps.size(), 4u);
  for (const auto & app : result->apps) {
    EXPECT_TRUE(app.component_id.empty())
        << "app " << app.id << " should have empty component_id, got '" << app.component_id << "'";
  }

  svr.stop();
  t.join();
}

// Vendor-only fallback: app has x-medkit.component_id but no is-located-on.
// Covers the happy-path for peers using the gateway's own vendor extension
// without the SOVD standard relationship field.
// @verifies REQ_INTEROP_018
TEST(PeerClientHappyPath, fetch_entities_parses_vendor_only_component_id_fallback) {
  httplib::Server svr;

  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"perception-ecu","name":"Perception ECU"}]})", "application/json");
  });
  svr.Get(R"(/api/v1/components/perception-ecu)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"perception-ecu","name":"Perception ECU"})", "application/json");
  });
  svr.Get(R"(/api/v1/components/perception-ecu/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"lidar-driver","name":"Lidar Driver",
           "x-medkit":{"component_id":"perception-ecu","source":"manifest","is_online":true}}
        ]})",
        "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "peer_vendor", 5000);
  auto result = client.fetch_entities();

  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->apps.size(), 1u);
  EXPECT_EQ(result->apps[0].id, "lidar-driver");
  EXPECT_EQ(result->apps[0].component_id, "perception-ecu");

  svr.stop();
  t.join();
}

// @verifies REQ_INTEROP_018
TEST(PeerClientHappyPath, forward_request_proxies_response_with_auth) {
  httplib::Server svr;
  svr.Get(R"(/api/v1/apps/nav/data)", [](const httplib::Request & req, httplib::Response & res) {
    nlohmann::json body;
    body["forwarded"] = true;
    body["has_auth"] = req.has_header("Authorization");
    if (req.has_header("Authorization")) {
      body["auth"] = req.get_header_value("Authorization");
    }
    res.set_content(body.dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  // forward_auth=true: Authorization header should be forwarded
  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000, true);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/nav/data";
  req.set_header("Authorization", "Bearer test-token");

  httplib::Response res;
  client.forward_request(req, res);

  EXPECT_EQ(res.status, 200);
  auto body = nlohmann::json::parse(res.body);
  EXPECT_TRUE(body["forwarded"].get<bool>());
  EXPECT_TRUE(body["has_auth"].get<bool>());
  EXPECT_EQ(body["auth"].get<std::string>(), "Bearer test-token");

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_request_does_not_forward_auth_by_default) {
  httplib::Server svr;
  svr.Get(R"(/api/v1/apps/nav/data)", [](const httplib::Request & req, httplib::Response & res) {
    nlohmann::json body;
    body["forwarded"] = true;
    body["has_auth"] = req.has_header("Authorization");
    res.set_content(body.dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  // forward_auth=false (default): Authorization header should NOT be forwarded
  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/nav/data";
  req.set_header("Authorization", "Bearer test-token");

  httplib::Response res;
  client.forward_request(req, res);

  EXPECT_EQ(res.status, 200);
  auto body = nlohmann::json::parse(res.body);
  EXPECT_TRUE(body["forwarded"].get<bool>());
  EXPECT_FALSE(body["has_auth"].get<bool>());

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_filters_response_headers) {
  httplib::Server svr;
  svr.Get("/api/v1/test", [](const httplib::Request &, httplib::Response & res) {
    res.set_header("ETag", "\"abc123\"");
    res.set_header("Cache-Control", "no-cache");
    res.set_header("Set-Cookie", "evil=1");
    res.set_header("Access-Control-Allow-Origin", "*");
    res.set_header("X-Medkit-Local-Only", "true");
    res.set_header("X-Medkit-Custom", "injected");
    res.set_content("{}", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/test";

  httplib::Response res;
  client.forward_request(req, res);

  EXPECT_EQ(res.status, 200);
  // Safe headers should be present
  EXPECT_TRUE(res.has_header("ETag"));
  EXPECT_TRUE(res.has_header("Cache-Control"));
  // Allowlisted x-medkit headers should be forwarded
  EXPECT_TRUE(res.has_header("X-Medkit-Local-Only"));
  // Non-allowlisted x-medkit headers should be blocked (injection prevention)
  EXPECT_FALSE(res.has_header("X-Medkit-Custom"));
  // Dangerous headers should be filtered
  EXPECT_FALSE(res.has_header("Set-Cookie"));
  EXPECT_FALSE(res.has_header("Access-Control-Allow-Origin"));

  svr.stop();
  t.join();
}

// @verifies REQ_INTEROP_018
TEST(PeerClientHappyPath, forward_and_get_json_returns_parsed_json) {
  httplib::Server svr;
  svr.Get("/api/v1/components/ecu/data", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"temperature":42.5,"status":"ok"})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  auto result = client.forward_and_get_json("GET", "/api/v1/components/ecu/data");

  ASSERT_TRUE(result.has_value());
  EXPECT_DOUBLE_EQ(result->at("temperature").get<double>(), 42.5);
  EXPECT_EQ(result->at("status").get<std::string>(), "ok");

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_and_get_json_with_auth_header_when_enabled) {
  httplib::Server svr;
  svr.Get("/api/v1/health", [](const httplib::Request & req, httplib::Response & res) {
    nlohmann::json body;
    body["has_auth"] = req.has_header("Authorization");
    if (req.has_header("Authorization")) {
      body["auth_value"] = req.get_header_value("Authorization");
    }
    res.set_content(body.dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  // forward_auth=true: auth header should be sent
  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000, true);
  auto result = client.forward_and_get_json("GET", "/api/v1/health", "Bearer my-jwt");

  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(result->at("has_auth").get<bool>());
  EXPECT_EQ(result->at("auth_value").get<std::string>(), "Bearer my-jwt");

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_and_get_json_does_not_forward_auth_by_default) {
  httplib::Server svr;
  svr.Get("/api/v1/health", [](const httplib::Request & req, httplib::Response & res) {
    nlohmann::json body;
    body["has_auth"] = req.has_header("Authorization");
    res.set_content(body.dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  // forward_auth=false (default): auth header should NOT be sent
  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  auto result = client.forward_and_get_json("GET", "/api/v1/health", "Bearer my-jwt");

  ASSERT_TRUE(result.has_value());
  EXPECT_FALSE(result->at("has_auth").get<bool>());

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_and_get_json_error_on_non_2xx) {
  httplib::Server svr;
  svr.Get("/api/v1/missing", [](const httplib::Request &, httplib::Response & res) {
    res.status = 404;
    res.set_content(R"({"error":"not found"})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  auto result = client.forward_and_get_json("GET", "/api/v1/missing");

  ASSERT_FALSE(result.has_value());
  EXPECT_TRUE(result.error().message.find("404") != std::string::npos);
  EXPECT_TRUE(result.error().message.find("test_peer") != std::string::npos);
  EXPECT_EQ(result.error().kind, PeerFailureKind::kErrorStatus);

  svr.stop();
  t.join();
}

// @verifies REQ_INTEROP_003
TEST(PeerClientHappyPath, forward_request_rejects_oversized_response) {
  httplib::Server svr;

  // Respond with a body slightly over MAX_PEER_RESPONSE_SIZE (10MB)
  svr.Get("/api/v1/apps/big/data", [](const httplib::Request &, httplib::Response & res) {
    // 10MB + 1 byte to exceed the limit
    std::string large_body(10 * 1024 * 1024 + 1, 'x');
    res.set_content(large_body, "application/octet-stream");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "big_peer", 10000);

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/big/data";
  httplib::Response res;
  client.forward_request(req, res);

  EXPECT_EQ(res.status, 502);

  auto body = nlohmann::json::parse(res.body, nullptr, false);
  ASSERT_FALSE(body.is_discarded());
  EXPECT_EQ(body["error_code"], "vendor-error");
  EXPECT_EQ(body["vendor_code"], "x-medkit-peer-unavailable");
  EXPECT_TRUE(body["message"].get<std::string>().find("size limit") != std::string::npos);

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_and_get_json_rejects_oversized_response) {
  httplib::Server svr;

  // Respond with a body slightly over MAX_PEER_RESPONSE_SIZE (10MB)
  svr.Get("/api/v1/components/big/data", [](const httplib::Request &, httplib::Response & res) {
    // Build a valid JSON body that exceeds 10MB
    std::string padding(10 * 1024 * 1024, 'a');
    nlohmann::json j;
    j["payload"] = padding;
    res.set_content(j.dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "big_peer", 10000);
  auto result = client.forward_and_get_json("GET", "/api/v1/components/big/data");

  ASSERT_FALSE(result.has_value());
  EXPECT_TRUE(result.error().message.find("size limit") != std::string::npos);
  EXPECT_TRUE(result.error().message.find("big_peer") != std::string::npos);
  EXPECT_EQ(result.error().kind, PeerFailureKind::kTooLarge);

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, forward_post_request) {
  httplib::Server svr;
  svr.Post("/api/v1/apps/nav/operations/restart", [](const httplib::Request & req, httplib::Response & res) {
    auto body = nlohmann::json::parse(req.body, nullptr, false);
    nlohmann::json response;
    response["executed"] = true;
    response["received_body"] = body;
    res.set_content(response.dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);

  httplib::Request req;
  req.method = "POST";
  req.path = "/api/v1/apps/nav/operations/restart";
  req.body = R"({"force":true})";
  req.set_header("Content-Type", "application/json");

  httplib::Response res;
  client.forward_request(req, res);

  EXPECT_EQ(res.status, 200);
  auto body = nlohmann::json::parse(res.body);
  EXPECT_TRUE(body["executed"].get<bool>());
  EXPECT_TRUE(body["received_body"]["force"].get<bool>());

  svr.stop();
  t.join();
}

// =============================================================================
// Entity ID validation tests - path traversal IDs are filtered
// =============================================================================

TEST(PeerClientHappyPath, fetch_entities_skips_entities_with_invalid_ids) {
  httplib::Server svr;
  // Return entities with path-traversal and other invalid IDs
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "valid_area"}, {"name", "Valid Area"}});
    items.push_back({{"id", "../etc/passwd"}, {"name", "Traversal Area"}});
    items.push_back({{"id", "area with spaces"}, {"name", "Spaced Area"}});
    items.push_back({{"id", "area/slash"}, {"name", "Slash Area"}});
    items.push_back({{"id", ""}, {"name", "Empty ID"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/areas/([^/]+)/subareas)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "valid-comp"}, {"name", "Valid"}});
    items.push_back({{"id", "comp%00null"}, {"name", "Null Byte"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/components/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    std::string match = req.matches[1].str();
    res.set_content(nlohmann::json({{"id", match}, {"name", match}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/components/([^/]+)/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "good_app"}, {"name", "Good"}});
    items.push_back({{"id", "../../traversal"}, {"name", "Bad"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "ok_func"}, {"name", "OK"}});
    items.push_back({{"id", "func;injection"}, {"name", "Injected"}});
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/functions/([^/]+))", [](const httplib::Request & req, httplib::Response & res) {
    std::string match = req.matches[1].str();
    res.set_content(nlohmann::json({{"id", match}, {"name", match}}).dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "malicious_peer", 5000);
  auto result = client.fetch_entities();

  ASSERT_TRUE(result.has_value());
  // Only valid entities should survive
  EXPECT_EQ(result->areas.size(), 1u);
  EXPECT_EQ(result->areas[0].id, "valid_area");
  EXPECT_EQ(result->components.size(), 1u);
  EXPECT_EQ(result->components[0].id, "valid-comp");
  EXPECT_EQ(result->apps.size(), 1u);
  EXPECT_EQ(result->apps[0].id, "good_app");
  EXPECT_EQ(result->functions.size(), 1u);
  EXPECT_EQ(result->functions[0].id, "ok_func");

  svr.stop();
  t.join();
}

// =============================================================================
// Per-collection limit tests
// =============================================================================

TEST(PeerClientHappyPath, fetch_entities_rejects_collection_exceeding_limit) {
  httplib::Server svr;
  // Return 1001 areas (exceeds MAX_ENTITIES_PER_COLLECTION = 1000)
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    for (int i = 0; i < 1001; ++i) {
      items.push_back({{"id", "area_" + std::to_string(i)}, {"name", "Area " + std::to_string(i)}});
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "oversized_peer", 5000);
  auto result = client.fetch_entities();

  ASSERT_FALSE(result.has_value());
  EXPECT_TRUE(result.error().find("1001") != std::string::npos);
  EXPECT_TRUE(result.error().find("areas") != std::string::npos);
  EXPECT_TRUE(result.error().find("1000") != std::string::npos);

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, fetch_entities_rejects_nested_areas_exceeding_limit) {
  httplib::Server svr;
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"top","name":"Top"}]})", "application/json");
  });
  // One top-level Area plus 1000 subareas is 1001 areas, past MAX_ENTITIES_PER_COLLECTION = 1000.
  svr.Get(R"(/api/v1/areas/([^/]+)/subareas)", [](const httplib::Request & req, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    if (req.matches[1].str() == "top") {
      for (int i = 0; i < 1000; ++i) {
        items.push_back({{"id", "sub_" + std::to_string(i)}, {"name", "Sub " + std::to_string(i)}});
      }
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "oversized_peer", 5000);
  auto result = client.fetch_entities();

  ASSERT_FALSE(result.has_value());
  // The fetch fails at the first area past the cap, before taking it.
  EXPECT_NE(result.error().find("Peer 'oversized_peer' returned more than 1000 areas and subareas"), std::string::npos)
      << result.error();

  svr.stop();
  t.join();
}

TEST(PeerClientHappyPath, fetch_entities_fails_on_a_detail_that_describes_another_entity) {
  // The id the detail names is the peer's text: a newline in it, and its
  // length, must not reach the warning the failed fetch is logged with.
  const std::string said = "admin\n[WARN] [forged]: " + std::string(1000, 'z');
  httplib::Server svr;
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu_1","name":"ECU 1"}]})", "application/json");
  });
  svr.Get("/api/v1/components/ecu_1", [&said](const httplib::Request &, httplib::Response & res) {
    res.set_content(nlohmann::json({{"id", said}, {"name", "ECU 1"}}).dump(), "application/json");
  });
  svr.Get(R"(/api/v1/(areas|apps|functions))", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "test_peer", 5000);
  auto result = client.fetch_entities();

  ASSERT_FALSE(result.has_value());
  const std::string & error = result.error();
  const std::string anchor = "answered the detail of Component 'ecu_1' as 'admin\\x0a[WARN] [forged]: zzz";
  ASSERT_NE(error.find(anchor), std::string::npos) << error;
  EXPECT_EQ(error.find('\n'), std::string::npos) << error;
  const std::string quoted = error.substr(error.find(" as '") + 5);
  EXPECT_LE(quoted.size(), kMaxQuotedPeerTextBytes + std::string("...'").size()) << error;
  EXPECT_EQ(quoted.substr(quoted.size() - 4), "...'") << error;

  svr.stop();
  t.join();
}

// Asset-identity survives a full peer round-trip: a Component with an identity
// nameplate is serialized via Component::to_json (as a peer would emit it under
// x-medkit.identity), parsed back by PeerClient::fetch_entities, then merged into a
// local entity by EntityMerger. The remote nameplate must be preserved end-to-end.
// Refs #482
TEST(PeerClientHappyPath, asset_identity_survives_fetch_and_merge) {
  // Build the remote Component with a populated identity and serialize it exactly the
  // way the gateway emits component detail responses.
  Component remote;
  remote.id = "plc_1";
  remote.name = "Line PLC";
  remote.identity.manufacturer = "Siemens AG";
  remote.identity.serial_number = "SN-42";
  remote.identity.firmware_version = "2.9.4";
  remote.identity.extra["slot"] = "3";
  remote.identity.provenance["serial_number"] = "opcua";
  const std::string remote_detail = remote.to_json().dump();

  httplib::Server svr;
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [&](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"plc_1","name":"Line PLC"}]})", "application/json");
  });
  svr.Get("/api/v1/components/plc_1", [&](const httplib::Request &, httplib::Response & res) {
    res.set_content(remote_detail, "application/json");
  });
  svr.Get("/api/v1/components/plc_1/subcomponents", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  int port = svr.bind_to_any_port("127.0.0.1");
  std::thread t([&]() {
    svr.listen_after_bind();
  });
  // stop() only interrupts a server that is already listening.
  svr.wait_until_ready();

  PeerClient client("http://127.0.0.1:" + std::to_string(port), "peer_plc", 5000);
  auto result = client.fetch_entities();
  svr.stop();
  t.join();

  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->components.size(), 1u);
  const auto & parsed = result->components[0].identity;

  // parse_component must have read x-medkit.identity back into the model.
  EXPECT_EQ(parsed.manufacturer, "Siemens AG");
  EXPECT_EQ(parsed.serial_number, "SN-42");
  EXPECT_EQ(parsed.firmware_version, "2.9.4");
  EXPECT_EQ(parsed.extra.at("slot"), "3");
  EXPECT_EQ(parsed.provenance.at("serial_number"), "opcua");

  // Collision merge: a local component with the same id but no identity must inherit
  // the remote nameplate (gap-fill), and a remote-only component carries it directly.
  Component local;
  local.id = "plc_1";
  local.name = "Line PLC";
  local.source = "manifest";

  EntityMerger merger("peer_plc");
  auto merged = merger.merge_components({local}, result->components);
  ASSERT_EQ(merged.size(), 1u);
  const auto & merged_id = merged[0].identity;
  EXPECT_EQ(merged_id.manufacturer, "Siemens AG");
  EXPECT_EQ(merged_id.serial_number, "SN-42");
  EXPECT_EQ(merged_id.firmware_version, "2.9.4");
  EXPECT_EQ(merged_id.extra.at("slot"), "3");
}

// =============================================================================
// Availability read-back
//
// `x-medkit.available` is emitted only when false, so absence is the peer
// saying the entity is reachable. Both directions are pinned here because the
// two failures are opposite and equally silent: dropping the read reports every
// unreachable entity of every peer as reachable, and defaulting to false
// reports every healthy one as unreachable.
// =============================================================================

namespace {

/// Serve the four collection roots a fetch always reads, so a test only has to
/// describe the routes it is actually about. httplib answers with the first
/// handler that matches, so this is installed AFTER the routes a test defines
/// itself and only fills in the ones it left out.
void install_empty_roots(httplib::Server & svr) {
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
}

/// A SOVD error body carrying the ``not-responding`` code, which is what a
/// gateway answers on every route of an entity whose contributor went quiet.
std::string not_responding_body(const std::string & member_id) {
  return nlohmann::json(
             {{"error_code", ERR_NOT_RESPONDING}, {"message", "Member '" + member_id + "' is not available"}})
      .dump();
}

/// Listen on a random port for the life of the scope. A failed ASSERT returns
/// from the test body, so a hand-written stop/join at the end of it never runs
/// and the listening thread outlives its server.
class ScopedServer {
 public:
  explicit ScopedServer(httplib::Server & svr) : svr_(svr) {
    port_ = svr_.bind_to_any_port("127.0.0.1");
    thread_ = std::thread([this]() {
      svr_.listen_after_bind();
    });
    // stop() only interrupts a server that is already listening.
    svr_.wait_until_ready();
  }

  ~ScopedServer() {
    svr_.stop();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  ScopedServer(const ScopedServer &) = delete;
  ScopedServer & operator=(const ScopedServer &) = delete;
  ScopedServer(ScopedServer &&) = delete;
  ScopedServer & operator=(ScopedServer &&) = delete;

  std::string url() const {
    return "http://127.0.0.1:" + std::to_string(port_);
  }

 private:
  httplib::Server & svr_;
  std::thread thread_;
  int port_{0};
};

}  // namespace

TEST(PeerClientAvailability, a_peers_statement_that_an_entity_is_unreachable_is_carried) {
  httplib::Server svr;

  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu-live","name":"ecu-live"},{"id":"ecu-quiet","name":"ecu-quiet"}]})",
                    "application/json");
  });
  // A 200 detail that names the entity unreachable. This is the only account of
  // the entity the aggregator gets, so the flag has to come off the body.
  svr.Get("/api/v1/components/ecu-quiet", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"ecu-quiet","name":"ecu-quiet","x-medkit":{"source":"manifest","available":false}})",
                    "application/json");
  });
  svr.Get("/api/v1/components/ecu-live", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"ecu-live","name":"ecu-live","x-medkit":{"source":"manifest"}})", "application/json");
  });
  svr.Get(R"(/api/v1/components/([^/]+)/subcomponents)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"app-live","name":"app-live","x-medkit":{"source":"manifest","is_online":true}},
          {"id":"app-quiet","name":"app-quiet","x-medkit":{"source":"manifest","available":false}}
        ]})",
        "application/json");
  });
  svr.Get(R"(/api/v1/apps/([^/]+)/operations)", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << result.error();

  ASSERT_EQ(result->components.size(), 2u);
  EXPECT_EQ(result->components[0].id, "ecu-live");
  EXPECT_TRUE(result->components[0].available) << "an entity the peer said nothing about was marked unreachable";
  EXPECT_EQ(result->components[1].id, "ecu-quiet");
  EXPECT_FALSE(result->components[1].available) << "the peer's statement that ecu-quiet is unreachable was dropped";

  ASSERT_EQ(result->apps.size(), 2u);
  EXPECT_EQ(result->apps[0].id, "app-live");
  EXPECT_TRUE(result->apps[0].available) << "an app the peer said nothing about was marked unreachable";
  EXPECT_EQ(result->apps[1].id, "app-quiet");
  EXPECT_FALSE(result->apps[1].available) << "the peer's statement that app-quiet is unreachable was dropped";
}

TEST(PeerClientAvailability, a_nested_collection_that_says_not_responding_does_not_abort_the_fetch) {
  httplib::Server svr;

  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu-quiet","name":"ecu-quiet"}]})", "application/json");
  });
  svr.Get("/api/v1/components/ecu-quiet", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"ecu-quiet","name":"ecu-quiet","x-medkit":{"source":"manifest","available":false}})",
                    "application/json");
  });
  // Every route of a retained member answers 504 not-responding, the nested
  // collections included. Read as a failed request it would discard the peer's
  // whole picture, including the entities that are perfectly reachable.
  svr.Get("/api/v1/components/ecu-quiet/subcomponents", [](const httplib::Request &, httplib::Response & res) {
    res.status = 504;
    res.set_content(not_responding_body("ecu-quiet"), "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"app-quiet","name":"app-quiet","x-medkit":{"available":false}}]})",
                    "application/json");
  });
  svr.Get("/api/v1/apps/app-quiet/operations", [](const httplib::Request &, httplib::Response & res) {
    res.status = 504;
    res.set_content(not_responding_body("app-quiet"), "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << "one unreachable member discarded the peer's whole picture: " << result.error();

  ASSERT_EQ(result->components.size(), 1u);
  EXPECT_FALSE(result->components[0].available);
  ASSERT_EQ(result->apps.size(), 1u);
  EXPECT_FALSE(result->apps[0].available);
}

TEST(PeerClientAvailability, a_504_that_is_not_a_statement_about_an_entity_still_fails_the_fetch) {
  httplib::Server svr;

  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"ecu-a","name":"ecu-a"}]})", "application/json");
  });
  svr.Get("/api/v1/components/ecu-a", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"id":"ecu-a","name":"ecu-a"})", "application/json");
  });
  // 504 without the not-responding code is an upstream proxy timing out, which
  // says nothing about the entity and leaves a hole in the picture.
  svr.Get("/api/v1/components/ecu-a/subcomponents", [](const httplib::Request &, httplib::Response & res) {
    res.status = 504;
    res.set_content(R"({"error_code":"vendor-error","message":"upstream timed out"})", "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  EXPECT_FALSE(result.has_value()) << "a gateway timeout was read as a statement that an entity is unreachable";
}

// =============================================================================
// A peer's topics
//
// An App's topics are discovered from the ROS graph, never declared, so what the
// peer reports on its own data route is the only record of them this gateway can
// have. Without it nothing here maps a peer's topic to the member that owns it,
// and the id a single-provider topic is listed under - the bare path - is
// unroutable.
// =============================================================================

TEST(PeerClientTopics, a_peers_topics_are_read_into_the_merged_app) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"nav","name":"Navigation"}]})", "application/json");
  });
  svr.Get("/api/v1/apps/nav/operations", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps/nav/data", [](const httplib::Request & req, httplib::Response & res) {
    // The peer must not re-ask ITS peers, or a bidirectionally peered pair bounces.
    EXPECT_EQ(req.get_header_value("X-Medkit-No-Fan-Out"), "1");
    res.set_content(
        R"({"items":[
          {"id":"/nav/pose","name":"/nav/pose","x-medkit":{"ros2":{"topic":"/nav/pose","direction":"publish"}}},
          {"id":"/nav/goal","name":"/nav/goal","x-medkit":{"ros2":{"topic":"/nav/goal","direction":"subscribe"}}},
          {"id":"/nav/odom","name":"/nav/odom","x-medkit":{"ros2":{"topic":"/nav/odom","direction":"both"}}}
        ]})",
        "application/json");
  });
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/components", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/functions", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << result.error();

  ASSERT_EQ(result->apps.size(), 1u);
  const auto & app = result->apps[0];
  EXPECT_EQ(app.topics.publishes, (std::vector<std::string>{"/nav/pose", "/nav/odom"}));
  EXPECT_EQ(app.topics.subscribes, (std::vector<std::string>{"/nav/goal", "/nav/odom"}));
}

TEST(PeerClientTopics, an_item_that_does_not_describe_a_topic_is_not_recorded_as_one) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"plc","name":"PLC bridge"}]})", "application/json");
  });
  svr.Get("/api/v1/apps/plc/operations", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  // A plugin's data point carries no ROS metadata at all, and a topic with no
  // direction says nothing about which side the App is on. Recorded anyway, each
  // would attribute a topic to a member that may not have it, and a bare id
  // built on that attribution is dispatched to the wrong gateway.
  svr.Get("/api/v1/apps/plc/data", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(
        R"({"items":[
          {"id":"tank_level","name":"tank_level","category":"currentData"},
          {"id":"valve","name":"valve","x-medkit":{"source":"opcua"}},
          {"id":"pump","name":"pump","x-medkit":{"ros2":{"type":"std_msgs/msg/Float32"}}},
          {"id":"/plc/raw","name":"/plc/raw","x-medkit":{"ros2":{"topic":"/plc/raw"}}},
          {"id":"/plc/aux","name":"/plc/aux","x-medkit":{"ros2":{"topic":"/plc/aux","direction":"sideways"}}}
        ]})",
        "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << result.error();

  ASSERT_EQ(result->apps.size(), 1u);
  EXPECT_TRUE(result->apps[0].topics.publishes.empty())
      << "an item that names no ROS topic was recorded as a published one";
  EXPECT_TRUE(result->apps[0].topics.subscribes.empty())
      << "an item that names no ROS topic was recorded as a subscribed one";
}

TEST(PeerClientTopics, a_peer_without_the_data_route_still_describes_its_apps) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"nav","name":"Navigation"}]})", "application/json");
  });
  // A gateway old enough not to serve the data route answers 404. Aggregation
  // works across that version boundary: the App is described by everything else
  // the peer does offer, and the missing route is reported rather than fatal.
  svr.Get("/api/v1/apps/nav/operations", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"name":"calibrate","x-medkit":{"ros2":{"service":"/nav/calibrate"}}}]})",
                    "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << "an absent data route discarded the peer's picture: " << result.error();

  ASSERT_EQ(result->apps.size(), 1u);
  EXPECT_EQ(result->apps[0].services.size(), 1u) << "the operations route was skipped along with the data route";
  EXPECT_TRUE(result->apps[0].topics.publishes.empty());
  EXPECT_NE(std::find(result->absent_routes.begin(), result->absent_routes.end(), "/apps/{id}/data"),
            result->absent_routes.end())
      << "the missing route was not reported";
}

TEST(PeerClientTopics, a_data_route_that_says_not_responding_does_not_abort_the_fetch) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"app-quiet","name":"app-quiet","x-medkit":{"available":false}}]})",
                    "application/json");
  });
  svr.Get("/api/v1/apps/app-quiet/operations", [](const httplib::Request &, httplib::Response & res) {
    res.status = 504;
    res.set_content(not_responding_body("app-quiet"), "application/json");
  });
  // Every route of a retained member answers 504 not-responding, the data route
  // included. Read as a failed request it would discard the peer's whole picture.
  svr.Get("/api/v1/apps/app-quiet/data", [](const httplib::Request &, httplib::Response & res) {
    res.status = 504;
    res.set_content(not_responding_body("app-quiet"), "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "peer_b", 5000);
  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << "one unreachable member discarded the peer's whole picture: " << result.error();

  ASSERT_EQ(result->apps.size(), 1u);
  EXPECT_FALSE(result->apps[0].available);
  EXPECT_TRUE(result->apps[0].topics.publishes.empty());
}

// =============================================================================
// Response size limit and request deadline
// =============================================================================

namespace {

/// MAX_PEER_RESPONSE_SIZE in peer_client.cpp.
constexpr size_t kResponseLimit = 10 * 1024 * 1024;

/// Set once by one thread, waited for with a deadline by another.
class Event {
 public:
  void set() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      set_ = true;
    }
    changed_.notify_all();
  }

  bool wait_for(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_for(lock, timeout, [this]() {
      return set_;
    });
  }

 private:
  std::mutex mutex_;
  std::condition_variable changed_;
  bool set_{false};
};

}  // namespace

TEST(PeerResponseLimit, a_chunked_answer_without_a_length_is_cut_at_the_limit) {
  // Far past the limit: a read that does not stop at it takes all of it.
  constexpr size_t kOffered = 96 * 1024 * 1024;
  std::atomic<size_t> written{0};
  Event finished;
  httplib::Server svr;
  svr.Get("/api/v1/components/big/data", [&](const httplib::Request &, httplib::Response & res) {
    res.set_chunked_content_provider(
        "application/json",
        [&](size_t /*offset*/, httplib::DataSink & sink) {
          const std::string chunk(64 * 1024, 'a');
          if (written.load() >= kOffered) {
            sink.done();
            return true;
          }
          if (!sink.write(chunk.data(), chunk.size())) {
            return false;
          }
          written += chunk.size();
          return true;
        },
        // Runs however the response ends: cpp-httplib stops calling the
        // provider once the socket is no longer writable.
        [&](bool /*success*/) {
          finished.set();
        });
  });
  ScopedServer running(svr);
  PeerClient client(running.url(), "chunked_peer", 10000);

  auto result = client.forward_and_get_json("GET", "/api/v1/components/big/data");
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().kind, PeerFailureKind::kTooLarge) << result.error().message;
  ASSERT_TRUE(finished.wait_for(std::chrono::seconds(30))) << "the peer could still send after the call returned";
  // The socket buffers of both ends hold some MB on top of what the gateway read.
  EXPECT_LT(written.load(), kResponseLimit + 38u * 1024 * 1024)
      << "the gateway took " << written.load() << " bytes of an answer it refuses past " << kResponseLimit;
}

TEST(PeerResponseLimit, an_answer_of_exactly_the_limit_is_read_and_one_byte_more_is_not) {
  // A JSON string, so a body of any length is valid JSON.
  const auto body_of = [](size_t size) {
    return "\"" + std::string(size - 2, 'a') + "\"";
  };
  httplib::Server svr;
  svr.Get("/api/v1/components/at/data", [&](const httplib::Request &, httplib::Response & res) {
    res.set_content(body_of(kResponseLimit), "application/json");
  });
  svr.Get("/api/v1/components/past/data", [&](const httplib::Request &, httplib::Response & res) {
    res.set_content(body_of(kResponseLimit + 1), "application/json");
  });
  ScopedServer running(svr);
  PeerClient client(running.url(), "limit_peer", 10000);

  auto at = client.forward_and_get_json("GET", "/api/v1/components/at/data");
  ASSERT_TRUE(at.has_value()) << at.error().message;
  ASSERT_TRUE(at->is_string());
  EXPECT_EQ(at->get_ref<const std::string &>().size(), kResponseLimit - 2);

  auto past = client.forward_and_get_json("GET", "/api/v1/components/past/data");
  ASSERT_FALSE(past.has_value());
  EXPECT_EQ(past.error().kind, PeerFailureKind::kTooLarge) << past.error().message;
}

TEST(PeerRequestDeadline, a_peer_that_keeps_sending_is_stopped_at_the_deadline) {
  httplib::Server svr;
  svr.Get("/api/v1/components/drip/data", [](const httplib::Request &, httplib::Response & res) {
    res.set_chunked_content_provider("application/json", [](size_t /*offset*/, httplib::DataSink & sink) {
      // One byte well inside every read budget: each read succeeds, the answer never ends.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      return sink.write(" ", 1);
    });
  });
  ScopedServer running(svr);
  // Connect, metadata read, forward read, write, request deadline. The deadline
  // of a metadata request is then its budgets added up, 200 + 200 + 300 ms.
  PeerClient client(running.url(), "dripping_peer", PeerTimeouts{200, 300, 300, 200, 100});

  const auto started = std::chrono::steady_clock::now();
  auto result = client.forward_and_get_json("GET", "/api/v1/components/drip/data");
  const auto elapsed = std::chrono::steady_clock::now() - started;

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().kind, PeerFailureKind::kTimeout) << result.error().message;
  EXPECT_NE(result.error().message.find("aggregation.request_deadline_ms (700ms"), std::string::npos)
      << result.error().message;
  EXPECT_GE(elapsed, std::chrono::milliseconds(700)) << "the call ended before its deadline";
  EXPECT_LT(elapsed, std::chrono::seconds(10)) << "the call ran on long past its deadline";
}

// =============================================================================
// PeerCallRegistry
// =============================================================================

namespace {

/// A connected pair of sockets, closed with the scope. One end stands for the
/// socket of a request.
class SocketPair {
 public:
  SocketPair() {
    if (::socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, fds_.data()) != 0) {
      throw std::system_error(errno, std::generic_category(), "socketpair");
    }
  }

  ~SocketPair() {
    ::close(fds_[0]);
    ::close(fds_[1]);
  }

  SocketPair(const SocketPair &) = delete;
  SocketPair & operator=(const SocketPair &) = delete;
  SocketPair(SocketPair &&) = delete;
  SocketPair & operator=(SocketPair &&) = delete;

  int request_end() const {
    return fds_[0];
  }

 private:
  std::array<int, 2> fds_{-1, -1};
};

/// True once `sock` has been shut down, waiting for it at most `timeout`. No
/// one writes to the pair, so a readable end is one that reads end of file.
bool shut_within(int sock, std::chrono::milliseconds timeout) {
  pollfd watched{};
  watched.fd = sock;
  watched.events = static_cast<decltype(watched.events)>(POLLIN | POLLRDHUP);
  if (::poll(&watched, 1, static_cast<int>(timeout.count())) <= 0) {
    return false;
  }
  char byte = 0;
  return ::recv(sock, &byte, 1, MSG_DONTWAIT) == 0;
}

}  // namespace

TEST(PeerCallRegistry, a_request_still_running_at_its_deadline_has_its_socket_shut) {
  PeerCallRegistry registry;
  httplib::Client cli("http://127.0.0.1:1");
  SocketPair socket;
  registry.add(&cli);
  registry.arm(&cli, std::chrono::milliseconds(50));
  registry.attach_socket(&cli, socket.request_end());

  EXPECT_TRUE(shut_within(socket.request_end(), std::chrono::seconds(10)));
  EXPECT_TRUE(registry.expired(&cli));
  EXPECT_TRUE(registry.disarm(&cli)) << "a request stopped at its deadline is not reported as such";
  registry.remove(&cli);
}

TEST(PeerCallRegistry, a_request_that_returns_before_its_deadline_is_not_stopped) {
  PeerCallRegistry registry;
  httplib::Client cli("http://127.0.0.1:1");
  SocketPair socket;
  registry.add(&cli);
  registry.arm(&cli, std::chrono::hours(1));
  registry.attach_socket(&cli, socket.request_end());

  EXPECT_FALSE(registry.expired(&cli));
  EXPECT_FALSE(registry.disarm(&cli));
  EXPECT_FALSE(shut_within(socket.request_end(), std::chrono::milliseconds(0)))
      << "disarming shut the socket of a request that ended in time";
  registry.remove(&cli);
}

TEST(PeerCallRegistry, a_socket_attached_after_the_deadline_is_shut_at_once) {
  PeerCallRegistry registry;
  httplib::Client cli("http://127.0.0.1:1");
  SocketPair socket;
  registry.add(&cli);
  registry.arm(&cli, std::chrono::milliseconds(1));
  // The reaper marks the request when the deadline passes.
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!registry.expired(&cli) && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_TRUE(registry.expired(&cli)) << "premise: the deadline passed before the socket existed";

  registry.attach_socket(&cli, socket.request_end());
  EXPECT_TRUE(shut_within(socket.request_end(), std::chrono::milliseconds(0)));
  EXPECT_TRUE(registry.disarm(&cli));
  registry.remove(&cli);
}

TEST(PeerCallRegistry, stop_all_shuts_the_socket_of_every_request_in_flight) {
  PeerCallRegistry registry;
  httplib::Client first("http://127.0.0.1:1");
  httplib::Client second("http://127.0.0.1:1");
  SocketPair first_socket;
  SocketPair second_socket;
  for (auto [cli, sock] : {std::pair<httplib::Client *, int>{&first, first_socket.request_end()},
                           std::pair<httplib::Client *, int>{&second, second_socket.request_end()}}) {
    registry.add(cli);
    registry.arm(cli, std::chrono::hours(1));
    registry.attach_socket(cli, sock);
  }

  registry.stop_all();
  EXPECT_TRUE(shut_within(first_socket.request_end(), std::chrono::milliseconds(0)));
  EXPECT_TRUE(shut_within(second_socket.request_end(), std::chrono::milliseconds(0)));
  // Stopped for shutdown, which a caller answers differently from a deadline.
  EXPECT_FALSE(registry.disarm(&first));
  EXPECT_FALSE(registry.disarm(&second));
  registry.remove(&first);
  registry.remove(&second);
}

// =============================================================================
// Shutdown
// =============================================================================

TEST(PeerClientShutdown, a_forward_in_flight_is_canceled_and_a_later_one_never_reaches_the_peer) {
  Event entered;
  Event released;
  std::atomic<int> later_calls{0};
  httplib::Server svr;
  svr.Get("/api/v1/apps/held/data", [&](const httplib::Request &, httplib::Response & res) {
    // A peer that has the request and does not answer it.
    entered.set();
    released.wait_for(std::chrono::seconds(60));
    res.set_content(R"({"items":[]})", "application/json");
  });
  svr.Get("/api/v1/apps/later/data", [&](const httplib::Request &, httplib::Response & res) {
    ++later_calls;
    res.set_content(R"({"items":[]})", "application/json");
  });
  ScopedServer running(svr);
  // Read budgets far longer than the test may take.
  PeerClient client(running.url(), "held_peer", PeerTimeouts{1000, 30000, 30000, 1000, 60000});

  httplib::Response held;
  std::thread call([&]() {
    httplib::Request req;
    req.method = "GET";
    req.path = "/api/v1/apps/held/data";
    client.forward_request(req, held);
  });
  const bool reached = entered.wait_for(std::chrono::seconds(10));
  const auto started = std::chrono::steady_clock::now();
  client.shutdown();
  call.join();
  const auto waited = std::chrono::steady_clock::now() - started;
  // The held handler returns before the server is stopped.
  released.set();

  ASSERT_TRUE(reached) << "premise: the peer never received the request";
  EXPECT_LT(waited, std::chrono::seconds(10)) << "shutdown waited for the peer's answer";
  EXPECT_EQ(held.status, 503) << held.body;
  auto body = nlohmann::json::parse(held.body, nullptr, false);
  ASSERT_TRUE(body.is_object()) << held.body;
  EXPECT_EQ(body.value("vendor_code", ""), "x-medkit-peer-unavailable");

  httplib::Request later;
  later.method = "GET";
  later.path = "/api/v1/apps/later/data";
  httplib::Response refused;
  client.forward_request(later, refused);
  EXPECT_EQ(refused.status, 503);
  EXPECT_EQ(later_calls.load(), 0) << "a forward after shutdown reached the peer";
}

// =============================================================================
// judge_peer_json: the value bound
// =============================================================================

TEST(PeerJsonValues, values_are_counted_at_every_level_up_to_the_bound) {
  EXPECT_EQ(judge_peer_json("[1,2,3]", kMaxPeerJsonDepth, 3), PeerJsonShape::kAcceptable);
  EXPECT_EQ(judge_peer_json("[1,2,3,4]", kMaxPeerJsonDepth, 3), PeerJsonShape::kTooManyValues);
  // The member a, the element 1, the member b.
  EXPECT_EQ(judge_peer_json(R"({"a":[1],"b":2})", kMaxPeerJsonDepth, 3), PeerJsonShape::kAcceptable);
  EXPECT_EQ(judge_peer_json(R"({"a":[1,2],"b":2})", kMaxPeerJsonDepth, 3), PeerJsonShape::kTooManyValues);
  // An empty container holds no value; a comma inside a string separates none.
  EXPECT_EQ(judge_peer_json("[[],{},[]]", kMaxPeerJsonDepth, 3), PeerJsonShape::kAcceptable);
  EXPECT_EQ(judge_peer_json(R"(["a,b,c,d"])", kMaxPeerJsonDepth, 1), PeerJsonShape::kAcceptable);
  EXPECT_EQ(judge_peer_json(R"(["a\",b"])", kMaxPeerJsonDepth, 1), PeerJsonShape::kAcceptable);
}

TEST(PeerJsonValues, the_default_bound_admits_a_million_values_and_no_more) {
  const auto list_of = [](size_t values) {
    std::string text = "[0";
    for (size_t i = 1; i < values; ++i) {
      text += ",0";
    }
    return text + "]";
  };
  EXPECT_EQ(judge_peer_json(list_of(kMaxPeerJsonValues)), PeerJsonShape::kAcceptable);
  EXPECT_EQ(judge_peer_json(list_of(kMaxPeerJsonValues + 1)), PeerJsonShape::kTooManyValues);
  EXPECT_EQ(describe_peer_json_shape(PeerJsonShape::kTooManyValues), "holds more than 1000000 values");
}

// =============================================================================
// is_json_media_type
// =============================================================================

TEST(PeerJsonMediaType, a_json_media_type_is_recognised_in_any_case) {
  EXPECT_TRUE(is_json_media_type("application/json"));
  EXPECT_TRUE(is_json_media_type("Application/JSON; charset=utf-8"));
  EXPECT_TRUE(is_json_media_type("APPLICATION/PROBLEM+JSON"));
  EXPECT_TRUE(is_json_media_type("application/problem+json"));
  EXPECT_FALSE(is_json_media_type("application/x-jsonlines"));
  EXPECT_FALSE(is_json_media_type("application/octet-stream"));
  EXPECT_FALSE(is_json_media_type(""));
}

// =============================================================================
// What one refresh keeps of a peer (FetchBudget)
// =============================================================================

namespace {

/// Budgets of 10 s each and a fetch deadline of 10 minutes. These cases are
/// about other bounds of a fetch, so the fetch deadline is kept out of their way.
PeerTimeouts without_fetch_deadline() {
  auto timeouts = PeerTimeouts::uniform(10000);
  timeouts.fetch_deadline_ms = 600000;
  return timeouts;
}

}  // namespace

TEST(PeerFetchBudget, a_refresh_past_the_record_bound_fails_the_fetch) {
  // 1000 Apps of 250 tags each are 251,000 records, past 250,000. Every
  // answer stays inside the size and value bounds.
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    nlohmann::json items = nlohmann::json::array();
    const nlohmann::json tags(std::vector<std::string>(250, "t"));
    for (int i = 0; i < 1000; ++i) {
      items.push_back({{"id", "app_" + std::to_string(i)}, {"name", "app"}, {"tags", tags}});
    }
    res.set_content(nlohmann::json({{"items", items}}).dump(), "application/json");
  });
  install_empty_roots(svr);
  ScopedServer running(svr);
  PeerClient client(running.url(), "tagged_peer", without_fetch_deadline());

  auto result = client.fetch_entities();
  ASSERT_FALSE(result.has_value());
  EXPECT_NE(result.error().find("more than 250000 records"), std::string::npos) << result.error();
}

TEST(PeerFetchBudget, a_refresh_past_the_text_bound_fails_the_fetch) {
  // 9 MiB of description on an Area and 8 MiB on an App, each answer inside
  // the 10 MB limit, 17 MiB in one refresh.
  httplib::Server svr;
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    const nlohmann::json area{{"id", "area_a"}, {"name", "a"}, {"description", std::string(9 * 1024 * 1024, 'd')}};
    res.set_content(nlohmann::json({{"items", {area}}}).dump(), "application/json");
  });
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    const nlohmann::json app{{"id", "app_a"}, {"name", "a"}, {"description", std::string(8 * 1024 * 1024, 'd')}};
    res.set_content(nlohmann::json({{"items", {app}}}).dump(), "application/json");
  });
  install_empty_roots(svr);
  ScopedServer running(svr);
  PeerClient client(running.url(), "wordy_peer", without_fetch_deadline());

  auto result = client.fetch_entities();
  ASSERT_FALSE(result.has_value());
  EXPECT_NE(result.error().find("more than 16 MiB of text"), std::string::npos) << result.error();
}

TEST(PeerFetchBudget, a_detail_that_replaces_its_list_entry_is_charged_once) {
  // 200,001 records in the list and the same in the detail: charged twice they
  // pass the 250,000 bound.
  const nlohmann::json component{
      {"id", "ecu"}, {"name", "ecu"}, {"tags", nlohmann::json(std::vector<std::string>(200000, "t"))}};
  httplib::Server svr;
  svr.Get("/api/v1/components", [&](const httplib::Request &, httplib::Response & res) {
    res.set_content(nlohmann::json({{"items", {component}}}).dump(), "application/json");
  });
  svr.Get("/api/v1/components/ecu", [&](const httplib::Request &, httplib::Response & res) {
    res.set_content(component.dump(), "application/json");
  });
  svr.Get("/api/v1/components/ecu/subcomponents", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  install_empty_roots(svr);
  ScopedServer running(svr);
  PeerClient client(running.url(), "detailed_peer", without_fetch_deadline());

  auto result = client.fetch_entities();
  ASSERT_TRUE(result.has_value()) << result.error();
  ASSERT_EQ(result->components.size(), 1u);
  EXPECT_EQ(result->components[0].tags.size(), 200000u);
}

// =============================================================================
// PeerResolver
// =============================================================================

TEST(PeerResolver, peer_host_port_reads_a_peer_url_as_the_http_client_does) {
  const auto expect_host_port = [](const std::string & url, const std::string & host, int port) {
    const auto read = peer_host_port(url);
    ASSERT_TRUE(read.has_value()) << url;
    EXPECT_EQ(read->host, host) << url;
    EXPECT_EQ(read->port, port) << url;
  };
  expect_host_port("http://peer.local:8081", "peer.local", 8081);
  expect_host_port("http://peer.local", "peer.local", 80);
  expect_host_port("https://peer.local", "peer.local", 443);
  expect_host_port("http://[::1]:9000", "::1", 9000);
  expect_host_port("peer.local:7000", "peer.local", 7000);
  EXPECT_FALSE(peer_host_port("http://[::1").has_value());
  EXPECT_FALSE(peer_host_port("http://:8080").has_value());
}

TEST(PeerResolver, an_ip_address_is_not_looked_up_and_localhost_resolves_to_loopback) {
  PeerResolver by_address("http://127.0.0.1:8080");
  const auto address = by_address.resolve(std::chrono::seconds(1));
  EXPECT_TRUE(address.outcome == PeerResolver::Outcome::kResolved);
  EXPECT_TRUE(address.addresses.empty()) << "an IP address was looked up";

  PeerResolver by_name("http://localhost:8080");
  EXPECT_EQ(by_name.host(), "localhost");
  const auto name = by_name.resolve(std::chrono::seconds(5));
  ASSERT_TRUE(name.outcome == PeerResolver::Outcome::kResolved);
  ASSERT_FALSE(name.addresses.empty());
  for (const auto & resolved : name.addresses) {
    EXPECT_TRUE(resolved.rfind("127.", 0) == 0 || resolved == "::1") << resolved;
  }
}

TEST(PeerResolver, after_cancel_a_lookup_is_not_waited_for) {
  PeerResolver resolver("http://localhost:8080");
  resolver.cancel();
  EXPECT_TRUE(resolver.resolve(std::chrono::seconds(10)).outcome == PeerResolver::Outcome::kCanceled);
}

namespace {

/// A peer named by host name that answers /health; thread starts refused
/// through RLIMIT_NPROC for one check. The exit status says what happened.
int check_a_named_peer_while_no_thread_can_start() {
  // The thread limit counts per real user and does not hold for root.
  if (::geteuid() == 0) {
    constexpr uid_t kNobody = 65534;
    if (::setresuid(kNobody, kNobody, kNobody) != 0) {
      std::fprintf(stderr, "premise: could not leave root: %s\n", std::strerror(errno));
      return 2;
    }
    // A change of user makes the process undumpable, which stops a sanitizer's
    // leak check at exit from attaching to its own threads.
    ::prctl(PR_SET_DUMPABLE, 1);
  }
  httplib::Server svr;
  svr.Get("/api/v1/health", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  ScopedServer running(svr);
  const auto port = running.url().substr(running.url().rfind(':') + 1);
  PeerClient client("http://localhost:" + port, "named_peer", 1000);
  client.check_health();
  if (!client.is_healthy()) {
    std::fprintf(stderr, "premise: the peer resolves and answers\n");
    return 3;
  }

  rlimit saved{};
  if (::getrlimit(RLIMIT_NPROC, &saved) != 0) {
    std::fprintf(stderr, "premise: getrlimit: %s\n", std::strerror(errno));
    return 4;
  }
  rlimit none = saved;
  none.rlim_cur = 1;
  if (::setrlimit(RLIMIT_NPROC, &none) != 0) {
    std::fprintf(stderr, "premise: setrlimit: %s\n", std::strerror(errno));
    return 4;
  }
  bool started = true;
  try {
    std::thread([]() {}).join();
  } catch (const std::system_error &) {
    started = false;
  }
  std::string threw;
  if (!started) {
    try {
      client.check_health();
    } catch (const std::system_error & e) {
      threw = e.what();
    }
  }
  const bool healthy_without_threads = client.is_healthy();
  ::setrlimit(RLIMIT_NPROC, &saved);
  if (started) {
    std::fprintf(stderr, "premise: a thread started under the limit\n");
    return 5;
  }
  if (!threw.empty()) {
    std::fprintf(stderr, "check_health threw when no lookup thread could start: %s\n", threw.c_str());
    return 6;
  }
  if (healthy_without_threads) {
    std::fprintf(stderr, "the peer was healthy although its name could not be looked up\n");
    return 7;
  }

  client.check_health();
  if (!client.is_healthy()) {
    std::fprintf(stderr, "the peer is unreachable after the thread limit was lifted\n");
    return 8;
  }
  return 0;
}

}  // namespace

// The case changes the process's thread limit, and as root its user, so it
// runs in a child of its own: the binary is re-executed for it.
TEST(PeerResolverDeathTest, a_lookup_thread_that_cannot_start_fails_the_call_and_the_next_call_looks_up_again) {
  ::testing::GTEST_FLAG(death_test_style) = "threadsafe";
  EXPECT_EXIT(std::exit(check_a_named_peer_while_no_thread_can_start()), ::testing::ExitedWithCode(0), "");
}

// =============================================================================
// A field of the wrong type
// =============================================================================

TEST(PeerClientFieldTypes, an_item_whose_id_is_not_a_string_fails_the_fetch) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":42,"name":"wrong_type"}]})", "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "typed_peer", 5000);
  auto result = client.fetch_entities();
  EXPECT_FALSE(result.has_value()) << "a wrong-typed id was dropped and the fetch published as complete, with "
                                   << (result ? result->apps.size() : 0u) << " apps";
}

TEST(PeerClientFieldTypes, an_item_whose_name_is_not_a_string_fails_the_fetch) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"typed_app","name":42}]})", "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "typed_peer", 5000);
  auto result = client.fetch_entities();
  EXPECT_FALSE(result.has_value());
}

TEST(PeerClientFieldTypes, an_item_that_is_not_an_object_fails_the_fetch) {
  httplib::Server svr;
  svr.Get("/api/v1/apps", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[42]})", "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "typed_peer", 5000);
  auto result = client.fetch_entities();
  ASSERT_FALSE(result.has_value()) << "an item that is not an object was dropped and the fetch published as complete";
  EXPECT_NE(result.error().find("not an object"), std::string::npos) << result.error();
}

TEST(PeerClientFieldTypes, a_nested_item_whose_id_is_not_a_string_fails_the_fetch) {
  httplib::Server svr;
  svr.Get("/api/v1/areas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":"zone","name":"zone"}]})", "application/json");
  });
  svr.Get("/api/v1/areas/zone/subareas", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[{"id":42,"name":"wrong_type"}]})", "application/json");
  });
  install_empty_roots(svr);

  ScopedServer running(svr);
  PeerClient client(running.url(), "typed_peer", 5000);
  auto result = client.fetch_entities();
  ASSERT_FALSE(result.has_value())
      << "a wrong-typed id in a nested list was dropped and the fetch published as complete";
  EXPECT_NE(result.error().find("id is not a string"), std::string::npos) << result.error();
}

// =============================================================================
// Health check: one missed check
// =============================================================================

TEST(PeerClientHealthRecheck, a_peer_that_misses_one_check_and_answers_the_next_stays_healthy) {
  std::atomic<int> asked{0};
  httplib::Server svr;
  svr.Get("/api/v1/health", [&asked](const httplib::Request &, httplib::Response & res) {
    if (asked.fetch_add(1) == 0) {
      // Every worker of the peer busy: the first answer comes after the read budget.
      std::this_thread::sleep_for(std::chrono::milliseconds(600));
    }
    res.set_content(R"({"status":"healthy"})", "application/json");
  });
  ScopedServer running(svr);
  // Health read budget 300 ms.
  PeerClient client(running.url(), "busy_peer", 300);

  client.check_health();
  EXPECT_TRUE(client.is_healthy()) << "one late /health marked a live peer unhealthy";
  EXPECT_EQ(asked.load(), 2);
}

TEST(PeerClientHealthRecheck, a_peer_that_misses_two_checks_in_a_row_is_unhealthy) {
  std::atomic<int> asked{0};
  httplib::Server svr;
  svr.Get("/api/v1/health", [&asked](const httplib::Request &, httplib::Response & res) {
    ++asked;
    res.status = 503;
    res.set_content(R"({"status":"busy"})", "application/json");
  });
  ScopedServer running(svr);
  PeerClient client(running.url(), "failing_peer", 300);

  client.check_health();
  EXPECT_FALSE(client.is_healthy());
  EXPECT_EQ(asked.load(), 2) << "the failed check was not asked again exactly once";
}

// =============================================================================
// Conditions a real process cannot produce on demand (peer_test_seams)
// =============================================================================

namespace {

void refuse_thread_start() {
  throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again), "thread limit");
}

/// Every thread start of the peer clients fails, for the life of the scope.
class NoThreadCanStart {
 public:
  NoThreadCanStart() {
    peer_test_seams::before_thread_start.store(&refuse_thread_start);
  }
  ~NoThreadCanStart() {
    peer_test_seams::before_thread_start.store(nullptr);
  }
  NoThreadCanStart(const NoThreadCanStart &) = delete;
  NoThreadCanStart & operator=(const NoThreadCanStart &) = delete;
  NoThreadCanStart(NoThreadCanStart &&) = delete;
  NoThreadCanStart & operator=(NoThreadCanStart &&) = delete;
};

int lookup_after_a_stall(const char * host, const char * port, const addrinfo * hints, addrinfo ** found) {
  // A resolver that is slow to answer.
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  return getaddrinfo(host, port, hints, found);
}

/// Every host name lookup answers after 500 ms, for the life of the scope.
class StalledResolver {
 public:
  StalledResolver() {
    peer_test_seams::lookup.store(&lookup_after_a_stall);
  }
  ~StalledResolver() {
    peer_test_seams::lookup.store(nullptr);
  }
  StalledResolver(const StalledResolver &) = delete;
  StalledResolver & operator=(const StalledResolver &) = delete;
  StalledResolver(StalledResolver &&) = delete;
  StalledResolver & operator=(StalledResolver &&) = delete;
};

std::string port_of(const std::string & url) {
  return url.substr(url.rfind(':') + 1);
}

}  // namespace

TEST(PeerClientThreadLimit, a_request_past_its_deadline_ends_there_when_no_thread_can_start) {
  httplib::Server svr;
  svr.Get("/api/v1/components/drip/data", [](const httplib::Request &, httplib::Response & res) {
    res.set_chunked_content_provider("application/json", [](size_t /*offset*/, httplib::DataSink & sink) {
      // One byte well inside every read budget: each read succeeds, the answer never ends.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      return sink.write(" ", 1);
    });
  });
  ScopedServer running(svr);
  // A deadline of 700 ms: the budgets added up, 200 + 200 + 300 ms.
  PeerClient client(running.url(), "dripping_peer", PeerTimeouts{200, 300, 300, 200, 100});
  NoThreadCanStart no_thread;

  const auto started = std::chrono::steady_clock::now();
  auto result = client.forward_and_get_json("GET", "/api/v1/components/drip/data");
  const auto elapsed = std::chrono::steady_clock::now() - started;

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().kind, PeerFailureKind::kTimeout) << result.error().message;
  EXPECT_NE(result.error().message.find("aggregation.request_deadline_ms (700ms"), std::string::npos)
      << result.error().message;
  EXPECT_LT(elapsed, std::chrono::seconds(10)) << "the call ran on long past its deadline";
}

TEST(PeerClientThreadLimit, shutdown_ends_a_request_in_flight_when_no_thread_can_start) {
  Event entered;
  Event released;
  httplib::Server svr;
  svr.Get("/api/v1/apps/held/data", [&](const httplib::Request &, httplib::Response & res) {
    // A peer that has the request and does not answer it.
    entered.set();
    released.wait_for(std::chrono::seconds(60));
    res.set_content(R"({"items":[]})", "application/json");
  });
  ScopedServer running(svr);
  // Budgets and a deadline far longer than the test may take: only the shutdown ends the call.
  auto client = std::make_unique<PeerClient>(running.url(), "held_peer", PeerTimeouts{1000, 30000, 30000, 1000, 60000});

  Event finished;
  httplib::Response held;
  std::thread call([&]() {
    httplib::Request req;
    req.method = "GET";
    req.path = "/api/v1/apps/held/data";
    client->forward_request(req, held);
    finished.set();
  });
  const bool reached = entered.wait_for(std::chrono::seconds(10));
  {
    NoThreadCanStart no_thread;
    EXPECT_NO_THROW(client->shutdown());
  }
  const bool ended = finished.wait_for(std::chrono::seconds(10));
  // The held handler returns before the server is stopped.
  released.set();
  if (ended) {
    call.join();
  } else {
    // The call waits in the registry for good: it and its client are left as they are.
    call.detach();
    static_cast<void>(client.release());
  }

  ASSERT_TRUE(reached) << "premise: the peer never received the request";
  ASSERT_TRUE(ended) << "the call never ended: it waits for a stop() that never started";
  EXPECT_EQ(held.status, 503) << held.body;
}

TEST(PeerClientThreadLimit, a_lookup_thread_that_cannot_start_is_not_reported_as_a_name_that_does_not_resolve) {
  httplib::Server svr;
  svr.Get("/api/v1/apps/sensor/data", [](const httplib::Request &, httplib::Response & res) {
    res.set_content(R"({"items":[]})", "application/json");
  });
  ScopedServer running(svr);
  // A host name, so the call needs a lookup thread.
  PeerClient client("http://localhost:" + port_of(running.url()), "named_peer", 1000);
  NoThreadCanStart no_thread;

  httplib::Request req;
  req.method = "GET";
  req.path = "/api/v1/apps/sensor/data";
  httplib::Response res;
  client.forward_request(req, res);

  EXPECT_EQ(res.status, 502) << res.body;
  auto body = nlohmann::json::parse(res.body, nullptr, false);
  ASSERT_TRUE(body.is_object()) << res.body;
  const auto message = body.value("message", "");
  EXPECT_NE(message.find("no thread could start"), std::string::npos) << message;
  EXPECT_EQ(message.find("does not resolve"), std::string::npos) << message;
}

TEST(AggregationManagerThreadLimit, a_peer_announced_when_no_thread_can_start_is_added_by_its_next_announcement) {
  AggregationConfig config;
  config.enabled = true;
  AggregationManager manager(config);
  {
    NoThreadCanStart no_thread;
    // The mDNS browse thread makes this call; an exception out of it ends the gateway.
    EXPECT_NO_THROW(manager.add_discovered_peer("http://192.168.1.50:8081", "announced_peer"));
    EXPECT_EQ(manager.peer_count(), 0u);
  }
  manager.add_discovered_peer("http://192.168.1.50:8081", "announced_peer");
  EXPECT_EQ(manager.peer_count(), 1u);
}

TEST(PeerClientFetchDeadline, a_stalled_lookup_ends_with_the_fetch_deadline) {
  httplib::Server svr;
  install_empty_roots(svr);
  ScopedServer running(svr);
  // Connect budget 1000 ms; the fetch has 100 ms.
  auto timeouts = PeerTimeouts::uniform(1000);
  timeouts.fetch_deadline_ms = 100;
  PeerClient client("http://localhost:" + port_of(running.url()), "slow_dns_peer", timeouts);
  StalledResolver stalled;

  const auto started = std::chrono::steady_clock::now();
  auto result = client.fetch_entities();
  const auto elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - started).count();

  ASSERT_FALSE(result.has_value());
  EXPECT_NE(result.error().find("fetch deadline"), std::string::npos) << result.error();
  EXPECT_LT(elapsed_ms, 400) << "the fetch waited for the stalled lookup past its 100 ms deadline";
}
