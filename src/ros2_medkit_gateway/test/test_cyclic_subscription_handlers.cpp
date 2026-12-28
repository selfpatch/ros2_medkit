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

#include <memory>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>

#include "null_gateway_services.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/managers/lock_manager.hpp"
#include "ros2_medkit_gateway/http/handlers/cyclic_subscription_handlers.hpp"
#include "typed_test_fixture.hpp"

using namespace ros2_medkit_gateway;
using namespace ros2_medkit_gateway::handlers;
// json alias already imported via the `using namespace` above (defined in
// core/auth/auth_models.hpp). A local `using json = nlohmann::json;` would
// shadow it and trip clang-diagnostic-shadow under clang-tidy.

// --- parse_resource_uri tests ---

// @verifies REQ_INTEROP_089
TEST(ParseResourceUriTest, DataCollectionWithTopic) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data/temperature");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->entity_type, "apps");
  EXPECT_EQ(result->entity_id, "node1");
  EXPECT_EQ(result->collection, "data");
  EXPECT_EQ(result->resource_path, "/temperature");
}

TEST(ParseResourceUriTest, FaultsCollectionNoPath) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/components/ecu1/faults");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->entity_type, "components");
  EXPECT_EQ(result->entity_id, "ecu1");
  EXPECT_EQ(result->collection, "faults");
  EXPECT_EQ(result->resource_path, "");
}

TEST(ParseResourceUriTest, FaultsCollectionWithId) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/faults/fault_001");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->collection, "faults");
  EXPECT_EQ(result->resource_path, "/fault_001");
}

TEST(ParseResourceUriTest, ConfigurationsCollection) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/components/ecu1/configurations/param1");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->collection, "configurations");
  EXPECT_EQ(result->resource_path, "/param1");
}

TEST(ParseResourceUriTest, VendorExtensionCollection) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/x-medkit-metrics/cpu_usage");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->collection, "x-medkit-metrics");
  EXPECT_EQ(result->resource_path, "/cpu_usage");
}

TEST(ParseResourceUriTest, FunctionVendorExtensionCollection) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/functions/func1/x-medkit-graph");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->entity_type, "functions");
  EXPECT_EQ(result->entity_id, "func1");
  EXPECT_EQ(result->collection, "x-medkit-graph");
  EXPECT_EQ(result->resource_path, "");
}

TEST(ParseResourceUriTest, MultiSegmentResourcePath) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data/parent/child/value");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->resource_path, "/parent/child/value");
}

TEST(ParseResourceUriTest, InvalidMissingCollection) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, InvalidMalformedUri) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/not/a/valid/uri");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, FunctionEntityTypeSupported) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/functions/func1/data/topic");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->entity_type, "functions");
  EXPECT_EQ(result->entity_id, "func1");
  EXPECT_EQ(result->collection, "data");
  EXPECT_EQ(result->resource_path, "/topic");
}

TEST(ParseResourceUriTest, PathTraversalRejected) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data/../../../etc/passwd");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, PathTraversalInMiddleRejected) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data/a/../b");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, BenignDoubleDotInSegmentAllowed) {
  // "/..foo" is not a traversal - '..' is part of a larger segment name
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data/..foo");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->resource_path, "/..foo");
}

TEST(ParseResourceUriTest, PathTraversalAtEndRejected) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data/a/..");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, DataCollectionEmptyResourcePath) {
  // data collection without a topic path - still parses, but handler rejects it
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/apps/node1/data");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->collection, "data");
  EXPECT_EQ(result->resource_path, "");
}

// --- parse_resource_uri: server-level update status ---

// @verifies REQ_INTEROP_089
TEST(ParseResourceUriTest, UpdateStatusUri) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/updates/my-package/status");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->entity_type, "");
  EXPECT_EQ(result->entity_id, "");
  EXPECT_EQ(result->collection, "updates");
  EXPECT_EQ(result->resource_path, "my-package");
}

TEST(ParseResourceUriTest, UpdateStatusUriWithHyphenatedId) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/updates/ADAS-v2-03-2154/status");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->collection, "updates");
  EXPECT_EQ(result->resource_path, "ADAS-v2-03-2154");
}

TEST(ParseResourceUriTest, UpdateStatusUriMissingStatus) {
  // /api/v1/updates/{id} without /status is not a subscribable resource
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/updates/my-package");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, UpdateStatusUriMissingId) {
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/updates//status");
  EXPECT_FALSE(result.has_value());
}

TEST(ParseResourceUriTest, UpdatesListNotSubscribable) {
  // /api/v1/updates (list endpoint) is not subscribable
  auto result = CyclicSubscriptionHandlers::parse_resource_uri("/api/v1/updates");
  EXPECT_FALSE(result.has_value());
}

// Error response format was previously asserted here against the legacy
// HandlerContext::send_error wrapper. Commit 30 removed that public
// surface; the canonical wire-format coverage now lives in
// test_primitives.cpp (write_generic_error / write_oauth2_error suites)
// and the per-route handler tests assert error bodies end-to-end via the
// typed router.

// --- validate_resource_path_support tests ---

namespace {

/// Fill `registry` the way the gateway fills its own: `data` and `updates`
/// narrow their payload to a named resource, the rest stream their whole
/// collection. ResourceSamplerRegistry holds a shared_mutex and so is neither
/// copyable nor movable - the caller owns the instance and passes it in.
void register_builtin_like_samplers(ResourceSamplerRegistry & registry) {
  auto stub = [](SovdEntityType, const std::string &,
                 const std::string &) -> tl::expected<nlohmann::json, std::string> {
    return nlohmann::json::object();
  };
  registry.register_sampler("data", stub, /*is_builtin=*/true, /*honours_resource_path=*/true);
  registry.register_sampler("updates", stub, /*is_builtin=*/true, /*honours_resource_path=*/true);
  registry.register_sampler("faults", stub, /*is_builtin=*/true);
  registry.register_sampler("configurations", stub, /*is_builtin=*/true);
  registry.register_sampler("logs", stub, /*is_builtin=*/true);
}

ParsedResourceUri parsed_uri(const std::string & resource) {
  auto parsed = CyclicSubscriptionHandlers::parse_resource_uri(resource);
  EXPECT_TRUE(parsed.has_value()) << "fixture URI must parse: " << resource;
  return parsed.value_or(ParsedResourceUri{});
}

}  // namespace

TEST(ValidateResourcePathSupportTest, ConfigurationsWithResourcePathRefused) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/components/ecu1/configurations/param1";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().code, ERR_X_MEDKIT_INVALID_RESOURCE_URI);
  EXPECT_NE(result.error().message.find("configurations"), std::string::npos);
  EXPECT_NE(result.error().message.find("streamed as a whole"), std::string::npos);
  EXPECT_EQ(result.error().params["collection"], "configurations");
  EXPECT_EQ(result.error().params["value"], resource);
}

TEST(ValidateResourcePathSupportTest, FaultsWithResourcePathRefused) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/apps/node1/faults/fault_001";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_NE(result.error().message.find("faults"), std::string::npos);
  EXPECT_EQ(result.error().params["collection"], "faults");
}

TEST(ValidateResourcePathSupportTest, LogsWithResourcePathRefused) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/apps/node1/logs/entry_7";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  ASSERT_FALSE(result.has_value());
  EXPECT_NE(result.error().message.find("logs"), std::string::npos);
}

TEST(ValidateResourcePathSupportTest, ConfigurationsWithoutResourcePathAccepted) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/components/ecu1/configurations";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  EXPECT_TRUE(result.has_value());
}

TEST(ValidateResourcePathSupportTest, FaultsWithoutResourcePathAccepted) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/apps/node1/faults";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  EXPECT_TRUE(result.has_value());
}

TEST(ValidateResourcePathSupportTest, DataWithTopicAccepted) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/apps/node1/data/temperature";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  EXPECT_TRUE(result.has_value());
}

TEST(ValidateResourcePathSupportTest, UpdateStatusPackageIdAccepted) {
  ResourceSamplerRegistry registry;
  register_builtin_like_samplers(registry);
  const std::string resource = "/api/v1/updates/my-package/status";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  EXPECT_TRUE(result.has_value());
}

TEST(ValidateResourcePathSupportTest, UndeclaredPluginSamplerRefusesResourcePath) {
  ResourceSamplerRegistry registry;
  registry.register_sampler(
      "x-medkit-metrics",
      [](SovdEntityType, const std::string &, const std::string &) -> tl::expected<nlohmann::json, std::string> {
        return nlohmann::json::object();
      });
  const std::string resource = "/api/v1/apps/node1/x-medkit-metrics/cpu_usage";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 400);
  EXPECT_EQ(result.error().params["collection"], "x-medkit-metrics");
}

TEST(ValidateResourcePathSupportTest, DeclaredPluginSamplerAcceptsResourcePath) {
  ResourceSamplerRegistry registry;
  registry.register_sampler(
      "x-medkit-metrics",
      [](SovdEntityType, const std::string &, const std::string &) -> tl::expected<nlohmann::json, std::string> {
        return nlohmann::json::object();
      },
      /*is_builtin=*/false, /*honours_resource_path=*/true);
  const std::string resource = "/api/v1/apps/node1/x-medkit-metrics/cpu_usage";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  EXPECT_TRUE(result.has_value());
}

TEST(ValidateResourcePathSupportTest, UndeclaredPluginSamplerAcceptsCollectionUri) {
  ResourceSamplerRegistry registry;
  registry.register_sampler(
      "x-medkit-graph",
      [](SovdEntityType, const std::string &, const std::string &) -> tl::expected<nlohmann::json, std::string> {
        return nlohmann::json::object();
      });
  const std::string resource = "/api/v1/functions/func1/x-medkit-graph";

  auto result = CyclicSubscriptionHandlers::validate_resource_path_support(registry, parsed_uri(resource), resource);

  EXPECT_TRUE(result.has_value());
}

// --- Lock access on the subscription writes ---

namespace {

constexpr const char * kCollectionPath = "/api/v1/apps/planner/cyclic-subscriptions";
constexpr const char * kCollectionPattern = R"(/api/v1/apps/([^/]+)/cyclic-subscriptions)";
constexpr const char * kItemPattern = R"(/api/v1/apps/([^/]+)/cyclic-subscriptions/([^/]+))";

/// A gateway that has an entity cache and a lock manager, and nothing else.
class LockingServices final : public test_support::NullGatewayServices {
 public:
  LockingServices() {
    Component ecu;
    ecu.id = "ecu";
    App planner;
    planner.id = "planner";
    planner.component_id = "ecu";
    cache_.update_all({}, {ecu}, {planner}, {});
  }

  LockManager * lock_manager() override {
    return &locks_;
  }

 private:
  static LockConfig config_with_a_requirement_on_components() {
    LockConfig config;
    config.type_defaults["component"].required_scopes = {"cyclic-subscriptions"};
    return config;
  }

  LockManager locks_{cache_, config_with_a_requirement_on_components()};
};

class AcceptingTransport final : public SubscriptionTransportProvider {
 public:
  std::string protocol() const override {
    return "sse";
  }
  tl::expected<std::string, std::string> start(const CyclicSubscriptionInfo & info, ResourceSamplerFn /*json_sampler*/,
                                               GatewayNode * /*node*/) override {
    return "/events/" + info.id;
  }
  void notify_update(const std::string & /*sub_id*/) override {
  }
  void stop(const std::string & /*sub_id*/) override {
  }
};

class SubscriptionLockTest : public ::testing::Test {
 protected:
  void SetUp() override {
    samplers_.register_sampler(
        "x-medkit-metrics",
        [](SovdEntityType, const std::string &, const std::string &) -> tl::expected<nlohmann::json, std::string> {
          return nlohmann::json::object();
        });
    transports_.register_transport(std::make_unique<AcceptingTransport>());
  }

  void lock(SovdEntityType type, const std::string & entity_id, const std::vector<std::string> & scopes) {
    ASSERT_TRUE(services_.lock_manager()->acquire(type, entity_id, "owner", scopes, 300).has_value());
  }

  auto create(const std::string & client_id, const std::string & entity_path = "/api/v1/apps/planner") {
    test::TypedTestFixture request;
    request.with_path(entity_path + "/cyclic-subscriptions")
        .with_route_pattern(R"(/api/v1/(?:apps|components)/([^/]+)/cyclic-subscriptions)");
    if (!client_id.empty()) {
      request.with_header("X-Client-Id", client_id);
    }
    dto::CyclicSubscriptionCreateRequest body;
    body.resource = entity_path + "/x-medkit-metrics";
    body.interval = "normal";
    body.duration = 60;
    return handlers_.post_subscription(request.build(), std::move(body));
  }

  auto update(const std::string & client_id, const std::string & sub_id) {
    test::TypedTestFixture request;
    request.with_path(std::string(kCollectionPath) + "/" + sub_id)
        .with_route_pattern(kItemPattern)
        .with_header("X-Client-Id", client_id);
    dto::CyclicSubscriptionUpdateRequest body;
    body.interval = "fast";
    return handlers_.put_subscription(request.build(), std::move(body));
  }

  auto remove(const std::string & client_id, const std::string & sub_id) {
    test::TypedTestFixture request;
    request.with_path(std::string(kCollectionPath) + "/" + sub_id)
        .with_route_pattern(kItemPattern)
        .with_header("X-Client-Id", client_id);
    return handlers_.del_subscription(request.build());
  }

  size_t listed() {
    test::TypedTestFixture request;
    request.with_path(kCollectionPath).with_route_pattern(kCollectionPattern);
    const auto result = handlers_.get_subscriptions(request.build());
    return result ? result->items.size() : 0;
  }

  static void expect_lock_broken(const ErrorInfo & error) {
    EXPECT_EQ(error.http_status, 409);
    EXPECT_EQ(error.code, ERR_LOCK_BROKEN);
    EXPECT_EQ(error.params["collection"], "cyclic-subscriptions");
  }

  LockingServices services_;
  CorsConfig cors_;
  AuthConfig auth_;
  TlsConfig tls_;
  HandlerContext ctx_{services_, cors_, auth_, tls_, nullptr};
  SubscriptionManager subscriptions_;
  ResourceSamplerRegistry samplers_;
  TransportRegistry transports_;
  CyclicSubscriptionHandlers handlers_{ctx_, subscriptions_, samplers_, transports_, 3600};
};

}  // namespace

TEST_F(SubscriptionLockTest, CreateIsRefusedWhileAnotherClientHoldsTheLock) {
  lock(SovdEntityType::APP, "planner", {"cyclic-subscriptions"});

  for (const std::string client : {"other", ""}) {
    const auto result = create(client);
    ASSERT_FALSE(result.has_value()) << "client '" << client << "'";
    expect_lock_broken(result.error());
  }
  EXPECT_EQ(listed(), 0u);
  EXPECT_TRUE(create("owner").has_value());
}

TEST_F(SubscriptionLockTest, UpdateAndDeleteAreRefusedWhileAnotherClientHoldsTheLock) {
  const auto created = create("other");
  ASSERT_TRUE(created.has_value());
  const std::string sub_id = created->first.value.id;
  lock(SovdEntityType::APP, "planner", {});

  const auto updated = update("other", sub_id);
  ASSERT_FALSE(updated.has_value());
  expect_lock_broken(updated.error());
  const auto removed = remove("other", sub_id);
  ASSERT_FALSE(removed.has_value());
  expect_lock_broken(removed.error());
  EXPECT_EQ(listed(), 1u) << "a refused write leaves the subscription, and reads stay open";

  EXPECT_TRUE(update("owner", sub_id).has_value());
  EXPECT_TRUE(remove("owner", sub_id).has_value());
}

TEST_F(SubscriptionLockTest, LockOnAnotherCollectionLeavesSubscriptionsOpen) {
  lock(SovdEntityType::APP, "planner", {"data", "configurations"});

  const auto created = create("other");
  ASSERT_TRUE(created.has_value());
  EXPECT_TRUE(update("other", created->first.value.id).has_value());
  EXPECT_TRUE(remove("other", created->first.value.id).has_value());
}

TEST_F(SubscriptionLockTest, LockOnTheParentComponentCoversTheApp) {
  lock(SovdEntityType::COMPONENT, "ecu", {"cyclic-subscriptions"});

  const auto result = create("other");
  ASSERT_FALSE(result.has_value());
  expect_lock_broken(result.error());
}

TEST_F(SubscriptionLockTest, RequiredScopeAsksForALock) {
  const auto refused = create("owner", "/api/v1/components/ecu");
  ASSERT_FALSE(refused.has_value());
  EXPECT_EQ(refused.error().http_status, 409);
  EXPECT_EQ(refused.error().code, ERR_INVALID_REQUEST);

  lock(SovdEntityType::COMPONENT, "ecu", {"cyclic-subscriptions"});
  EXPECT_TRUE(create("owner", "/api/v1/components/ecu").has_value());
}
