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

#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>
#include <utility>

#include "../src/openapi/capability_generator.hpp"
#include "../src/openapi/route_registry.hpp"
#include "null_gateway_services.hpp"
#include "ros2_medkit_gateway/core/config.hpp"
#include "ros2_medkit_gateway/core/plugins/core_plugin_context.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/types/type_schema_provider.hpp"
#include "ros2_medkit_gateway/core/version.hpp"
#include "ros2_medkit_gateway/dto/health.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"

using namespace ros2_medkit_gateway;
using namespace ros2_medkit_gateway::openapi;

using namespace std::chrono_literals;

namespace {

// Typed seed handler - never invoked by CapabilityGenerator tests; the
// generator only consumes the route's path / tag / summary metadata.
http::Result<dto::Health> noop_cap_handler(http::TypedRequest /*req*/) {
  return dto::Health{};
}

void seed_get(RouteRegistry & reg, const std::string & path, const std::string & tag, const std::string & summary) {
  std::function<http::Result<dto::Health>(http::TypedRequest)> h = &noop_cap_handler;
  reg.get<dto::Health>(path, std::move(h)).tag(tag).summary(summary);
}

void seed_get_no_summary(RouteRegistry & reg, const std::string & path, const std::string & tag) {
  std::function<http::Result<dto::Health>(http::TypedRequest)> h = &noop_cap_handler;
  reg.get<dto::Health>(path, std::move(h)).tag(tag);
}

/// A route whose only outcome is 501, the shape `/data-categories` and
/// `/data-groups` are registered with in `rest_server.cpp`.
void seed_get_501(RouteRegistry & reg, const std::string & path, const std::string & tag) {
  std::function<http::Result<dto::Health>(http::TypedRequest)> h = &noop_cap_handler;
  reg.get<dto::Health>(path, std::move(h)).tag(tag).only_status(501, "Not implemented for ROS 2");
}

// Populate a RouteRegistry with representative routes matching what the real
// gateway registers. The sub-documents are a projection of this registry, so
// what it holds is what the tests below can observe - a collection missing
// here is missing from every sub-document, which is the property the
// `EntityDocumentOffersNoCollectionWithoutARoute` case turns into an
// assertion.
void populate_test_routes(RouteRegistry & reg) {
  seed_get(reg, "/health", "Server", "Health check");
  seed_get(reg, "/", "Server", "API overview");
  seed_get(reg, "/version-info", "Server", "SOVD version information");

  for (const auto * et : {"areas", "components", "apps", "functions"}) {
    std::string base = std::string("/") + et;
    std::string singular = et;
    if (!singular.empty() && singular.back() == 's') {
      singular.pop_back();
    }
    std::string entity_path = base;
    entity_path.append("/{").append(singular).append("_id}");

    seed_get(reg, base, "Discovery", std::string("List ") + et);
    seed_get(reg, entity_path, "Discovery", std::string("Get ") + singular);
    seed_get_no_summary(reg, entity_path + "/data", "Data");
    seed_get_no_summary(reg, entity_path + "/data/{data_id}", "Data");
    seed_get_501(reg, entity_path + "/data-categories", "Data");
    seed_get_501(reg, entity_path + "/data-groups", "Data");
    seed_get_no_summary(reg, entity_path + "/operations", "Operations");
    seed_get_no_summary(reg, entity_path + "/operations/{operation_id}", "Operations");
    seed_get_no_summary(reg, entity_path + "/configurations", "Configuration");
    seed_get_no_summary(reg, entity_path + "/faults", "Faults");
    seed_get_no_summary(reg, entity_path + "/faults/{fault_code}", "Faults");
    seed_get_no_summary(reg, entity_path + "/logs", "Logs");
    seed_get_no_summary(reg, entity_path + "/logs/configuration", "Logs");
    seed_get_no_summary(reg, entity_path + "/bulk-data", "Bulk Data");
    seed_get_no_summary(reg, entity_path + "/triggers", "Triggers");
    seed_get_no_summary(reg, entity_path + "/cyclic-subscriptions", "Subscriptions");
  }

  seed_get(reg, "/faults", "Faults", "List all faults globally");
  seed_get(reg, "/faults/stream", "Faults", "Stream fault events (SSE)");
}

/// The id of some component the running node discovered, or an empty string.
std::string first_component_id(const GatewayNode & node) {
  const auto & cache = node.get_thread_safe_cache();
  auto components = cache.get_components();
  return components.empty() ? std::string{} : components.front().id;
}

// No type introspection is needed by the generation-race cases below.
class EmptySchemaProvider final : public TypeSchemaProvider {
 public:
  bool type_available(const std::string & type, TypeUse /*use*/) const override {
    EXPECT_FALSE(peer_only) << "Unexpected local lookup of " << type;
    if (on_lookup) {
      on_lookup(type);
    }
    if (!unrelated.empty()) {
      EXPECT_NE(type, unrelated);
    }
    return type.empty() || type != unavailable;
  }
  std::string unavailable;
  std::function<void(const std::string &)> on_lookup;
  bool peer_only{false};
  std::string unrelated;

  std::optional<nlohmann::json> message_schema(const std::string & /*type_name*/) override {
    return std::nullopt;
  }
  std::optional<nlohmann::json> type_info(const std::string & /*type_name*/) override {
    return std::nullopt;
  }
  std::shared_ptr<const nlohmann::json> service_type_info(const std::string & /*type_name*/) override {
    return nullptr;
  }
  std::shared_ptr<const nlohmann::json> action_type_info(const std::string & /*type_name*/) override {
    return nullptr;
  }
};

TEST(RequestTypesTest, SharesOnlyPositiveResultsForTheSameUseAndRequest) {
  EmptySchemaProvider schemas;
  const std::string type = "example/action/Task";
  handlers::RequestTypes request;
  EXPECT_TRUE(request.available(schemas, type, TypeUse::Operation));
  schemas.unavailable = type;
  EXPECT_TRUE(request.available(schemas, type, TypeUse::Operation));
  EXPECT_FALSE(request.available(schemas, type, TypeUse::Message));
  EXPECT_TRUE(request.skip_cache);
  handlers::RequestTypes next;
  EXPECT_FALSE(next.available(schemas, type, TypeUse::Operation));
  schemas.unavailable.clear();
  EXPECT_TRUE(next.available(schemas, type, TypeUse::Operation));
}

class GenerationChangingServices final : public test_support::NullGatewayServices {
 public:
  TypeSchemaProvider * type_schemas() override {
    return &schemas_;
  }

  const ThreadSafeEntityCache & entity_cache() const override {
    if (on_build_ && --reads_until_build_ == 0) {
      // Disarm before calling, so a second request can read the cache too.
      auto callback = std::exchange(on_build_, {});
      callback();
    }
    return cache;
  }

  PluginManager * plugin_manager() override {
    if (on_capabilities_) {
      auto callback = std::exchange(on_capabilities_, {});
      callback();
    }
    return plugins;
  }

  // Change the graph after hierarchy validation and the first capability
  // read, before the resource paths are built.
  void on_capability_lookup(std::function<void()> callback) {
    on_capabilities_ = std::move(callback);
  }

  // A scoped document first reads the cache for its key, then for hierarchy
  // validation. Change the graph on that second read, with no timing sleeps.
  void on_document_build(std::function<void()> callback) {
    reads_until_build_ = 2;
    on_build_ = std::move(callback);
  }

  ThreadSafeEntityCache cache;
  PluginManager * plugins{nullptr};

  EmptySchemaProvider schemas_;

 private:
  mutable unsigned int reads_until_build_{0};
  mutable std::function<void()> on_build_;
  std::function<void()> on_capabilities_;
};

}  // namespace

// =============================================================================
// Test fixture - creates a full GatewayNode for integration-level tests
// =============================================================================

class CapabilityGeneratorTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite() {
    rclcpp::shutdown();
  }

  void SetUp() override {
    rclcpp::NodeOptions options;
    options.append_parameter_override("server.port", 0);
    node_ = std::make_shared<GatewayNode>(options);

    CorsConfig cors_config;
    AuthConfig auth_config;
    TlsConfig tls_config;

    ctx_ = std::make_unique<handlers::HandlerContext>(*node_, cors_config, auth_config, tls_config, nullptr);

    // Create a test route registry with representative routes
    route_registry_ = std::make_unique<RouteRegistry>();
    populate_test_routes(*route_registry_);

    generator_ =
        std::make_unique<CapabilityGenerator>(*ctx_, node_->get_plugin_manager(), route_registry_.get(),
                                              node_->get_parameter("server.host").as_string(), node_->bound_port());
  }

  void TearDown() override {
    generator_.reset();
    route_registry_.reset();
    ctx_.reset();
    node_.reset();
  }

  std::shared_ptr<GatewayNode> node_;
  std::unique_ptr<handlers::HandlerContext> ctx_;
  std::unique_ptr<RouteRegistry> route_registry_;
  std::unique_ptr<CapabilityGenerator> generator_;
};

// =============================================================================
// Root path generation
// =============================================================================

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateRootReturnsValidOpenApiSpec) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  // Verify OpenAPI 3.1.0 version
  ASSERT_TRUE(spec.contains("openapi"));
  EXPECT_EQ(spec["openapi"], "3.1.0");

  // Verify info block
  ASSERT_TRUE(spec.contains("info"));
  EXPECT_EQ(spec["info"]["title"], "ROS 2 Medkit Gateway");
  EXPECT_EQ(spec["info"]["version"], ros2_medkit_gateway::kGatewayVersion);
  ASSERT_TRUE(spec["info"].contains("x-sovd-version"));
  EXPECT_EQ(spec["info"]["x-sovd-version"], "1.0.0");

  // Verify servers array
  ASSERT_TRUE(spec.contains("servers"));
  ASSERT_TRUE(spec["servers"].is_array());
  ASSERT_FALSE(spec["servers"].empty());

  // Verify paths object exists
  ASSERT_TRUE(spec.contains("paths"));
  ASSERT_TRUE(spec["paths"].is_object());
}

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateRootContainsHealthEndpoint) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  ASSERT_TRUE(spec["paths"].contains("/health"));
  ASSERT_TRUE(spec["paths"]["/health"].contains("get"));
}

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateRootContainsVersionInfo) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  ASSERT_TRUE(spec["paths"].contains("/version-info"));
  ASSERT_TRUE(spec["paths"]["/version-info"].contains("get"));
}

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateRootContainsEntityCollections) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/areas"));
  EXPECT_TRUE(spec["paths"].contains("/components"));
  EXPECT_TRUE(spec["paths"].contains("/apps"));
  EXPECT_TRUE(spec["paths"].contains("/functions"));
}

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateRootContainsEntityDetailPaths) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/areas/{area_id}"));
  EXPECT_TRUE(spec["paths"].contains("/components/{component_id}"));
  EXPECT_TRUE(spec["paths"].contains("/apps/{app_id}"));
  EXPECT_TRUE(spec["paths"].contains("/functions/{function_id}"));
}

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateRootContainsGlobalFaults) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/faults"));
  EXPECT_TRUE(spec["paths"].contains("/faults/stream"));
}

TEST_F(CapabilityGeneratorTest, GenerateRootContainsGenericErrorResponse) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  ASSERT_TRUE(spec.contains("components"));
  ASSERT_TRUE(spec["components"].contains("responses"));
  EXPECT_TRUE(spec["components"]["responses"].contains("GenericError"));
}

// =============================================================================
// Empty path treated as root
// =============================================================================

TEST_F(CapabilityGeneratorTest, GenerateEmptyPathReturnsRoot) {
  auto result = generator_->generate("");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_EQ(spec["openapi"], "3.1.0");
  EXPECT_TRUE(spec["paths"].contains("/health"));
}

// =============================================================================
// Invalid / unresolvable paths
// =============================================================================

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateInvalidPathReturnsNullopt) {
  auto result = generator_->generate("/nonexistent/path");
  EXPECT_FALSE(result.has_value());
}

TEST_F(CapabilityGeneratorTest, GenerateReservedSegmentReturnsNullopt) {
  auto result = generator_->generate("/apps/docs");
  EXPECT_FALSE(result.has_value());
}

TEST_F(CapabilityGeneratorTest, GenerateSingleInvalidSegmentReturnsNullopt) {
  auto result = generator_->generate("/foobar");
  EXPECT_FALSE(result.has_value());
}

// =============================================================================
// Entity collection generation
// =============================================================================

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, GenerateEntityCollectionReturnsSpec) {
  auto result = generator_->generate("/areas");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_EQ(spec["openapi"], "3.1.0");
  ASSERT_TRUE(spec["paths"].contains("/areas"));
}

TEST_F(CapabilityGeneratorTest, GenerateComponentCollectionReturnsSpec) {
  auto result = generator_->generate("/components");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/components"));
}

TEST_F(CapabilityGeneratorTest, GenerateAppCollectionReturnsSpec) {
  auto result = generator_->generate("/apps");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/apps"));
}

TEST_F(CapabilityGeneratorTest, GenerateFunctionCollectionReturnsSpec) {
  auto result = generator_->generate("/functions");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/functions"));
}

// =============================================================================
// Specific entity - validates entity existence
// =============================================================================

TEST_F(CapabilityGeneratorTest, GenerateNonexistentEntityReturnsNullopt) {
  // Entity doesn't exist in cache
  auto result = generator_->generate("/apps/nonexistent_app_12345");
  EXPECT_FALSE(result.has_value());
}

TEST_F(CapabilityGeneratorTest, GenerateNonexistentComponentReturnsNullopt) {
  auto result = generator_->generate("/components/nonexistent_component_xyz");
  EXPECT_FALSE(result.has_value());
}

// The entity sub-document is the second surface that advertises an entity's
// collections - the `capabilities` array on the detail response is the first.
//
// Since the sub-document became a projection of the routes the gateway
// registers, the guarantee is structural rather than a matter of keeping two
// lists agreeing: a collection appears here exactly when a route answers it.
// `/data-lists`, `/modes`, `/updates` and `/communication-logs` used to be
// published with a fabricated 200 while no route served any of them.
TEST_F(CapabilityGeneratorTest, EntityDocumentOffersNoCollectionWithoutARoute) {
  const std::string component_id = first_component_id(*node_);
  ASSERT_FALSE(component_id.empty()) << "no component discovered - the assertions below would prove nothing";
  const std::string entity_path = "/components/" + component_id;

  auto result = generator_->generate(entity_path);
  ASSERT_TRUE(result.has_value());

  for (const auto * phantom : {"/data-lists", "/modes", "/updates", "/communication-logs"}) {
    EXPECT_FALSE(result->at("paths").contains(entity_path + phantom)) << phantom;
  }
  // ... while every collection the registry does hold is offered.
  for (const auto * served : {"/data", "/data-categories", "/data-groups", "/operations", "/configurations", "/faults",
                              "/logs", "/bulk-data", "/triggers", "/cyclic-subscriptions"}) {
    EXPECT_TRUE(result->at("paths").contains(entity_path + served)) << served;
  }
}

// A collection a plugin registered for some entities only is offered in the
// /docs of those entities and left out of the others'. A plugin collection no
// entity registered is kept, as any plugin route.
TEST_F(CapabilityGeneratorTest, EntityDocumentOffersAPerEntityPluginCollectionOnlyWhereRegistered) {
  const std::string component_id = first_component_id(*node_);
  ASSERT_FALSE(component_id.empty()) << "no component discovered - the assertions below would prove nothing";
  const std::string entity_path = "/components/" + component_id;
  const std::string vendor_path = entity_path + "/x-vendor-diag";
  seed_get_no_summary(*route_registry_, "/components/{component_id}/x-vendor-diag", "Vendor");
  auto * plugin_ctx = node_->get_plugin_manager()->get_context();
  ASSERT_NE(plugin_ctx, nullptr);
  // A registration does not change the entity cache generation the document
  // cache is keyed on (a plugin registers while discovery runs), so each step
  // asks a new generator.
  const auto fresh_document = [this, &entity_path]() {
    CapabilityGenerator generator(*ctx_, node_->get_plugin_manager(), route_registry_.get(),
                                  node_->get_parameter("server.host").as_string(), node_->bound_port());
    return generator.generate(entity_path);
  };

  auto unregistered = fresh_document();
  ASSERT_TRUE(unregistered.has_value());
  EXPECT_TRUE(unregistered->at("paths").contains(vendor_path)) << "a plugin route no entity registered is kept";

  plugin_ctx->register_entity_capability(SovdEntityType::COMPONENT, component_id + "_other", "x-vendor-diag");
  auto elsewhere = fresh_document();
  ASSERT_TRUE(elsewhere.has_value());
  EXPECT_FALSE(elsewhere->at("paths").contains(vendor_path)) << "registered for another component only";

  plugin_ctx->register_entity_capability(SovdEntityType::COMPONENT, component_id, "x-vendor-diag");
  auto own = fresh_document();
  ASSERT_TRUE(own.has_value());
  EXPECT_TRUE(own->at("paths").contains(vendor_path)) << "registered for this component too";
}

// data-categories and data-groups are registered with `.only_status(501, ...)`,
// so the sub-document must not offer a success a client can never observe. It
// used to fall through to a generic listing that declared a 200.
//
// The response set is not asserted to be *only* 501: the framework declares
// 416 on every operation, `only_status` or not, because cpp-httplib answers an
// unparseable `Range` before any handler runs. What must be absent is a 2xx.
TEST_F(CapabilityGeneratorTest, NotImplementedCollectionsDeclareNoSuccess) {
  const std::string component_id = first_component_id(*node_);
  ASSERT_FALSE(component_id.empty()) << "no component discovered - the assertions below would prove nothing";
  const std::string entity_path = "/components/" + component_id;

  auto result = generator_->generate(entity_path);
  ASSERT_TRUE(result.has_value());

  for (const auto * col : {"/data-categories", "/data-groups"}) {
    const auto & responses = result->at("paths").at(entity_path + col).at("get").at("responses");
    EXPECT_TRUE(responses.contains("501")) << col;
    for (auto it = responses.begin(); it != responses.end(); ++it) {
      EXPECT_FALSE(!it.key().empty() && it.key().front() == '2') << col << " declares success " << it.key();
    }
  }
}

// Substituting the id into the path key without removing the parameter that
// described it publishes a parameter the path no longer has - a document a
// strict validator rejects and a generated client builds a call signature
// from.
TEST_F(CapabilityGeneratorTest, EntityDocumentDropsTheParameterItSubstituted) {
  const std::string component_id = first_component_id(*node_);
  ASSERT_FALSE(component_id.empty()) << "no component discovered - the assertions below would prove nothing";
  const std::string entity_path = "/components/" + component_id;

  auto result = generator_->generate(entity_path);
  ASSERT_TRUE(result.has_value());
  ASSERT_TRUE(result->at("paths").contains(entity_path));

  for (const auto & [path, item] : result->at("paths").items()) {
    EXPECT_EQ(path.find("{component_id}"), std::string::npos) << path;
    for (const auto & [method, operation] : item.items()) {
      if (!operation.is_object() || !operation.contains("parameters")) {
        continue;
      }
      for (const auto & param : operation.at("parameters")) {
        EXPECT_FALSE(param.at("in") == "path" && param.at("name") == "component_id") << path << " " << method;
      }
    }
  }
  // The parameters a substitution did not answer stay: the data item route
  // still templates `{data_id}` and still declares it.
  const auto & item = result->at("paths").at(entity_path + "/data/{data_id}").at("get");
  ASSERT_TRUE(item.contains("parameters"));
  bool declares_data_id = false;
  for (const auto & param : item.at("parameters")) {
    declares_data_id = declares_data_id || (param.at("in") == "path" && param.at("name") == "data_id");
  }
  EXPECT_TRUE(declares_data_id);
}

// A prefix match on the string would let `/data-groups` and `/data-categories`
// answer under `/data`, so the data collection's sub-document would describe
// two collections it is not about.
TEST_F(CapabilityGeneratorTest, ResourceCollectionDocumentStopsAtTheSegmentBoundary) {
  const std::string component_id = first_component_id(*node_);
  ASSERT_FALSE(component_id.empty()) << "no component discovered - the assertions below would prove nothing";
  const std::string entity_path = "/components/" + component_id;

  auto result = generator_->generate(entity_path + "/data");
  ASSERT_TRUE(result.has_value());

  const auto & paths = result->at("paths");
  EXPECT_TRUE(paths.contains(entity_path + "/data"));
  EXPECT_TRUE(paths.contains(entity_path + "/data/{data_id}"));
  EXPECT_FALSE(paths.contains(entity_path + "/data-groups"));
  EXPECT_FALSE(paths.contains(entity_path + "/data-categories"));
}

// A sub-document that names a schema it does not carry publishes a `$ref` no
// client can resolve. Every one of these documents used to do exactly that.
//
// Rooted at the whole document, not at `paths`. `referenced_schemas()` walks
// only `paths`, so a chain that leaves through `components/responses` is
// precisely the case a paths-rooted check could not see - the one this is named
// for. It happens to be safe today (the five response components
// `OpenApiSpecBuilder` always emits name only `GenericError` and `OAuth2Error`,
// which it always backfills), but "happens to be safe" is what the walk is here
// to stop depending on.
TEST_F(CapabilityGeneratorTest, SubDocumentCarriesTheSchemasItReferences) {
  const std::string component_id = first_component_id(*node_);
  ASSERT_FALSE(component_id.empty()) << "no component discovered - the assertions below would prove nothing";
  const std::string entity_path = "/components/" + component_id;

  for (const auto & sub_path : {std::string("/components"), entity_path, entity_path + "/faults", entity_path + "/logs",
                                entity_path + "/data"}) {
    auto result = generator_->generate(sub_path);
    ASSERT_TRUE(result.has_value()) << sub_path;

    size_t refs_seen = 0;
    std::function<void(const nlohmann::json &)> check = [&](const nlohmann::json & node) {
      if (node.is_array()) {
        for (const auto & element : node) {
          check(element);
        }
        return;
      }
      if (!node.is_object()) {
        return;
      }
      for (const auto & [key, value] : node.items()) {
        static const std::string kPrefix = "#/components/";
        if (key == "$ref" && value.is_string() && value.get_ref<const std::string &>().rfind(kPrefix, 0) == 0) {
          const std::string & ref = value.get_ref<const std::string &>();
          const auto slash = ref.rfind('/');
          const std::string section = ref.substr(kPrefix.size(), slash - kPrefix.size());
          ++refs_seen;
          EXPECT_TRUE(result->at("components").contains(section) &&
                      result->at("components").at(section).contains(ref.substr(slash + 1)))
              << sub_path << " -> " << ref;
          continue;
        }
        check(value);
      }
    };
    check(*result);
    // A document whose walk found nothing would pass vacuously.
    EXPECT_GT(refs_seen, 0u) << sub_path;
  }
}

// =============================================================================
// Resource collection - validates entity existence
// =============================================================================

TEST_F(CapabilityGeneratorTest, GenerateResourceCollectionOfNonexistentEntityReturnsNullopt) {
  auto result = generator_->generate("/apps/nonexistent_app_12345/data");
  EXPECT_FALSE(result.has_value());
}

// =============================================================================
// Specific resource - validates entity existence
// =============================================================================

TEST_F(CapabilityGeneratorTest, GenerateSpecificResourceOfNonexistentEntityReturnsNullopt) {
  auto result = generator_->generate("/apps/nonexistent_app_12345/data/temperature");
  EXPECT_FALSE(result.has_value());
}

// =============================================================================
// Nested path validation
// =============================================================================

TEST_F(CapabilityGeneratorTest, GenerateNestedPathWithNonexistentParentReturnsNullopt) {
  auto result = generator_->generate("/areas/nonexistent_area/components/nonexistent_comp");
  EXPECT_FALSE(result.has_value());
}

// =============================================================================
// Server URL construction
// =============================================================================

TEST_F(CapabilityGeneratorTest, ServerUrlContainsApiV1Prefix) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  ASSERT_FALSE(spec["servers"].empty());
  std::string server_url = spec["servers"][0]["url"];
  EXPECT_NE(server_url.find("/api/v1"), std::string::npos);
}

TEST_F(CapabilityGeneratorTest, ServerUrlUsesHttpProtocol) {
  auto result = generator_->generate("/");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  ASSERT_FALSE(spec["servers"].empty());
  std::string server_url = spec["servers"][0]["url"];
  EXPECT_EQ(server_url.substr(0, 4), "http");
}

// =============================================================================
// Entity collection generates both list and detail paths
// =============================================================================

TEST_F(CapabilityGeneratorTest, EntityCollectionContainsBothListAndDetailPaths) {
  auto result = generator_->generate("/apps");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  // Should have both the collection listing and the detail path
  EXPECT_TRUE(spec["paths"].contains("/apps"));
  EXPECT_TRUE(spec["paths"].contains("/apps/{app_id}"));
}

TEST_F(CapabilityGeneratorTest, AreaCollectionContainsBothListAndDetailPaths) {
  auto result = generator_->generate("/areas");

  ASSERT_TRUE(result.has_value());
  auto & spec = *result;

  EXPECT_TRUE(spec["paths"].contains("/areas"));
  EXPECT_TRUE(spec["paths"].contains("/areas/{area_id}"));
}

// @verifies REQ_INTEROP_002
TEST_F(CapabilityGeneratorTest, EntityCollectionDetailPathHasParameters) {
  // Entity collection specs use template paths (/apps/{app_id}), so they should
  // include path parameters for the entity ID
  auto result = generator_->generate("/apps");
  ASSERT_TRUE(result.has_value());
  auto & spec = *result;
  ASSERT_TRUE(spec["paths"].contains("/apps/{app_id}"));
  auto & detail = spec["paths"]["/apps/{app_id}"];
  ASSERT_TRUE(detail["get"].contains("parameters"));
  EXPECT_EQ(detail["get"]["parameters"][0]["name"], "app_id");
}

// =============================================================================
// Caching tests
// =============================================================================

TEST_F(CapabilityGeneratorTest, CacheReturnsSameResultForSamePath) {
  auto spec1 = generator_->generate("/apps");
  auto spec2 = generator_->generate("/apps");
  ASSERT_TRUE(spec1.has_value());
  ASSERT_TRUE(spec2.has_value());
  EXPECT_EQ(*spec1, *spec2);
}

TEST_F(CapabilityGeneratorTest, CacheReturnsSameResultForRootPath) {
  auto spec1 = generator_->generate("/");
  auto spec2 = generator_->generate("/");
  ASSERT_TRUE(spec1.has_value());
  ASSERT_TRUE(spec2.has_value());
  EXPECT_EQ(*spec1, *spec2);
}

TEST_F(CapabilityGeneratorTest, CacheReturnsDifferentResultsForDifferentPaths) {
  auto spec1 = generator_->generate("/apps");
  auto spec2 = generator_->generate("/components");
  ASSERT_TRUE(spec1.has_value());
  ASSERT_TRUE(spec2.has_value());
  // Different paths should produce different specs (different titles at minimum)
  EXPECT_NE(*spec1, *spec2);
}

TEST_F(CapabilityGeneratorTest, CacheDoesNotReturnResultForInvalidPath) {
  auto spec1 = generator_->generate("/nonexistent/path");
  EXPECT_FALSE(spec1.has_value());
  // Calling again should also return nullopt (invalid results are not cached)
  auto spec2 = generator_->generate("/nonexistent/path");
  EXPECT_FALSE(spec2.has_value());
}

// =============================================================================
// ThreadSafeEntityCache generation counter tests (standalone, no GatewayNode)
// =============================================================================

TEST(ThreadSafeEntityCacheGenerationTest, GenerationStartsAtZero) {
  ThreadSafeEntityCache cache;
  EXPECT_EQ(cache.generation(), 0u);
}

TEST(ThreadSafeEntityCacheGenerationTest, GenerationIncrementsOnUpdateAll) {
  // Empty-into-empty is a no-op; a real change (inserting an entity) must bump.
  ThreadSafeEntityCache cache;
  Area ar;
  ar.id = "ar1";
  ar.name = "Area 1";
  cache.update_all({ar}, {}, {}, {});
  EXPECT_EQ(cache.generation(), 1u);

  // Identical second call - no-op, generation must NOT advance.
  cache.update_all({ar}, {}, {}, {});
  EXPECT_EQ(cache.generation(), 1u);
}

TEST(ThreadSafeEntityCacheGenerationTest, GenerationIncrementsOnEachUpdate) {
  // Each per-type updater bumps generation ONLY when it changes the cache.
  // We seed distinct entities per call so every call is a real change.
  ThreadSafeEntityCache cache;

  Area ar;
  ar.id = "ar1";
  ar.name = "Area 1";
  cache.update_areas({ar});
  EXPECT_EQ(cache.generation(), 1u);

  Component comp;
  comp.id = "comp1";
  comp.name = "Comp 1";
  cache.update_components({comp});
  EXPECT_EQ(cache.generation(), 2u);

  App app;
  app.id = "app1";
  app.name = "App 1";
  app.component_id = "comp1";
  cache.update_apps({app});
  EXPECT_EQ(cache.generation(), 3u);

  Function func;
  func.id = "func1";
  func.name = "Func 1";
  cache.update_functions({func});
  EXPECT_EQ(cache.generation(), 4u);

  // update_all with different data (remove the area, keep rest) - real change.
  cache.update_all({}, {comp}, {app}, {func});
  EXPECT_EQ(cache.generation(), 5u);

  // Repeat the same update_all - identical, must NOT bump.
  cache.update_all({}, {comp}, {app}, {func});
  EXPECT_EQ(cache.generation(), 5u);
}

TEST(ThreadSafeEntityCacheGenerationTest, TopicTypesUpdateIncrementsGeneration) {
  // Topic types affect OpenAPI schemas via SchemaBuilder::from_ros_msg(),
  // so changes must invalidate the spec cache.
  ThreadSafeEntityCache cache;
  cache.update_topic_types({{"topic", "std_msgs/msg/String"}});
  EXPECT_EQ(cache.generation(), 1u);
}

// =============================================================================
// Cache size limit tests
// =============================================================================

TEST_F(CapabilityGeneratorTest, RepeatedCacheHitsDoNotGrow) {
  // Verify that repeated requests for the same small set of paths
  // are served from cache without unbounded growth.
  // Note: with generation-based keys only 4 distinct entries are created,
  // so this primarily tests cache hit behavior, not eviction.
  const std::vector<std::string> entity_types = {"areas", "components", "apps", "functions"};
  for (int i = 0; i < 300; ++i) {
    auto path = "/" + entity_types[static_cast<size_t>(i) % entity_types.size()];
    auto result = generator_->generate(path);
    ASSERT_TRUE(result.has_value()) << "Failed to generate spec for: " << path;
  }
  // Four distinct paths were requested, so four entries is the whole cache.
  EXPECT_EQ(generator_->cache_entry_count(), 4u);
}

// What the cache holds is the serialized document, and the byte total it
// bounds itself with has to agree with that. Asserting the total equals the
// summed key+text lengths is what makes `cache_byte_size` a measurement
// rather than a counter that happens to go up.
TEST_F(CapabilityGeneratorTest, CacheAccountsForTheBytesItHolds) {
  const std::vector<std::string> paths = {"/", "/areas", "/apps"};
  size_t serialized = 0;
  for (const auto & path : paths) {
    auto document = generator_->generate_serialized(path);
    ASSERT_TRUE(document.has_value()) << "Failed to generate document for: " << path;
    serialized += document->size();
  }
  ASSERT_EQ(generator_->cache_entry_count(), paths.size());

  // Each key is "<generation>:<path>", so the accounted total is the documents
  // plus those keys - never less than the documents alone.
  EXPECT_GT(generator_->cache_byte_size(), serialized);
  size_t keys = 0;
  for (const auto & path : paths) {
    keys += std::to_string(node_->get_thread_safe_cache().generation()).size() + 1 + path.size();
  }
  EXPECT_EQ(generator_->cache_byte_size(), serialized + keys);
}

// The bound the entry count could not give: with documents this size, 256
// entries is tens of megabytes. Driven through the overridable budget rather
// than by generating 16 MiB of documents.
TEST_F(CapabilityGeneratorTest, ByteBudgetEvictsBeforeTheEntryCountWould) {
  auto first = generator_->generate_serialized("/areas");
  ASSERT_TRUE(first.has_value());

  // A budget that fits one document of this size but not two.
  openapi::DocsCacheBounds bounds;
  bounds.max_bytes = first->size() + 64;
  CapabilityGenerator bounded(*ctx_, node_->get_plugin_manager(), route_registry_.get(),
                              node_->get_parameter("server.host").as_string(), node_->bound_port(), bounds);

  ASSERT_TRUE(bounded.generate_serialized("/areas").has_value());
  ASSERT_EQ(bounded.cache_entry_count(), 1u);

  ASSERT_TRUE(bounded.generate_serialized("/apps").has_value());
  // Well under kDocsCacheMaxEntries, so only the byte budget can have evicted.
  EXPECT_EQ(bounded.cache_entry_count(), 1u);
  EXPECT_LE(bounded.cache_byte_size(), bounds.max_bytes);
}

// A single document larger than the whole budget is served but not stored -
// caching it would hold the cache over its bound indefinitely.
TEST_F(CapabilityGeneratorTest, DocumentLargerThanTheBudgetIsServedUncached) {
  openapi::DocsCacheBounds bounds;
  bounds.max_bytes = 16;
  CapabilityGenerator bounded(*ctx_, node_->get_plugin_manager(), route_registry_.get(),
                              node_->get_parameter("server.host").as_string(), node_->bound_port(), bounds);

  auto document = bounded.generate_serialized("/areas");
  ASSERT_TRUE(document.has_value());
  EXPECT_GT(document->size(), bounds.max_bytes);
  EXPECT_EQ(bounded.cache_entry_count(), 0u);
  EXPECT_EQ(bounded.cache_byte_size(), 0u);
}

// The entry count is the other half of the bound, and it still has to bite.
TEST_F(CapabilityGeneratorTest, EntryCountEvictsWhenTheByteBudgetIsSlack) {
  openapi::DocsCacheBounds bounds;
  bounds.max_entries = 2;
  CapabilityGenerator bounded(*ctx_, node_->get_plugin_manager(), route_registry_.get(),
                              node_->get_parameter("server.host").as_string(), node_->bound_port(), bounds);

  ASSERT_TRUE(bounded.generate_serialized("/areas").has_value());
  ASSERT_TRUE(bounded.generate_serialized("/apps").has_value());
  ASSERT_EQ(bounded.cache_entry_count(), 2u);

  // Third distinct path trips the clear-all, leaving just the new entry.
  ASSERT_TRUE(bounded.generate_serialized("/components").has_value());
  EXPECT_EQ(bounded.cache_entry_count(), 1u);
  EXPECT_LT(bounded.cache_byte_size(), bounds.max_bytes);
}

// The parsed accessor must describe the same document the routes serve.
TEST_F(CapabilityGeneratorTest, SerializedAndParsedFormsAgree) {
  auto document = generator_->generate_serialized("/apps");
  auto parsed = generator_->generate("/apps");
  ASSERT_TRUE(document.has_value());
  ASSERT_TRUE(parsed.has_value());
  EXPECT_EQ(*document, parsed->dump(2));
}

// =============================================================================
// Cache invalidation - verify generation-based key prevents stale results
// =============================================================================

TEST(CapabilityGeneratorCacheRaceTest, RoutedComponentOnlyDocumentsResourcesOfTheServingPeer) {
  GenerationChangingServices services;
  Component component;
  component.id = "shared";
  component.routed_to = "owner";
  component.topics.publishes = {"/local"};
  component.services = {{"reset", "/reset", "std_srvs/srv/Trigger", std::nullopt}};
  App local;
  local.id = "local_app";
  local.component_id = component.id;
  local.topics.publishes = {"/local_app"};
  local.services = {{"ping", "/ping", "std_srvs/srv/Trigger", std::nullopt}};
  services.cache.update_all({}, {component}, {local}, {});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);
  const std::string data = "/components/shared/data";
  const std::string ops = "/components/shared/operations";
  auto check = [&](bool populated) {
    const auto topics = generator.generate(data);
    const auto operations = generator.generate(ops);
    ASSERT_TRUE(topics.has_value());
    ASSERT_TRUE(operations.has_value());
    const auto & paths = topics->at("paths");
    const auto & op_paths = operations->at("paths");
    EXPECT_TRUE(paths.contains(data));
    EXPECT_TRUE(op_paths.contains(ops));
    EXPECT_FALSE(paths.contains(data + "//local"));
    EXPECT_FALSE(paths.contains(data + "//local_app"));
    EXPECT_FALSE(op_paths.contains(ops + "/reset"));
    EXPECT_EQ(paths.contains(data + "//reading"), populated);
    EXPECT_EQ(op_paths.contains(ops + "/ping"), populated);
  };
  check(false);
  App peer = local;
  peer.id = "remote";
  peer.source = "peer:owner";
  peer.topics.publishes = {"/reading"};
  services.cache.update_all({}, {component}, {local, peer}, {});
  check(true);

  // A name collision is local to this aggregator. The forwarded component
  // addresses its members by their IDs on the serving gateway.
  peer.original_id = local.id;
  peer.id = "owner__" + local.id;
  App actuator = local;
  actuator.id = "actuator";
  actuator.source = peer.source;
  actuator.services.front().full_path = "/actuator/ping";
  services.cache.update_all({}, {component}, {local, peer, actuator}, {});
  const auto qualified = generator.generate(ops);
  ASSERT_TRUE(qualified.has_value());
  const auto & paths = qualified->at("paths");
  EXPECT_TRUE(paths.contains(ops + "/local_app:ping"));
  EXPECT_TRUE(paths.contains(ops + "/actuator:ping"));
  EXPECT_FALSE(paths.contains(ops + "/owner__local_app:ping"));
}

TEST(CapabilityGeneratorCacheRaceTest, MemberDocumentsDoNotInheritAnotherLocalMembersPut) {
  GenerationChangingServices services;
  App sensor;
  sensor.id = "sensor";
  sensor.topics.publishes = {"/reading"};
  App monitor;
  monitor.id = "monitor";
  monitor.topics.subscribes = {"/reading"};
  Function function;
  function.id = "measure";
  function.hosts = {sensor.id, monitor.id};
  services.cache.update_all({}, {}, {sensor, monitor}, {function});
  services.cache.update_topic_types({{"/reading", "std_msgs/msg/Bool"}});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  std::function<http::Result<dto::Health>(http::TypedRequest)> put = &noop_cap_handler;
  routes.put<dto::Health>("/functions/{function_id}/data/{data_id}", std::move(put)).tag("Data");
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);
  for (const std::string member : {"sensor", "monitor", "unknown"}) {
    const auto path = "/functions/measure/data/" + member + ":/reading";
    const auto document = generator.generate(path);
    ASSERT_TRUE(document.has_value());
    const auto & item = document->at("paths").at(path);
    EXPECT_TRUE(item.contains("get"));
    EXPECT_EQ(item.contains("put"), member != "sensor") << member;
  }
}

TEST(CapabilityGeneratorCacheRaceTest, LocalFunctionDoesNotProbeTypesOfPeerMembers) {
  GenerationChangingServices services;
  services.schemas_.peer_only = true;
  App app;
  app.id = "sensor";
  app.source = "peer:owner";
  app.topics.publishes = {"/reading"};
  app.services = {{"ping", "/ping", "std_srvs/srv/Trigger", std::nullopt}};
  Function function;
  function.id = "measure";
  function.hosts = {app.id};
  services.cache.update_all({}, {}, {app}, {function});
  services.cache.update_topic_types({{"/reading", "sensor_msgs/msg/Range"}});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  std::function<http::Result<dto::Health>(http::TypedRequest)> put = &noop_cap_handler;
  routes.put<dto::Health>("/functions/{function_id}/data/{data_id}", std::move(put)).tag("Data");
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);

  const auto data = generator.generate("/functions/measure/data");
  ASSERT_TRUE(data.has_value());
  EXPECT_TRUE(data->at("paths").contains("/functions/measure/data//reading"));
  const auto ops = generator.generate("/functions/measure/operations");
  ASSERT_TRUE(ops.has_value());
  EXPECT_TRUE(ops->at("paths").contains("/functions/measure/operations/ping"));

  auto local = app;
  local.id = "local";
  local.source = "manifest";
  local.topics.publishes.clear();
  local.topics.subscribes = {"/reading"};
  function.hosts.push_back(local.id);
  services.schemas_.peer_only = false;
  services.schemas_.unavailable = "sensor_msgs/msg/Range";
  services.cache.update_all({}, {}, {app, local}, {function});
  services.cache.update_topic_types({{"/reading", "sensor_msgs/msg/Range"}});
  const auto mixed = generator.generate("/functions/measure/data");
  ASSERT_TRUE(mixed.has_value());
  EXPECT_FALSE(mixed->at("paths").contains("/functions/measure/data//reading"));
  const std::string path = "/functions/measure/data/sensor:/reading";
  ASSERT_TRUE(mixed->at("paths").contains(path));
  EXPECT_FALSE(mixed->at("paths").at(path).contains("put"));

  services.schemas_.peer_only = true;
  const auto peer = generator.generate(path);
  ASSERT_TRUE(peer.has_value());
  ASSERT_TRUE(peer->at("paths").contains(path));
  EXPECT_FALSE(peer->at("paths").at(path).contains("put"));
  services.schemas_.peer_only = false;

  std::swap(local.topics, app.topics);
  services.cache.update_all({}, {}, {app, local}, {function});
  services.cache.update_topic_types({{"/reading", "sensor_msgs/msg/Range"}});
  const auto writable = generator.generate("/functions/measure/data");
  ASSERT_TRUE(writable.has_value());
  EXPECT_TRUE(writable->at("paths").at(path).contains("put"));
  services.schemas_.peer_only = true;
  const auto writable_peer = generator.generate(path);
  ASSERT_TRUE(writable_peer.has_value());
  EXPECT_TRUE(writable_peer->at("paths").at(path).contains("put"));
}

TEST(CapabilityGeneratorCacheRaceTest, MissingTypeCanRecoverWithinOneGeneration) {
  GenerationChangingServices services;
  App app;
  app.id = "sensor";
  app.topics.publishes = {"/reading", "/other"};
  app.services = {{"ping", "/ping", "std_srvs/srv/Trigger", std::nullopt}};
  services.cache.update_apps({app});
  services.cache.update_topic_types({{"/reading", "sensor_msgs/msg/Range"}, {"/other", "std_msgs/msg/Bool"}});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);

  services.schemas_.unavailable = "sensor_msgs/msg/Range";
  auto partial = generator.generate("/apps/sensor/data");
  ASSERT_TRUE(partial.has_value());
  EXPECT_FALSE(partial->at("paths").contains("/apps/sensor/data//reading"));
  EXPECT_TRUE(partial->at("paths").contains("/apps/sensor/data//other"));
  EXPECT_EQ(generator.cache_entry_count(), 0u);
  EXPECT_FALSE(generator.generate("/apps/sensor/data/reading").has_value());

  services.schemas_.unavailable.clear();
  auto full = generator.generate("/apps/sensor/data");
  ASSERT_TRUE(full.has_value());
  EXPECT_TRUE(full->at("paths").contains("/apps/sensor/data//reading"));
  EXPECT_EQ(generator.cache_entry_count(), 1u);

  // A package can also disappear after a successful document was cached.
  // The first interface was already verified before the second went missing.
  int probes = 0;
  services.schemas_.on_lookup = [&](const std::string & type) {
    if (type == "sensor_msgs/msg/Range") {
      ++probes;
    }
  };
  services.schemas_.unavailable = "std_msgs/msg/Bool";
  auto first_only = generator.generate("/apps/sensor/data");
  ASSERT_TRUE(first_only.has_value());
  EXPECT_TRUE(first_only->at("paths").contains("/apps/sensor/data//reading"));
  EXPECT_FALSE(first_only->at("paths").contains("/apps/sensor/data//other"));
  EXPECT_EQ(probes, 1);
  services.schemas_.on_lookup = {};
  services.schemas_.unavailable = "sensor_msgs/msg/Range";
  auto reduced = generator.generate("/apps/sensor/data");
  ASSERT_TRUE(reduced.has_value());
  EXPECT_FALSE(reduced->at("paths").contains("/apps/sensor/data//reading"));
  EXPECT_TRUE(reduced->at("paths").contains("/apps/sensor/data//other"));
  services.schemas_.unavailable.clear();
  EXPECT_EQ(full, generator.generate("/apps/sensor/data"));

  services.schemas_.unrelated = "std_msgs/msg/Bool";
  EXPECT_TRUE(generator.generate("/apps/sensor/data/reading").has_value());
  services.schemas_.unrelated = "sensor_msgs/msg/Range";
  EXPECT_TRUE(generator.generate("/apps/sensor/data/other").has_value());
  services.schemas_.unrelated = "std_srvs/srv/Trigger";
  EXPECT_TRUE(generator.generate("/apps/sensor/data/unknown").has_value());
  services.schemas_.unrelated = "sensor_msgs/msg/Range";
  EXPECT_TRUE(generator.generate("/apps/sensor/operations/ping").has_value());

  services.schemas_.unrelated.clear();
  services.schemas_.unavailable = "absent_pkg/srv/Reset";
  app.services.push_back({"reset", "/reset", services.schemas_.unavailable, std::nullopt});
  services.cache.update_apps({app});
  EXPECT_FALSE(generator.generate("/apps/sensor/operations/reset").has_value());
  EXPECT_TRUE(generator.generate("/apps/sensor/operations/ping").has_value());
  EXPECT_TRUE(generator.generate("/apps/sensor/operations/unknown").has_value());

  app.services.back().full_path = "/legacy/reset";
  app.services.push_back({"reset", "/reset", "std_srvs/srv/Trigger", std::nullopt});
  services.cache.update_apps({app});
  const auto root = generator.generate("/apps/sensor/operations//reset");
  ASSERT_TRUE(root.has_value());
  EXPECT_TRUE(root->at("paths").contains("/apps/sensor/operations//reset"));
  EXPECT_FALSE(generator.generate("/apps/sensor/operations/reset").has_value());
}

TEST(CapabilityGeneratorCacheRaceTest, DataDocumentUsesOneEntityGeneration) {
  GenerationChangingServices services;
  App app;
  app.id = "sensor";
  app.topics.publishes = {"/old_reading"};
  services.cache.update_apps({app});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);

  services.on_capability_lookup([&]() {
    app.topics.publishes = {"/new_reading"};
    services.cache.update_apps({app});
  });

  const auto old_document = generator.generate("/apps/sensor/data");
  ASSERT_TRUE(old_document.has_value());
  EXPECT_TRUE(old_document->at("paths").contains("/apps/sensor/data//old_reading"));
  EXPECT_FALSE(old_document->at("paths").contains("/apps/sensor/data//new_reading"));
  EXPECT_EQ(generator.cache_entry_count(), 0u);

  const auto new_document = generator.generate("/apps/sensor/data");
  ASSERT_TRUE(new_document.has_value());
  EXPECT_FALSE(new_document->at("paths").contains("/apps/sensor/data//old_reading"));
  EXPECT_TRUE(new_document->at("paths").contains("/apps/sensor/data//new_reading"));
  EXPECT_EQ(generator.cache_entry_count(), 1u);
}

TEST(CapabilityGeneratorCacheRaceTest, OperationDocumentUsesValidatedHierarchy) {
  GenerationChangingServices services;
  App app;
  app.id = "sensor";
  app.component_id = "old_host";
  app.services = {{"old_op", "/sensor/old_op", "std_srvs/srv/Trigger", std::nullopt}};
  Component old_host;
  old_host.id = "old_host";
  Component new_host;
  new_host.id = "new_host";
  services.cache.update_all({}, {old_host, new_host}, {app}, {});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  seed_get_no_summary(routes, "/components/{component_id}/apps/{app_id}/operations", "Operations");
  seed_get_no_summary(routes, "/components/{component_id}/apps/{app_id}/operations/{operation_id}", "Operations");
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);

  services.on_capability_lookup([&]() {
    // In the new generation, the app no longer belongs to the requested
    // component and exposes a different service. Neither may leak into the
    // document validated against the old hierarchy.
    app.component_id = "new_host";
    app.services = {{"new_op", "/sensor/new_op", "std_srvs/srv/Trigger", std::nullopt}};
    services.cache.update_apps({app});
  });

  const std::string old_path = "/components/old_host/apps/sensor/operations";
  const auto old_document = generator.generate(old_path);
  ASSERT_TRUE(old_document.has_value());
  EXPECT_TRUE(old_document->at("paths").contains(old_path + "/old_op"));
  EXPECT_FALSE(old_document->at("paths").contains(old_path + "/new_op"));
  EXPECT_EQ(generator.cache_entry_count(), 0u);
  EXPECT_FALSE(generator.generate(old_path).has_value());
  const std::string new_path = "/components/new_host/apps/sensor/operations";
  const auto new_document = generator.generate(new_path);
  ASSERT_TRUE(new_document.has_value());
  EXPECT_TRUE(new_document->at("paths").contains(new_path + "/new_op"));
}

TEST(CapabilityGeneratorCacheRaceTest, PluginCapabilityUsesTheSameEntitySnapshot) {
  GenerationChangingServices services;
  App app;
  app.id = "sensor";
  services.cache.update_apps({app});
  CorePluginContext plugin_context(&services, {});
  PluginManager plugins;
  plugins.set_context(plugin_context);
  services.plugins = &plugins;
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  plugin_context.register_entity_capability("sensor", "x-vendor-diag");
#pragma GCC diagnostic pop
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  seed_get_no_summary(routes, "/apps/{app_id}/x-vendor-diag", "Vendor");
  CapabilityGenerator generator(ctx, &plugins, &routes, "localhost", 8080);

  services.on_capability_lookup([&]() {
    // The id-only capability was unambiguous when the document started.
    // Another entity now holds the same id, so new documents must omit it.
    Component component;
    component.id = "sensor";
    services.cache.update_components({component});
  });

  const auto old_document = generator.generate("/apps/sensor");
  ASSERT_TRUE(old_document.has_value());
  EXPECT_TRUE(old_document->at("paths").contains("/apps/sensor/x-vendor-diag"));
  EXPECT_EQ(generator.cache_entry_count(), 0u);
  const auto new_document = generator.generate("/apps/sensor");
  ASSERT_TRUE(new_document.has_value());
  EXPECT_FALSE(new_document->at("paths").contains("/apps/sensor/x-vendor-diag"));
}

TEST(CapabilityGeneratorCacheRaceTest, GenerationChangeDuringBuildSkipsInsertion) {
  GenerationChangingServices services;
  App app;
  app.id = "sensor";
  app.name = "Sensor";
  services.cache.update_apps({app});
  const auto generation = services.cache.generation();
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080);

  services.on_document_build([&]() {
    app.name = "Updated sensor";
    services.cache.update_apps({app});
  });

  // No newer /docs request has invalidated the document cache yet, but the
  // entity generation has already advanced before this request stores.
  auto stale = generator.generate_serialized("/apps/sensor");
  ASSERT_TRUE(stale.has_value());
  ASSERT_GT(services.cache.generation(), generation);
  EXPECT_EQ(generator.cache_entry_count(), 0u);
  EXPECT_EQ(generator.cache_byte_size(), 0u);

  // With no change during the next request, normal caching resumes.
  auto current = generator.generate_serialized("/apps/sensor");
  ASSERT_TRUE(current.has_value());
  EXPECT_EQ(generator.cache_entry_count(), 1u);
  EXPECT_EQ(generator.generate_serialized("/apps/sensor"), current);
}

TEST(CapabilityGeneratorCacheRaceTest, LateInsertionCannotEvictNewerDocument) {
  GenerationChangingServices services;
  App app;
  app.id = "sensor";
  app.name = "Sensor";
  services.cache.update_apps({app});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  RouteRegistry routes;
  populate_test_routes(routes);
  DocsCacheBounds bounds;
  bounds.max_entries = 1;
  CapabilityGenerator generator(ctx, nullptr, &routes, "localhost", 8080, bounds);

  std::optional<std::string> current;
  services.on_document_build([&]() {
    app.name = "Updated sensor";
    services.cache.update_apps({app});

    // A second request completes under the newer generation before the
    // first request resumes. Give it a separate thread (as HTTP would), but
    // join it here so the interleaving is deterministic.
    std::thread newer([&]() {
      current = generator.generate_serialized("/areas");
    });
    newer.join();
  });

  ASSERT_TRUE(generator.generate_serialized("/apps/sensor").has_value());
  ASSERT_TRUE(current.has_value());
  const auto key = std::to_string(services.cache.generation()) + ":/areas";
  EXPECT_EQ(generator.cache_entry_count(), 1u);
  EXPECT_EQ(generator.cache_byte_size(), key.size() + current->size());
  EXPECT_EQ(generator.generate_serialized("/areas"), current);
}

TEST_F(CapabilityGeneratorTest, DifferentGenerationsProduceDifferentCacheKeys) {
  // First generate should work and be cacheable
  auto spec1 = generator_->generate("/");
  ASSERT_TRUE(spec1.has_value());
  EXPECT_EQ((*spec1)["openapi"], "3.1.0");

  // GatewayNode::get_thread_safe_cache() returns const ref, so we cannot directly
  // call update_areas() to trigger a generation change from outside the node.
  // The generation counter mechanism is verified separately in
  // ThreadSafeEntityCacheGenerationTest. Here we verify that the cache returns
  // identical results when the generation has not changed.
  auto spec2 = generator_->generate("/");
  ASSERT_TRUE(spec2.has_value());
  EXPECT_EQ((*spec2)["openapi"], "3.1.0");

  // Specs should be identical when entity cache hasn't changed
  EXPECT_EQ(*spec1, *spec2);
}

TEST(CacheGenerationTest, GenerationCounterTracksEntityUpdates) {
  // Standalone test verifying the generation counter mechanism
  // that CapabilityGenerator depends on for cache invalidation.
  // Only REAL changes (insert / modify / remove) advance the counter;
  // identical repeated calls must not, so the spec cache stays valid
  // across no-op discovery ticks.
  ThreadSafeEntityCache cache;
  EXPECT_EQ(cache.generation(), 0u);

  Area ar;
  ar.id = "ar1";
  ar.name = "Area 1";
  cache.update_areas({ar});
  EXPECT_EQ(cache.generation(), 1u);

  Component comp;
  comp.id = "comp1";
  comp.name = "Comp 1";
  cache.update_components({comp});
  EXPECT_EQ(cache.generation(), 2u);

  // Identical repeated calls are no-ops - generation must not advance.
  cache.update_areas({ar});
  EXPECT_EQ(cache.generation(), 2u);

  cache.update_components({comp});
  EXPECT_EQ(cache.generation(), 2u);

  // A real modification (rename) DOES bump - CapabilityGenerator would
  // see a new cache key and regenerate the spec.
  ar.name = "Area 1 Renamed";
  cache.update_areas({ar});
  EXPECT_EQ(cache.generation(), 3u);
}
