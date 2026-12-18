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

#include "../src/openapi/capability_generator.hpp"
#include "../src/openapi/route_registry.hpp"
#include "null_gateway_services.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/data_provider.hpp"
#include "ros2_medkit_gateway/core/providers/fault_provider.hpp"
#include "ros2_medkit_gateway/core/providers/operation_provider.hpp"
#include "ros2_medkit_gateway/dto/data.hpp"
#include "ros2_medkit_gateway/dto/faults.hpp"
#include "ros2_medkit_gateway/dto/health.hpp"
#include "ros2_medkit_gateway/dto/operations.hpp"
#include "ros2_medkit_gateway/http/handlers/handler_context.hpp"
#include "ros2_medkit_gateway/http/handlers/served_capabilities.hpp"
#include "ros2_medkit_gateway/http/typed_router.hpp"
#include "ros2_medkit_gateway/ros2/ros2_type_schema_provider.hpp"

using namespace ros2_medkit_gateway;
// json alias already available via ros2_medkit_gateway namespace headers

// --- Mock plugin implementing DataProvider + OperationProvider ---

class MockDataOpPlugin : public GatewayPlugin, public DataProvider, public OperationProvider {
 public:
  std::string name() const override {
    return name_;
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  // DataProvider
  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & entity_id) override {
    return dto::DataListResult{json{{"items", json::array({{{"id", "test_data"}, {"entity", entity_id}}})}}};
  }
  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & /*entity_id*/,
                                                                const std::string & resource) override {
    return dto::DataValue{json{{"value", resource}}};
  }
  tl::expected<dto::DataWriteResult, DataProviderErrorInfo>
  write_data(const std::string & /*entity_id*/, const std::string & /*resource*/, const json & /*payload*/) override {
    return dto::DataWriteResult{json{{"status", "ok"}}};
  }

  // OperationProvider
  tl::expected<dto::Collection<dto::OperationItem>, OperationProviderErrorInfo>
  list_operations(const std::string & entity_id) override {
    dto::Collection<dto::OperationItem> coll;
    dto::OperationItem item;
    item.id = "test_op";
    item.name = "test_op";
    dto::XMedkitOperationItem xm;
    xm.entity_id = entity_id;
    item.x_medkit = xm;
    coll.items.push_back(std::move(item));
    return coll;
  }
  tl::expected<dto::OperationExecutionResult, OperationProviderErrorInfo>
  execute_operation(const std::string & /*entity_id*/, const std::string & op, const json & /*params*/) override {
    return dto::OperationExecutionResult{json{{"executed", op}}};
  }

  std::string name_ = "test_plugin";
};

// --- Mock plugin without providers ---

class MockBarePlugin : public GatewayPlugin {
 public:
  std::string name() const override {
    return "bare_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }
};

// --- Mock plugin that owns a mix of servable and unservable entities ---
//
// Mirrors the real OPC-UA plugin shape: one DataProvider/OperationProvider
// implementation shared across every entity the plugin owns, but only
// "data_entity" actually has data/operations - "group_entity" (like the
// auto-browsed Component) has neither. Exercises the has_data/has_operations
// gate PluginManager applies on top of plain ownership.
class MockMixedFitnessPlugin : public GatewayPlugin, public DataProvider, public OperationProvider {
 public:
  std::string name() const override {
    return "mixed_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & entity_id) override {
    return dto::DataListResult{json{{"items", json::array({{{"entity", entity_id}}})}}};
  }
  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & /*entity_id*/,
                                                                const std::string & resource) override {
    return dto::DataValue{json{{"value", resource}}};
  }
  tl::expected<dto::DataWriteResult, DataProviderErrorInfo>
  write_data(const std::string & /*entity_id*/, const std::string & /*resource*/, const json & /*payload*/) override {
    return dto::DataWriteResult{json{{"status", "ok"}}};
  }
  bool has_data(const std::string & entity_id) const override {
    return entity_id == "data_entity";
  }

  tl::expected<dto::Collection<dto::OperationItem>, OperationProviderErrorInfo>
  list_operations(const std::string & /*entity_id*/) override {
    return dto::Collection<dto::OperationItem>{};
  }
  tl::expected<dto::OperationExecutionResult, OperationProviderErrorInfo>
  execute_operation(const std::string & /*entity_id*/, const std::string & op, const json & /*params*/) override {
    return dto::OperationExecutionResult{json{{"executed", op}}};
  }
  bool has_operations(const std::string & entity_id) const override {
    return entity_id == "data_entity";
  }
};

// =============================================================================
// Entity Ownership Tests
// =============================================================================

TEST(PluginEntityRouting, UnknownEntityReturnsNullopt) {
  PluginManager mgr;
  EXPECT_FALSE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "nonexistent").has_value());
  EXPECT_EQ(mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "nonexistent"), nullptr);
  EXPECT_EQ(mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "nonexistent"), nullptr);
}

TEST(PluginEntityRouting, RegisteredEntityReturnsOwner) {
  PluginManager mgr;
  mgr.register_entity_ownership("uds_gateway",
                                {{SovdEntityType::COMPONENT, "ecu1"}, {SovdEntityType::COMPONENT, "ecu2"}});

  auto owner1 = mgr.get_entity_owner(SovdEntityType::COMPONENT, "ecu1");
  ASSERT_TRUE(owner1.has_value());
  EXPECT_EQ(*owner1, "uds_gateway");

  auto owner2 = mgr.get_entity_owner(SovdEntityType::COMPONENT, "ecu2");
  ASSERT_TRUE(owner2.has_value());
  EXPECT_EQ(*owner2, "uds_gateway");

  EXPECT_FALSE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "ecu3").has_value());
}

TEST(PluginEntityRouting, MultiplePluginsOwnDifferentEntities) {
  PluginManager mgr;
  mgr.register_entity_ownership("uds_gateway", {{SovdEntityType::COMPONENT, "ecu1"}});
  mgr.register_entity_ownership("opcua_gateway", {{SovdEntityType::COMPONENT, "plc1"}});

  EXPECT_EQ(*mgr.get_entity_owner(SovdEntityType::COMPONENT, "ecu1"), "uds_gateway");
  EXPECT_EQ(*mgr.get_entity_owner(SovdEntityType::COMPONENT, "plc1"), "opcua_gateway");
}

// =============================================================================
// Provider Routing Tests (with in-process plugins via add_plugin)
// =============================================================================

TEST(PluginEntityRouting, RoutedComponentUsesPeerCollectionsBeforeLocalProviders) {
  struct Services final : test_support::NullGatewayServices {
    PluginManager plugins;
    PluginManager * plugin_manager() override {
      return &plugins;
    }
  } services;
  services.plugins.add_plugin(std::make_unique<MockDataOpPlugin>());
  services.plugins.add_plugin(std::make_unique<MockBarePlugin>());
  constexpr auto type = SovdEntityType::COMPONENT;
  services.plugins.register_entity_ownership("test_plugin", {{type, "full"}});
  services.plugins.register_entity_ownership("bare_plugin", {{type, "bare"}});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  ThreadSafeEntityCache cache;
  Component full;
  full.id = "full";
  full.routed_to = "owner";
  full.peer_serves_data = false;
  full.peer_serves_operations = false;
  Component bare;
  bare.id = "bare";
  bare.routed_to = "owner";
  bare.peer_serves_data = true;
  bare.peer_serves_operations = true;
  cache.update_components({full, bare});
  const auto hidden = handlers::served_capabilities(type, full.id, ctx, cache);
  handlers::ResourceDiscovery discovery;
  discovery.collection = "operations";
  const auto visible =
      handlers::served_capabilities(type, bare.id, ctx, cache, nullptr, {}, false, nullptr, &discovery);
  EXPECT_FALSE(discovery.items.operations.has_value());
  for (const auto * name : {"data", "operations"}) {
    EXPECT_FALSE(handlers::has_capability(hidden, name)) << name;
    EXPECT_TRUE(handlers::has_capability(visible, name)) << name;
  }
}

TEST(PluginEntityRouting, PluginDocumentsDoNotRequireLocalRosTypes) {
  struct Services final : test_support::NullGatewayServices {
    ThreadSafeEntityCache cache;
    PluginManager plugins;
    ros2::Ros2TypeSchemaProvider schemas;
    const ThreadSafeEntityCache & entity_cache() const override {
      return cache;
    }
    PluginManager * plugin_manager() override {
      return &plugins;
    }
    TypeSchemaProvider * type_schemas() override {
      return &schemas;
    }
  } services;
  Component component;
  component.id = "ecu";
  component.source = "plugin";
  component.topics.publishes = {"/test_data"};
  component.services = {{"test_op", "/test_op", "absent_pkg/srv/Reset", std::nullopt}};
  services.cache.update_components({component});
  services.cache.update_topic_types({{"/test_data", "absent_pkg/msg/Reading"}});
  services.plugins.add_plugin(std::make_unique<MockDataOpPlugin>());
  services.plugins.register_entity_ownership("test_plugin", {{SovdEntityType::COMPONENT, component.id}});
  handlers::HandlerContext ctx(services, CorsConfig{}, AuthConfig{}, TlsConfig{}, nullptr);
  handlers::ResourceDiscovery discovery;
  discovery.collection = "operations";
  const auto caps = handlers::served_capabilities(SovdEntityType::COMPONENT, component.id, ctx, &discovery);
  EXPECT_TRUE(handlers::has_capability(caps, "operations"));
  EXPECT_FALSE(discovery.items.operations.has_value());
  openapi::RouteRegistry routes;
  for (const auto * suffix : {"/data", "/data/{data_id}", "/operations", "/operations/{operation_id}"}) {
    std::function<http::Result<dto::Health>(http::TypedRequest)> handler = [](http::TypedRequest) {
      return dto::Health{};
    };
    routes.get<dto::Health>(std::string("/components/{component_id}") + suffix, std::move(handler)).tag("Test");
  }
  openapi::CapabilityGenerator generator(ctx, &services.plugins, &routes, "localhost", 8080);
  const auto data = generator.generate("/components/ecu/data");
  const auto ops = generator.generate("/components/ecu/operations");
  ASSERT_TRUE(data.has_value());
  ASSERT_TRUE(ops.has_value());
  EXPECT_TRUE(data->at("paths").contains("/components/ecu/data//test_data"));
  EXPECT_TRUE(ops->at("paths").contains("/components/ecu/operations/test_op"));
  EXPECT_TRUE(generator.generate("/components/ecu/data/test_data").has_value());
  EXPECT_TRUE(generator.generate("/components/ecu/operations/test_op").has_value());
}

TEST(PluginEntityRouting, DataProviderResolvedForOwnedEntity) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockDataOpPlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));

  // Register ownership
  mgr.register_entity_ownership("test_plugin", {{SovdEntityType::COMPONENT, "my_ecu"}});

  // Should resolve to the plugin's DataProvider
  auto * dp = mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "my_ecu");
  ASSERT_NE(dp, nullptr);
  EXPECT_EQ(dp, static_cast<DataProvider *>(raw));

  // Verify it actually works
  auto result = dp->list_data("my_ecu");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content["items"][0]["entity"], "my_ecu");
}

TEST(PluginEntityRouting, OperationProviderResolvedForOwnedEntity) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockDataOpPlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));

  mgr.register_entity_ownership("test_plugin", {{SovdEntityType::COMPONENT, "my_ecu"}});

  auto * op = mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "my_ecu");
  ASSERT_NE(op, nullptr);
  EXPECT_EQ(op, static_cast<OperationProvider *>(raw));

  auto result = op->execute_operation("my_ecu", "reset", json::object());
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content["executed"], "reset");
}

TEST(PluginEntityRouting, BarePluginReturnsNullProviders) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockBarePlugin>();
  mgr.add_plugin(std::move(plugin));

  mgr.register_entity_ownership("bare_plugin", {{SovdEntityType::COMPONENT, "entity1"}});

  // Entity is owned, but plugin doesn't implement providers
  auto owner = mgr.get_entity_owner(SovdEntityType::COMPONENT, "entity1");
  ASSERT_TRUE(owner.has_value());
  EXPECT_EQ(*owner, "bare_plugin");

  EXPECT_EQ(mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "entity1"), nullptr);
  EXPECT_EQ(mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "entity1"), nullptr);
}

TEST(PluginEntityRouting, UnownedEntityReturnsNullProviders) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockDataOpPlugin>();
  mgr.add_plugin(std::move(plugin));

  // Don't register ownership - entity is not owned by any plugin
  EXPECT_EQ(mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "unowned"), nullptr);
  EXPECT_EQ(mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "unowned"), nullptr);
}

// =============================================================================
// Per-entity fitness gating (has_data / has_operations)
// =============================================================================
//
// Ownership alone used to be enough for PluginManager to hand back a
// plugin's DataProvider/OperationProvider, which over-advertised `data` and
// `operations` capabilities for entities the plugin owns but does not
// actually serve (e.g. a grouping Component built by auto-browse discovery -
// see the OPC-UA plugin's has_data/has_operations overrides). These pin the
// gate at the PluginManager level with a generic mock, independent of the
// OPC-UA specifics covered in ros2_medkit_opcua's own tests.

TEST(PluginEntityRouting, DataProviderWithheldForEntityWithoutData) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockMixedFitnessPlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership(
      "mixed_plugin", {{SovdEntityType::COMPONENT, "data_entity"}, {SovdEntityType::COMPONENT, "group_entity"}});

  // Owned and data-bearing: provider resolves.
  auto * dp = mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "data_entity");
  ASSERT_NE(dp, nullptr);
  EXPECT_EQ(dp, static_cast<DataProvider *>(raw));

  // Owned but not data-bearing: PluginManager withholds the provider even
  // though the plugin owns the entity, so the /data route (and capability
  // advertisement built on this same lookup) both see "no provider" instead
  // of delegating into a plugin call that would 404 anyway.
  EXPECT_EQ(mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "group_entity"), nullptr);
}

TEST(PluginEntityRouting, OperationProviderWithheldForEntityWithoutOperations) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockMixedFitnessPlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership(
      "mixed_plugin", {{SovdEntityType::COMPONENT, "data_entity"}, {SovdEntityType::COMPONENT, "group_entity"}});

  auto * op = mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "data_entity");
  ASSERT_NE(op, nullptr);
  EXPECT_EQ(op, static_cast<OperationProvider *>(raw));

  EXPECT_EQ(mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "group_entity"), nullptr);
}

TEST(PluginEntityRouting, EntityOwnershipUnaffectedByFitnessGating) {
  // get_entity_owner reports ownership regardless of has_data/has_operations -
  // only the provider getters are gated. Callers that need "does this plugin
  // own the entity at all" (e.g. HandlerContext::apply_routing) must keep
  // working for group_entity even though it serves neither data nor
  // operations.
  PluginManager mgr;
  auto plugin = std::make_unique<MockMixedFitnessPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("mixed_plugin", {{SovdEntityType::COMPONENT, "group_entity"}});

  auto owner = mgr.get_entity_owner(SovdEntityType::COMPONENT, "group_entity");
  ASSERT_TRUE(owner.has_value());
  EXPECT_EQ(*owner, "mixed_plugin");
}

// =============================================================================
// FaultProvider Routing Tests
// =============================================================================

class MockFaultPlugin : public GatewayPlugin, public FaultProvider {
 public:
  std::string name() const override {
    return "fault_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<dto::FaultListResult, FaultProviderErrorInfo> list_faults(const std::string & entity_id) override {
    return dto::FaultListResult{json{{"items", json::array({{{"code", "DTC_001"}, {"entity", entity_id}}})}}};
  }
  tl::expected<dto::FaultDetailResult, FaultProviderErrorInfo> get_fault(const std::string & /*entity_id*/,
                                                                         const std::string & code) override {
    return dto::FaultDetailResult{json{{"code", code}, {"status", "pending"}}};
  }
  tl::expected<dto::FaultClearResult, FaultProviderErrorInfo> clear_fault(const std::string & /*entity_id*/,
                                                                          const std::string & code) override {
    return dto::FaultClearResult{json{{"code", code}, {"cleared", true}}};
  }
};

TEST(PluginEntityRouting, FaultProviderResolvedForOwnedEntity) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockFaultPlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));

  mgr.register_entity_ownership("fault_plugin", {{SovdEntityType::COMPONENT, "my_ecu"}});

  auto * fp = mgr.get_fault_provider_for_entity(SovdEntityType::COMPONENT, "my_ecu");
  ASSERT_NE(fp, nullptr);
  EXPECT_EQ(fp, static_cast<FaultProvider *>(raw));

  auto result = fp->list_faults("my_ecu");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content["items"][0]["code"], "DTC_001");
}

// The gateway get_fault handler prefers the fault_manager's environment-enriched
// record when a plugin entity owns the fault, and falls back to the plugin's own
// FaultProvider for faults the fault_manager does not hold (e.g. on-demand UDS
// DTCs). This pins the plugin-served payload the handler forwards verbatim on
// that fallback path.
TEST(PluginEntityRouting, FaultProviderFallbackServesPluginOwnedPayload) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockFaultPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("fault_plugin", {{SovdEntityType::COMPONENT, "my_ecu"}});

  auto * fp = mgr.get_fault_provider_for_entity(SovdEntityType::COMPONENT, "my_ecu");
  ASSERT_NE(fp, nullptr);

  auto result = fp->get_fault("my_ecu", "DTC_042");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content["code"], "DTC_042");
  EXPECT_EQ(result->content["status"], "pending");
}

TEST(PluginEntityRouting, BarePluginReturnsNullFaultProvider) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockBarePlugin>();
  mgr.add_plugin(std::move(plugin));

  mgr.register_entity_ownership("bare_plugin", {{SovdEntityType::COMPONENT, "entity1"}});
  EXPECT_EQ(mgr.get_fault_provider_for_entity(SovdEntityType::COMPONENT, "entity1"), nullptr);
}

TEST(PluginEntityRouting, UnownedEntityReturnsNullFaultProvider) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockFaultPlugin>();
  mgr.add_plugin(std::move(plugin));

  EXPECT_EQ(mgr.get_fault_provider_for_entity(SovdEntityType::COMPONENT, "unowned"), nullptr);
}

// =============================================================================
// Error Propagation Tests
// =============================================================================

class MockErrorPlugin : public GatewayPlugin, public DataProvider, public FaultProvider {
 public:
  std::string name() const override {
    return "error_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & /*entity_id*/) override {
    return tl::make_unexpected(DataProviderErrorInfo{DataProviderError::TransportError, "backend unavailable", 503});
  }
  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & /*entity_id*/,
                                                                const std::string & /*resource*/) override {
    return tl::make_unexpected(DataProviderErrorInfo{DataProviderError::ResourceNotFound, "no such resource", 404});
  }
  tl::expected<dto::DataWriteResult, DataProviderErrorInfo>
  write_data(const std::string & /*entity_id*/, const std::string & /*resource*/, const json & /*payload*/) override {
    return tl::make_unexpected(DataProviderErrorInfo{DataProviderError::ReadOnly, "read-only entity", 403});
  }

  tl::expected<dto::FaultListResult, FaultProviderErrorInfo> list_faults(const std::string & /*entity_id*/) override {
    return tl::make_unexpected(FaultProviderErrorInfo{FaultProviderError::TransportError, "not reachable", 503});
  }
  tl::expected<dto::FaultDetailResult, FaultProviderErrorInfo> get_fault(const std::string & /*entity_id*/,
                                                                         const std::string & /*code*/) override {
    return tl::make_unexpected(FaultProviderErrorInfo{FaultProviderError::FaultNotFound, "unknown fault", 404});
  }
  tl::expected<dto::FaultClearResult, FaultProviderErrorInfo> clear_fault(const std::string & /*entity_id*/,
                                                                          const std::string & /*code*/) override {
    return tl::make_unexpected(FaultProviderErrorInfo{FaultProviderError::Internal, "cannot clear", 409});
  }
};

TEST(PluginEntityRouting, DataProviderErrorPropagation) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockErrorPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("error_plugin", {{SovdEntityType::COMPONENT, "bad_ecu"}});

  auto * dp = mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "bad_ecu");
  ASSERT_NE(dp, nullptr);

  auto result = dp->list_data("bad_ecu");
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 503);
  EXPECT_EQ(result.error().message, "backend unavailable");
  EXPECT_EQ(result.error().code, DataProviderError::TransportError);
}

TEST(PluginEntityRouting, FaultProviderErrorPropagation) {
  PluginManager mgr;

  auto plugin = std::make_unique<MockErrorPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("error_plugin", {{SovdEntityType::COMPONENT, "bad_ecu"}});

  auto * fp = mgr.get_fault_provider_for_entity(SovdEntityType::COMPONENT, "bad_ecu");
  ASSERT_NE(fp, nullptr);

  auto result = fp->get_fault("bad_ecu", "DTC_999");
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().message, "unknown fault");
}

// =============================================================================
// Entity Ownership Conflict Tests
// =============================================================================

TEST(PluginEntityRouting, OwnershipConflictLastWins) {
  PluginManager mgr;
  mgr.register_entity_ownership("plugin_a", {{SovdEntityType::COMPONENT, "shared_entity"}});
  mgr.register_entity_ownership("plugin_b", {{SovdEntityType::COMPONENT, "shared_entity"}});

  auto owner = mgr.get_entity_owner(SovdEntityType::COMPONENT, "shared_entity");
  ASSERT_TRUE(owner.has_value());
  EXPECT_EQ(*owner, "plugin_b");
}

TEST(PluginEntityRouting, ClearEntityOwnership) {
  PluginManager mgr;
  mgr.register_entity_ownership("plugin_a", {{SovdEntityType::COMPONENT, "ent1"}, {SovdEntityType::COMPONENT, "ent2"}});
  mgr.register_entity_ownership("plugin_b", {{SovdEntityType::COMPONENT, "ent3"}});

  mgr.clear_entity_ownership("plugin_a");

  EXPECT_FALSE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "ent1").has_value());
  EXPECT_FALSE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "ent2").has_value());
  // plugin_b's entity should be unaffected
  EXPECT_EQ(*mgr.get_entity_owner(SovdEntityType::COMPONENT, "ent3"), "plugin_b");
}

// =============================================================================
// OperationProvider list+filter contract (used by handle_get_operation)
// =============================================================================

// =============================================================================
// OperationProvider Error Propagation Tests
// =============================================================================

class MockErrorOpPlugin : public GatewayPlugin, public OperationProvider {
 public:
  std::string name() const override {
    return "error_op_plugin";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<dto::Collection<dto::OperationItem>, OperationProviderErrorInfo>
  list_operations(const std::string & /*entity_id*/) override {
    return tl::make_unexpected(OperationProviderErrorInfo{OperationProviderError::TransportError, "unreachable", 503});
  }
  tl::expected<dto::OperationExecutionResult, OperationProviderErrorInfo>
  execute_operation(const std::string & /*entity_id*/, const std::string & /*op*/, const json & /*params*/) override {
    return tl::make_unexpected(OperationProviderErrorInfo{OperationProviderError::Rejected, "rejected", 409});
  }
};

TEST(PluginEntityRouting, OperationProviderErrorPropagation) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockErrorOpPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("error_op_plugin", {{SovdEntityType::COMPONENT, "bad_ecu"}});

  auto * op = mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "bad_ecu");
  ASSERT_NE(op, nullptr);

  auto list_result = op->list_operations("bad_ecu");
  ASSERT_FALSE(list_result.has_value());
  EXPECT_EQ(list_result.error().http_status, 503);
  EXPECT_EQ(list_result.error().code, OperationProviderError::TransportError);

  auto exec_result = op->execute_operation("bad_ecu", "reset", json::object());
  ASSERT_FALSE(exec_result.has_value());
  EXPECT_EQ(exec_result.error().http_status, 409);
  EXPECT_EQ(exec_result.error().code, OperationProviderError::Rejected);
}

// =============================================================================
// get_operation() default implementation tests
// =============================================================================

TEST(PluginEntityRouting, GetOperationDefaultFindsMatch) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockDataOpPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("test_plugin", {{SovdEntityType::COMPONENT, "my_ecu"}});

  auto * op = mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "my_ecu");
  ASSERT_NE(op, nullptr);

  auto result = op->get_operation("my_ecu", "test_op");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->id, "test_op");
  ASSERT_TRUE(result->x_medkit.has_value());
  ASSERT_TRUE(result->x_medkit->entity_id.has_value());
  EXPECT_EQ(*result->x_medkit->entity_id, "my_ecu");
}

TEST(PluginEntityRouting, GetOperationDefaultReturnsNotFound) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockDataOpPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("test_plugin", {{SovdEntityType::COMPONENT, "my_ecu"}});

  auto * op = mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "my_ecu");
  ASSERT_NE(op, nullptr);

  auto result = op->get_operation("my_ecu", "nonexistent_op");
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 404);
  EXPECT_EQ(result.error().code, OperationProviderError::OperationNotFound);
}

TEST(PluginEntityRouting, GetOperationPropagatesListError) {
  PluginManager mgr;
  auto plugin = std::make_unique<MockErrorOpPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("error_op_plugin", {{SovdEntityType::COMPONENT, "bad_ecu"}});

  auto * op = mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "bad_ecu");
  ASSERT_NE(op, nullptr);

  auto result = op->get_operation("bad_ecu", "any_op");
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 503);
}

TEST(PluginEntityRouting, OwnershipForNonLoadedPluginReturnsNullProviders) {
  PluginManager mgr;
  mgr.register_entity_ownership("ghost_plugin", {{SovdEntityType::COMPONENT, "entity1"}});

  auto owner = mgr.get_entity_owner(SovdEntityType::COMPONENT, "entity1");
  ASSERT_TRUE(owner.has_value());
  EXPECT_EQ(*owner, "ghost_plugin");

  EXPECT_EQ(mgr.get_data_provider_for_entity(SovdEntityType::COMPONENT, "entity1"), nullptr);
  EXPECT_EQ(mgr.get_operation_provider_for_entity(SovdEntityType::COMPONENT, "entity1"), nullptr);
  EXPECT_EQ(mgr.get_fault_provider_for_entity(SovdEntityType::COMPONENT, "entity1"), nullptr);
}

TEST(PluginEntityRouting, ClearAndReregisterOwnership) {
  PluginManager mgr;
  mgr.register_entity_ownership("plugin_a", {{SovdEntityType::COMPONENT, "ent1"}, {SovdEntityType::COMPONENT, "ent2"}});

  // Simulate refresh: entity2 disappeared, entity3 appeared
  mgr.clear_entity_ownership("plugin_a");
  mgr.register_entity_ownership("plugin_a", {{SovdEntityType::COMPONENT, "ent1"}, {SovdEntityType::COMPONENT, "ent3"}});

  EXPECT_TRUE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "ent1").has_value());
  EXPECT_FALSE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "ent2").has_value());  // removed
  EXPECT_TRUE(mgr.get_entity_owner(SovdEntityType::COMPONENT, "ent3").has_value());   // added
}
