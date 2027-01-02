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

#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "ros2_medkit_gateway/core/data/data_item_reader.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_http_types.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/providers/data_provider.hpp"
#include "ros2_medkit_gateway/core/providers/fault_provider.hpp"
#include "ros2_medkit_gateway/core/providers/operation_provider.hpp"
#include "ros2_medkit_gateway/dto/data.hpp"
#include "ros2_medkit_gateway/dto/faults.hpp"
#include "ros2_medkit_gateway/dto/operations.hpp"
#include "ros2_medkit_gateway/entity_freeze_frame_capture.hpp"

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

// A plugin that serves /data ONLY through its DataProvider: no vendor route,
// which is what an in-tree plugin looks like.
class ProviderOnlyPlugin : public GatewayPlugin, public DataProvider {
 public:
  std::string name() const override {
    return "provider_only";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & entity_id) override {
    if (throws_) {
      throw std::runtime_error("provider exploded");
    }
    return dto::DataListResult{
        json{{"connected", true}, {"items", json::array({{{"id", "level"}, {"value", 7.5}, {"entity", entity_id}}})}}};
  }
  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & /*entity_id*/,
                                                                const std::string & resource) override {
    return dto::DataValue{json{{"value", resource}}};
  }
  tl::expected<dto::DataWriteResult, DataProviderErrorInfo>
  write_data(const std::string & /*entity_id*/, const std::string & /*resource*/, const json & /*payload*/) override {
    return dto::DataWriteResult{json{{"status", "ok"}}};
  }

  bool throws_ = false;
};

// A plugin that serves the SAME entity through BOTH a DataProvider and its own
// data route, with different values in each. Without this fixture the
// provider-first order is unpinned: every provider-only and route-only case
// passes under either order, so restoring route-first breaks nothing and is
// caught by nothing.
class ProviderAndRoutePlugin : public GatewayPlugin, public DataProvider {
 public:
  static constexpr double kProviderLevel = 11.0;
  static constexpr double kRouteLevel = 99.0;

  std::string name() const override {
    return "provider_and_route";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }

  std::vector<PluginRoute> get_routes() override {
    return {
        {"GET", R"(apps/([^/]+)/x-plc-data)",
         [this](const PluginRequest & /*req*/, PluginResponse & res) {
           ++route_calls;
           res.send_json(json{{"connected", route_connected},
                              {"items", json::array({{{"id", "level"}, {"value", kRouteLevel}}})}});
         }},
    };
  }

  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & /*entity_id*/) override {
    ++provider_calls;
    // A provider envelope carries the link state in its x-medkit block.
    return dto::DataListResult{json{{"x-medkit", {{"connected", provider_connected}}},
                                    {"items", json::array({{{"id", "level"}, {"value", kProviderLevel}}})}}};
  }
  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & /*entity_id*/,
                                                                const std::string & resource) override {
    return dto::DataValue{json{{"value", resource}}};
  }
  tl::expected<dto::DataWriteResult, DataProviderErrorInfo>
  write_data(const std::string & /*entity_id*/, const std::string & /*resource*/, const json & /*payload*/) override {
    return dto::DataWriteResult{json{{"status", "ok"}}};
  }

  int provider_calls = 0;
  int route_calls = 0;
  bool provider_connected = true;
  bool route_connected = true;
};

// The same both-sources shape, with a provider that throws. Used to show the
// route really is reachable on this fixture, so the order test above is about
// the order and not about an unreachable route.
class ThrowingProviderAndRoutePlugin : public ProviderAndRoutePlugin {
 public:
  std::string name() const override {
    return "throwing_provider_and_route";
  }
  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & /*entity_id*/) override {
    ++provider_calls;
    throw std::runtime_error("provider exploded");
  }
};

// A plugin that exposes no DataProvider at all and registers no route either,
// which is every grouping-only plugin.
class NoDataPlugin : public GatewayPlugin {
 public:
  std::string name() const override {
    return "no_data";
  }
  void configure(const json & /*config*/) override {
  }
  void shutdown() override {
  }
};

// =============================================================================
// fetch_entity_data_content - which source an entity's /data comes from
//
// Provider first, the plugin's own vendor route only when it exposes no
// provider. The fault-trigger engine reads rule values through this and
// enumerates a rule's data points through it, so reading the route first meant
// a rule on a provider-served app evaluated to nothing every tick and sat
// there silently.
// =============================================================================

TEST(PluginEntityDataContent, ProviderServesAnEntityWithNoVendorRoute) {
  PluginManager mgr;
  auto plugin = std::make_unique<ProviderOnlyPlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("provider_only", {{SovdEntityType::APP, "tank"}});

  auto content = mgr.fetch_entity_data_content(SovdEntityType::APP, "tank");

  ASSERT_TRUE(content.has_value()) << "an entity served by a DataProvider must not read as having no data";
  ASSERT_TRUE(content->contains("items"));
  EXPECT_EQ((*content)["items"][0]["id"], "level");
  EXPECT_DOUBLE_EQ((*content)["items"][0]["value"].get<double>(), 7.5);
}

TEST(PluginEntityDataContent, AThrowingProviderFallsThroughInsteadOfEscaping) {
  // The fault-trigger engine calls this on its own evaluation loop, and a
  // plugin exception must not leave that loop.
  PluginManager mgr;
  auto plugin = std::make_unique<ProviderOnlyPlugin>();
  plugin->throws_ = true;
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("provider_only", {{SovdEntityType::APP, "tank"}});

  std::optional<json> content;
  EXPECT_NO_THROW(content = mgr.fetch_entity_data_content(SovdEntityType::APP, "tank"));
  // No vendor route behind it, so there is nothing left to answer with.
  EXPECT_FALSE(content.has_value());
}

TEST(PluginEntityDataContent, NeitherProviderNorRouteIsNullopt) {
  PluginManager mgr;
  mgr.add_plugin(std::make_unique<NoDataPlugin>());
  mgr.register_entity_ownership("no_data", {{SovdEntityType::APP, "grouping"}});

  EXPECT_FALSE(mgr.fetch_entity_data_content(SovdEntityType::APP, "grouping").has_value());
}

TEST(PluginEntityDataContent, AnUnownedEntityIsNullopt) {
  PluginManager mgr;
  EXPECT_FALSE(mgr.fetch_entity_data_content(SovdEntityType::APP, "nobody").has_value());
}

// One entity, both sources, different values in each. This is the only fixture
// in which the ORDER is observable at all.
TEST(PluginEntityDataContent, TheProviderIsReadBeforeTheVendorRoute) {
  PluginManager mgr;
  auto plugin = std::make_unique<ProviderAndRoutePlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("provider_and_route", {{SovdEntityType::APP, "tank"}});

  auto content = mgr.fetch_entity_data_content(SovdEntityType::APP, "tank");

  ASSERT_TRUE(content.has_value());
  EXPECT_DOUBLE_EQ((*content)["items"][0]["value"].get<double>(), ProviderAndRoutePlugin::kProviderLevel)
      << "the route answered first, so a provider-served entity reads its vendor route instead";
  EXPECT_EQ(raw->provider_calls, 1);
  EXPECT_EQ(raw->route_calls, 0) << "the route must not be dispatched when the provider answered";
}

// The route is the fallback, not the second opinion. On the same both-sources
// fixture, a provider that throws hands over and the value then comes from the
// route, which is what makes the previous test about ORDER rather than about the
// route being unreachable.
TEST(PluginEntityDataContent, TheVendorRouteAnswersWhenTheProviderThrows) {
  PluginManager mgr;
  auto plugin = std::make_unique<ThrowingProviderAndRoutePlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("throwing_provider_and_route", {{SovdEntityType::APP, "tank"}});

  auto content = mgr.fetch_entity_data_content(SovdEntityType::APP, "tank");

  ASSERT_TRUE(content.has_value());
  EXPECT_DOUBLE_EQ((*content)["items"][0]["value"].get<double>(), ProviderAndRoutePlugin::kRouteLevel);
  EXPECT_EQ(raw->route_calls, 1) << "the route is the fallback and must have been dispatched";
}

// The trigger fetcher's link-down guard reads `x-medkit.connected` off a provider
// envelope. Without it the guard cannot fire for a provider-served entity, and a
// rule evaluates on frozen last-known values for a whole outage.
TEST(PluginEntityDataContent, ADisconnectedProviderEnvelopeReportsDisconnected) {
  PluginManager mgr;
  auto plugin = std::make_unique<ProviderAndRoutePlugin>();
  auto * raw = plugin.get();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("provider_and_route", {{SovdEntityType::APP, "tank"}});
  raw->provider_connected = false;

  auto content = mgr.fetch_entity_data_content(SovdEntityType::APP, "tank");

  ASSERT_TRUE(content.has_value());
  EXPECT_TRUE(EntityFreezeFrameCapture::content_has_live_data(*content));
  EXPECT_TRUE(EntityFreezeFrameCapture::content_reports_disconnected(*content))
      << "a provider envelope reporting a down link must read as disconnected, "
         "or the trigger fetcher evaluates on frozen values";
}

// The control on the same harness: a connected provider envelope must NOT read
// as disconnected, so the assertion above is about the flag and not about the
// guard answering true for everything.
TEST(PluginEntityDataContent, AConnectedProviderEnvelopeReportsConnected) {
  PluginManager mgr;
  auto plugin = std::make_unique<ProviderAndRoutePlugin>();
  mgr.add_plugin(std::move(plugin));
  mgr.register_entity_ownership("provider_and_route", {{SovdEntityType::APP, "tank"}});

  auto content = mgr.fetch_entity_data_content(SovdEntityType::APP, "tank");

  ASSERT_TRUE(content.has_value());
  EXPECT_FALSE(EntityFreezeFrameCapture::content_reports_disconnected(*content));
}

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
    return tl::make_unexpected(DataProviderErrorInfo{DataProviderError::ResourceNotFound, read_error, 404});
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

  std::string read_error = "no such resource";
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

// The JSON writer refuses text that is not UTF-8, so a plugin message is cut between two characters, and a byte
// that is not UTF-8 is replaced.
TEST(PluginEntityRouting, DataProviderErrorMessageIsServedAsUtf8) {
  const std::string a_ogonek = "\xC4\x85";
  std::string split = "p";
  std::string split_expected;
  for (int i = 0; i < 400; ++i) {
    split += a_ogonek;
    if (i == 254) {  // 1 + 255 * 2 = 511 bytes
      split_expected = split + "...";
    }
  }
  const std::pair<std::string, std::string> cases[] = {
      {split, split_expected},
      {std::string(512, 'a'), std::string(512, 'a')},
      {std::string(513, 'a'), std::string(512, 'a') + "..."},
      {"caf\xE9", "caf\xEF\xBF\xBD"},  // Latin-1
      {"", ""},
  };
  for (const auto & [message, expected] : cases) {
    SCOPED_TRACE(std::to_string(message.size()) + " bytes");
    PluginManager mgr;
    auto plugin = std::make_unique<MockErrorPlugin>();
    plugin->read_error = message;
    mgr.add_plugin(std::move(plugin));
    mgr.register_entity_ownership("error_plugin", {{SovdEntityType::COMPONENT, "bad_ecu"}});

    auto result = read_plugin_data_item(&mgr, SovdEntityType::COMPONENT, "bad_ecu", "speed");
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().http_status, 404);
    EXPECT_EQ(result.error().message, expected);
    EXPECT_NO_THROW(nlohmann::json(result.error().message).dump());
  }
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
