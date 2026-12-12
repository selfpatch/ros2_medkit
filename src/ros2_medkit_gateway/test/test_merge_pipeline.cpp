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

#include "ros2_medkit_gateway/core/discovery/discovery_layer.hpp"
#include "ros2_medkit_gateway/core/discovery/layers/manifest_layer.hpp"
#include "ros2_medkit_gateway/core/discovery/layers/runtime_layer.hpp"
#include "ros2_medkit_gateway/core/discovery/merge_types.hpp"
#include "ros2_medkit_gateway/discovery/layers/plugin_layer.hpp"
#include "ros2_medkit_gateway/discovery/manifest/runtime_linker.hpp"
#include "ros2_medkit_gateway/discovery/merge_pipeline.hpp"

#include <gtest/gtest.h>
#include <rcutils/logging.h>

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

using namespace ros2_medkit_gateway::discovery;
using namespace ros2_medkit_gateway;

// Concrete test layer for unit testing
class TestLayer : public DiscoveryLayer {
 public:
  TestLayer(std::string name, LayerOutput output, std::unordered_map<FieldGroup, MergePolicy> policies = {},
            bool owns_protected = false)
    : name_(std::move(name))
    , output_(std::move(output))
    , policies_(std::move(policies))
    , owns_protected_(owns_protected) {
  }

  std::string name() const override {
    return name_;
  }
  bool owns_protected_entities() const override {
    return owns_protected_;
  }
  bool provides_runtime_apps() const override {
    return name_ == "runtime";
  }
  std::vector<App> get_linking_apps() const override {
    return output_.apps;
  }
  LayerOutput discover() override {
    return output_;
  }

  MergePolicy policy_for(FieldGroup group) const override {
    auto it = policies_.find(group);
    if (it != policies_.end()) {
      return it->second;
    }
    return MergePolicy::ENRICHMENT;  // default
  }

 private:
  std::string name_;
  LayerOutput output_;
  std::unordered_map<FieldGroup, MergePolicy> policies_;
  bool owns_protected_{false};
};

// @verifies REQ_INTEROP_003
TEST(MergeTypesTest, MergePolicyValues) {
  // Verify enum values exist and are distinct
  EXPECT_NE(static_cast<int>(MergePolicy::AUTHORITATIVE), static_cast<int>(MergePolicy::ENRICHMENT));
  EXPECT_NE(static_cast<int>(MergePolicy::ENRICHMENT), static_cast<int>(MergePolicy::FALLBACK));
}

TEST(MergeTypesTest, FieldGroupValues) {
  // Verify all 5 field groups exist
  EXPECT_NE(static_cast<int>(FieldGroup::IDENTITY), static_cast<int>(FieldGroup::HIERARCHY));
  EXPECT_NE(static_cast<int>(FieldGroup::LIVE_DATA), static_cast<int>(FieldGroup::STATUS));
  auto metadata = FieldGroup::METADATA;
  (void)metadata;
}

TEST(MergeTypesTest, MergeReportDefaultEmpty) {
  MergeReport report;
  EXPECT_TRUE(report.conflicts.empty());
  EXPECT_TRUE(report.entity_source.empty());
  EXPECT_EQ(report.total_entities, 0u);
  EXPECT_EQ(report.enriched_count, 0u);
  EXPECT_EQ(report.conflict_count, 0u);
  EXPECT_EQ(report.id_collision_count, 0u);
}

TEST(MergeTypesTest, MergeReportToJson) {
  MergeReport report;
  report.layers = {"manifest", "runtime"};
  report.total_entities = 10;
  report.enriched_count = 7;
  report.conflict_count = 2;
  report.id_collision_count = 0;

  auto j = report.to_json();
  EXPECT_EQ(j["total_entities"], 10);
  EXPECT_EQ(j["enriched_count"], 7);
  EXPECT_EQ(j["conflict_count"], 2);
  EXPECT_EQ(j["id_collisions"], 0);
  EXPECT_EQ(j["layers"].size(), 2u);
}

TEST(DiscoveryLayerTest, TestLayerReturnsConfiguredOutput) {
  LayerOutput output;
  Area area;
  area.id = "powertrain";
  area.name = "Powertrain";
  output.areas.push_back(area);

  TestLayer layer("test", output);
  EXPECT_EQ(layer.name(), "test");

  auto result = layer.discover();
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].id, "powertrain");
}

TEST(DiscoveryLayerTest, PolicyForReturnsConfiguredPolicy) {
  TestLayer layer("test", {},
                  {{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}, {FieldGroup::LIVE_DATA, MergePolicy::FALLBACK}});

  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::FALLBACK);
  EXPECT_EQ(layer.policy_for(FieldGroup::STATUS), MergePolicy::ENRICHMENT);  // default
}

// Helper to create test entities
namespace {

Area make_area(const std::string & id, const std::string & name = "") {
  Area a;
  a.id = id;
  a.name = name.empty() ? id : name;
  a.namespace_path = "/" + id;
  return a;
}

Component make_component(const std::string & id, const std::string & area = "", const std::string & ns = "/") {
  Component c;
  c.id = id;
  c.name = id;
  c.area = area;
  c.namespace_path = ns;
  c.fqn = ns == "/" ? "/" + id : ns + "/" + id;
  c.source = "test";
  return c;
}

App make_app(const std::string & id, const std::string & component_id = "") {
  App a;
  a.id = id;
  a.name = id;
  a.component_id = component_id;
  a.source = "test";
  return a;
}

Function make_function(const std::string & id, const std::string & name = "") {
  Function f;
  f.id = id;
  f.name = name.empty() ? id : name;
  return f;
}

}  // namespace

// @verifies REQ_INTEROP_003
class MergePipelineTest : public ::testing::Test {
 protected:
  MergePipeline pipeline_;
};

TEST_F(MergePipelineTest, EmptyPipelineReturnsEmptyResult) {
  auto result = pipeline_.execute();
  EXPECT_TRUE(result.areas.empty());
  EXPECT_TRUE(result.components.empty());
  EXPECT_TRUE(result.apps.empty());
  EXPECT_TRUE(result.functions.empty());
  EXPECT_EQ(result.report.total_entities, 0u);
}

TEST_F(MergePipelineTest, SingleLayerPassthrough) {
  LayerOutput output;
  output.areas.push_back(make_area("powertrain"));
  output.components.push_back(make_component("engine", "powertrain", "/powertrain"));
  output.apps.push_back(make_app("engine_app", "engine"));

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", output));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].id, "powertrain");
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].id, "engine");
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].id, "engine_app");
  EXPECT_EQ(result.report.total_entities, 3u);
  EXPECT_EQ(result.report.conflict_count, 0u);
}

TEST_F(MergePipelineTest, MultipleLayersDisjointEntities) {
  LayerOutput manifest_output;
  manifest_output.areas.push_back(make_area("powertrain"));

  LayerOutput runtime_output;
  runtime_output.areas.push_back(make_area("chassis"));

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_output));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_output));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.areas.size(), 2u);
  EXPECT_EQ(result.report.total_entities, 2u);
  EXPECT_EQ(result.report.conflict_count, 0u);
}

TEST_F(MergePipelineTest, AuthoritativeWinsOverEnrichment) {
  // Manifest: IDENTITY=AUTH, LIVE_DATA=ENRICH
  // Runtime: IDENTITY=FALLBACK, LIVE_DATA=AUTH
  // Same component in both - manifest name wins, runtime topics win

  Component manifest_comp = make_component("engine", "powertrain", "/powertrain");
  manifest_comp.name = "Engine ECU";
  manifest_comp.source = "manifest";

  Component runtime_comp = make_component("engine", "powertrain", "/powertrain");
  runtime_comp.name = "engine";
  runtime_comp.source = "node";
  runtime_comp.topics.publishes = {"/powertrain/engine/rpm"};

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);

  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT}}));

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].name, "Engine ECU");           // manifest IDENTITY wins
  EXPECT_EQ(result.components[0].topics.publishes.size(), 1u);  // runtime LIVE_DATA wins
  EXPECT_EQ(result.components[0].source, "manifest");           // higher priority source
}

TEST_F(MergePipelineTest, EnrichmentFillsEmptyFields) {
  // Manifest has name but no topics
  // Runtime has topics
  // Both declare ENRICHMENT for LIVE_DATA
  // Result: topics filled from runtime

  Component manifest_comp = make_component("engine", "powertrain", "/powertrain");
  manifest_comp.source = "manifest";

  Component runtime_comp = make_component("engine", "powertrain", "/powertrain");
  runtime_comp.topics.publishes = {"/powertrain/engine/rpm"};
  runtime_comp.topics.subscribes = {"/powertrain/engine/throttle"};

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);

  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_FALSE(result.components[0].topics.publishes.empty());
}

TEST_F(MergePipelineTest, AssetIdentityMergedFromMultipleSourcesWithProvenance) {
  // Same Component id from two sources. The manifest carries manufacturer + role;
  // a protocol read carries serial + firmware and a better manufacturer. Identity
  // precedence (opcua > manifest) is independent of structural policy. The layers are
  // deliberately NOT named after their source tags: authority is ranked on each
  // entity's canonical `Component.source`, never the free-form layer name.
  Component manifest_comp = make_component("plc_1", "line", "/line");
  manifest_comp.source = "manifest";
  manifest_comp.identity.manufacturer = "Siemens";
  manifest_comp.identity.role = "plc";

  Component opcua_comp = make_component("plc_1", "line", "/line");
  opcua_comp.source = "opcua";  // protocol-class tag set by the provider
  opcua_comp.identity.manufacturer = "Siemens AG";
  opcua_comp.identity.serial_number = "SN-42";
  opcua_comp.identity.firmware_version = "2.9.4";
  opcua_comp.identity.extra["slot"] = "3";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  LayerOutput opcua_out;
  opcua_out.components.push_back(opcua_comp);

  // First layer added is the highest structural priority -> base. Names are arbitrary.
  pipeline_.add_layer(std::make_unique<TestLayer>("structure_layer", manifest_out));
  pipeline_.add_layer(std::make_unique<TestLayer>("device_info_layer", opcua_out));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  const auto & id = result.components[0].identity;

  EXPECT_EQ(id.manufacturer, "Siemens AG");  // opcua outranks manifest
  EXPECT_EQ(id.role, "plc");                 // only manifest had it
  EXPECT_EQ(id.serial_number, "SN-42");
  EXPECT_EQ(id.firmware_version, "2.9.4");
  EXPECT_EQ(id.extra.at("slot"), "3");

  EXPECT_EQ(id.provenance.at("manufacturer"), "opcua");
  EXPECT_EQ(id.provenance.at("role"), "manifest");
  EXPECT_EQ(id.provenance.at("serial_number"), "opcua");
  EXPECT_EQ(id.provenance.at("firmware_version"), "opcua");
  EXPECT_EQ(id.provenance.at("extra.slot"), "opcua");
}

TEST_F(MergePipelineTest, AssetIdentityPrecedenceConfigurable) {
  // Flip precedence so the manifest wins identity over the protocol read.
  IdentityMergeConfig cfg;
  cfg.source_precedence = {"manifest", "opcua"};
  pipeline_.set_identity_merge_config(cfg);

  Component manifest_comp = make_component("plc_1", "line", "/line");
  manifest_comp.source = "manifest";
  manifest_comp.identity.manufacturer = "Manifest Vendor";
  Component opcua_comp = make_component("plc_1", "line", "/line");
  opcua_comp.source = "opcua";
  opcua_comp.identity.manufacturer = "Opcua Vendor";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  LayerOutput opcua_out;
  opcua_out.components.push_back(opcua_comp);

  // Layer names intentionally unrelated to the source tags.
  pipeline_.add_layer(std::make_unique<TestLayer>("layer_a", manifest_out));
  pipeline_.add_layer(std::make_unique<TestLayer>("layer_b", opcua_out));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].identity.manufacturer, "Manifest Vendor");
  EXPECT_EQ(result.components[0].identity.provenance.at("manufacturer"), "manifest");
}

TEST_F(MergePipelineTest, AuthoritativeVsAuthoritativeHigherPriorityWins) {
  // Both layers claim AUTHORITATIVE for IDENTITY
  // Higher priority (first added) wins, conflict logged

  Component manifest_comp = make_component("engine", "powertrain", "/powertrain");
  manifest_comp.name = "Manifest Engine";

  Component runtime_comp = make_component("engine", "powertrain", "/powertrain");
  runtime_comp.name = "Runtime Engine";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].name, "Manifest Engine");  // higher priority wins
  EXPECT_EQ(result.report.conflict_count, 1u);              // conflict recorded
}

TEST_F(MergePipelineTest, CollectionFieldsUnionOnEnrichment) {
  // Both layers provide services for the same component with ENRICHMENT
  // Result: union of services (deduped by full_path)

  Component layer1_comp = make_component("engine", "", "/powertrain");
  layer1_comp.services.push_back(
      ServiceInfo{"calibrate", "/powertrain/engine/calibrate", "std_srvs/srv/Trigger", std::nullopt});

  Component layer2_comp = make_component("engine", "", "/powertrain");
  layer2_comp.services.push_back(
      ServiceInfo{"calibrate", "/powertrain/engine/calibrate", "std_srvs/srv/Trigger", std::nullopt});
  layer2_comp.services.push_back(
      ServiceInfo{"reset", "/powertrain/engine/reset", "std_srvs/srv/Trigger", std::nullopt});

  LayerOutput out1, out2;
  out1.components.push_back(layer1_comp);
  out2.components.push_back(layer2_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer1", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer2", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  // Union: calibrate (deduped) + reset = 2 services
  EXPECT_EQ(result.components[0].services.size(), 2u);
}

// --- ManifestLayer and RuntimeLayer tests ---

// @verifies REQ_INTEROP_003
TEST(ManifestLayerTest, DefaultPolicies) {
  ManifestLayer layer(nullptr);
  EXPECT_EQ(layer.name(), "manifest");
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::HIERARCHY), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::ENRICHMENT);
  EXPECT_EQ(layer.policy_for(FieldGroup::STATUS), MergePolicy::FALLBACK);
  EXPECT_EQ(layer.policy_for(FieldGroup::METADATA), MergePolicy::AUTHORITATIVE);
}

TEST(ManifestLayerTest, PolicyOverride) {
  ManifestLayer layer(nullptr);
  layer.set_policy(FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::AUTHORITATIVE);
}

TEST(ManifestLayerTest, DiscoverReturnsEmptyWhenNoManifest) {
  ManifestLayer layer(nullptr);
  auto output = layer.discover();
  EXPECT_TRUE(output.areas.empty());
  EXPECT_TRUE(output.components.empty());
  EXPECT_TRUE(output.apps.empty());
  EXPECT_TRUE(output.functions.empty());
}

// @verifies REQ_INTEROP_003
TEST(RuntimeLayerTest, DefaultPolicies) {
  RuntimeLayer layer(nullptr);
  EXPECT_EQ(layer.name(), "runtime");
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::FALLBACK);
  EXPECT_EQ(layer.policy_for(FieldGroup::HIERARCHY), MergePolicy::FALLBACK);
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::STATUS), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::METADATA), MergePolicy::ENRICHMENT);
}

TEST(RuntimeLayerTest, DiscoverReturnsEmptyWhenNoStrategy) {
  RuntimeLayer layer(nullptr);
  auto output = layer.discover();
  EXPECT_TRUE(output.areas.empty());
  EXPECT_TRUE(output.components.empty());
}

// --- PluginLayer tests ---

class MockIntrospectionProvider : public IntrospectionProvider {
 public:
  IntrospectionResult introspect(const IntrospectionInput & input) override {
    last_input_ = input;
    introspect_called_ = true;
    return result_;
  }

  IntrospectionResult result_;
  IntrospectionInput last_input_;
  bool introspect_called_{false};
};

// @verifies REQ_INTEROP_003
TEST(PluginLayerTest, DefaultPolicies) {
  auto provider = std::make_shared<MockIntrospectionProvider>();
  PluginLayer layer("lidar_mapper", provider.get());
  EXPECT_EQ(layer.name(), "lidar_mapper");
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::ENRICHMENT);
  EXPECT_EQ(layer.policy_for(FieldGroup::METADATA), MergePolicy::ENRICHMENT);
}

TEST(PluginLayerTest, MapsNewEntitiesToLayerOutput) {
  auto provider = std::make_shared<MockIntrospectionProvider>();

  Component new_comp;
  new_comp.id = "lidar_unit";
  new_comp.name = "LiDAR Processing Unit";
  new_comp.source = "plugin";
  provider->result_.new_entities.components.push_back(new_comp);

  PluginLayer layer("lidar_mapper", provider.get());
  auto output = layer.discover();
  ASSERT_EQ(output.components.size(), 1u);
  EXPECT_EQ(output.components[0].id, "lidar_unit");
}

TEST(PluginLayerTest, MetadataPassedThrough) {
  auto provider = std::make_shared<MockIntrospectionProvider>();
  provider->result_.metadata["engine"] = {{"x-medkit-temperature", 85}};

  PluginLayer layer("sensor_plugin", provider.get());
  auto output = layer.discover();
  ASSERT_EQ(output.entity_metadata.size(), 1u);
  EXPECT_TRUE(output.entity_metadata.count("engine"));
  EXPECT_EQ(layer.get_metadata().at("engine")["x-medkit-temperature"], 85);
}

TEST(PluginLayerTest, DiscoverReturnsEmptyWhenNoProvider) {
  PluginLayer layer("broken_plugin", nullptr);
  auto output = layer.discover();
  EXPECT_TRUE(output.areas.empty());
  EXPECT_TRUE(output.components.empty());
  EXPECT_TRUE(output.apps.empty());
  EXPECT_TRUE(output.entity_metadata.empty());
}

// @verifies REQ_INTEROP_003
TEST_F(MergePipelineTest, PluginReceivesDiscoveryContext) {
  // Manifest layer provides a component
  LayerOutput manifest_out;
  manifest_out.components.push_back(make_component("engine", "powertrain", "/powertrain"));
  manifest_out.apps.push_back(make_app("engine_ecu", "engine"));
  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out));

  // Runtime layer provides an area
  LayerOutput runtime_out;
  runtime_out.areas.push_back(make_area("powertrain"));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out));

  // Plugin layer should see entities from manifest + runtime
  auto provider = std::make_shared<MockIntrospectionProvider>();
  auto plugin = std::make_unique<PluginLayer>("test_plugin", provider.get());
  pipeline_.add_layer(std::move(plugin));

  pipeline_.execute();

  // Plugin's introspect() should have received the context from previous layers
  ASSERT_TRUE(provider->introspect_called_);
  EXPECT_EQ(provider->last_input_.components.size(), 1u);
  EXPECT_EQ(provider->last_input_.components[0].id, "engine");
  EXPECT_EQ(provider->last_input_.apps.size(), 1u);
  EXPECT_EQ(provider->last_input_.apps[0].id, "engine_ecu");
  EXPECT_EQ(provider->last_input_.areas.size(), 1u);
  EXPECT_EQ(provider->last_input_.areas[0].id, "powertrain");
}

TEST_F(MergePipelineTest, PluginLayerMapsFunctionsThroughPipeline) {
  auto provider = std::make_shared<MockIntrospectionProvider>();
  Function func;
  func.id = "engine-monitoring";
  func.name = "Engine Monitoring";
  func.hosts = {"engine_temp_sensor"};
  provider->result_.new_entities.functions = {func};

  auto plugin_layer = std::make_unique<PluginLayer>("test_beacon", provider.get());
  pipeline_.add_layer(std::move(plugin_layer));

  auto result = pipeline_.execute();
  auto functions = result.functions;
  ASSERT_EQ(functions.size(), 1u);
  EXPECT_EQ(functions[0].id, "engine-monitoring");
  EXPECT_EQ(functions[0].hosts.size(), 1u);
}

TEST_F(MergePipelineTest, PluginFunctionEnrichesExistingFunction) {
  // Manifest layer provides a function with identity only
  Function manifest_func = make_function("engine-monitoring", "Engine Monitoring");
  manifest_func.source = "manifest";

  LayerOutput manifest_out;
  manifest_out.functions.push_back(manifest_func);
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::HIERARCHY, MergePolicy::ENRICHMENT}}));

  // Plugin layer enriches the same function with hosts
  auto provider = std::make_shared<MockIntrospectionProvider>();
  Function plugin_func;
  plugin_func.id = "engine-monitoring";
  plugin_func.name = "engine-monitoring-plugin";
  plugin_func.hosts = {"engine_temp_sensor", "oil_pressure_sensor"};
  plugin_func.source = "plugin";
  provider->result_.new_entities.functions = {plugin_func};

  auto plugin_layer = std::make_unique<PluginLayer>("test_beacon", provider.get());
  pipeline_.add_layer(std::move(plugin_layer));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.functions.size(), 1u);
  // AUTHORITATIVE manifest identity wins
  EXPECT_EQ(result.functions[0].name, "Engine Monitoring");
  // ENRICHMENT from plugin fills hosts
  EXPECT_EQ(result.functions[0].hosts.size(), 2u);
}

// --- GapFillConfig tests ---

// @verifies REQ_INTEROP_003
TEST(GapFillConfigTest, DefaultAllowsAll) {
  GapFillConfig config;
  EXPECT_TRUE(config.allow_heuristic_apps);
  EXPECT_FALSE(config.allow_heuristic_functions);
}

TEST(GapFillConfigTest, NamespaceBlacklist) {
  GapFillConfig config;
  config.namespace_blacklist = {"/rosout", "/parameter_events"};
  EXPECT_EQ(config.namespace_blacklist.size(), 2u);
  EXPECT_EQ(config.namespace_blacklist[0], "/rosout");
}

TEST(RuntimeLayerTest, GapFillFilterBlocksApps) {
  GapFillConfig gap_fill;
  gap_fill.allow_heuristic_apps = false;

  RuntimeLayer layer(nullptr);
  layer.set_gap_fill_config(gap_fill);
  auto output = layer.discover();
  EXPECT_TRUE(output.apps.empty());
}

TEST(MergeReportTest, FilteredByGapFillInJson) {
  MergeReport report;
  report.layers = {"manifest", "runtime"};
  report.total_entities = 5;
  report.filtered_by_gap_fill = 3;

  auto j = report.to_json();
  EXPECT_EQ(j["filtered_by_gap_fill"], 3);
}

TEST(RuntimeLayerTest, FilteredCountTracked) {
  // RuntimeLayer with no strategy returns 0 filtered
  RuntimeLayer layer(nullptr);
  auto output = layer.discover();
  EXPECT_EQ(layer.filtered_count(), 0u);
}

// --- Post-merge linking tests ---

TEST_F(MergePipelineTest, PostMergeLinkingSetsAppOnlineStatus) {
  // Manifest provides app with ros_binding
  App manifest_app = make_app("controller_app", "nav_comp");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "controller";
  binding.namespace_pattern = "/nav";
  manifest_app.ros_binding = binding;

  // Runtime provides matching app (node)
  App runtime_node;
  runtime_node.id = "controller";
  runtime_node.name = "controller";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/nav/controller";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_node);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  // Enable linking
  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // Both apps in result (different IDs). Linker matches controller_app's binding
  // to runtime controller's bound_fqn.
  auto it = std::find_if(result.apps.begin(), result.apps.end(), [](const App & a) {
    return a.id == "controller_app";
  });
  ASSERT_NE(it, result.apps.end());
  EXPECT_TRUE(it->is_online);
  EXPECT_EQ(it->bound_fqn, "/nav/controller");
}

TEST_F(MergePipelineTest, PostMergeLinkingReportsOrphanNodes) {
  // Runtime provides an app (node) with no matching manifest app
  App orphan_node;
  orphan_node.id = "orphan_node";
  orphan_node.name = "orphan_node";
  orphan_node.source = "heuristic";
  orphan_node.is_online = true;
  orphan_node.bound_fqn = "/test/orphan_node";

  LayerOutput runtime_out;
  runtime_out.apps.push_back(orphan_node);

  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  auto linking = pipeline_.get_linking_result();
  EXPECT_FALSE(linking.orphan_nodes.empty());
}

// --- M4: Cross-type entity ID collision detection ---

TEST_F(MergePipelineTest, CrossTypeIdCollisionDetected) {
  // Same ID used for both an Area and a Component - should detect collision
  LayerOutput output;
  output.areas.push_back(make_area("shared_id"));
  output.components.push_back(make_component("shared_id"));

  pipeline_.add_layer(std::make_unique<TestLayer>("layer1", output));

  auto result = pipeline_.execute();
  EXPECT_EQ(result.report.id_collision_count, 1u);
}

TEST_F(MergePipelineTest, SameTypeIdIsNotCollision) {
  // Same ID in two layers of the same type - normal merge, not a collision
  LayerOutput out1;
  out1.areas.push_back(make_area("powertrain"));
  LayerOutput out2;
  out2.areas.push_back(make_area("powertrain"));

  pipeline_.add_layer(std::make_unique<TestLayer>("layer1", out1));
  pipeline_.add_layer(std::make_unique<TestLayer>("layer2", out2));

  auto result = pipeline_.execute();
  EXPECT_EQ(result.report.id_collision_count, 0u);
  EXPECT_EQ(result.areas.size(), 1u);  // merged, not duplicated
}

namespace {

// Layer that returns whatever the test holds in `output` at the time of the call.
class SwitchableLayer : public DiscoveryLayer {
 public:
  explicit SwitchableLayer(const LayerOutput * output) : output_(output) {
  }
  std::string name() const override {
    return "switchable";
  }
  LayerOutput discover() override {
    return *output_;
  }
  MergePolicy policy_for(FieldGroup /*group*/) const override {
    return MergePolicy::ENRICHMENT;
  }

 private:
  const LayerOutput * output_;
};

std::vector<std::string> g_cross_type_lines;

void capture_cross_type_line(const rcutils_log_location_t * /*location*/, int /*severity*/, const char * /*name*/,
                             rcutils_time_point_value_t /*timestamp*/, const char * format, va_list * args) {
  va_list copy;
  va_copy(copy, *args);
  char buffer[1024];
  // The format comes from the logging call site. clang reports -Wformat-nonliteral here, GCC does not.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
  std::vsnprintf(buffer, sizeof(buffer), format, copy);
#pragma GCC diagnostic pop
  va_end(copy);
  std::string line(buffer);
  if (line.find("is held by two entity types") != std::string::npos) {
    g_cross_type_lines.push_back(line);
  }
}

// Routes rcutils log output to capture_cross_type_line while in scope.
class CrossTypeLogCapture {
 public:
  CrossTypeLogCapture() {
    const rcutils_ret_t init_ret = rcutils_logging_initialize();
    EXPECT_EQ(init_ret, RCUTILS_RET_OK);
    previous_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture_cross_type_line);
    g_cross_type_lines.clear();
  }
  ~CrossTypeLogCapture() {
    rcutils_logging_set_output_handler(previous_);
  }
  CrossTypeLogCapture(const CrossTypeLogCapture &) = delete;
  CrossTypeLogCapture & operator=(const CrossTypeLogCapture &) = delete;
  CrossTypeLogCapture(CrossTypeLogCapture &&) = delete;
  CrossTypeLogCapture & operator=(CrossTypeLogCapture &&) = delete;

  /// Lines captured since the last call.
  std::vector<std::string> take() {
    auto lines = std::move(g_cross_type_lines);
    g_cross_type_lines.clear();
    return lines;
  }

 private:
  rcutils_logging_output_handler_t previous_{nullptr};
};

std::string joined(const std::vector<std::string> & lines) {
  std::string out;
  for (const auto & l : lines) {
    out += l + "\n";
  }
  return out;
}

bool names_component_and_app(const std::string & line) {
  return line.find("Component and App") != std::string::npos || line.find("App and Component") != std::string::npos;
}

}  // namespace

bool names_area_pair(const std::string & line) {
  return line.find("Area and Component") != std::string::npos || line.find("Area and App") != std::string::npos;
}

// A Component-App pair that stays is logged once, even while an Area with the same id comes and goes.
// The Area's own pairs are logged when it arrives and again when it comes back.
TEST_F(MergePipelineTest, CrossTypePairIsNotLoggedAgainWhenAThirdTypeLeaves) {
  CrossTypeLogCapture capture;
  LayerOutput output;
  output.components.push_back(make_component("x"));
  output.apps.push_back(make_app("x"));
  pipeline_.add_layer(std::make_unique<SwitchableLayer>(&output));

  pipeline_.execute();
  auto first = capture.take();
  ASSERT_EQ(first.size(), 1u) << joined(first);
  EXPECT_TRUE(names_component_and_app(first[0])) << first[0];

  output.areas.push_back(make_area("x"));
  pipeline_.execute();
  auto with_area = capture.take();
  EXPECT_EQ(with_area.size(), 2u) << joined(with_area);
  EXPECT_TRUE(std::all_of(with_area.begin(), with_area.end(), names_area_pair)) << joined(with_area);

  output.areas.clear();
  pipeline_.execute();
  auto after_area = capture.take();
  EXPECT_TRUE(after_area.empty()) << "the Component-App pair never went away, yet logged again:\n"
                                  << joined(after_area) << "lines while the Area was present:\n"
                                  << joined(with_area);

  output.areas.push_back(make_area("x"));
  pipeline_.execute();
  auto area_back = capture.take();
  EXPECT_EQ(area_back.size(), 2u) << "the Area came back, so its pairs are logged again:\n" << joined(area_back);
  EXPECT_TRUE(std::all_of(area_back.begin(), area_back.end(), names_area_pair)) << joined(area_back);
}

// Three types on one id from the first run: the Component-App pair is logged too.
TEST_F(MergePipelineTest, CrossTypeIdOfThreeTypesLogsTheComponentAppPair) {
  CrossTypeLogCapture capture;
  LayerOutput output;
  output.areas.push_back(make_area("x"));
  output.components.push_back(make_component("x"));
  output.apps.push_back(make_app("x"));
  pipeline_.add_layer(std::make_unique<SwitchableLayer>(&output));

  pipeline_.execute();
  auto lines = capture.take();
  EXPECT_TRUE(std::any_of(lines.begin(), lines.end(), names_component_and_app))
      << "no line names the Component-App pair:\n"
      << joined(lines);
}

// --- M5: FALLBACK policy behavior ---

TEST_F(MergePipelineTest, FallbackVsFallbackKeepsTargetWhenBothHaveData) {
  // Both layers declare FALLBACK for IDENTITY, both have name set
  // Higher priority target keeps its value (first non-empty)
  Component comp1 = make_component("engine", "powertrain", "/powertrain");
  comp1.name = "First Layer Engine";

  Component comp2 = make_component("engine", "powertrain", "/powertrain");
  comp2.name = "Second Layer Engine";

  LayerOutput out1, out2;
  out1.components.push_back(comp1);
  out2.components.push_back(comp2);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer1", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer2", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].name, "First Layer Engine");
  EXPECT_EQ(result.report.conflict_count, 0u);
}

TEST_F(MergePipelineTest, FallbackVsFallbackFillsEmptyFields) {
  // Target has empty description, source has it - FALLBACK should fill the gap
  Component comp1 = make_component("engine", "powertrain", "/powertrain");
  comp1.description = "";

  Component comp2 = make_component("engine", "powertrain", "/powertrain");
  comp2.description = "Engine control unit";

  LayerOutput out1, out2;
  out1.components.push_back(comp1);
  out2.components.push_back(comp2);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer1", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer2", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].description, "Engine control unit");
}

TEST_F(MergePipelineTest, FallbackVsEnrichmentEnrichmentWins) {
  // ENRICHMENT > FALLBACK
  Component comp1 = make_component("engine", "powertrain", "/powertrain");
  comp1.name = "Fallback Name";

  Component comp2 = make_component("engine", "powertrain", "/powertrain");
  comp2.name = "Enrichment Name";

  LayerOutput out1, out2;
  out1.components.push_back(comp1);
  out2.components.push_back(comp2);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "fallback", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "enrich", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].name, "Enrichment Name");  // ENRICHMENT wins over FALLBACK
}

// --- M6: MergeConflict struct fields ---

TEST_F(MergePipelineTest, MergeConflictStructPopulated) {
  // AUTH vs AUTH on same entity - verify conflict fields
  Component comp1 = make_component("engine", "powertrain", "/powertrain");
  comp1.name = "Manifest Engine";

  Component comp2 = make_component("engine", "powertrain", "/powertrain");
  comp2.name = "Runtime Engine";

  LayerOutput out1, out2;
  out1.components.push_back(comp1);
  out2.components.push_back(comp2);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", out1,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", out2,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.report.conflicts.size(), 1u);
  EXPECT_EQ(result.report.conflict_count, 1u);

  // Find the IDENTITY conflict for "engine"
  bool found = false;
  for (const auto & c : result.report.conflicts) {
    if (c.entity_id == "engine" && c.field_group == FieldGroup::IDENTITY) {
      EXPECT_EQ(c.winning_layer, "manifest");
      EXPECT_EQ(c.losing_layer, "runtime");
      found = true;
      break;
    }
  }
  EXPECT_TRUE(found) << "Expected IDENTITY conflict for entity 'engine'";
}

// --- m9: MergeReport::to_json() includes conflicts ---

TEST(MergeTypesTest, MergeReportToJsonIncludesConflicts) {
  MergeReport report;
  report.layers = {"manifest", "runtime"};
  report.conflict_count = 1;
  report.conflicts.push_back({"engine", FieldGroup::IDENTITY, "manifest", "runtime"});

  auto j = report.to_json();
  ASSERT_TRUE(j.contains("conflicts"));
  ASSERT_EQ(j["conflicts"].size(), 1u);
  EXPECT_EQ(j["conflicts"][0]["entity_id"], "engine");
  EXPECT_EQ(j["conflicts"][0]["field_group"], "IDENTITY");
  EXPECT_EQ(j["conflicts"][0]["winning_layer"], "manifest");
  EXPECT_EQ(j["conflicts"][0]["losing_layer"], "runtime");
}

// --- Three-layer merge (manifest + runtime + plugin) ---

// @verifies REQ_INTEROP_003
TEST_F(MergePipelineTest, ThreeLayerMerge_PluginEnrichesManifestEntity) {
  // Manifest: component "engine" with AUTHORITATIVE identity
  Component manifest_comp = make_component("engine", "powertrain", "/powertrain");
  manifest_comp.name = "Engine ECU";
  manifest_comp.description = "Main engine controller";

  // Runtime: component "engine" with FALLBACK identity, AUTHORITATIVE live_data (topics)
  Component runtime_comp = make_component("engine", "powertrain", "/powertrain");
  runtime_comp.name = "engine";  // heuristic name, should not override manifest
  ServiceInfo svc;
  svc.name = "get_status";
  svc.full_path = "/powertrain/get_status";
  svc.type = "std_srvs/srv/Trigger";
  runtime_comp.services.push_back(svc);

  // Plugin: component "engine" with ENRICHMENT metadata - adds vendor extension
  Component plugin_comp = make_component("engine", "powertrain", "/powertrain");
  plugin_comp.description = "Plugin-enriched description";  // IDENTITY: won't override manifest AUTH
  plugin_comp.source = "vendor-plugin";                     // METADATA: will fill empty field

  LayerOutput manifest_out, runtime_out, plugin_out;
  manifest_out.components.push_back(manifest_comp);
  runtime_out.components.push_back(runtime_comp);
  plugin_out.components.push_back(plugin_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT},
                                                  {FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::ENRICHMENT},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT},
                                                  {FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);

  const auto & merged = result.components[0];
  // Name from manifest (AUTHORITATIVE IDENTITY wins over plugin ENRICHMENT)
  EXPECT_EQ(merged.name, "Engine ECU");
  // Description from manifest (AUTHORITATIVE beats ENRICHMENT)
  EXPECT_EQ(merged.description, "Main engine controller");
  // Services from runtime (AUTHORITATIVE LIVE_DATA)
  EXPECT_EQ(merged.services.size(), 1u);
  // entity_source tracks the first layer that introduced this entity
  EXPECT_EQ(result.report.entity_source["engine"], "manifest");
}

// --- App STATUS field group merge ---

// @verifies REQ_INTEROP_003
TEST_F(MergePipelineTest, AppStatusMerge_BoolOrSemantics) {
  // Two layers provide the same App with different is_online values
  App app1 = make_app("controller", "nav_comp");
  app1.is_online = false;

  App app2 = make_app("controller", "nav_comp");
  app2.is_online = true;
  app2.bound_fqn = "/nav/controller";

  LayerOutput out1, out2;
  out1.apps.push_back(app1);
  out2.apps.push_back(app2);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  // Runtime STATUS is AUTHORITATIVE, so is_online=true and bound_fqn set
  EXPECT_TRUE(result.apps[0].is_online);
  EXPECT_EQ(result.apps[0].bound_fqn, "/nav/controller");
}

// @verifies REQ_INTEROP_003
TEST_F(MergePipelineTest, ThreeLayerMerge_PerFieldGroupOwnerTracking) {
  // Regression test: verify that when Runtime wins STATUS (AUTH) over Manifest (FALLBACK),
  // a Plugin (ENRICH) cannot override Runtime's authoritative STATUS.
  // Previously, owner_layer_idx was fixed to first layer, so Plugin compared against
  // Manifest's FALLBACK policy instead of Runtime's AUTH, incorrectly winning STATUS.
  App manifest_app = make_app("controller", "nav_comp");
  manifest_app.is_online = false;

  App runtime_app = make_app("controller", "nav_comp");
  runtime_app.is_online = true;
  runtime_app.bound_fqn = "/nav/controller";

  App plugin_app = make_app("controller", "nav_comp");
  plugin_app.is_online = false;  // Plugin says offline - should NOT override Runtime's AUTH
  plugin_app.bound_fqn = std::nullopt;

  LayerOutput manifest_out, runtime_out, plugin_out;
  manifest_out.apps.push_back(manifest_app);
  runtime_out.apps.push_back(runtime_app);
  plugin_out.apps.push_back(plugin_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::FALLBACK},
                                                  {FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::IDENTITY, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::ENRICHMENT},
                                                  {FieldGroup::IDENTITY, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  // Runtime's AUTH should win STATUS - plugin's ENRICH cannot override
  EXPECT_TRUE(result.apps[0].is_online);
  EXPECT_EQ(result.apps[0].bound_fqn, "/nav/controller");
}

// --- App METADATA merge: external classification ---

// A protocol plugin introspects an external asset (e.g. a PLC over OPC UA) and
// emits its App with external=true and no ROS binding. In hybrid mode the
// manifest may declare the same App id as a bare stub (so a Function's
// hosted_by can reference it) without an `external:` key, which leaves the
// tri-state classification unset (nullopt). The manifest's AUTHORITATIVE
// METADATA is the base, but a layer that does not classify must not shadow the
// plugin's classification - merge_external gap-fills it. collect_app_fqn()
// grants an empty-fqn App its bare-id fault scope only when external is true,
// so dropping the flag would silently empty the App's fault rollup on every
// route that aggregates it (#517).
TEST_F(MergePipelineTest, PluginExternalClassificationSurvivesManifestMetadataMerge) {
  // Manifest stub: declares the App id, no external key -> stays unset (nullopt).
  App manifest_app = make_app("plc_process", "s7_1500");
  manifest_app.source = "manifest";

  // Plugin introspection: same id, classified external, no ROS binding.
  App plugin_app = make_app("plc_process", "s7_1500");
  plugin_app.external = true;
  plugin_app.source = "opcua";

  LayerOutput manifest_out, plugin_out;
  manifest_out.apps.push_back(manifest_app);
  plugin_out.apps.push_back(plugin_app);

  // Policies mirror the real layer defaults: ManifestLayer METADATA=AUTHORITATIVE,
  // PluginLayer METADATA=ENRICHMENT.
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_TRUE(result.apps[0].external.value_or(false)) << "hybrid merge dropped the plugin's external classification";
  // The manifest stays the entity's structural owner.
  EXPECT_EQ(result.apps[0].source, "manifest");
}

// --- GapFillConfig namespace filtering ---
// These tests verify the namespace matching semantics used by RuntimeLayer.
// Since filter_by_namespace is internal to runtime_layer.cpp, we replicate the
// matching logic here to test the *semantics* of GapFillConfig lists.

namespace {
// Mirrors the is_namespace_allowed() semantics in runtime_layer.cpp:
// path-segment boundary matching (ns == w || ns starts with w + "/").
bool is_namespace_allowed(const std::string & ns, const GapFillConfig & config) {
  if (!config.namespace_whitelist.empty()) {
    bool found =
        std::any_of(config.namespace_whitelist.begin(), config.namespace_whitelist.end(), [&ns](const std::string & w) {
          return ns == w || ns.find(w + "/") == 0;
        });
    if (!found) {
      return false;
    }
  }
  for (const auto & b : config.namespace_blacklist) {
    if (ns == b || ns.find(b + "/") == 0) {
      return false;
    }
  }
  return true;
}
}  // namespace

// @verifies REQ_INTEROP_003
TEST(GapFillConfigTest, NamespaceWhitelistFiltersAreas) {
  GapFillConfig config;
  config.namespace_whitelist = {"/robot"};

  // Exact match passes
  EXPECT_TRUE(is_namespace_allowed("/robot", config));
  // Child namespace passes (path-segment boundary)
  EXPECT_TRUE(is_namespace_allowed("/robot/nav", config));
  // Different namespace blocked
  EXPECT_FALSE(is_namespace_allowed("/sensor", config));
  // Prefix that is NOT a path segment boundary should be blocked
  EXPECT_FALSE(is_namespace_allowed("/robotics", config));
}

// @verifies REQ_INTEROP_003
TEST(GapFillConfigTest, NamespaceBlacklistFiltersAreas) {
  GapFillConfig config;
  config.namespace_blacklist = {"/rosout"};

  // Not blacklisted
  EXPECT_TRUE(is_namespace_allowed("/robot", config));
  // Exact match blocked
  EXPECT_FALSE(is_namespace_allowed("/rosout", config));
  // Child namespace blocked (path-segment boundary)
  EXPECT_FALSE(is_namespace_allowed("/rosout/sub", config));
  // Prefix that is NOT a path segment boundary should pass
  EXPECT_TRUE(is_namespace_allowed("/rosoutput", config));
}

// --- Pipeline exception safety ---

namespace {
class ThrowingLayer : public DiscoveryLayer {
 public:
  std::string name() const override {
    return "throwing";
  }
  LayerOutput discover() override {
    throw std::runtime_error("plugin crash");
  }
  MergePolicy policy_for(FieldGroup /*group*/) const override {
    return MergePolicy::ENRICHMENT;
  }
};
}  // namespace

// @verifies REQ_INTEROP_003
TEST_F(MergePipelineTest, LayerExceptionDoesNotCrashPipeline) {
  // A good layer followed by a throwing layer - good layer's data should survive
  LayerOutput good_output;
  good_output.areas.push_back(make_area("powertrain"));
  pipeline_.add_layer(std::make_unique<TestLayer>("good", good_output));
  pipeline_.add_layer(std::make_unique<ThrowingLayer>());

  auto result = pipeline_.execute();
  // Good layer's data should be present despite the throwing layer
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].id, "powertrain");
}

TEST_F(MergePipelineTest, FunctionMerge_HostsAndIdentity) {
  // Layer 1 (AUTH for IDENTITY): function with name, no hosts
  Function auth_func = make_function("diagnostics", "Diagnostics Suite");
  auth_func.source = "manifest";

  LayerOutput auth_output;
  auth_output.functions.push_back(auth_func);

  // Layer 2 (ENRICHMENT): function with hosts, different name
  Function enrich_func = make_function("diagnostics", "diag_runtime");
  enrich_func.hosts = {"engine_ecu", "brake_controller"};
  enrich_func.source = "runtime";

  LayerOutput enrich_output;
  enrich_output.functions.push_back(enrich_func);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", auth_output,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::HIERARCHY, MergePolicy::ENRICHMENT}}));

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", enrich_output,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK},
                                                  {FieldGroup::HIERARCHY, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.functions.size(), 1u);
  EXPECT_EQ(result.functions[0].name, "Diagnostics Suite");  // AUTH identity wins
  EXPECT_EQ(result.functions[0].hosts.size(), 2u);           // ENRICHMENT fills hosts
  EXPECT_EQ(result.functions[0].source, "manifest");         // higher priority source
}

// --- field_group_from_string / merge_policy_from_string parsing ---

TEST(MergeTypesParsingTest, FieldGroupFromStringValid) {
  EXPECT_EQ(field_group_from_string("identity"), FieldGroup::IDENTITY);
  EXPECT_EQ(field_group_from_string("hierarchy"), FieldGroup::HIERARCHY);
  EXPECT_EQ(field_group_from_string("live_data"), FieldGroup::LIVE_DATA);
  EXPECT_EQ(field_group_from_string("status"), FieldGroup::STATUS);
  EXPECT_EQ(field_group_from_string("metadata"), FieldGroup::METADATA);
}

TEST(MergeTypesParsingTest, FieldGroupFromStringInvalid) {
  EXPECT_EQ(field_group_from_string(""), std::nullopt);
  EXPECT_EQ(field_group_from_string("IDENTITY"), std::nullopt);
  EXPECT_EQ(field_group_from_string("Identity"), std::nullopt);
  EXPECT_EQ(field_group_from_string("unknown"), std::nullopt);
  EXPECT_EQ(field_group_from_string("live-data"), std::nullopt);
}

TEST(MergeTypesParsingTest, MergePolicyFromStringValid) {
  EXPECT_EQ(merge_policy_from_string("authoritative"), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(merge_policy_from_string("enrichment"), MergePolicy::ENRICHMENT);
  EXPECT_EQ(merge_policy_from_string("fallback"), MergePolicy::FALLBACK);
}

TEST(MergeTypesParsingTest, MergePolicyFromStringInvalid) {
  EXPECT_EQ(merge_policy_from_string(""), std::nullopt);
  EXPECT_EQ(merge_policy_from_string("AUTHORITATIVE"), std::nullopt);
  EXPECT_EQ(merge_policy_from_string("auth"), std::nullopt);
  EXPECT_EQ(merge_policy_from_string("unknown"), std::nullopt);
}

// --- ManifestLayer / RuntimeLayer set_policy override ---

TEST(LayerPolicyOverrideTest, ManifestLayerSetPolicyOverridesDefault) {
  ManifestLayer layer(nullptr);

  // Default: LIVE_DATA = ENRICHMENT
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::ENRICHMENT);

  // Override to AUTHORITATIVE
  layer.set_policy(FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::AUTHORITATIVE);

  // Other policies unchanged
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::STATUS), MergePolicy::FALLBACK);
}

TEST(LayerPolicyOverrideTest, RuntimeLayerSetPolicyOverridesDefault) {
  RuntimeLayer layer(nullptr);

  // Default: IDENTITY = FALLBACK
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::FALLBACK);

  // Override to AUTHORITATIVE
  layer.set_policy(FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::AUTHORITATIVE);

  // Other policies unchanged
  EXPECT_EQ(layer.policy_for(FieldGroup::LIVE_DATA), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::METADATA), MergePolicy::ENRICHMENT);
}

TEST(LayerPolicyOverrideTest, PluginLayerSetPolicyOverridesDefault) {
  PluginLayer layer("test_plugin", nullptr);

  // Default: all ENRICHMENT
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::ENRICHMENT);

  // Override IDENTITY to AUTHORITATIVE
  layer.set_policy(FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::IDENTITY), MergePolicy::AUTHORITATIVE);
  EXPECT_EQ(layer.policy_for(FieldGroup::HIERARCHY), MergePolicy::ENRICHMENT);
}

// --- Policy override affects merge behavior end-to-end ---

TEST_F(MergePipelineTest, PolicyOverrideChangedMergeBehavior) {
  // Manifest layer with LIVE_DATA overridden from ENRICHMENT to AUTHORITATIVE
  // This means manifest topics should win over runtime topics
  LayerOutput manifest_output;
  manifest_output.areas.push_back(make_area("powertrain"));

  Component manifest_comp;
  manifest_comp.id = "engine";
  manifest_comp.area = "powertrain";
  manifest_comp.source = "manifest";
  manifest_comp.topics.publishes = {"manifest_topic"};
  manifest_output.components.push_back(manifest_comp);

  // Runtime layer provides same component with different topics
  Component runtime_comp;
  runtime_comp.id = "engine";
  runtime_comp.area = "powertrain";
  runtime_comp.source = "runtime";
  runtime_comp.topics.publishes = {"runtime_topic"};

  LayerOutput runtime_output;
  runtime_output.components.push_back(runtime_comp);

  // Use TestLayers with actual ManifestLayer/RuntimeLayer default policies + override
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_output,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::HIERARCHY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE},  // overridden!
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK},
                                                  {FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_output,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::FALLBACK},
                                                  {FieldGroup::HIERARCHY, MergePolicy::FALLBACK},
                                                  {FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);

  // With both layers AUTH for LIVE_DATA, manifest (higher priority) wins
  // This means we get a conflict but manifest topics survive
  EXPECT_EQ(result.components[0].source, "manifest");
  EXPECT_EQ(result.report.conflict_count, 1u);
}

// --- external field belongs in METADATA, not STATUS (#260c) ---

// --- Post-linking suppression of duplicate components/areas (#307) ---

TEST_F(MergePipelineTest, SuppressLinkedRuntimeComponents) {
  // Manifest component "lidar-sim" in /sensors
  Component manifest_comp = make_component("lidar-sim", "", "/sensors");
  manifest_comp.source = "manifest";

  // Runtime synthetic component "lidar_sim" in /sensors (heuristic, different ID)
  Component runtime_comp = make_component("lidar_sim", "", "/sensors");
  runtime_comp.source = "heuristic";

  // Manifest app with ros_binding to link
  App manifest_app = make_app("lidar_app", "lidar-sim");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "lidar_node";
  binding.namespace_pattern = "/sensors";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime app (node) that the linker will match
  App runtime_node;
  runtime_node.id = "lidar_node";
  runtime_node.name = "lidar_node";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/sensors/lidar_node";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);
  runtime_out.apps.push_back(runtime_node);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // Only the manifest component should remain; runtime duplicate suppressed
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].id, "lidar-sim");
  EXPECT_EQ(result.components[0].source, "manifest");
}

TEST_F(MergePipelineTest, SuppressLinkedRuntimeAreas) {
  // Manifest area "sensors" in /sensors
  Area manifest_area;
  manifest_area.id = "sensors";
  manifest_area.name = "Sensors";
  manifest_area.namespace_path = "/sensors";
  manifest_area.source = "manifest";

  // Runtime heuristic area "sensors" in /sensors (same ID, but source differs)
  // In practice, IDs might differ, but same namespace is the key
  Area runtime_area;
  runtime_area.id = "sensors_rt";
  runtime_area.name = "sensors";
  runtime_area.namespace_path = "/sensors";
  runtime_area.source = "heuristic";

  // Manifest app with ros_binding to create linking
  App manifest_app = make_app("sensor_app", "sensor_comp");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "sensor_node";
  binding.namespace_pattern = "/sensors";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime app (node)
  App runtime_node;
  runtime_node.id = "sensor_node";
  runtime_node.name = "sensor_node";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/sensors/sensor_node";

  LayerOutput manifest_out;
  manifest_out.areas.push_back(manifest_area);
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.areas.push_back(runtime_area);
  runtime_out.apps.push_back(runtime_node);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // Only the manifest area should remain; runtime duplicate suppressed
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].id, "sensors");
  EXPECT_EQ(result.areas[0].source, "manifest");
}

TEST_F(MergePipelineTest, RuntimeComponentInUncoveredNamespaceNotSuppressed) {
  // Manifest component in /sensors namespace
  Component manifest_comp = make_component("lidar-sim", "", "/sensors");
  manifest_comp.source = "manifest";

  // Runtime component in a DIFFERENT namespace (/actuators) - should survive
  Component runtime_comp = make_component("motor_ctrl", "", "/actuators");
  runtime_comp.source = "heuristic";

  // Manifest app with binding in /sensors only
  App manifest_app = make_app("lidar_app", "lidar-sim");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "lidar_node";
  binding.namespace_pattern = "/sensors";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime app in /sensors (will be linked)
  App runtime_node;
  runtime_node.id = "lidar_node";
  runtime_node.name = "lidar_node";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/sensors/lidar_node";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);
  runtime_out.apps.push_back(runtime_node);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // Both components should remain: manifest in /sensors and runtime in /actuators
  ASSERT_EQ(result.components.size(), 2u);
  // Verify the uncovered runtime component survived
  bool found_motor = false;
  for (const auto & c : result.components) {
    if (c.id == "motor_ctrl") {
      found_motor = true;
      EXPECT_EQ(c.source, "heuristic");
    }
  }
  EXPECT_TRUE(found_motor) << "Runtime component in uncovered namespace should not be suppressed";
}

TEST_F(MergePipelineTest, AppExternalField_AuthoritativeOmittedCannotClearEnrichmentTrue) {
  // SOURCE-winner branch of merge_external: the base entity comes from a plugin
  // (ENRICHMENT) that classified the app external; a later AUTHORITATIVE layer
  // wins METADATA but OMITS the classification (nullopt). Omission is a no-op -
  // a layer that does not classify cannot clear one another layer expressed, so
  // the plugin's external=true survives (#517).
  App plugin_app = make_app("plc_process", "s7_1500");
  plugin_app.external = true;

  App manifest_app = make_app("plc_process", "s7_1500");  // external omitted -> nullopt

  LayerOutput plugin_out, manifest_out;
  plugin_out.apps.push_back(plugin_app);
  manifest_out.apps.push_back(manifest_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_TRUE(result.apps[0].external.value_or(false));
}

TEST_F(MergePipelineTest, AppExternalField_AuthoritativeExplicitFalseOverridesPluginTrue) {
  // The durable-fix capability a plain bool could not express: an explicit
  // AUTHORITATIVE manifest `external: false` corrects a wrong plugin `external:
  // true`. Production layer order - manifest is the base (AUTHORITATIVE), the
  // plugin enters as ENRICHMENT source; TARGET wins and keeps the explicit
  // false. This is the branch omission must NOT reach (that would resurrect the
  // OR behavior).
  App manifest_app = make_app("plc_process", "s7_1500");
  manifest_app.external = false;  // explicit, authoritative: this IS a ROS node

  App plugin_app = make_app("plc_process", "s7_1500");
  plugin_app.external = true;  // plugin misclassified it

  LayerOutput manifest_out, plugin_out;
  manifest_out.apps.push_back(manifest_app);
  plugin_out.apps.push_back(plugin_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  ASSERT_TRUE(result.apps[0].external.has_value());
  EXPECT_FALSE(result.apps[0].external.value()) << "authoritative external: false must override plugin true";
}

TEST_F(MergePipelineTest, PluginExternalClassificationSurvivesManifestComponentMetadataMerge) {
  // Manifest stub: declares the component id, no external key -> nullopt.
  Component manifest_comp = make_component("s7_1500");
  manifest_comp.source = "manifest";

  // Plugin introspection: same id, classified external.
  Component plugin_comp = make_component("s7_1500");
  plugin_comp.external = true;
  plugin_comp.source = "opcua";

  LayerOutput manifest_out, plugin_out;
  manifest_out.components.push_back(manifest_comp);
  plugin_out.components.push_back(plugin_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_TRUE(result.components[0].external.value_or(false))
      << "hybrid merge dropped the plugin's external classification";
  EXPECT_EQ(result.components[0].source, "manifest");
}

TEST_F(MergePipelineTest, AuthoritativeManifestExternalFalseCorrectsPluginComponent) {
  Component manifest_comp = make_component("s7_1500");
  manifest_comp.external = false;  // explicit, authoritative: this IS a ROS node
  manifest_comp.source = "manifest";

  Component plugin_comp = make_component("s7_1500");
  plugin_comp.external = true;  // plugin misclassified it
  plugin_comp.source = "opcua";

  LayerOutput manifest_out, plugin_out;
  manifest_out.components.push_back(manifest_comp);
  plugin_out.components.push_back(plugin_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "plugin", plugin_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  ASSERT_TRUE(result.components[0].external.has_value());
  EXPECT_FALSE(result.components[0].external.value()) << "authoritative external: false must override plugin true";
}

// --- Area field group merge tests ---

TEST_F(MergePipelineTest, AreaIdentityMerge_ManifestAuthoritativeWinsName) {
  // Manifest layer (IDENTITY=AUTH) has area with name="Sensors Area"
  // Runtime layer (IDENTITY=ENRICHMENT) has same area ID with name="sensors"
  // After merge, name should be "Sensors Area" (manifest wins)
  Area manifest_area = make_area("sensors", "Sensors Area");
  manifest_area.source = "manifest";

  Area runtime_area = make_area("sensors", "sensors");
  runtime_area.source = "heuristic";

  LayerOutput manifest_out, runtime_out;
  manifest_out.areas.push_back(manifest_area);
  runtime_out.areas.push_back(runtime_area);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].name, "Sensors Area");
}

TEST_F(MergePipelineTest, AreaHierarchyMerge_ManifestParentAreaPreserved) {
  // Manifest layer (HIERARCHY=AUTH) has area with parent_area_id="vehicle"
  // Runtime layer (HIERARCHY=ENRICHMENT) has same area ID with empty parent_area_id
  // After merge, parent_area_id should be "vehicle" (manifest wins)
  Area manifest_area = make_area("sensors", "Sensors");
  manifest_area.parent_area_id = "vehicle";
  manifest_area.source = "manifest";

  Area runtime_area = make_area("sensors", "Sensors");
  // runtime has no parent_area_id set (empty string is default)
  runtime_area.source = "heuristic";

  LayerOutput manifest_out, runtime_out;
  manifest_out.areas.push_back(manifest_area);
  runtime_out.areas.push_back(runtime_area);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::HIERARCHY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::HIERARCHY, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].parent_area_id, "vehicle");
}

// --- merge_bool ENRICHMENT vs ENRICHMENT ---

TEST_F(MergePipelineTest, MergeBool_EnrichmentVsEnrichment_OrSemantics) {
  // Two layers both with STATUS=ENRICHMENT, providing is_online with conflicting values
  // ENRICHMENT vs ENRICHMENT resolves to BOTH -> merge_bool uses OR semantics
  // false OR true = true
  App app1 = make_app("controller", "nav_comp");
  app1.is_online = false;

  App app2 = make_app("controller", "nav_comp");
  app2.is_online = true;

  LayerOutput out1, out2;
  out1.apps.push_back(app1);
  out2.apps.push_back(app2);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer1", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::ENRICHMENT}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer2", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].is_online, true);
}

// --- PluginLayer entity ID validation ---

TEST(PluginLayerTest, ValidationDropsEmptyId) {
  auto provider = std::make_shared<MockIntrospectionProvider>();

  App empty_id_app;
  empty_id_app.id = "";
  empty_id_app.name = "ghost";

  App valid_app;
  valid_app.id = "valid_app";
  valid_app.name = "Valid App";

  provider->result_.new_entities.apps = {empty_id_app, valid_app};

  PluginLayer layer("test_plugin", provider.get());
  auto output = layer.discover();
  ASSERT_EQ(output.apps.size(), 1u);
  EXPECT_EQ(output.apps[0].id, "valid_app");
}

TEST(PluginLayerTest, ValidationDropsOversizedId) {
  auto provider = std::make_shared<MockIntrospectionProvider>();

  App oversized_app;
  oversized_app.id = std::string(257, 'a');  // >256 chars
  oversized_app.name = "Too Long";

  App valid_app;
  valid_app.id = "ok_app";
  valid_app.name = "OK";

  provider->result_.new_entities.apps = {oversized_app, valid_app};

  PluginLayer layer("test_plugin", provider.get());
  auto output = layer.discover();
  ASSERT_EQ(output.apps.size(), 1u);
  EXPECT_EQ(output.apps[0].id, "ok_app");
}

TEST(PluginLayerTest, ValidationDropsSpecialCharacterId) {
  auto provider = std::make_shared<MockIntrospectionProvider>();

  App slash_app;
  slash_app.id = "app/with/slashes";
  slash_app.name = "Slashy";

  App valid_app;
  valid_app.id = "clean-app_1";
  valid_app.name = "Clean";

  provider->result_.new_entities.apps = {slash_app, valid_app};

  PluginLayer layer("test_plugin", provider.get());
  auto output = layer.discover();
  ASSERT_EQ(output.apps.size(), 1u);
  EXPECT_EQ(output.apps[0].id, "clean-app_1");
}

TEST(PluginLayerTest, ValidationKeepsAllValidEntities) {
  auto provider = std::make_shared<MockIntrospectionProvider>();

  App app1;
  app1.id = "alpha";
  App app2;
  app2.id = "beta-2";
  App app3;
  app3.id = "gamma_3";
  App bad1;
  bad1.id = "";
  App bad2;
  bad2.id = "has space";
  App bad3;
  bad3.id = std::string(257, 'x');

  provider->result_.new_entities.apps = {app1, bad1, app2, bad2, app3, bad3};

  PluginLayer layer("test_plugin", provider.get());
  auto output = layer.discover();
  ASSERT_EQ(output.apps.size(), 3u);
  EXPECT_EQ(output.apps[0].id, "alpha");
  EXPECT_EQ(output.apps[1].id, "beta-2");
  EXPECT_EQ(output.apps[2].id, "gamma_3");
}

// --- Runtime layer produces no areas or components ---

TEST_F(MergePipelineTest, RuntimeLayerProducesNoAreasOrComponents) {
  // Runtime discovery never creates Areas or Components.
  // Verify the pipeline works correctly with only apps from runtime layer.

  App runtime_app = make_app("sensor_node", "");
  runtime_app.source = "heuristic";

  LayerOutput runtime_out;
  // No areas or components - runtime discovery only provides apps and functions
  runtime_out.apps.push_back(runtime_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  auto result = pipeline_.execute();
  EXPECT_TRUE(result.areas.empty());
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].id, "sensor_node");
}

// --- External classification gap-fills across same-priority layers (#517) ---

// BOTH-winner branch (ENRICHMENT vs ENRICHMENT): the base layer does not
// classify (nullopt), so a later same-priority layer's external=true gap-fills
// the classification. Omission never blocks a later classification. (An
// explicit false in the base would instead be kept - ties resolve to the base -
// which is the AuthoritativeExplicitFalseOverridesPluginTrue case; a plain bool
// could not tell the two apart, which is what regressed as #517.)
TEST_F(MergePipelineTest, AppExternalField_EnrichmentClassificationGapFills) {
  App layer1_app = make_app("controller", "nav_comp");  // external omitted -> nullopt

  App layer2_app = make_app("controller", "nav_comp");
  layer2_app.external = true;

  LayerOutput out1, out2;
  out1.apps.push_back(layer1_app);
  out2.apps.push_back(layer2_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer1", out1, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "layer2", out2, std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::METADATA, MergePolicy::ENRICHMENT}}));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  // A later layer's classification fills the base layer's gap.
  EXPECT_TRUE(result.apps[0].external.value_or(false));
}

TEST_F(MergePipelineTest, SuppressDoesNotAffectEmptyNamespaceEntities) {
  // A manifest app bound to a root-level node (/root_node) adds "/" to
  // linked_namespaces. But a runtime component with empty namespace_path ""
  // (distinct from "/") should NOT be suppressed - empty namespace != root.

  // Manifest app with ros_binding to a root-level node
  App manifest_app = make_app("root_app", "some_comp");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "root_node";
  binding.namespace_pattern = "/";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime app (node at root namespace)
  App runtime_node;
  runtime_node.id = "root_node";
  runtime_node.name = "root_node";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/root_node";

  // Runtime component with empty namespace_path (root namespace)
  Component runtime_comp = make_component("root_comp", "", "");
  runtime_comp.source = "heuristic";
  runtime_comp.namespace_path = "";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_node);
  runtime_out.components.push_back(runtime_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // The runtime component with empty namespace_path should NOT be suppressed.
  // linked_namespaces contains "/" (from the root-level node), but "" != "/".
  bool found_root_comp = false;
  for (const auto & c : result.components) {
    if (c.id == "root_comp") {
      found_root_comp = true;
    }
  }
  EXPECT_TRUE(found_root_comp) << "Runtime component in root namespace should not be suppressed";
}

// Regression test: add_layer() after execute() must not crash.
// Plugins are loaded after the initial pipeline execution in gateway_node.cpp,
// so add_layer() must be callable after execute().
TEST_F(MergePipelineTest, AddLayerAfterExecuteDoesNotCrash) {
  // First layer with one app
  LayerOutput manifest_output;
  manifest_output.apps.push_back(make_app("app-one", ""));
  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_output));

  // Execute pipeline
  auto result1 = pipeline_.execute();
  EXPECT_EQ(result1.apps.size(), 1u);

  // Add another layer AFTER execute - simulates plugin registration
  // in gateway_node.cpp where plugins are loaded after initial discovery
  LayerOutput plugin_output;
  plugin_output.apps.push_back(make_app("plugin-app", ""));
  pipeline_.add_layer(std::make_unique<TestLayer>("plugin", plugin_output));

  // Re-execute should include the new layer's entities
  auto result2 = pipeline_.execute();
  EXPECT_EQ(result2.apps.size(), 2u);
}

// Regression: root-namespace linked nodes must suppress heuristic entities (#307)
TEST_F(MergePipelineTest, SuppressRootNamespaceHeuristicComponents) {
  // Manifest component in root namespace
  Component manifest_comp = make_component("fault-manager", "", "/");
  manifest_comp.source = "manifest";

  // Runtime heuristic component also in root namespace (different ID)
  Component runtime_comp = make_component("fault_manager", "", "/");
  runtime_comp.source = "heuristic";

  // Manifest app with ros_binding to root-namespace node
  App manifest_app = make_app("medkit-fault-manager", "fault-manager");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "fault_manager";
  binding.namespace_pattern = "/";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime app (node) that linker will match
  App runtime_node;
  runtime_node.id = "fault_manager";
  runtime_node.name = "fault_manager";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/fault_manager";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);
  runtime_out.apps.push_back(runtime_node);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
                                                  {FieldGroup::STATUS, MergePolicy::FALLBACK}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // Only manifest component should remain; root-namespace heuristic suppressed
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].id, "fault-manager");
  EXPECT_EQ(result.components[0].source, "manifest");
}

// Regression: root-namespace heuristic areas must be suppressed (#307)
TEST_F(MergePipelineTest, SuppressRootNamespaceHeuristicAreas) {
  // Manifest area in /sensors
  Area manifest_area;
  manifest_area.id = "sensors";
  manifest_area.name = "Sensors";
  manifest_area.namespace_path = "/sensors";
  manifest_area.source = "manifest";

  // Heuristic "root" area with namespace_path "/" - should be suppressed
  Area root_area;
  root_area.id = "root";
  root_area.name = "root";
  root_area.namespace_path = "/";
  root_area.source = "heuristic";

  // Manifest app with ros_binding - root-namespace node links "/" into linked_namespaces
  App manifest_app = make_app("fault-mgr", "fault-comp");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "fault_manager";
  binding.namespace_pattern = "/";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  App runtime_node;
  runtime_node.id = "fault_manager";
  runtime_node.name = "fault_manager";
  runtime_node.source = "heuristic";
  runtime_node.is_online = true;
  runtime_node.bound_fqn = "/fault_manager";

  LayerOutput manifest_out;
  manifest_out.areas.push_back(manifest_area);
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.areas.push_back(root_area);
  runtime_out.apps.push_back(runtime_node);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // Only manifest area should remain; root heuristic area suppressed
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].id, "sensors");
  EXPECT_EQ(result.areas[0].source, "manifest");
}

// Heuristic apps in covered namespaces are suppressed; uncovered survive (#307)
TEST_F(MergePipelineTest, SuppressHeuristicAppsInCoveredNamespace) {
  // Manifest app in /sensors namespace
  App manifest_app = make_app("lidar-sim", "lidar-unit");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "lidar_sim";
  binding.namespace_pattern = "/sensors";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime app that links to manifest (same namespace - /sensors)
  App linked_runtime;
  linked_runtime.id = "lidar_sim";
  linked_runtime.name = "lidar_sim";
  linked_runtime.source = "heuristic";
  linked_runtime.is_online = true;
  linked_runtime.bound_fqn = "/sensors/lidar_sim";

  // Heuristic app in root namespace - root is covered (linked via /fault_manager)
  App root_heuristic;
  root_heuristic.id = "_param_client_node";
  root_heuristic.name = "_param_client_node";
  root_heuristic.source = "heuristic";
  root_heuristic.is_online = true;
  root_heuristic.bound_fqn = "/_param_client_node";

  // Manifest app in root namespace (creates "/" in linked_namespaces)
  App root_manifest = make_app("fault-mgr", "fault-comp");
  root_manifest.source = "manifest";
  App::RosBinding root_binding;
  root_binding.node_name = "fault_manager";
  root_binding.namespace_pattern = "/";
  root_binding.topic_namespace = "";
  root_manifest.ros_binding = root_binding;

  App root_runtime;
  root_runtime.id = "fault_manager";
  root_runtime.name = "fault_manager";
  root_runtime.source = "heuristic";
  root_runtime.is_online = true;
  root_runtime.bound_fqn = "/fault_manager";

  // Gap-fill app in uncovered namespace (/actuators) - should survive
  App gapfill_app;
  gapfill_app.id = "motor_ctrl";
  gapfill_app.name = "motor_ctrl";
  gapfill_app.source = "heuristic";
  gapfill_app.is_online = true;
  gapfill_app.bound_fqn = "/actuators/motor_ctrl";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  manifest_out.apps.push_back(root_manifest);

  LayerOutput runtime_out;
  runtime_out.apps.push_back(linked_runtime);
  runtime_out.apps.push_back(root_heuristic);
  runtime_out.apps.push_back(root_runtime);
  runtime_out.apps.push_back(gapfill_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig manifest_config;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), manifest_config);

  auto result = pipeline_.execute();
  // 2 manifest apps + 1 gap-fill (/actuators) + 1 orphan (_param_client_node, not in linked_app_ids)
  // Removed: linked_runtime (FQN-deduped with lidar-sim), root_runtime (FQN-deduped with fault-mgr)
  ASSERT_EQ(result.apps.size(), 4u);
  std::set<std::string> app_ids;
  for (const auto & a : result.apps) {
    app_ids.insert(a.id);
  }
  EXPECT_TRUE(app_ids.count("lidar-sim")) << "manifest app should survive";
  EXPECT_TRUE(app_ids.count("fault-mgr")) << "manifest app should survive";
  EXPECT_TRUE(app_ids.count("motor_ctrl")) << "gap-fill app in uncovered namespace should survive";
  EXPECT_TRUE(app_ids.count("_param_client_node"))
      << "unmanifested heuristic app should survive (ID-based suppression only targets linked IDs)";

  // Verify source provenance on surviving apps
  for (const auto & a : result.apps) {
    if (a.id == "lidar-sim" || a.id == "fault-mgr") {
      EXPECT_EQ(a.source, "manifest") << a.id << " should be manifest-sourced";
    } else {
      EXPECT_EQ(a.source, "heuristic") << a.id << " should be heuristic-sourced";
    }
  }
}

// =============================================================================
// unmanifested_nodes: ignore policy tests
// =============================================================================

TEST_F(MergePipelineTest, IgnorePolicyHidesOrphanApps) {
  // Manifest app with ros_binding
  App manifest_app = make_app("nav_app", "compute_unit");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "nav_controller";
  binding.namespace_pattern = "/navigation";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime nodes: one matches manifest, one is orphan
  App runtime_nav;
  runtime_nav.id = "nav_controller";
  runtime_nav.name = "nav_controller";
  runtime_nav.source = "heuristic";
  runtime_nav.is_online = true;
  runtime_nav.bound_fqn = "/navigation/nav_controller";

  App runtime_orphan;
  runtime_orphan.id = "_param_client_node";
  runtime_orphan.name = "_param_client_node";
  runtime_orphan.source = "heuristic";
  runtime_orphan.is_online = true;
  runtime_orphan.bound_fqn = "/_param_client_node";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_nav);
  runtime_out.apps.push_back(runtime_orphan);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig config;
  config.unmanifested_nodes = ManifestConfig::UnmanifestedNodePolicy::IGNORE;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);

  auto result = pipeline_.execute();

  // Only manifest app should remain - orphan _param_client_node should be hidden
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].id, "nav_app");
  EXPECT_EQ(result.apps[0].source, "manifest");
}

TEST_F(MergePipelineTest, IgnorePolicySuppressesOrphanNamespaceComponents) {
  // Manifest component in /navigation
  Component manifest_comp = make_component("compute_unit", "", "/navigation");
  manifest_comp.source = "manifest";

  // Runtime synthetic component in /perception (orphan namespace)
  Component runtime_comp = make_component("perception", "", "/perception");
  runtime_comp.source = "heuristic";

  // Manifest app linked to /navigation
  App manifest_app = make_app("nav_app", "compute_unit");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "nav_controller";
  binding.namespace_pattern = "/navigation";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime nodes
  App runtime_nav;
  runtime_nav.id = "nav_controller";
  runtime_nav.name = "nav_controller";
  runtime_nav.source = "heuristic";
  runtime_nav.is_online = true;
  runtime_nav.bound_fqn = "/navigation/nav_controller";

  App runtime_perception;
  runtime_perception.id = "camera_node";
  runtime_perception.name = "camera_node";
  runtime_perception.source = "heuristic";
  runtime_perception.is_online = true;
  runtime_perception.bound_fqn = "/perception/camera_node";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);
  runtime_out.apps.push_back(runtime_nav);
  runtime_out.apps.push_back(runtime_perception);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig config;
  config.unmanifested_nodes = ManifestConfig::UnmanifestedNodePolicy::IGNORE;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);

  auto result = pipeline_.execute();

  // Only manifest component should remain - /perception suppressed
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].id, "compute_unit");

  // Only manifest app - orphan camera_node hidden
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].id, "nav_app");
}

TEST_F(MergePipelineTest, WarnPolicyKeepsOrphanApps) {
  // Same setup as IgnorePolicyHidesOrphanApps but with WARN policy
  App manifest_app = make_app("nav_app", "compute_unit");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "nav_controller";
  binding.namespace_pattern = "/navigation";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  App runtime_nav;
  runtime_nav.id = "nav_controller";
  runtime_nav.name = "nav_controller";
  runtime_nav.source = "heuristic";
  runtime_nav.is_online = true;
  runtime_nav.bound_fqn = "/navigation/nav_controller";

  App runtime_orphan;
  runtime_orphan.id = "orphan_node";
  runtime_orphan.name = "orphan_node";
  runtime_orphan.source = "heuristic";
  runtime_orphan.is_online = true;
  runtime_orphan.bound_fqn = "/orphan_node";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_nav);
  runtime_out.apps.push_back(runtime_orphan);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig config;
  config.unmanifested_nodes = ManifestConfig::UnmanifestedNodePolicy::WARN;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);

  auto result = pipeline_.execute();

  // WARN policy should keep orphan apps (gap-fill behavior)
  EXPECT_GE(result.apps.size(), 2u);
  bool found_orphan = false;
  for (const auto & app : result.apps) {
    if (app.id == "orphan_node") {
      found_orphan = true;
    }
  }
  EXPECT_TRUE(found_orphan) << "WARN policy should preserve orphan apps";
}

TEST_F(MergePipelineTest, IgnorePolicyFiltersHeuristicAppsWithoutBoundFqn) {
  // Manifest app with ros_binding
  App manifest_app = make_app("nav_app", "compute_unit");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "nav_controller";
  binding.namespace_pattern = "/navigation";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  // Runtime node matching manifest
  App runtime_nav;
  runtime_nav.id = "nav_controller";
  runtime_nav.name = "nav_controller";
  runtime_nav.source = "heuristic";
  runtime_nav.is_online = true;
  runtime_nav.bound_fqn = "/navigation/nav_controller";

  // Heuristic app WITHOUT bound_fqn (e.g., _param_client_node from topic inspection)
  App heuristic_no_fqn;
  heuristic_no_fqn.id = "_param_client_node";
  heuristic_no_fqn.name = "_param_client_node";
  heuristic_no_fqn.source = "heuristic";
  heuristic_no_fqn.is_online = true;
  // No bound_fqn set - this is the bug scenario

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);

  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_nav);
  runtime_out.apps.push_back(heuristic_no_fqn);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));

  ManifestConfig config;
  config.unmanifested_nodes = ManifestConfig::UnmanifestedNodePolicy::IGNORE;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);

  auto result = pipeline_.execute();

  // Only manifest app should remain - heuristic app without bound_fqn should be hidden
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].id, "nav_app");
  EXPECT_EQ(result.apps[0].source, "manifest");
}

// =============================================================================
// Provenance (`source`) is not policy-driven content
//
// `is_protected_source(source)` decides whether the orphan/dedup filters may
// delete an entity, so no field-group policy may reassign it. These cases pin
// that at all four merge sites (Area, Component, App, Function) by demoting the
// manifest layer's METADATA policy below the runtime layer's - which is what
// `discovery.merge_pipeline.layers.manifest.metadata: fallback` and the
// manifest's `allow_manifest_override: false` both do.
// =============================================================================

namespace {

// The shipped manifest-layer policies (manifest_layer.cpp).
std::unordered_map<FieldGroup, MergePolicy> manifest_policies(MergePolicy metadata) {
  return {{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE},
          {FieldGroup::HIERARCHY, MergePolicy::AUTHORITATIVE},
          {FieldGroup::LIVE_DATA, MergePolicy::ENRICHMENT},
          {FieldGroup::STATUS, MergePolicy::FALLBACK},
          {FieldGroup::METADATA, metadata}};
}

// The shipped runtime-layer policies (runtime_layer.cpp).
std::unordered_map<FieldGroup, MergePolicy> runtime_policies() {
  return {{FieldGroup::IDENTITY, MergePolicy::FALLBACK},
          {FieldGroup::HIERARCHY, MergePolicy::FALLBACK},
          {FieldGroup::LIVE_DATA, MergePolicy::AUTHORITATIVE},
          {FieldGroup::STATUS, MergePolicy::AUTHORITATIVE},
          {FieldGroup::METADATA, MergePolicy::ENRICHMENT}};
}

}  // namespace

// --- Site 1: Area ---

TEST_F(MergePipelineTest, AreaProvenanceSurvivesManifestMetadataDemotion) {
  Area manifest_area = make_area("powertrain");
  manifest_area.source = "manifest";

  Area runtime_area = make_area("powertrain");
  runtime_area.source = "heuristic";

  LayerOutput manifest_out;
  manifest_out.areas.push_back(manifest_area);
  LayerOutput runtime_out;
  runtime_out.areas.push_back(runtime_area);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.areas.size(), 1u);
  EXPECT_EQ(result.areas[0].source, "manifest") << "a METADATA policy must not be able to rewrite an Area's provenance";
}

// --- Site 2: Component ---

TEST_F(MergePipelineTest, ComponentProvenanceSurvivesManifestMetadataDemotion) {
  Component manifest_comp = make_component("engine", "powertrain", "/powertrain");
  manifest_comp.source = "manifest";

  Component runtime_comp = make_component("engine", "powertrain", "/powertrain");
  runtime_comp.source = "synthetic";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].source, "manifest")
      << "a METADATA policy must not be able to rewrite a Component's provenance";
}

// --- Site 3: App ---

TEST_F(MergePipelineTest, AppProvenanceSurvivesManifestMetadataDemotion) {
  App manifest_app = make_app("temp_sensor", "engine");
  manifest_app.source = "manifest";

  App runtime_app = make_app("temp_sensor", "engine");
  runtime_app.source = "heuristic";
  runtime_app.is_online = true;
  runtime_app.bound_fqn = "/powertrain/engine/temp_sensor";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_app);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].source, "manifest") << "a METADATA policy must not be able to rewrite an App's provenance";
}

// --- Site 4: Function ---

TEST_F(MergePipelineTest, FunctionProvenanceSurvivesManifestMetadataDemotion) {
  Function manifest_fn = make_function("braking");
  manifest_fn.source = "manifest";

  Function runtime_fn = make_function("braking");
  runtime_fn.source = "heuristic";

  LayerOutput manifest_out;
  manifest_out.functions.push_back(manifest_fn);
  LayerOutput runtime_out;
  runtime_out.functions.push_back(runtime_fn);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.functions.size(), 1u);
  EXPECT_EQ(result.functions[0].source, "manifest")
      << "a METADATA policy must not be able to rewrite a Function's provenance";
}

// --- The consequence the provenance rewrite had: the entity was deleted ---

namespace {

// Builds the exact shape that reproduces the defect on a live gateway: a
// manifest app whose `id` equals the name of the node it binds to, so both
// layers contribute an entity under the same id and the merge runs.
void seed_self_named_manifest_app(MergePipeline & pipeline, MergePolicy manifest_metadata) {
  App manifest_app = make_app("temp_sensor", "engine");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "temp_sensor";
  binding.namespace_pattern = "/powertrain/engine";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  App runtime_app = make_app("temp_sensor", "engine");
  runtime_app.source = "heuristic";
  runtime_app.is_online = true;
  runtime_app.bound_fqn = "/powertrain/engine/temp_sensor";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_app);

  pipeline.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(manifest_metadata)));
  pipeline.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));
  pipeline.set_linker(std::make_unique<RuntimeLinker>(nullptr), ManifestConfig{});
}

}  // namespace

TEST_F(MergePipelineTest, SelfNamedManifestAppSurvivesTheOrphanFilterUnderMetadataDemotion) {
  seed_self_named_manifest_app(pipeline_, MergePolicy::FALLBACK);

  auto result = pipeline_.execute();

  ASSERT_EQ(result.apps.size(), 1u) << "the linked manifest app must not be deduplicated against itself; "
                                       "losing its 'manifest' provenance is what let the filter delete it";
  EXPECT_EQ(result.apps[0].id, "temp_sensor");
  EXPECT_EQ(result.apps[0].source, "manifest");
  EXPECT_TRUE(result.apps[0].is_online);
  ASSERT_TRUE(result.apps[0].bound_fqn.has_value());
  EXPECT_EQ(*result.apps[0].bound_fqn, "/powertrain/engine/temp_sensor");
}

// There are TWO filters keyed on is_protected_source, and they run in
// different translation units: RuntimeLinker::link drops unprotected apps whose
// bound_fqn is already linked, and only afterwards does MergePipeline run its
// own id-based dedup. The case above cannot say which of the two deleted the
// app. This one isolates the linker leg.
//
// The runtime app reports is_online=false, and STATUS resolves to the runtime
// layer, so the merge alone can only produce is_online=false. The single place
// that can turn it true is RuntimeLinker::link, and that assignment happens
// BEFORE the linker's own suppression pass. So a final is_online==true proves
// the app was linked AND survived the linker's filter - not just the pipeline's.
TEST_F(MergePipelineTest, SelfNamedManifestAppSurvivesTheLinkersOwnFilterUnderMetadataDemotion) {
  App manifest_app = make_app("temp_sensor", "engine");
  manifest_app.source = "manifest";
  manifest_app.is_online = false;
  App::RosBinding binding;
  binding.node_name = "temp_sensor";
  binding.namespace_pattern = "/powertrain/engine";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  App runtime_app = make_app("temp_sensor", "engine");
  runtime_app.source = "heuristic";
  runtime_app.is_online = false;  // the merge cannot make this true
  runtime_app.bound_fqn = "/powertrain/engine/temp_sensor";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_app);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), ManifestConfig{});

  auto result = pipeline_.execute();

  // Direct measurement of the linker leg: LinkingResult is snapshotted at the
  // END of RuntimeLinker::link, after its own suppression pass, so this counts
  // what survived THAT filter specifically - before MergePipeline's dedup has
  // had any chance to run.
  ASSERT_EQ(result.linking_result.linked_apps.size(), 1u)
      << "the app was removed inside RuntimeLinker::link, not by the pipeline";
  EXPECT_EQ(result.linking_result.linked_apps[0].source, "manifest");
  EXPECT_EQ(result.linking_result.app_to_node.count("temp_sensor"), 1u);

  // ... and it also survives the pipeline's own id-based dedup afterwards.
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].source, "manifest");
  EXPECT_TRUE(result.apps[0].is_online) << "only RuntimeLinker::link sets is_online here, so a false value means "
                                           "the app never came back out of the linker's suppression pass";
}

// Control: the identical fixture under the shipped default METADATA policy.
// Pins that the difference above is the policy and not the fixture, and that
// this slice changed nothing in the default configuration.
TEST_F(MergePipelineTest, SelfNamedManifestAppSurvivesUnderDefaultMetadataPolicy) {
  seed_self_named_manifest_app(pipeline_, MergePolicy::AUTHORITATIVE);

  auto result = pipeline_.execute();

  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].id, "temp_sensor");
  EXPECT_EQ(result.apps[0].source, "manifest");
}

// --- Protection follows the OWNING LAYER, not the `source` string ---
//
// A plugin provider chooses its own `source` tag. The whitelist could never
// know them all: a provider that stamped "beacon" (or anything else unlisted)
// had its entities swept by unmanifested_nodes=ignore. The owning layer is
// what the pipeline knows for certain, so that is what protection reads.

TEST_F(MergePipelineTest, PluginOwnedEntityWithUnlistedSourceSurvivesIgnorePolicy) {
  App manifest_app = make_app("nav_app", "compute_unit");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "nav_controller";
  binding.namespace_pattern = "/navigation";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;

  App runtime_orphan;
  runtime_orphan.id = "_param_client_node";
  runtime_orphan.name = "_param_client_node";
  runtime_orphan.source = "heuristic";
  runtime_orphan.is_online = true;
  runtime_orphan.bound_fqn = "/_param_client_node";

  // The entity under test: contributed by a plugin layer, carrying a tag the
  // source whitelist does not list.
  App plugin_app = make_app("beacon_temp", "compute_unit");
  plugin_app.source = "beacon";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_orphan);
  LayerOutput plugin_out;
  plugin_out.apps.push_back(plugin_app);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "manifest", manifest_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::IDENTITY, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>("some_plugin", plugin_out,
                                                  std::unordered_map<FieldGroup, MergePolicy>{},
                                                  /*owns_protected=*/true));

  ManifestConfig config;
  config.unmanifested_nodes = ManifestConfig::UnmanifestedNodePolicy::IGNORE;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);

  auto result = pipeline_.execute();

  std::set<std::string> ids;
  for (const auto & a : result.apps) {
    ids.insert(a.id);
  }
  EXPECT_TRUE(ids.count("beacon_temp"))
      << "a plugin-owned app must survive `ignore` whatever source tag it carries; got: " << result.apps.size()
      << " apps";
  EXPECT_TRUE(ids.count("nav_app")) << "the manifest app must still survive";
  EXPECT_FALSE(ids.count("_param_client_node")) << "a genuine runtime orphan must still be swept";

  // Protection did NOT come from the string - the tag is untouched, because
  // `source` is public API and feeds identity provenance.
  for (const auto & a : result.apps) {
    if (a.id == "beacon_temp") {
      EXPECT_EQ(a.source, "beacon") << "the fix must not rewrite the provider's source tag";
    }
  }
}

// The limitation, pinned so nobody "fixes" it: enrichment does not protect.
TEST_F(MergePipelineTest, PluginEnrichmentDoesNotProtectAnotherLayersEntity) {
  App runtime_orphan;
  runtime_orphan.id = "shadowed_node";
  runtime_orphan.name = "shadowed_node";
  runtime_orphan.source = "heuristic";
  runtime_orphan.is_online = true;
  runtime_orphan.bound_fqn = "/shadowed_node";

  // Same id, contributed by the plugin layer - but the runtime layer is added
  // first, so the runtime layer OWNS it and the plugin only enriches.
  App plugin_shadow = make_app("shadowed_node", "");
  plugin_shadow.source = "beacon";

  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_orphan);
  LayerOutput plugin_out;
  plugin_out.apps.push_back(plugin_shadow);

  pipeline_.add_layer(std::make_unique<TestLayer>(
      "runtime", runtime_out,
      std::unordered_map<FieldGroup, MergePolicy>{{FieldGroup::STATUS, MergePolicy::AUTHORITATIVE}}));
  pipeline_.add_layer(std::make_unique<TestLayer>("some_plugin", plugin_out,
                                                  std::unordered_map<FieldGroup, MergePolicy>{},
                                                  /*owns_protected=*/true));

  ManifestConfig config;
  config.unmanifested_nodes = ManifestConfig::UnmanifestedNodePolicy::IGNORE;
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);

  auto result = pipeline_.execute();

  for (const auto & a : result.apps) {
    EXPECT_NE(a.id, "shadowed_node") << "a plugin that only enriches a runtime app must not make it undeletable";
  }
}

// --- inherit_runtime_resources gates the MERGE, not only enrich_app ---
//
// merge_entities<App>() runs before RuntimeLinker::link(), and under the
// shipped policies (runtime LIVE_DATA authoritative) its LIVE_DATA group
// replaces the topics, services and actions of any app both layers contribute
// under the same id with the runtime layer's. Gating only enrich_app would
// leave the flag inert for exactly the app someone names after its own node.

namespace {

// A manifest app and a runtime app under the SAME id, each carrying its own
// live data, so the LIVE_DATA merge has something to replace.
void seed_same_id_app_with_resources(MergePipeline & pipeline, bool inherit_runtime_resources) {
  App manifest_app = make_app("temp_sensor", "engine");
  manifest_app.source = "manifest";
  App::RosBinding binding;
  binding.node_name = "temp_sensor";
  binding.namespace_pattern = "/powertrain/engine";
  binding.topic_namespace = "";
  manifest_app.ros_binding = binding;
  manifest_app.topics.publishes = {"/declared/topic"};

  App runtime_app = make_app("temp_sensor", "engine");
  runtime_app.source = "heuristic";
  runtime_app.is_online = true;
  runtime_app.bound_fqn = "/powertrain/engine/temp_sensor";
  runtime_app.topics.publishes = {"/powertrain/engine/temperature"};
  ServiceInfo svc;
  svc.full_path = "/powertrain/engine/calibrate";
  runtime_app.services.push_back(svc);

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_app);

  pipeline.add_layer(
      std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::AUTHORITATIVE)));
  pipeline.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  ManifestConfig config;
  config.inherit_runtime_resources = inherit_runtime_resources;
  pipeline.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);
}

}  // namespace

TEST_F(MergePipelineTest, InheritFalseKeepsSameNamedAppToItsDeclaredResources) {
  seed_same_id_app_with_resources(pipeline_, /*inherit_runtime_resources=*/false);

  auto result = pipeline_.execute();

  ASSERT_EQ(result.apps.size(), 1u);
  const auto & app = result.apps[0];
  EXPECT_EQ(app.source, "manifest");
  EXPECT_EQ(app.topics.publishes, std::vector<std::string>{"/declared/topic"})
      << "the merge must not slip runtime topics past inherit_runtime_resources=false";
  EXPECT_TRUE(app.services.empty()) << "nor runtime services";
  // The binding itself is unaffected: the app is still online and still names
  // the node. Only the resource copy is gated.
  EXPECT_TRUE(app.is_online);
  ASSERT_TRUE(app.bound_fqn.has_value());
  EXPECT_EQ(*app.bound_fqn, "/powertrain/engine/temp_sensor");
}

TEST_F(MergePipelineTest, InheritTrueStillGivesSameNamedAppTheRuntimeResources) {
  seed_same_id_app_with_resources(pipeline_, /*inherit_runtime_resources=*/true);

  auto result = pipeline_.execute();

  ASSERT_EQ(result.apps.size(), 1u);
  const auto & app = result.apps[0];
  EXPECT_NE(std::find(app.topics.publishes.begin(), app.topics.publishes.end(), "/powertrain/engine/temperature"),
            app.topics.publishes.end())
      << "with the flag on, the runtime topic must still arrive";
  EXPECT_FALSE(app.services.empty()) << "and the runtime service too";
}

// --- The exemption is `source` alone, not the whole METADATA group ---

TEST_F(MergePipelineTest, MetadataDemotionStillHandsComponentVariantToTheLowerLayer) {
  Component manifest_comp = make_component("engine", "powertrain", "/powertrain");
  manifest_comp.source = "manifest";
  manifest_comp.variant = "declared-variant";

  Component runtime_comp = make_component("engine", "powertrain", "/powertrain");
  runtime_comp.source = "synthetic";
  runtime_comp.variant = "observed-variant";

  LayerOutput manifest_out;
  manifest_out.components.push_back(manifest_comp);
  LayerOutput runtime_out;
  runtime_out.components.push_back(runtime_comp);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.components.size(), 1u);
  EXPECT_EQ(result.components[0].variant, "observed-variant")
      << "only `source` is exempt from the METADATA policy; ordinary metadata still follows it";
  EXPECT_EQ(result.components[0].source, "manifest");
}

TEST_F(MergePipelineTest, MetadataDemotionStillHandsAppMetadataToTheLowerLayer) {
  App manifest_app = make_app("temp_sensor", "engine");
  manifest_app.source = "manifest";
  manifest_app.external = false;

  App runtime_app = make_app("temp_sensor", "engine");
  runtime_app.source = "heuristic";
  runtime_app.external = true;
  App::RosBinding runtime_binding;
  runtime_binding.node_name = "temp_sensor";
  runtime_binding.namespace_pattern = "/powertrain/engine";
  runtime_binding.topic_namespace = "";
  runtime_app.ros_binding = runtime_binding;

  LayerOutput manifest_out;
  manifest_out.apps.push_back(manifest_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_app);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  ASSERT_TRUE(result.apps[0].external.has_value());
  EXPECT_TRUE(*result.apps[0].external) << "the lower layer still wins ordinary METADATA under FALLBACK";
  ASSERT_TRUE(result.apps[0].ros_binding.has_value());
  EXPECT_EQ(result.apps[0].ros_binding->node_name, "temp_sensor");
  EXPECT_EQ(result.apps[0].source, "manifest");
}

// --- Provenance is still gap-filled when the target has none ---
//
// A layer may contribute an entity with no `source` at all (plugin stubs do).
// The gap fill must stay resolution-independent: it has to work under the
// TARGET branch (manifest AUTHORITATIVE) as well as the SOURCE branch
// (manifest FALLBACK), because otherwise an entity would reach the orphan
// filter with an empty provenance string.

TEST_F(MergePipelineTest, EmptyProvenanceIsGapFilledUnderAuthoritativeMetadata) {
  App target_app = make_app("temp_sensor", "engine");
  target_app.source.clear();

  App runtime_app = make_app("temp_sensor", "engine");
  runtime_app.source = "heuristic";

  LayerOutput manifest_out;
  manifest_out.apps.push_back(target_app);
  LayerOutput runtime_out;
  runtime_out.apps.push_back(runtime_app);

  pipeline_.add_layer(
      std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::AUTHORITATIVE)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.apps.size(), 1u);
  EXPECT_EQ(result.apps[0].source, "heuristic") << "an entity with no provenance must still inherit one";
}

TEST_F(MergePipelineTest, EmptyProvenanceIsGapFilledUnderFallbackMetadata) {
  Function target_fn = make_function("braking");
  target_fn.source.clear();

  Function runtime_fn = make_function("braking");
  runtime_fn.source = "heuristic";

  LayerOutput manifest_out;
  manifest_out.functions.push_back(target_fn);
  LayerOutput runtime_out;
  runtime_out.functions.push_back(runtime_fn);

  pipeline_.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::FALLBACK)));
  pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));

  auto result = pipeline_.execute();
  ASSERT_EQ(result.functions.size(), 1u);
  EXPECT_EQ(result.functions[0].source, "heuristic");
}

// --- A manifest app is tied to a node by its ros_binding, never by its id ---
//
// merge_entities<App>() joins entities by id alone, and the runtime layer is
// authoritative for STATUS and LIVE_DATA. So a running node whose runtime app
// id equals a manifest app's id hands that app its bound_fqn, is_online and
// topics, services and actions in the merge, whatever the app's ros_binding
// says. RuntimeLinker takes that state back before matching, so only a binding
// match can give it to the app. These cases run the shipped layer policies
// through the real linker (#769).

class ManifestBindingByIdTest : public MergePipelineTest {
 protected:
  // A runtime app as the ROS graph introspection reports a running node: its
  // id, its FQN, and one resource of each kind, all named after the FQN so a
  // leak is visible by name. `shared_topic` is published too when given, to
  // build two nodes that share a topic name.
  static App running_node(const std::string & id, const std::string & fqn, const std::string & shared_topic = "") {
    App node;
    node.id = id;
    node.name = id;
    node.source = "heuristic";
    node.is_online = true;
    node.bound_fqn = fqn;
    node.topics.publishes = {fqn + "/reading"};
    if (!shared_topic.empty()) {
      node.topics.publishes.push_back(shared_topic);
    }
    node.topics.subscribes = {fqn + "/command"};
    ServiceInfo svc;
    svc.name = "recalibrate";
    svc.full_path = fqn + "/recalibrate";
    svc.type = "std_srvs/srv/Trigger";
    node.services.push_back(svc);
    ActionInfo act;
    act.name = "sweep";
    act.full_path = fqn + "/sweep";
    act.type = "example_interfaces/action/Fibonacci";
    node.actions.push_back(act);
    return node;
  }

  static App manifest_app(const std::string & id, const std::string & node_name = "", const std::string & ns = "") {
    App app = make_app(id, "engine");
    app.source = "manifest";
    if (!node_name.empty()) {
      App::RosBinding binding;
      binding.node_name = node_name;
      binding.namespace_pattern = ns;
      binding.topic_namespace = "";
      app.ros_binding = binding;
    }
    return app;
  }

  // Manifest, runtime and (when given) one plugin layer with the shipped
  // policies, and the real linker.
  MergeResult run(const std::vector<App> & manifest_apps, const std::vector<App> & runtime_apps,
                  bool inherit_runtime_resources = true, const std::vector<App> & plugin_apps = {}) {
    LayerOutput manifest_out;
    manifest_out.apps = manifest_apps;
    LayerOutput runtime_out;
    runtime_out.apps = runtime_apps;
    pipeline_.add_layer(
        std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::AUTHORITATIVE)));
    pipeline_.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policies()));
    if (!plugin_apps.empty()) {
      LayerOutput plugin_out;
      plugin_out.apps = plugin_apps;
      // PluginLayer: ENRICHMENT for every group (the TestLayer default), owns its entities.
      pipeline_.add_layer(std::make_unique<TestLayer>("opcua", plugin_out,
                                                      std::unordered_map<FieldGroup, MergePolicy>{},
                                                      /*owns_protected=*/true));
    }
    ManifestConfig config;
    config.inherit_runtime_resources = inherit_runtime_resources;
    pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), config);
    return pipeline_.execute();
  }

  static const App * find_app(const MergeResult & result, const std::string & id) {
    auto it = std::find_if(result.apps.begin(), result.apps.end(), [&](const App & a) {
      return a.id == id;
    });
    return it == result.apps.end() ? nullptr : &*it;
  }

  static bool contains(const std::vector<std::string> & values, const std::string & value) {
    return std::find(values.begin(), values.end(), value) != values.end();
  }

  static std::vector<std::string> service_paths(const App & app) {
    std::vector<std::string> paths;
    paths.reserve(app.services.size());
    for (const auto & s : app.services) {
      paths.push_back(s.full_path);
    }
    return paths;
  }

  static std::vector<std::string> action_paths(const App & app) {
    std::vector<std::string> paths;
    paths.reserve(app.actions.size());
    for (const auto & a : app.actions) {
      paths.push_back(a.full_path);
    }
    return paths;
  }

  static bool has_no_resources(const App & app) {
    return app.topics.publishes.empty() && app.topics.subscribes.empty() && app.services.empty() && app.actions.empty();
  }
};

// The declared node is down and a node with the same name runs in another
// namespace. Its runtime app takes the bare name as id, so the merge folds it
// into the manifest app - which must still come out unbound and offline.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, DeclaredNodeDownAndSameNamedNodeElsewhereLeavesTheAppUnbound) {
  auto result = run({manifest_app("temp_sensor", "temp_sensor", "/powertrain/engine")},
                    {running_node("temp_sensor", "/other/temp_sensor")});

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_EQ(app->source, "manifest");
  EXPECT_FALSE(app->bound_fqn.has_value()) << "bound to " << app->bound_fqn.value_or("");
  EXPECT_FALSE(app->is_online);
  EXPECT_EQ(app->effective_fqn(), "/powertrain/engine/temp_sensor")
      << "configurations, faults and handlers must resolve the declared node, not the foreign one";
  EXPECT_TRUE(has_no_resources(*app)) << "the foreign node's topics, services and actions leaked in";
  EXPECT_EQ(result.linking_result.app_to_node.count("temp_sensor"), 0u);
  EXPECT_TRUE(contains(result.linking_result.unlinked_app_ids, "temp_sensor"));
  EXPECT_TRUE(contains(result.linking_result.orphan_nodes, "/other/temp_sensor"))
      << "the foreign node is not bound to any app, so it is reported as unmanifested";
}

// The binding names node Y while a node X with the app's id runs too. The app
// is Y's: Y's FQN and Y's resources, none of X's - also where X and Y publish
// a topic of the same name, which X's removal must not take from Y.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, BindingToAnotherNodeWinsOverTheSameIdNode) {
  auto result = run({manifest_app("controller", "nav_controller", "/nav")},
                    {running_node("controller", "/foo/controller", "/shared/odom"),
                     running_node("nav_controller", "/nav/nav_controller", "/shared/odom")});

  const App * app = find_app(result, "controller");
  ASSERT_NE(app, nullptr);
  EXPECT_TRUE(app->is_online);
  EXPECT_EQ(app->bound_fqn.value_or(""), "/nav/nav_controller");
  EXPECT_EQ(app->topics.publishes, (std::vector<std::string>{"/nav/nav_controller/reading", "/shared/odom"}));
  EXPECT_EQ(app->topics.subscribes, std::vector<std::string>{"/nav/nav_controller/command"});
  EXPECT_EQ(service_paths(*app), std::vector<std::string>{"/nav/nav_controller/recalibrate"});
  EXPECT_EQ(action_paths(*app), std::vector<std::string>{"/nav/nav_controller/sweep"});
  EXPECT_TRUE(contains(result.linking_result.orphan_nodes, "/foo/controller"));
  EXPECT_FALSE(contains(result.linking_result.orphan_nodes, "/nav/nav_controller"));
}

// Same shape with inherit_runtime_resources=false: still bound to Y, and the
// app exposes only what the manifest declared - nothing of X, nothing of Y.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, BindingToAnotherNodeWithoutInheritExposesOnlyTheDeclaredResources) {
  App declared = manifest_app("controller", "nav_controller", "/nav");
  declared.topics.publishes = {"/declared/topic"};

  auto result = run({declared},
                    {running_node("controller", "/foo/controller", "/shared/odom"),
                     running_node("nav_controller", "/nav/nav_controller", "/shared/odom")},
                    /*inherit_runtime_resources=*/false);

  const App * app = find_app(result, "controller");
  ASSERT_NE(app, nullptr);
  EXPECT_TRUE(app->is_online);
  EXPECT_EQ(app->bound_fqn.value_or(""), "/nav/nav_controller");
  EXPECT_EQ(app->topics.publishes, std::vector<std::string>{"/declared/topic"});
  EXPECT_TRUE(app->topics.subscribes.empty());
  EXPECT_TRUE(app->services.empty());
  EXPECT_TRUE(app->actions.empty());
}

// A manifest app with no ros_binding is never linked, even when its id is the
// name of a running node.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, AppWithoutBindingNamedAfterARunningNodeStaysUnbound) {
  auto result = run({manifest_app("temp_sensor")}, {running_node("temp_sensor", "/powertrain/engine/temp_sensor")});

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_FALSE(app->bound_fqn.has_value()) << "bound to " << app->bound_fqn.value_or("");
  EXPECT_FALSE(app->is_online);
  EXPECT_EQ(app->effective_fqn(), "");
  EXPECT_TRUE(has_no_resources(*app));
  EXPECT_TRUE(contains(result.linking_result.unlinked_app_ids, "temp_sensor"));
  EXPECT_TRUE(contains(result.linking_result.orphan_nodes, "/powertrain/engine/temp_sensor"));
}

// An external manifest app is not a ROS node. A running node with its id must
// not make it one: no FQN, no node resources, not online.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, ExternalAppNamedAfterARunningNodeIsNotBound) {
  App external = manifest_app("temp_sensor");
  external.external = true;

  auto result = run({external}, {running_node("temp_sensor", "/powertrain/engine/temp_sensor")});

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_FALSE(app->bound_fqn.has_value()) << "bound to " << app->bound_fqn.value_or("");
  EXPECT_FALSE(app->is_online) << "the runtime node's status cannot be attributed to an external app";
  EXPECT_TRUE(has_no_resources(*app));
  EXPECT_FALSE(contains(result.linking_result.unlinked_app_ids, "temp_sensor"))
      << "external apps are not candidates for linking";
  EXPECT_TRUE(contains(result.linking_result.orphan_nodes, "/powertrain/engine/temp_sensor"));
}

// The common case is unchanged: the app is named after the node its binding
// names, so the node the merge folded in is the one linking binds.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, SelfNamedAppBoundToItsOwnNodeStaysLinkedWithTheNodeResources) {
  auto result = run({manifest_app("temp_sensor", "temp_sensor", "/powertrain/engine")},
                    {running_node("temp_sensor", "/powertrain/engine/temp_sensor")});

  ASSERT_EQ(result.apps.size(), 1u);
  const App & app = result.apps[0];
  EXPECT_EQ(app.source, "manifest");
  EXPECT_TRUE(app.is_online);
  EXPECT_EQ(app.bound_fqn.value_or(""), "/powertrain/engine/temp_sensor");
  EXPECT_EQ(app.topics.publishes, std::vector<std::string>{"/powertrain/engine/temp_sensor/reading"});
  EXPECT_EQ(app.topics.subscribes, std::vector<std::string>{"/powertrain/engine/temp_sensor/command"});
  EXPECT_EQ(service_paths(app), std::vector<std::string>{"/powertrain/engine/temp_sensor/recalibrate"});
  EXPECT_EQ(action_paths(app), std::vector<std::string>{"/powertrain/engine/temp_sensor/sweep"});
  EXPECT_EQ(result.linking_result.app_to_node.at("temp_sensor"), "/powertrain/engine/temp_sensor");
  EXPECT_TRUE(result.linking_result.orphan_nodes.empty());
  EXPECT_TRUE(result.linking_result.unlinked_app_ids.empty());
}

// --- Apps the manifest does not declare are not the linker's ---
//
// RuntimeLinker receives every merged app, but binds only the manifest's. An
// unmanifested node's heuristic app and a plugin's app keep the status their
// own layer reported - as they do in the modes without a linker - and are not
// counted as unlinked manifest apps (#769).

// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, AppsTheManifestDoesNotDeclareKeepTheirStatusThroughLinking) {
  App pump = make_app("pump_controller", "plc");
  pump.source = "opcua";
  pump.external = true;
  pump.is_online = true;
  pump.topics.publishes = {"/plc/pump/speed"};
  // A beacon-style contribution under a running node's id: it only enriches
  // the runtime layer's app, which keeps the node's status.
  App logger_shadow = make_app("logger", "");
  logger_shadow.source = "beacon";

  auto result = run({manifest_app("planner", "planner", "/nav"), manifest_app("offline-app", "missing_node", "/nav")},
                    {running_node("planner", "/nav/planner"), running_node("logger", "/tools/logger")},
                    /*inherit_runtime_resources=*/true, {pump, logger_shadow});

  const App * logger = find_app(result, "logger");
  ASSERT_NE(logger, nullptr) << "the unmanifested node is served under the default warn policy";
  EXPECT_EQ(logger->source, "heuristic");
  EXPECT_TRUE(logger->is_online) << "a running unmanifested node is online";
  EXPECT_EQ(logger->bound_fqn.value_or(""), "/tools/logger");
  EXPECT_EQ(logger->topics.publishes, std::vector<std::string>{"/tools/logger/reading"});

  const App * plugin_app = find_app(result, "pump_controller");
  ASSERT_NE(plugin_app, nullptr);
  EXPECT_TRUE(plugin_app->is_online) << "the plugin's own status must survive linking";
  EXPECT_EQ(plugin_app->topics.publishes, std::vector<std::string>{"/plc/pump/speed"});

  const App * planner = find_app(result, "planner");
  ASSERT_NE(planner, nullptr);
  EXPECT_TRUE(planner->is_online);

  EXPECT_EQ(result.linking_result.unlinked_app_ids, std::vector<std::string>{"offline-app"})
      << "only manifest apps can be unlinked";
  EXPECT_TRUE(contains(result.linking_result.orphan_nodes, "/tools/logger"))
      << "serving the node's app does not make it declared";
}

// A manifest stub for an asset a protocol plugin serves: the plugin classifies
// it external and reports its connection state. No node shares its id, so the
// runtime layer contributed nothing and the plugin's status stands.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, ExternalManifestAppServedByAPluginKeepsThePluginStatus) {
  App served = make_app("plc_process", "plc");
  served.source = "opcua";
  served.external = true;
  served.is_online = true;
  served.topics.publishes = {"/plc/process/value"};

  auto result = run({manifest_app("plc_process")}, {running_node("planner", "/nav/planner")},
                    /*inherit_runtime_resources=*/true, {served});

  const App * app = find_app(result, "plc_process");
  ASSERT_NE(app, nullptr);
  EXPECT_EQ(app->source, "manifest");
  EXPECT_TRUE(app->external.value_or(false));
  EXPECT_TRUE(app->is_online) << "the serving plugin's status must survive linking";
  EXPECT_FALSE(app->bound_fqn.has_value());
  EXPECT_EQ(app->topics.publishes, std::vector<std::string>{"/plc/process/value"});
  EXPECT_FALSE(contains(result.linking_result.unlinked_app_ids, "plc_process"));
}

// The limit of the case above: a running ROS node whose runtime app has the
// external app's id. With the default policies the runtime layer is
// authoritative for STATUS and LIVE_DATA and the plugin only enriches, so the
// merge has already replaced the plugin's status and topics with the node's
// before linking runs. What reaches the linker is the node's state, which it
// must not attribute to the app: the app reads offline, unbound and without
// resources. The fix for a deployment is an external app id that no ROS node
// uses.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, ExternalManifestAppServedByAPluginReadsOfflineWhileASameIdNodeRuns) {
  App served = make_app("plc_process", "plc");
  served.source = "opcua";
  served.external = true;
  served.is_online = true;
  served.topics.publishes = {"/plc/process/value"};

  auto result = run({manifest_app("plc_process")}, {running_node("plc_process", "/bridge/plc_process")},
                    /*inherit_runtime_resources=*/true, {served});

  const App * app = find_app(result, "plc_process");
  ASSERT_NE(app, nullptr);
  EXPECT_TRUE(app->external.value_or(false));
  EXPECT_FALSE(app->is_online) << "the merged status is the node's, not the plugin's";
  EXPECT_FALSE(app->bound_fqn.has_value()) << "bound to " << app->bound_fqn.value_or("");
  EXPECT_TRUE(has_no_resources(*app)) << "the merge replaced the plugin's topics with the node's";
  EXPECT_TRUE(contains(result.linking_result.orphan_nodes, "/bridge/plc_process"));
}

namespace {

// The runtime layer as RuntimeLayer behaves with gap-fill keeping a node's app
// out of the merge (allow_heuristic_apps=false, or a namespace filter): it
// contributes no app, but still hands every node to the linker.
class GapFilledRuntimeLayer : public DiscoveryLayer {
 public:
  explicit GapFilledRuntimeLayer(std::vector<App> linking_apps) : linking_apps_(std::move(linking_apps)) {
  }
  std::string name() const override {
    return "runtime";
  }
  bool provides_runtime_apps() const override {
    return true;
  }
  std::vector<App> get_linking_apps() const override {
    return linking_apps_;
  }
  LayerOutput discover() override {
    return {};
  }
  MergePolicy policy_for(FieldGroup group) const override {
    return runtime_policies().at(group);
  }

 private:
  std::vector<App> linking_apps_;
};

}  // namespace

// A same-id node the gap-fill filter kept out of the merge contributed
// nothing to the app, so nothing may be removed on its account - not even an
// entry another layer contributed under a name the node also publishes.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, SameIdNodeKeptOutOfTheMergeRemovesNothingFromTheApp) {
  App bridged = make_app("temp_sensor", "");
  bridged.topics.publishes = {"/powertrain/engine/temperature"};

  LayerOutput manifest_out;
  manifest_out.apps = {manifest_app("temp_sensor", "temp_sensor", "/powertrain/engine")};
  pipeline_.add_layer(
      std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::AUTHORITATIVE)));
  pipeline_.add_layer(std::make_unique<GapFilledRuntimeLayer>(
      std::vector<App>{running_node("temp_sensor", "/other/temp_sensor", "/powertrain/engine/temperature")}));
  LayerOutput plugin_out;
  plugin_out.apps = {bridged};
  pipeline_.add_layer(std::make_unique<TestLayer>("bridge", plugin_out, std::unordered_map<FieldGroup, MergePolicy>{},
                                                  /*owns_protected=*/true));
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), ManifestConfig{});

  auto result = pipeline_.execute();

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_FALSE(app->bound_fqn.has_value());
  EXPECT_FALSE(app->is_online);
  EXPECT_EQ(app->topics.publishes, std::vector<std::string>{"/powertrain/engine/temperature"})
      << "the plugin's topic was removed because a node that never entered the merge publishes it too";
}

// With inherit_runtime_resources=false the pipeline has already restored the
// declared collections before linking, so there are no runtime resources left
// to remove - and a declared entry the bound node also exposes must survive.
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, InheritFalseKeepsADeclaredTopicTheBoundNodeAlsoPublishes) {
  App declared = manifest_app("temp_sensor", "temp_sensor", "/powertrain/engine");
  declared.topics.publishes = {"/powertrain/engine/temp_sensor/reading"};

  auto result = run({declared}, {running_node("temp_sensor", "/powertrain/engine/temp_sensor")},
                    /*inherit_runtime_resources=*/false);

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_TRUE(app->is_online);
  EXPECT_EQ(app->bound_fqn.value_or(""), "/powertrain/engine/temp_sensor");
  EXPECT_EQ(app->topics.publishes, std::vector<std::string>{"/powertrain/engine/temp_sensor/reading"})
      << "a declared topic was removed because the bound node publishes it too";
  EXPECT_TRUE(app->services.empty());
  EXPECT_TRUE(app->actions.empty());
}

// Whether the same-id node contributed to the merge must not be inferred from
// the STATUS group: the documented status overrides keep the node's FQN off the
// app while the authoritative runtime LIVE_DATA still copies the node's topics,
// services and actions in. The node's app went into the merge, so its
// resources must still come back off.
namespace {

MergeResult run_with_status_policies(MergePipeline & pipeline, MergePolicy manifest_status, MergePolicy runtime_status,
                                     const App & manifest_app, const App & node) {
  auto manifest_policy = manifest_policies(MergePolicy::AUTHORITATIVE);
  manifest_policy[FieldGroup::STATUS] = manifest_status;
  auto runtime_policy = runtime_policies();
  runtime_policy[FieldGroup::STATUS] = runtime_status;

  LayerOutput manifest_out;
  manifest_out.apps = {manifest_app};
  LayerOutput runtime_out;
  runtime_out.apps = {node};
  pipeline.add_layer(std::make_unique<TestLayer>("manifest", manifest_out, manifest_policy));
  pipeline.add_layer(std::make_unique<TestLayer>("runtime", runtime_out, runtime_policy));
  pipeline.set_linker(std::make_unique<RuntimeLinker>(nullptr), ManifestConfig{});
  return pipeline.execute();
}

}  // namespace

// discovery.merge_pipeline.layers.manifest.status: authoritative
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, ManifestStatusAuthoritativeStillTakesBackTheSameIdNodeResources) {
  auto result = run_with_status_policies(pipeline_, MergePolicy::AUTHORITATIVE, MergePolicy::AUTHORITATIVE,
                                         manifest_app("temp_sensor", "temp_sensor", "/powertrain/engine"),
                                         running_node("temp_sensor", "/other/temp_sensor"));

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_FALSE(app->bound_fqn.has_value());
  EXPECT_FALSE(app->is_online);
  EXPECT_TRUE(has_no_resources(*app)) << "the same-id node's resources stayed on the unlinked app";
}

// layers.manifest.status: enrichment with layers.runtime.status: fallback
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, RuntimeStatusFallbackStillTakesBackTheSameIdNodeResources) {
  auto result =
      run_with_status_policies(pipeline_, MergePolicy::ENRICHMENT, MergePolicy::FALLBACK, manifest_app("temp_sensor"),
                               running_node("temp_sensor", "/powertrain/engine/temp_sensor"));

  const App * app = find_app(result, "temp_sensor");
  ASSERT_NE(app, nullptr);
  EXPECT_FALSE(app->bound_fqn.has_value());
  EXPECT_FALSE(app->is_online);
  EXPECT_TRUE(has_no_resources(*app)) << "the same-id node's resources stayed on the unbound app";
}

// A plugin serving manifest apps reports a FQN that happens to be a same-id
// node's, while gap-fill keeps those nodes out of the merge. The nodes
// contributed nothing, so nothing the plugin supplied may be taken away: the
// external app keeps all of it, the ROS app its resources (its bound_fqn and
// is_online are the linker's in any case).
// @verifies REQ_INTEROP_003
TEST_F(ManifestBindingByIdTest, PluginFqnEqualToAKeptOutNodeFqnRemovesNothing) {
  App plc = make_app("plc_process", "plc");
  plc.source = "opcua";
  plc.external = true;
  plc.is_online = true;
  plc.bound_fqn = "/bridge/plc_process";
  plc.topics.publishes = {"/bridge/plc_process/reading"};
  App bridged = make_app("temp_sensor", "");
  bridged.bound_fqn = "/other/temp_sensor";
  bridged.topics.publishes = {"/other/temp_sensor/reading"};

  LayerOutput manifest_out;
  manifest_out.apps = {manifest_app("plc_process"), manifest_app("temp_sensor", "temp_sensor", "/powertrain/engine")};
  pipeline_.add_layer(
      std::make_unique<TestLayer>("manifest", manifest_out, manifest_policies(MergePolicy::AUTHORITATIVE)));
  pipeline_.add_layer(std::make_unique<GapFilledRuntimeLayer>(std::vector<App>{
      running_node("plc_process", "/bridge/plc_process"), running_node("temp_sensor", "/other/temp_sensor")}));
  LayerOutput plugin_out;
  plugin_out.apps = {plc, bridged};
  pipeline_.add_layer(std::make_unique<TestLayer>("opcua", plugin_out, std::unordered_map<FieldGroup, MergePolicy>{},
                                                  /*owns_protected=*/true));
  pipeline_.set_linker(std::make_unique<RuntimeLinker>(nullptr), ManifestConfig{});

  auto result = pipeline_.execute();

  const App * external = find_app(result, "plc_process");
  ASSERT_NE(external, nullptr);
  EXPECT_TRUE(external->is_online);
  EXPECT_EQ(external->bound_fqn.value_or(""), "/bridge/plc_process");
  EXPECT_EQ(external->topics.publishes, std::vector<std::string>{"/bridge/plc_process/reading"})
      << "the plugin's topic was removed on account of a node that never entered the merge";

  const App * ros_app = find_app(result, "temp_sensor");
  ASSERT_NE(ros_app, nullptr);
  EXPECT_FALSE(ros_app->bound_fqn.has_value());
  EXPECT_FALSE(ros_app->is_online);
  EXPECT_EQ(ros_app->topics.publishes, std::vector<std::string>{"/other/temp_sensor/reading"})
      << "the plugin's topic was removed on account of a node that never entered the merge";
}
