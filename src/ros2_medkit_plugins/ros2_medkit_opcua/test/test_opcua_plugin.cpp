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

// Unit tests for OpcuaPlugin's DataProvider/OperationProvider/FaultProvider
// methods. These test the provider layer directly (no HTTP, no OPC-UA server)
// by constructing the plugin with a pre-loaded NodeMap and a fake poller
// snapshot. The gateway's PluginContext is stubbed with a minimal
// FakePluginContext that returns entities and faults on demand.

#include "ros2_medkit_opcua/opcua_plugin.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <ros2_medkit_msgs/srv/clear_fault.hpp>
#include <ros2_medkit_msgs/srv/report_fault.hpp>

#include "medkit_test/wait_until.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/plugins/ros_plugin_context.hpp"

// -- Stub PluginRequest/PluginResponse (same pattern as graph_provider test) --

namespace ros2_medkit_gateway {

// What the route tests hand the stubs below. The provider tests never build a
// request or a response, so a null impl answers empty and records nothing.
struct StubRequest {
  std::vector<std::string> path_params;  // index 0 is the full match
};
struct StubResponse {
  int status = 0;
  std::string error_code;
  nlohmann::json body;
};

PluginRequest::PluginRequest(const void * impl) : impl_(impl) {
}
std::string PluginRequest::path_param(size_t index) const {
  const auto * req = static_cast<const StubRequest *>(impl_);
  if (req != nullptr && index < req->path_params.size()) {
    return req->path_params[index];
  }
  return {};
}
std::string PluginRequest::header(const std::string & /*name*/) const {
  return {};
}
const std::string & PluginRequest::path() const {
  static const std::string empty;
  return empty;
}
const std::string & PluginRequest::body() const {
  static const std::string empty;
  return empty;
}
std::string PluginRequest::query_param(const std::string & /*name*/) const {
  return {};
}

PluginResponse::PluginResponse(void * impl) : impl_(impl) {
}
void PluginResponse::send_json(const nlohmann::json & data) {
  auto * res = static_cast<StubResponse *>(impl_);
  if (res != nullptr) {
    res->status = 200;
    res->body = data;
  }
}
void PluginResponse::send_error(int status, const std::string & error_code, const std::string & message,
                                const nlohmann::json & /*parameters*/) {
  auto * res = static_cast<StubResponse *>(impl_);
  if (res != nullptr) {
    res->status = status;
    res->error_code = error_code;
    res->body = {{"message", message}};
  }
}

// -- FakePluginContext --

class FakePluginContext : public RosPluginContext {
 public:
  std::unordered_map<std::string, PluginEntityInfo> entities;
  nlohmann::json all_faults = nlohmann::json::object();

  rclcpp::Node * node() const override {
    return nullptr;
  }

  std::optional<PluginEntityInfo> get_entity(const std::string & id) const override {
    auto it = entities.find(id);
    if (it != entities.end()) {
      return it->second;
    }
    return std::nullopt;
  }

  std::vector<PluginEntityInfo> get_child_apps(const std::string & /*entity_id*/) const override {
    return {};
  }

  nlohmann::json list_entity_faults(const std::string & entity_id) const override {
    // Contract: a bare JSON array of fault objects scoped to the entity.
    nlohmann::json result = nlohmann::json::array();
    if (all_faults.contains("faults")) {
      for (const auto & f : all_faults["faults"]) {
        bool in_scope = f.value("source_id", "") == entity_id;
        if (!in_scope && f.contains("reporting_sources") && f["reporting_sources"].is_array()) {
          for (const auto & src : f["reporting_sources"]) {
            in_scope = in_scope || (src.is_string() && src.get<std::string>() == entity_id);
          }
        }
        if (in_scope) {
          result.push_back(f);
        }
      }
    }
    return result;
  }

  std::optional<PluginEntityInfo> validate_entity_for_route(const PluginRequest & /*req*/, PluginResponse & /*res*/,
                                                            const std::string & entity_id) const override {
    return get_entity(entity_id);
  }

  // Recorded so tests can assert exactly which entities get which vendor
  // capability (e.g. x-plc-data must not be registered for a def with no
  // data points - see the auto_alarms fallback entity below).
  std::vector<std::pair<std::string, std::string>> registered_entity_capabilities;

  void register_capability(SovdEntityType /*type*/, const std::string & /*capability*/) override {
  }
  void register_entity_capability(const std::string & entity_id, const std::string & capability) override {
    registered_entity_capabilities.emplace_back(entity_id, capability);
  }
  std::vector<std::string> get_type_capabilities(SovdEntityType /*type*/) const override {
    return {};
  }
  std::vector<std::string> get_entity_capabilities(const std::string & /*entity_id*/) const override {
    return {};
  }
  LockAccessResult check_lock(const std::string & /*entity_id*/, const std::string & /*collection*/,
                              const std::string & /*client_id*/) const override {
    return {true, "", "", ""};
  }
  tl::expected<LockInfo, LockError> acquire_lock(const std::string & /*entity_id*/, const std::string & /*collection*/,
                                                 const std::vector<std::string> & /*scopes*/,
                                                 int /*expiration_s*/) override {
    return tl::make_unexpected(LockError{"not supported", "", 409, std::nullopt});
  }
  tl::expected<void, LockError> release_lock(const std::string & /*entity_id*/,
                                             const std::string & /*lock_id*/) override {
    return tl::make_unexpected(LockError{"not supported", "", 409, std::nullopt});
  }
  IntrospectionInput get_entity_snapshot() const override {
    return {};
  }
  nlohmann::json list_all_faults() const override {
    return all_faults;
  }
  void register_sampler(const std::string & /*topic*/, const std::function<tl::expected<nlohmann::json, std::string>(
                                                           SovdEntityType, const std::string &, const std::string &)> &
                        /*sampler*/) override {
  }
  ResourceChangeNotifier * get_resource_change_notifier() override {
    return nullptr;
  }
  ConditionRegistry * get_condition_registry() override {
    return nullptr;
  }
};

// -- Test fixture --

class OpcuaPluginTest : public ::testing::Test {
 protected:
  void SetUp() override {
    // Write a test node map YAML
    yaml_path_ = "/tmp/test_opcua_plugin_nodemap.yaml";
    std::ofstream f(yaml_path_);
    f << R"(
area_id: test_plc
component_id: test_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    display_name: Tank Level
    unit: mm
    data_type: float
    writable: true
    min_value: 0.0
    max_value: 1000.0
  - node_id: "ns=2;i=2"
    entity_id: tank
    data_name: pressure
    display_name: Tank Pressure
    unit: bar
    data_type: float
    writable: false
)";
    f.close();

    // Configure plugin with the test node map
    nlohmann::json config;
    config["node_map_path"] = yaml_path_;
    config["endpoint_url"] = "opc.tcp://nonexistent:4840";
    plugin_.configure(config);

    // Set up fake context with PLC entities
    ctx_.entities["tank"] = {SovdEntityType::APP, "tank", "/test_plc", "/test_plc/test_runtime/tank"};
    ctx_.entities["test_runtime"] = {SovdEntityType::COMPONENT, "test_runtime", "/test_plc", "/test_plc/test_runtime"};
    plugin_.set_context(ctx_);
  }

  std::string yaml_path_;
  OpcuaPlugin plugin_;
  FakePluginContext ctx_;
};

// -- DataProvider tests --

// The provider's list envelope carries link state in its x-medkit block. Without it
// the fault-trigger engine's link-down guard (content_reports_disconnected) never
// fires for a provider-served entity, and a threshold rule evaluates on a stale
// number for the whole outage. The fixture endpoint never connects.
TEST_F(OpcuaPluginTest, ListDataEnvelopeCarriesLinkState) {
  auto result = plugin_.list_data("tank");

  ASSERT_TRUE(result.has_value());
  ASSERT_TRUE(result->content.contains("x-medkit")) << "the list envelope must report link state";
  const auto & x_medkit = result->content["x-medkit"];
  ASSERT_TRUE(x_medkit.contains("connected")) << "the list envelope must report link state";
  EXPECT_FALSE(x_medkit["connected"].get<bool>()) << "the fixture endpoint never connects";
  ASSERT_TRUE(x_medkit.contains("timestamp")) << "the list envelope must date its values";
}

TEST_F(OpcuaPluginTest, ListDataReturnsItems) {
  auto result = plugin_.list_data("tank");
  ASSERT_TRUE(result.has_value());
  ASSERT_TRUE(result->content.contains("items"));
  EXPECT_EQ(result->content["items"].size(), 2u);
  EXPECT_EQ(result->content["items"][0]["id"], "level");
  EXPECT_EQ(result->content["items"][1]["id"], "pressure");
}

TEST(OpcuaPluginIntrospectTopics, DeclaresValueBridgeTopicsOnOwningEntity) {
  // #584: graph discovery attributes /plc/* topics to the gateway node (their
  // publisher), so the plugin must declare them on the entity that owns the
  // data points or entity-scoped topic lookup (data trigger resolution) stays
  // empty. String-typed entries get no publisher and must not be declared.
  const std::string yaml_path = "/tmp/test_opcua_introspect_topics.yaml";
  {
    std::ofstream f(yaml_path);
    f << R"(
area_id: test_plc
component_id: test_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
  - node_id: "ns=2;i=2"
    entity_id: tank
    data_name: label
    data_type: string
)";
  }
  OpcuaPlugin plugin;
  nlohmann::json config;
  config["node_map_path"] = yaml_path;
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";
  plugin.configure(config);

  auto result = plugin.introspect({});
  const auto it = std::find_if(result.new_entities.apps.begin(), result.new_entities.apps.end(), [](const App & a) {
    return a.id == "tank";
  });
  ASSERT_NE(it, result.new_entities.apps.end());
  ASSERT_EQ(it->topics.publishes.size(), 1u) << "only the float entry has a publisher";
  EXPECT_EQ(it->topics.publishes[0], "/plc/tank/level");
  EXPECT_TRUE(it->topics.subscribes.empty());
  // Both call sites (create_value_publishers and the declaration above) share
  // entry_has_value_publisher(), so the predicate itself must classify these
  // two fixture entries the way the declaration did - if either call site
  // stops using the predicate, review must catch it here.
  NodeMap map;
  ASSERT_TRUE(map.load(yaml_path));
  std::vector<std::string> predicate_topics;
  for (const auto & e : map.entries()) {
    if (entry_has_value_publisher(e)) {
      predicate_topics.push_back(e.ros2_topic);
    }
  }
  EXPECT_EQ(it->topics.publishes, predicate_topics);
}

TEST_F(OpcuaPluginTest, ListDataEntityNotFound) {
  auto result = plugin_.list_data("nonexistent");
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, DataProviderError::EntityNotFound);
  EXPECT_EQ(result.error().http_status, 404);
}

TEST_F(OpcuaPluginTest, ReadDataReturnsValue) {
  auto result = plugin_.read_data("tank", "level");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content["id"], "level");
  EXPECT_EQ(result->content["unit"], "mm");
  EXPECT_EQ(result->content["data_type"], "float");
#if MEDKIT_OPCUA_READ_ONLY
  // The fixture map says writable: true. A read-only build ignores that, and
  // the value it reports has to match what it will actually do.
  EXPECT_EQ(result->content["writable"], false);
#else
  EXPECT_EQ(result->content["writable"], true);
#endif
}

TEST_F(OpcuaPluginTest, ReadDataNotFound) {
  auto result = plugin_.read_data("tank", "nonexistent");
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, DataProviderError::ResourceNotFound);
}

#if MEDKIT_OPCUA_READ_ONLY
// A read-only build refuses every write before it looks anything up, so the
// point being writable, read-only or absent, and the body being well formed or
// not, all reach the same answer: 501 and a message naming the build property.
TEST_F(OpcuaPluginTest, WriteDataRefusedOnAReadOnlyBuild) {
  const std::vector<std::string> resources{"level", "pressure", "nonexistent"};
  const std::vector<nlohmann::json> bodies{nlohmann::json{{"value", 5.0}}, nlohmann::json{{"not_value", 42}},
                                           nlohmann::json::object()};
  for (const auto & resource : resources) {
    for (const auto & body : bodies) {
      auto result = plugin_.write_data("tank", resource, body);
      ASSERT_FALSE(result.has_value()) << resource << " / " << body.dump();
      EXPECT_EQ(result.error().code, DataProviderError::ReadOnly);
      EXPECT_EQ(result.error().http_status, 501);
      EXPECT_NE(result.error().message.find("MEDKIT_OPCUA_READ_ONLY"), std::string::npos)
          << "the refusal must name the build property, got: " << result.error().message;
    }
  }
}

// The refusal is not entity-scoped either: an entity this plugin does not own
// is refused the same way rather than answering 404, which would suggest some
// other entity could be written.
TEST_F(OpcuaPluginTest, WriteDataRefusedForUnknownEntityOnAReadOnlyBuild) {
  auto result = plugin_.write_data("nonexistent", "level", nlohmann::json{{"value", 5.0}});
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().http_status, 501);
}
#else
TEST_F(OpcuaPluginTest, WriteDataReadOnly) {
  nlohmann::json body = {{"value", 5.0}};
  auto result = plugin_.write_data("tank", "pressure", body);
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, DataProviderError::ReadOnly);
  EXPECT_EQ(result.error().http_status, 400);
}

// The checks a value passes before it is sent. No server is connected, so one that passes them ends in a
// transport error.
class OpcuaPluginWriteChecksTest : public OpcuaPluginTest {
 protected:
  void SetUp() override {
    OpcuaPluginTest::SetUp();
    const std::string path = "/tmp/test_opcua_plugin_write_checks.yaml";
    {
      std::ofstream f(path);
      f << R"(
area_id: test_plc
component_id: test_runtime
nodes:
  - {node_id: "ns=2;i=1", entity_id: tank, data_name: percent, data_type: int, writable: true,
     min_value: 0, max_value: 100}
  - {node_id: "ns=2;i=2", entity_id: tank, data_name: counter, data_type: int, writable: true}
  - {node_id: "ns=2;i=3", entity_id: tank, data_name: total, data_type: int, writable: true,
     min_value: 0, max_value: 9007199254740992}
  - {node_id: "ns=2;i=4", entity_id: tank, data_name: at_most, data_type: float, writable: true, max_value: 100}
  - {node_id: "ns=2;i=5", entity_id: tank, data_name: at_least, data_type: int, writable: true, min_value: 10}
)";
    }
    write_plugin_.configure({{"node_map_path", path}, {"endpoint_url", "opc.tcp://nonexistent:4840"}});
    write_plugin_.set_context(ctx_);
  }

  DataProviderError error_of(const std::string & resource, const nlohmann::json & value) {
    const auto result = write_plugin_.write_data("tank", resource, nlohmann::json{{"value", value}});
    EXPECT_FALSE(result.has_value());
    return result.has_value() ? DataProviderError::Internal : result.error().code;
  }

  OpcuaPlugin write_plugin_;
};

// An integer used to be cut to 32 bits before the range check: 4294967297 became 1, passed 0..100 and was
// written.
TEST_F(OpcuaPluginWriteChecksTest, WriteDataNeverChangesAnInteger) {
  EXPECT_EQ(error_of("percent", 4294967297), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("percent", 50), DataProviderError::TransportError);
  // 2^53 + 1 is not a double: rounded, it would equal the maximum.
  EXPECT_EQ(error_of("total", 9007199254740993), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("total", 9007199254740992), DataProviderError::TransportError);
  EXPECT_EQ(error_of("counter", 4294967297), DataProviderError::TransportError);
  // Past int64_t there is no value to carry it in.
  EXPECT_EQ(error_of("counter", std::numeric_limits<uint64_t>::max()), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("counter", 1e300), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("counter", 5.5), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("counter", 5.0), DataProviderError::TransportError);
}

// A limit set alone used to be ignored.
TEST_F(OpcuaPluginWriteChecksTest, WriteDataChecksALimitSetAlone) {
  EXPECT_EQ(error_of("at_most", 100.5), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("at_most", -1e6), DataProviderError::TransportError);
  EXPECT_EQ(error_of("at_least", 9), DataProviderError::InvalidValue);
  EXPECT_EQ(error_of("at_least", 1000000), DataProviderError::TransportError);
}

TEST_F(OpcuaPluginTest, WriteDataMissingValue) {
  nlohmann::json body = {{"not_value", 42}};
  auto result = plugin_.write_data("tank", "level", body);
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, DataProviderError::InvalidValue);
}
#endif

// has_data gates PluginManager::get_data_provider_for_entity (and, through
// it, the gateway's `data` capability advertisement) at entity granularity -
// see discovery_handlers.cpp's prune_plugin_unserved_capabilities. It must
// track list_data's own "no entries" check exactly.
TEST_F(OpcuaPluginTest, HasDataTrueForDataBearingEntity) {
  EXPECT_TRUE(plugin_.has_data("tank"));
}

TEST_F(OpcuaPluginTest, HasDataTrueForComponentHealth) {
  // The PLC Component has no NodeMap entries, but it serves health data.
  EXPECT_TRUE(plugin_.has_data("test_runtime"));
  EXPECT_FALSE(plugin_.has_data("test_plc"));
}

TEST_F(OpcuaPluginTest, HasDataFalseForUnknownEntity) {
  EXPECT_FALSE(plugin_.has_data("nonexistent"));
}

TEST_F(OpcuaPluginTest, ReadComponentHealthWhenDisconnected) {
  auto list = plugin_.list_data("test_runtime");
  ASSERT_TRUE(list.has_value());
  EXPECT_EQ(list->content["x-medkit"]["freeze_frame_capture"], false);
  const auto & items = list->content["items"];
  ASSERT_TRUE(items.is_array());
  const std::vector<std::string> expected_ids{
      "connected",    "endpoint_url", "server_description", "mode",       "write_capable",
      "poll_count",   "error_count",  "last_error",         "node_count", "unresolved_browse_paths",
      "entity_count", "last_update",  "active_alarms"};
  EXPECT_EQ(items.size(), expected_ids.size());
  for (const auto & id : expected_ids) {
    auto it = std::find_if(items.begin(), items.end(), [&id](const nlohmann::json & item) {
      return item.value("id", "") == id;
    });
    ASSERT_NE(it, items.end()) << id;
    EXPECT_EQ((*it)["writable"], false) << id;
    EXPECT_EQ((*it)["category"], "currentData") << id;
    auto read = plugin_.read_data("test_runtime", id);
    ASSERT_TRUE(read.has_value()) << id;
    EXPECT_EQ(read->content["id"], id);
    EXPECT_EQ(read->content["writable"], false);
    EXPECT_TRUE(read->content.contains("value"));
    EXPECT_TRUE(read->content.contains("timestamp"));
  }

  auto connected = plugin_.read_data("test_runtime", "connected");
  ASSERT_TRUE(connected.has_value());
  EXPECT_EQ(connected->content["value"], false);
  auto mapped_count = plugin_.read_data("test_runtime", "node_count");
  ASSERT_TRUE(mapped_count.has_value());
  EXPECT_EQ(mapped_count->content["value"], 2);
  EXPECT_FALSE(plugin_.read_data("tank", "connected").has_value());

  auto unknown = plugin_.read_data("test_runtime", "nonexistent");
  ASSERT_FALSE(unknown.has_value());
  EXPECT_EQ(unknown.error().code, DataProviderError::ResourceNotFound);
  EXPECT_EQ(unknown.error().http_status, 404);
}

TEST_F(OpcuaPluginTest, ComponentHealthCannotBeWritten) {
  auto result = plugin_.write_data("test_runtime", "connected", nlohmann::json{{"value", true}});
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, DataProviderError::ReadOnly);
#if MEDKIT_OPCUA_READ_ONLY
  EXPECT_EQ(result.error().http_status, 501);
#else
  EXPECT_EQ(result.error().http_status, 400);
#endif
}

// -- LifecycleProvider tests --

TEST_F(OpcuaPluginTest, LifecycleStatusDoesNotAdvertiseTransitions) {
  for (const auto * id : {"test_runtime", "tank"}) {
    auto result = plugin_.get_status(id);
    ASSERT_TRUE(result.has_value()) << id;
    EXPECT_EQ(result->status, "notReady");
    EXPECT_FALSE(result->start.has_value());
    EXPECT_FALSE(result->restart.has_value());
    EXPECT_FALSE(result->force_restart.has_value());
    EXPECT_FALSE(result->shutdown.has_value());
    EXPECT_FALSE(result->force_shutdown.has_value());
    auto transition = plugin_.request_transition(id, "restart");
    ASSERT_FALSE(transition.has_value());
    EXPECT_EQ(transition.error().code, LifecycleProviderError::Unsupported);
    EXPECT_EQ(transition.error().http_status, 501);
  }
}

TEST_F(OpcuaPluginTest, LifecycleStatusRejectsUnownedEntityAndArea) {
  for (const auto * id : {"nonexistent", "test_plc"}) {
    auto result = plugin_.get_status(id);
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().code, LifecycleProviderError::EntityNotFound);
    EXPECT_EQ(result.error().http_status, 404);
  }
}

// -- OperationProvider tests --

#if MEDKIT_OPCUA_READ_ONLY
// The tree must not advertise what the box cannot do: with no writable point
// there is no set_* operation to offer, even though the map asks for one.
TEST_F(OpcuaPluginTest, ListOperationsOffersNoWriteOnAReadOnlyBuild) {
  auto result = plugin_.list_operations("tank");
  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(result->items.empty());
}
#else
TEST_F(OpcuaPluginTest, ListOperationsOnlyWritable) {
  auto result = plugin_.list_operations("tank");
  ASSERT_TRUE(result.has_value());
  // Only 'level' is writable, 'pressure' is read-only
  EXPECT_EQ(result->items.size(), 1u);
  EXPECT_EQ(result->items[0].id, "set_level");
}
#endif

TEST_F(OpcuaPluginTest, ListOperationsEntityNotFound) {
  auto result = plugin_.list_operations("nonexistent");
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, OperationProviderError::EntityNotFound);
}

// has_operations mirrors list_operations' own entity_defs() lookup so it
// gates PluginManager::get_operation_provider_for_entity at the same
// granularity list_operations already uses to 404.
TEST_F(OpcuaPluginTest, HasOperationsTrueForKnownEntityDef) {
  EXPECT_TRUE(plugin_.has_operations("tank"));
}

TEST_F(OpcuaPluginTest, HasOperationsFalseForComponentEntity) {
  // "test_runtime" has no entity_defs entry (see build_entity_defs' comment
  // on why the Component id is deliberately excluded), so it has no
  // operations even though the plugin implements OperationProvider.
  EXPECT_FALSE(plugin_.has_operations("test_runtime"));
}

TEST_F(OpcuaPluginTest, HasOperationsFalseForUnknownEntity) {
  EXPECT_FALSE(plugin_.has_operations("nonexistent"));
}

#if MEDKIT_OPCUA_READ_ONLY
// Nothing routes to the value-write branch on a read-only build, but a client
// that posts the operation id directly still has to be refused, and refused for
// the reason that is true.
TEST_F(OpcuaPluginTest, ExecuteOperationRefusedOnAReadOnlyBuild) {
  const std::vector<std::string> ops{"set_level", "set_pressure", "set_nonexistent", "acknowledge_fault",
                                     "confirm_fault"};
  const std::vector<nlohmann::json> params_list{nlohmann::json{{"value", 5.0}}, nlohmann::json{{"not_value", 42}},
                                                nlohmann::json{{"fault_code", "PLC_OVERPRESSURE"}}};
  for (const auto & op : ops) {
    for (const auto & params : params_list) {
      auto result = plugin_.execute_operation("tank", op, params);
      ASSERT_FALSE(result.has_value()) << op << " / " << params.dump();
      EXPECT_EQ(result.error().code, OperationProviderError::Rejected);
      EXPECT_EQ(result.error().http_status, 501);
      EXPECT_NE(result.error().message.find("MEDKIT_OPCUA_READ_ONLY"), std::string::npos)
          << "the refusal must name the build property, got: " << result.error().message;
    }
  }
}
#else
TEST_F(OpcuaPluginTest, ExecuteOperationMissingValue) {
  nlohmann::json params = {{"not_value", 42}};
  auto result = plugin_.execute_operation("tank", "set_level", params);
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, OperationProviderError::InvalidParameters);
}

TEST_F(OpcuaPluginTest, ExecuteOperationReadOnly) {
  nlohmann::json params = {{"value", 5.0}};
  auto result = plugin_.execute_operation("tank", "set_pressure", params);
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, OperationProviderError::Rejected);
}
#endif

// -- infer_writable: an explicit request is distinguishable from the default --

TEST(OpcuaPluginAutoBrowseConfig, InferWritableSourceRecordsTheParameterSpelling) {
  OpcuaPlugin plugin;
  nlohmann::json config;
  config["endpoint_url"] = "opc.tcp://nonexistent:4840";
  config["auto_browse"] = nlohmann::json{{"enabled", true}, {"infer_writable", true}};
  plugin.configure(config);
  EXPECT_EQ(plugin.auto_browse_config_for_test().infer_writable_source, "plugins.opcua.auto_browse.infer_writable");
}

TEST(OpcuaPluginAutoBrowseConfig, InferWritableSourceStaysEmptyWhenTheParameterIsAbsent) {
  OpcuaPlugin plugin;
  nlohmann::json config;
  config["endpoint_url"] = "opc.tcp://nonexistent:4840";
  config["auto_browse"] = nlohmann::json{{"enabled", true}};
  plugin.configure(config);
  // Enabled, and infer_writable still defaults to true - but nobody asked, so a
  // read-only build has nothing to warn about.
  EXPECT_TRUE(plugin.auto_browse_config_for_test().enabled);
  EXPECT_TRUE(plugin.auto_browse_config_for_test().infer_writable);
  EXPECT_TRUE(plugin.auto_browse_config_for_test().infer_writable_source.empty());
}

// A read-only guard beside a curated node map (auto_browse: false) must not
// turn the walk on: only "enabled" or a walk knob does.
TEST(OpcuaPluginAutoBrowseConfig, InferWritableAloneKeepsTheWalkOff) {
  OpcuaPlugin plugin;
  nlohmann::json config;
  config["endpoint_url"] = "opc.tcp://nonexistent:4840";
  config["auto_browse"] = nlohmann::json{{"infer_writable", false}};
  plugin.configure(config);
  EXPECT_FALSE(plugin.auto_browse_config_for_test().enabled);
  EXPECT_FALSE(plugin.auto_browse_config_for_test().infer_writable);
}

TEST(OpcuaPluginAutoBrowseConfig, WalkKnobWithoutEnabledTurnsTheWalkOn) {
  OpcuaPlugin plugin;
  nlohmann::json config;
  config["endpoint_url"] = "opc.tcp://nonexistent:4840";
  config["auto_browse"] = nlohmann::json{{"max_depth", 4}};
  plugin.configure(config);
  EXPECT_TRUE(plugin.auto_browse_config_for_test().enabled);
}

// -- Condition operations (acknowledge / confirm) per build variant --------
//
// Acknowledging an alarm changes condition state on the controller, so a
// read-only build neither offers nor performs it. An entity with an
// event_alarms source is the only one those operations are ever offered on.

class OpcuaPluginEventAlarmsTest : public ::testing::Test {
 protected:
  void SetUp() override {
    yaml_path_ = "/tmp/test_opcua_plugin_event_alarms_nodemap.yaml";
    std::ofstream f(yaml_path_);
    f << R"(
area_id: test_plc
component_id: test_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
event_alarms:
  - alarm_source: "ns=2;s=Alarms.Overpressure"
    entity_id: tank
    fault_code: PLC_OVERPRESSURE
)";
    f.close();

    nlohmann::json config;
    config["node_map_path"] = yaml_path_;
    config["endpoint_url"] = "opc.tcp://nonexistent:4840";
    plugin_.configure(config);
    ctx_.entities["tank"] = {SovdEntityType::APP, "tank", "/test_plc", "/test_plc/test_runtime/tank"};
    plugin_.set_context(ctx_);
  }

  std::string yaml_path_;
  OpcuaPlugin plugin_;
  FakePluginContext ctx_;
};

TEST_F(OpcuaPluginEventAlarmsTest, ConditionOperationsOfferedOnlyWhenTheBuildCanPerformThem) {
  auto result = plugin_.list_operations("tank");
  ASSERT_TRUE(result.has_value());
  std::vector<std::string> ids;
  for (const auto & item : result->items) {
    ids.push_back(item.id);
  }
  const bool has_ack = std::find(ids.begin(), ids.end(), "acknowledge_fault") != ids.end();
  const bool has_confirm = std::find(ids.begin(), ids.end(), "confirm_fault") != ids.end();
#if MEDKIT_OPCUA_READ_ONLY
  EXPECT_FALSE(has_ack) << "a read-only build must not advertise an alarm acknowledge";
  EXPECT_FALSE(has_confirm) << "a read-only build must not advertise an alarm confirm";
#else
  EXPECT_TRUE(has_ack);
  EXPECT_TRUE(has_confirm);
#endif
}

#if MEDKIT_OPCUA_READ_ONLY
TEST_F(OpcuaPluginEventAlarmsTest, ConditionOperationsRefusedOnAReadOnlyBuild) {
  for (const auto & op : {std::string("acknowledge_fault"), std::string("confirm_fault")}) {
    auto result = plugin_.execute_operation("tank", op, nlohmann::json{{"fault_code", "PLC_OVERPRESSURE"}});
    ASSERT_FALSE(result.has_value()) << op;
    EXPECT_EQ(result.error().code, OperationProviderError::Rejected);
    EXPECT_EQ(result.error().http_status, 501);
    EXPECT_NE(result.error().message.find("MEDKIT_OPCUA_READ_ONLY"), std::string::npos)
        << "the refusal must name the build property, got: " << result.error().message;
  }
}
#endif

// -- auto_alarms fallback entity: has data/operations fitness + introspect
// -- capability registration --
//
// build_entity_defs() gives the auto_alarms fallback entity ("<component>_
// alarms") an entity_defs entry purely to host faults (has_faults=true) -
// it owns no NodeMap entries. Before this fix introspect() unconditionally
// registered x-plc-data for every entity_defs entry, so this fallback
// entity advertised x-plc-data (and, via the plugin-wide DataProvider, the
// base SOVD `data` capability) despite list_data 404ing on it.

class OpcuaPluginAlarmsFitnessTest : public ::testing::Test {
 protected:
  void SetUp() override {
    yaml_path_ = "/tmp/test_opcua_plugin_alarms_fitness_nodemap.yaml";
    std::ofstream f(yaml_path_);
    f << R"(
area_id: test_plc
component_id: test_runtime
auto_alarms:
  enabled: true
  source_node_id: "ns=2;i=999"
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    display_name: Tank Level
    data_type: float
    writable: false
)";
    f.close();

    nlohmann::json config;
    config["node_map_path"] = yaml_path_;
    config["endpoint_url"] = "opc.tcp://nonexistent:4840";
    plugin_.configure(config);
    plugin_.set_context(ctx_);
  }

  std::string yaml_path_;
  OpcuaPlugin plugin_;
  FakePluginContext ctx_;
  // "<component_id>_alarms" per NodeMap::finalize_auto_alarms_overlay's
  // default when auto_alarms.entity_id is not set explicitly.
  static constexpr const char * kAlarmsEntityId = "test_runtime_alarms";
};

TEST_F(OpcuaPluginAlarmsFitnessTest, HasDataFalseForAlarmsFallbackEntity) {
  EXPECT_FALSE(plugin_.has_data(kAlarmsEntityId));
}

TEST_F(OpcuaPluginAlarmsFitnessTest, HasOperationsTrueForAlarmsFallbackEntity) {
  // The fallback entity DOES have an entity_defs entry (it exists purely to
  // host faults), so list_operations succeeds (with an empty or
  // ack/confirm-only list) rather than 404ing - unlike the Component, whose
  // id never appears in entity_defs() at all.
  EXPECT_TRUE(plugin_.has_operations(kAlarmsEntityId));
}

TEST_F(OpcuaPluginAlarmsFitnessTest, IntrospectSkipsXPlcDataForAlarmsFallbackEntity) {
  auto result = plugin_.introspect({});

  bool alarms_got_x_plc_data = false;
  bool tank_got_x_plc_data = false;
  for (const auto & [entity_id, capability] : ctx_.registered_entity_capabilities) {
    if (capability != "x-plc-data") {
      continue;
    }
    if (entity_id == kAlarmsEntityId) {
      alarms_got_x_plc_data = true;
    }
    if (entity_id == "tank") {
      tank_got_x_plc_data = true;
    }
  }
  EXPECT_FALSE(alarms_got_x_plc_data) << "auto_alarms fallback entity has no data points - "
                                         "x-plc-data must not be registered for it";
  EXPECT_TRUE(tank_got_x_plc_data) << "data-bearing entities must keep x-plc-data";
}

// -- Route tests --

namespace {

// Calls the plugin's GET route under components/ for ``component_id`` and
// returns what the handler sent.
StubResponse get_component_status(OpcuaPlugin & plugin, const std::string & component_id) {
  StubResponse recorded;
  const auto routes = plugin.get_routes();
  const auto route = std::find_if(routes.begin(), routes.end(), [](const GatewayPlugin::PluginRoute & r) {
    return r.method == "GET" && r.pattern.rfind("components/", 0) == 0;
  });
  if (route == routes.end()) {
    ADD_FAILURE() << "the plugin registers no GET route under components/";
    return recorded;
  }
  // The handler reads capture group 1 only.
  StubRequest request{{"", component_id}};
  PluginRequest req(&request);
  PluginResponse res(&recorded);
  route->handler(req, res);
  return recorded;
}

}  // namespace

// The status route describes this plugin's own OPC UA session: its endpoint,
// its mode and whether it is connected. In a gateway that loads several
// plugins, other components share the entity tree, and that session says
// nothing about them. So the route serves the plugin's own component and
// answers any other one with the 404 the data route gives an entity with no
// mapped points. The own component is asked on the same plugin first, which
// shows that this harness does record a served status.
TEST_F(OpcuaPluginTest, StatusRouteServesOnlyThePluginsOwnComponent) {
  ctx_.entities["other_device"] = {SovdEntityType::COMPONENT, "other_device", "/other_area",
                                   "/other_area/other_device"};

  const StubResponse own = get_component_status(plugin_, "test_runtime");
  ASSERT_EQ(own.status, 200) << own.body.dump();
  EXPECT_EQ(own.body.value("component_id", ""), "test_runtime");
  ASSERT_TRUE(own.body.contains("connected")) << "the plugin's own component must report link state";
  EXPECT_FALSE(own.body["connected"].get<bool>()) << "the fixture endpoint never connects";

  auto health = plugin_.list_data("test_runtime");
  ASSERT_TRUE(health.has_value());
  const auto & items = health->content["items"];
  EXPECT_EQ(own.body.size(), items.size() + 1);
  for (const auto & item : items) {
    EXPECT_TRUE(own.body.contains(item["id"].get<std::string>()));
  }

  const StubResponse other = get_component_status(plugin_, "other_device");
  EXPECT_EQ(other.status, 404) << "a component the plugin does not own was answered with " << other.body.dump();
  EXPECT_EQ(other.error_code, ERR_RESOURCE_NOT_FOUND);
  EXPECT_FALSE(other.body.contains("endpoint_url")) << "the plugin's session must not be reported under another id";
}

// -- FaultProvider tests --

TEST_F(OpcuaPluginTest, ListFaultsEmpty) {
  auto result = plugin_.list_faults("tank");
  ASSERT_TRUE(result.has_value());
  ASSERT_TRUE(result->content.contains("items"));
  EXPECT_TRUE(result->content["items"].empty());
}

TEST_F(OpcuaPluginTest, ListFaultsWithData) {
  ctx_.all_faults = {{"faults", {{{"fault_code", "PLC_LOW_LEVEL"}, {"source_id", "tank"}, {"severity", 2}}}}};
  auto result = plugin_.list_faults("tank");
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content["items"].size(), 1u);
  EXPECT_EQ(result->content["items"][0]["code"], "PLC_LOW_LEVEL");
}

TEST_F(OpcuaPluginTest, ListFaultsPassesThroughOccurrenceData) {
  // The entity-scoped route must not drop the occurrence fields the fault
  // manager provides - clients rendered "time unknown" when the serializer
  // projected only {code, severity, description, status, source_id}.
  ctx_.all_faults = {{"faults",
                      {{{"fault_code", "PLC_LOW_LEVEL"},
                        {"source_id", "tank"},
                        {"severity", 2},
                        {"severity_label", "ERROR"},
                        {"status", "CONFIRMED"},
                        {"first_occurred", 100.5},
                        {"last_occurred", 200.25},
                        {"occurrence_count", 7},
                        {"reporting_sources", {"tank"}}}}}};
  auto result = plugin_.list_faults("tank");
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->content["items"].size(), 1u);
  const auto & item = result->content["items"][0];
  EXPECT_EQ(item["code"], "PLC_LOW_LEVEL");
  EXPECT_EQ(item["first_occurred"], 100.5);
  EXPECT_EQ(item["last_occurred"], 200.25);
  EXPECT_EQ(item["occurrence_count"], 7);
  EXPECT_EQ(item["severity_label"], "ERROR");
  EXPECT_EQ(item["reporting_sources"][0], "tank");
  EXPECT_EQ(item["source_id"], "tank");
}

TEST_F(OpcuaPluginTest, ListFaultsDerivesSourceIdFromReportingSources) {
  // Fault-manager records carry reporting_sources, not source_id; the item's
  // source_id must fall back to the first reporting source instead of "".
  ctx_.all_faults = {
      {"faults", {{{"fault_code", "PLC_LOW_LEVEL"}, {"severity", 2}, {"reporting_sources", {"tank", "other"}}}}}};
  auto result = plugin_.list_faults("tank");
  ASSERT_TRUE(result.has_value());
  ASSERT_EQ(result->content["items"].size(), 1u);
  EXPECT_EQ(result->content["items"][0]["source_id"], "tank");
}

TEST_F(OpcuaPluginTest, GetFaultNotFound) {
  auto result = plugin_.get_fault("tank", "NONEXISTENT");
  EXPECT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, FaultProviderError::FaultNotFound);
}

TEST_F(OpcuaPluginTest, GetFaultFound) {
  // Regression pin for the shape contract: list_entity_faults yields a bare
  // array of fault objects scoped to the entity, not a {"faults": [...]}
  // object. get_fault must locate the matching fault in that bare array.
  ctx_.all_faults = {{"faults", {{{"fault_code", "PLC_LOW_LEVEL"}, {"source_id", "tank"}, {"severity", 2}}}}};
  auto result = plugin_.get_fault("tank", "PLC_LOW_LEVEL");
  ASSERT_TRUE(result.has_value());
  ASSERT_TRUE(result->content.contains("fault_code"));
  EXPECT_EQ(result->content["fault_code"], "PLC_LOW_LEVEL");
}

// A fault code is half of a record's identity, so a detail read on entity A must
// not serve entity B's record of the same code. What keeps them apart is the
// entity-scoped list this scan runs over, not a comparison inside the scan, and
// that is what this pins: two owners of one code, and only the addressed
// entity's record comes back.
TEST_F(OpcuaPluginTest, GetFaultServesOnlyTheAddressedEntitysRecordOfASharedCode) {
  ctx_.all_faults = {{"faults",
                      {{{"fault_code", "SHARED_CODE"}, {"source_id", "other_tank"}, {"severity", 2}},
                       {{"fault_code", "SHARED_CODE"}, {"source_id", "tank"}, {"severity", 3}}}}};

  auto result = plugin_.get_fault("tank", "SHARED_CODE");

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->content.value("source_id", ""), "tank") << "served another owner's record of the same code";
  EXPECT_EQ(result->content.value("severity", 0), 3);

  auto other = plugin_.get_fault("other_tank", "SHARED_CODE");
  ASSERT_TRUE(other.has_value());
  EXPECT_EQ(other->content.value("source_id", ""), "other_tank");
}

// -- configure() validation (issue #481) --

TEST(OpcuaPluginConfigureTest, ThrowsOnInvalidNodeMap) {
  // A node map that fails validation (here a duplicate fault_code) must make
  // configure() throw so PluginManager disables the plugin instead of starting
  // the poller against a map whose global fault-code uniqueness was rejected.
  std::string path = "/tmp/test_opcua_plugin_invalid_nodemap.yaml";
  std::ofstream f(path);
  f << R"(
area_id: test
component_id: test
nodes:
  - node_id: "ns=1;i=1"
    entity_id: ent_a
    data_name: a
    alarm:
      fault_code: DUP_CODE
      threshold: 1.0
  - node_id: "ns=1;i=2"
    entity_id: ent_b
    data_name: b
    alarm:
      fault_code: DUP_CODE
      threshold: 2.0
)";
  f.close();

  OpcuaPlugin plugin;
  nlohmann::json config;
  config["node_map_path"] = path;
  config["endpoint_url"] = "opc.tcp://nonexistent:4840";
  EXPECT_THROW(plugin.configure(config), std::runtime_error);
}

// Issue #389: condition-replay strategy parsing (used by the poller's
// reconnect / restart active-condition replay).
TEST(ConditionReplayStrategyParse, KnownValues) {
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("method"), ConditionReplayStrategy::Method);
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("read"), ConditionReplayStrategy::Read);
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("read_fallback"), ConditionReplayStrategy::Read);
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("off"), ConditionReplayStrategy::Off);
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("auto"), ConditionReplayStrategy::Auto);
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("AUTO"), ConditionReplayStrategy::Auto);
  // Unknown -> safe default (Auto: method with read fallback).
  EXPECT_EQ(OpcuaPoller::parse_replay_strategy("bogus"), ConditionReplayStrategy::Auto);
}

// -- Issue #479/#478: read-replay reconcile must not falsely clear faults -----

TEST(ReconcileShouldClearCondition, ClearsActiveConditionAbsentFromSuccessfulScan) {
  // An active condition that the (successful) scan did not observe is gone -
  // but only when its source is positively known to model condition nodes.
  std::set<std::string> seen;                      // condition not seen this scan
  std::set<std::string> failed_sources;            // its source scanned fine
  std::set<std::string> modeled_sources{"src-1"};  // source exposes condition nodes
  EXPECT_TRUE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Confirmed, "cond-1", "src-1", seen, failed_sources,
                                                  modeled_sources));
  EXPECT_TRUE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Healed, "cond-1", "src-1", seen, failed_sources,
                                                  modeled_sources));
}

TEST(ReconcileShouldClearCondition, KeepsConditionStillSeen) {
  std::set<std::string> seen{"cond-1"};
  std::set<std::string> failed_sources;
  std::set<std::string> modeled_sources{"src-1"};
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Confirmed, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
}

TEST(ReconcileShouldClearCondition, SkipsClearWhenSourceScanFailed) {
  // The false-clear guard: source scan failed (browse error / disconnect),
  // so the condition's absence from ``seen`` must NOT clear it.
  std::set<std::string> seen;                     // not observed...
  std::set<std::string> failed_sources{"src-1"};  // ...because its source failed
  std::set<std::string> modeled_sources{"src-1"};
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Confirmed, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Healed, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
}

// Issue #496: comms-lost debounce gate.
TEST(CommsLostShouldRaise, RaisesAfterDebounceElapsed) {
  const auto t0 = std::chrono::steady_clock::time_point{};
  const auto debounce = std::chrono::milliseconds(5000);
  // Continuously down for the full window -> raise.
  EXPECT_TRUE(OpcuaPoller::comms_lost_should_raise(/*enabled=*/true, /*already_raised=*/false, t0,
                                                   t0 + std::chrono::milliseconds(5000), debounce));
  EXPECT_TRUE(OpcuaPoller::comms_lost_should_raise(true, false, t0, t0 + std::chrono::seconds(9), debounce));
}

TEST(CommsLostShouldRaise, HoldsDuringDebounceWindow) {
  const auto t0 = std::chrono::steady_clock::time_point{};
  const auto debounce = std::chrono::milliseconds(5000);
  // A blip shorter than the window must not raise.
  EXPECT_FALSE(OpcuaPoller::comms_lost_should_raise(true, false, t0, t0 + std::chrono::milliseconds(4999), debounce));
}

TEST(CommsLostShouldRaise, IdempotentAndDisabled) {
  const auto t0 = std::chrono::steady_clock::time_point{};
  const auto debounce = std::chrono::milliseconds(5000);
  const auto late = t0 + std::chrono::seconds(30);
  // Already raised -> do not raise again (one-shot).
  EXPECT_FALSE(OpcuaPoller::comms_lost_should_raise(true, /*already_raised=*/true, t0, late, debounce));
  // Disabled -> never raise.
  EXPECT_FALSE(OpcuaPoller::comms_lost_should_raise(/*enabled=*/false, false, t0, late, debounce));
}

// ---------------------------------------------------------------------------
// Endpoint rediscovery while disconnected (config-less discovery)
// ---------------------------------------------------------------------------

namespace {

// Fake port scanner backed by a set of open "ip:port" hosts.
PortScanFn fake_scan(std::set<std::string> open) {
  return [open = std::move(open)](const std::string & ip, uint16_t port, int) {
    return open.count(ip + ":" + std::to_string(port)) > 0;
  };
}

// Fake GetEndpoints identify keyed by connect URL. Anything else is unreachable.
IdentifyFn fake_identify(std::map<std::string, IdentifyResult> table) {
  return [table = std::move(table)](const std::string & url, int) -> IdentifyResult {
    const auto it = table.find(url);
    if (it != table.end()) {
      return it->second;
    }
    IdentifyResult r;
    r.error = "unreachable";
    return r;
  };
}

IdentifyResult plc_identity() {
  IdentifyResult r;
  r.ok = true;
  r.advertised_url = "opc.tcp://192.168.1.10:4840";
  r.application_uri = "urn:SIMATIC.S7-1500.OPC-UA.Application:Software PLC_1";
  r.product_uri = "https://www.siemens.com/s7-1500";
  r.application_name = "SIMATIC.S7-1500";
  r.application_type = 0;  // Server
  r.security_policies = {{"None", 1}};
  r.anonymous_none_available = true;
  return r;
}

OpcuaDiscoveryConfig rescan_cfg() {
  OpcuaDiscoveryConfig cfg;
  cfg.enabled = true;
  cfg.subnets = {"192.168.1.0/24"};  // explicit, so no local-interface derivation
  cfg.ports = {4840};
  return cfg;
}

// Discards log output. The tests assert on the selected endpoint, not the text.
const std::function<void(const std::string &)> kSilent = [](const std::string &) {};

// Silent reporter: no repeat-suppression memory, so every pass reports in full
// (into the void). Tests that assert on the log build their own.
OpcuaPlugin::DiscoveryReporter silent_reporter() {
  OpcuaPlugin::DiscoveryReporter reporter;
  reporter.info = kSilent;
  reporter.warn = kSilent;
  return reporter;
}

}  // namespace

TEST(DiscoverEndpoint, ScanBeforeThePlcIsUpSelectsNothingAndALaterRescanAdoptsIt) {
  // The field race: the gateway scans 2 s after start while the PLC is still
  // booting. Nothing answers, so nothing is selected and the caller keeps the
  // default endpoint.
  const auto empty_pass = OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, fake_scan({}),
                                                         fake_identify({}), silent_reporter());
  EXPECT_FALSE(empty_pass.has_value());

  // The PLC finishes booting. The same call with the same config now finds it,
  // which is what the reconnect arm applies to the next connect attempt.
  const auto later_pass = OpcuaPlugin::discover_endpoint(
      rescan_cfg(), /*endpoint_configured=*/false, fake_scan({"192.168.1.10:4840"}),
      fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}), silent_reporter());
  ASSERT_TRUE(later_pass.has_value());
  EXPECT_EQ(*later_pass, "opc.tcp://192.168.1.10:4840");
}

TEST(DiscoverEndpoint, AnExplicitEndpointIsNeverRescanned) {
  // Positive control: the very scan that DOES find a server above finds the
  // same server here, and is still refused because the operator pinned an
  // endpoint. Discovery must not open a second session on a polled PLC.
  const auto chosen = OpcuaPlugin::discover_endpoint(
      rescan_cfg(), /*endpoint_configured=*/true, fake_scan({"192.168.1.10:4840"}),
      fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}), silent_reporter());
  EXPECT_FALSE(chosen.has_value());
}

TEST(DiscoverEndpoint, DisabledDiscoveryScansNothing) {
  OpcuaDiscoveryConfig cfg = rescan_cfg();
  cfg.enabled = false;
  bool scanned = false;
  auto counting_scan = [&scanned](const std::string &, uint16_t, int) {
    scanned = true;
    return true;
  };
  const auto chosen = OpcuaPlugin::discover_endpoint(cfg, /*endpoint_configured=*/false, counting_scan,
                                                     fake_identify({}), silent_reporter());
  EXPECT_FALSE(chosen.has_value());
  EXPECT_FALSE(scanned) << "a disabled discovery must not touch the network";
}

// ---------------------------------------------------------------------------
// The binding file: what a restarted process reads its constraint from
// ---------------------------------------------------------------------------

namespace {

// A directory of this process's own, so two worktrees running the suite at once
// do not delete each other's fixtures.
class ScopedBindingDir {
 public:
  ScopedBindingDir() {
    std::string pattern = (std::filesystem::temp_directory_path() / "medkit_opcua_binding_XXXXXX").string();
    std::vector<char> buffer(pattern.begin(), pattern.end());
    buffer.push_back('\0');
    const char * made = mkdtemp(buffer.data());
    if (made == nullptr) {
      throw std::runtime_error("mkdtemp(" + pattern + ") failed: " + std::strerror(errno));
    }
    dir_ = std::filesystem::path(made);
  }
  ~ScopedBindingDir() {
    std::error_code ec;
    std::filesystem::remove_all(dir_, ec);
  }
  ScopedBindingDir(const ScopedBindingDir &) = delete;
  ScopedBindingDir & operator=(const ScopedBindingDir &) = delete;
  ScopedBindingDir(ScopedBindingDir &&) = delete;
  ScopedBindingDir & operator=(ScopedBindingDir &&) = delete;

  std::string file(const std::string & name) const {
    return (dir_ / name).string();
  }
  const std::filesystem::path & dir() const {
    return dir_;
  }

 private:
  std::filesystem::path dir_;
};

void write_file(const std::string & path, const std::string & contents) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << "cannot open " << path;
  out << contents;
  ASSERT_TRUE(out.good()) << "write to " << path << " failed";
}

}  // namespace

TEST(PersistedBinding, AUriWrittenIsTheUriReadBack) {
  ScopedBindingDir tmp;
  const std::string path = tmp.file("nested/binding");
  const std::string uri = "urn:siemens:s7-1500:line-a";

  // The parent directory does not exist yet: the write makes it, which is what
  // the state directory of a container that mounts one needs.
  EXPECT_EQ(OpcuaPlugin::write_persisted_binding(path, uri), "");
  EXPECT_TRUE(std::filesystem::exists(path));
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(path), uri);

  // The temporary the atomic write goes through does not survive it, so a
  // later reader cannot find a half-written binding lying beside the real one.
  EXPECT_FALSE(std::filesystem::exists(path + ".tmp"));

  // A second binding replaces the first, and the file still holds one line.
  const std::string other = "urn:beckhoff:cx5140:line-b";
  EXPECT_EQ(OpcuaPlugin::write_persisted_binding(path, other), "");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(path), other);
  std::ifstream in(path);
  std::string first;
  std::getline(in, first);
  EXPECT_EQ(first, other);
  EXPECT_FALSE(std::getline(in, first)) << "the binding file carries more than the URI";
}

TEST(PersistedBinding, NothingToKeepAndNowhereToKeepIt) {
  ScopedBindingDir tmp;

  // Persistence disabled: nothing is written and nothing is read.
  EXPECT_EQ(OpcuaPlugin::write_persisted_binding("", "urn:siemens:s7-1500:line-a"), "");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(""), "");

  // A server with no ApplicationUri has no binding to keep.
  const std::string path = tmp.file("binding");
  EXPECT_EQ(OpcuaPlugin::write_persisted_binding(path, ""), "");
  EXPECT_FALSE(std::filesystem::exists(path));

  // Never written: a process starting here has never been bound.
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(tmp.file("absent")), "");

  const std::string uri = "urn:siemens:s7-1500:line-a";

  // Written by hand with nothing on the first line.
  const std::string blank = tmp.file("blank");
  write_file(blank, "   \n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(blank), "")
      << "a blank line was read as a binding, which constrains the plugin to a server named by nothing";

  // Written by hand with the URI and a trailing newline and spaces.
  const std::string padded = tmp.file("padded");
  write_file(padded, "  " + uri + "  \n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(padded), uri);

  // An editor that writes CRLF.
  const std::string crlf = tmp.file("crlf");
  write_file(crlf, uri + "\r\n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(crlf), uri) << "the carriage return stayed in the URI";

  // An editor that writes a UTF-8 BOM. It is invisible in a log, so a binding
  // carrying one shows the refusal as two identical URIs.
  const std::string bom = tmp.file("bom");
  write_file(bom, std::string("\xEF\xBB\xBF") + uri + "\n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(bom), uri) << "the byte-order mark stayed in the URI";

  // Anything after the first line is not part of the binding.
  const std::string extra = tmp.file("extra");
  write_file(extra, uri + "\nurn:test:ignored\n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(extra), uri);

  // A file holding something that is not an ApplicationUri.
  const std::string nul = tmp.file("nul");
  write_file(nul, std::string("urn:test:\0plc", 13) + "\n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(nul), "") << "a NUL byte was read as part of a binding";
  const std::string control = tmp.file("control");
  write_file(control, "urn:test:\x01plc\n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(control), "") << "a control character was read as part of a binding";
  const std::string del = tmp.file("del");
  write_file(del, "urn:test:\x7Fplc\n");
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(del), "") << "DEL was read as part of a binding";

  // A URI that would read back truncated is refused at the write, whichever
  // line break it carries.
  const std::string split = tmp.file("split");
  EXPECT_NE(OpcuaPlugin::write_persisted_binding(split, "urn:test:a\nurn:test:b"), "");
  EXPECT_FALSE(std::filesystem::exists(split));
  const std::string split_cr = tmp.file("split_cr");
  EXPECT_NE(OpcuaPlugin::write_persisted_binding(split_cr, "urn:test:a\rurn:test:b"), "");
  EXPECT_FALSE(std::filesystem::exists(split_cr));
}

TEST(PersistedBinding, AParentThatCannotHoldTheFileIsReportedAndNotThrown) {
  ScopedBindingDir tmp;
  // A regular FILE where the parent directory has to be: create_directories
  // fails with ENOTDIR for every user, root included, so this exercises the
  // failure branch wherever the suite runs.
  const std::string parent = tmp.file("afile");
  write_file(parent, "not a directory\n");
  const std::string path = parent + "/binding";

  std::string failure;
  ASSERT_NO_THROW(failure = OpcuaPlugin::write_persisted_binding(path, "urn:siemens:s7-1500:line-a"));
  EXPECT_NE(failure, "") << "a parent that cannot hold the file was reported as a successful write";
  EXPECT_NE(failure.find(parent), std::string::npos)
      << "the failure does not name the path an operator has to fix: " << failure;
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(path), "");
}

TEST(PersistedBinding, AParentThatCannotBeLookedUpIsReportedAndNotThrown) {
  ScopedBindingDir tmp;
  // Two links naming each other: every lookup through them fails with ELOOP, for
  // root too. status() reports that as an error, where ENOTDIR reads as absent.
  const std::string loop_a = tmp.file("loop_a");
  const std::string loop_b = tmp.file("loop_b");
  std::filesystem::create_symlink(loop_b, loop_a);
  std::filesystem::create_symlink(loop_a, loop_b);
  const std::string path = loop_a + "/nested/binding";

  std::string failure;
  ASSERT_NO_THROW(failure = OpcuaPlugin::write_persisted_binding(path, "urn:siemens:s7-1500:line-a"));
  EXPECT_NE(failure, "") << "a parent that cannot be looked up was reported as a successful write";
}

TEST(PersistedBinding, ASymlinkedPathKeepsItsTarget) {
  ScopedBindingDir tmp;
  const std::string uri = "urn:siemens:s7-1500:line-a";
  std::error_code ec;

  // A file symlink: an operator points the configured path at a file they keep
  // elsewhere. Replacing the link with a plain file leaves that file stale.
  const std::string real_file = tmp.file("real_binding");
  write_file(real_file, "urn:test:stale\n");
  const std::string link = tmp.file("link_binding");
  std::filesystem::create_symlink(real_file, link, ec);
  ASSERT_FALSE(ec) << ec.message();

  EXPECT_EQ(OpcuaPlugin::write_persisted_binding(link, uri), "");
  EXPECT_TRUE(std::filesystem::is_symlink(link)) << "the symlink was replaced by a plain file";
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(real_file), uri) << "the symlink's target was not updated";
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(link), uri);

  // A file symlink whose target does not exist yet, which is the state before
  // the first bind: the target is created and the link is kept.
  const std::string absent_target = tmp.file("absent_binding");
  const std::string dangling = tmp.file("dangling_binding");
  std::filesystem::create_symlink(absent_target, dangling, ec);
  ASSERT_FALSE(ec) << ec.message();

  EXPECT_EQ(OpcuaPlugin::write_persisted_binding(dangling, uri), "");
  EXPECT_TRUE(std::filesystem::is_symlink(dangling)) << "the dangling symlink was replaced by a plain file";
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(absent_target), uri) << "the symlink's target was not created";
  EXPECT_EQ(OpcuaPlugin::read_persisted_binding(dangling), uri);
}

TEST(EffectiveRescanInterval, DefaultsWhenDiscoveryIsOnWithNoCadenceAndIsOffOtherwise) {
  OpcuaDiscoveryConfig cfg = rescan_cfg();
  // Config-less: discovery on, no interval stated -> the built-in cadence, not
  // "never rescan". This is the deployment that most needs the rescan.
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(cfg, /*endpoint_configured=*/false),
            OpcuaPlugin::kDefaultRescanIntervalS);
  // An operator-stated cadence wins.
  cfg.interval_s = 120;
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(cfg, false), 120);
  // An explicit endpoint, or discovery off, means no rescan at all.
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(cfg, /*endpoint_configured=*/true), 0);
  cfg.enabled = false;
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(cfg, false), 0);
}

TEST(EffectiveRescanInterval, ExplicitZeroKeepsDiscoveryOnAndStopsRescanning) {
  // The three states an operator can be in, all with discovery enabled and no
  // endpoint pinned.
  OpcuaDiscoveryConfig unset = rescan_cfg();  // (1) unset -> the built-in cadence
  EXPECT_FALSE(unset.interval_s.has_value());
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(unset, false), OpcuaPlugin::kDefaultRescanIntervalS);

  OpcuaDiscoveryConfig explicit_zero = rescan_cfg();  // (2) explicit 0 -> one-shot
  explicit_zero.interval_s = 0;
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(explicit_zero, false), 0)
      << "an explicit interval_s: 0 must stop the rescan, not fall back to the default";

  // (3) A negative value never reaches here: the parse warns and leaves the
  // cadence unset, so what arrives is case (1).
  std::vector<std::string> warnings;
  const auto parsed =
      parse_discovery_config(nlohmann::json{{"enabled", true}, {"interval_s", -1}}, [&warnings](const std::string & m) {
        warnings.push_back(m);
      });
  EXPECT_EQ(warnings.size(), 1u);
  EXPECT_EQ(OpcuaPlugin::effective_rescan_interval_s(parsed, false), OpcuaPlugin::kDefaultRescanIntervalS);
}

// ---------------------------------------------------------------------------
// Rescan cadence: measured from the END of the previous sweep
// ---------------------------------------------------------------------------

TEST(RescanStep, SpacesSweepsFromTheEndOfThePreviousOne) {
  // A legal /16 sweep runs for minutes. With the cadence stamped at the START,
  // the next sweep is due the instant the current one returns, so the poll
  // thread sweeps back to back and the reconnect attempt drops to one a sweep.
  const auto t0 = std::chrono::steady_clock::time_point{};
  const auto sweep_duration = std::chrono::seconds(390);  // a /16 at the defaults
  auto clock_now = t0;
  const auto now = [&clock_now]() {
    return clock_now;
  };

  int sweeps = 0;
  const auto sweep = [&sweeps, &clock_now, sweep_duration]() -> std::optional<std::string> {
    ++sweeps;
    clock_now += sweep_duration;  // the sweep blocks for its whole duration
    return std::nullopt;
  };

  auto last_end = t0;
  clock_now = t0 + std::chrono::seconds(30);
  OpcuaPlugin::rescan_step(30, now, &last_end, sweep);
  ASSERT_EQ(sweeps, 1);
  EXPECT_EQ(last_end, clock_now) << "the cadence must be stamped when the sweep finished";

  // One second after the sweep returned: not due, even though it STARTED 391 s
  // ago.
  clock_now += std::chrono::seconds(1);
  OpcuaPlugin::rescan_step(30, now, &last_end, sweep);
  EXPECT_EQ(sweeps, 1) << "a rescan ran less than one interval after the previous sweep ended";

  // A full interval after the end: due again.
  clock_now += std::chrono::seconds(29);
  OpcuaPlugin::rescan_step(30, now, &last_end, sweep);
  EXPECT_EQ(sweeps, 2);
}

TEST(RescanStep, AThrowingSweepStillStampsTheCadence) {
  // A sweep that throws still consumed its minutes. If the stamp were owed only
  // on the normal path, the next poll iteration would find the cadence due and
  // start another sweep immediately, so a server that makes the identify throw
  // would turn the poll thread into a continuous scanner.
  //
  // The rethrow here is not the poll thread surviving on its own - it has no
  // try, so an exception reaching it is std::terminate. What catches is
  // rescan_guarded, which is what the plugin's hook actually calls; this
  // function only guarantees that the stamp is taken before the exception
  // travels there.
  const auto t0 = std::chrono::steady_clock::time_point{};
  auto clock_now = t0 + std::chrono::seconds(30);
  const auto now = [&clock_now]() {
    return clock_now;
  };
  int sweeps = 0;
  const auto throwing_sweep = [&sweeps, &clock_now]() -> std::optional<std::string> {
    ++sweeps;
    clock_now += std::chrono::seconds(120);
    throw std::runtime_error("identify blew up mid-sweep");
  };

  auto last_end = t0;
  EXPECT_THROW(OpcuaPlugin::rescan_step(30, now, &last_end, throwing_sweep), std::runtime_error);
  EXPECT_EQ(sweeps, 1);
  EXPECT_EQ(last_end, clock_now) << "a sweep that threw still has to stamp the cadence";

  // Inside the interval after that failed sweep: not due, so no second sweep.
  clock_now += std::chrono::seconds(29);
  EXPECT_NO_THROW(OpcuaPlugin::rescan_step(30, now, &last_end, throwing_sweep));
  EXPECT_EQ(sweeps, 1) << "a failed sweep let the next one start inside the interval";

  // Positive control: one full interval later it is due again (and throws again).
  clock_now += std::chrono::seconds(1);
  EXPECT_THROW(OpcuaPlugin::rescan_step(30, now, &last_end, throwing_sweep), std::runtime_error);
  EXPECT_EQ(sweeps, 2);
}

TEST(RescanGuarded, AThrowingSweepEndsAsNoEndpoint) {
  // What the poll thread runs. The poll thread has no try of its own, so an
  // exception reaching it is std::terminate for the whole gateway - a
  // std::system_error from a thread the parallel scan cannot create, or a
  // bad_alloc on a wide target list. A sweep that failed is a sweep that found
  // nothing.
  const auto t0 = std::chrono::steady_clock::time_point{};
  auto clock_now = t0 + std::chrono::seconds(30);
  const auto now = [&clock_now]() {
    return clock_now;
  };
  auto last_end = t0;
  const auto std_throw = [&clock_now]() -> std::optional<std::string> {
    clock_now += std::chrono::seconds(120);
    throw std::system_error(std::make_error_code(std::errc::resource_unavailable_try_again),
                            "Resource temporarily unavailable");
  };
  std::optional<std::string> chosen;
  ASSERT_NO_THROW(chosen = OpcuaPlugin::rescan_guarded(30, now, &last_end, std_throw));
  EXPECT_FALSE(chosen.has_value()) << "a failed sweep must not name an endpoint";
  EXPECT_EQ(last_end, clock_now) << "the cadence stamp is owed even when the sweep threw";

  // Anything at all, std::exception or otherwise: open62541 and the identify
  // path are C libraries wrapped by C++, and a non-standard throw is still a
  // terminate without the catch-all.
  clock_now += std::chrono::seconds(30);
  const auto alien_throw = []() -> std::optional<std::string> {
    throw 42;
  };
  ASSERT_NO_THROW(chosen = OpcuaPlugin::rescan_guarded(30, now, &last_end, alien_throw));
  EXPECT_FALSE(chosen.has_value());

  // Positive control on the same harness: a sweep that works still hands its
  // endpoint through, so the guard is not swallowing the normal path.
  clock_now += std::chrono::seconds(30);
  const auto good_sweep = []() -> std::optional<std::string> {
    return std::string("opc.tcp://192.168.1.10:4840");
  };
  chosen = OpcuaPlugin::rescan_guarded(30, now, &last_end, good_sweep);
  ASSERT_TRUE(chosen.has_value());
  EXPECT_EQ(*chosen, "opc.tcp://192.168.1.10:4840");
}

TEST(RescanStep, DoesNothingWithoutACadence) {
  const auto t0 = std::chrono::steady_clock::time_point{};
  auto last_end = t0;
  int sweeps = 0;
  const auto now = [t0]() {
    return t0 + std::chrono::hours(1);
  };
  const auto sweep = [&sweeps]() -> std::optional<std::string> {
    ++sweeps;
    return std::string("opc.tcp://192.168.1.10:4840");
  };
  // 0 is the operator's "do not re-scan" (and also discovery off / endpoint
  // pinned, both of which effective_rescan_interval_s maps to 0).
  EXPECT_FALSE(OpcuaPlugin::rescan_step(0, now, &last_end, sweep).has_value());
  EXPECT_EQ(sweeps, 0);
  // Positive control on the same harness: with a cadence the very same call
  // sweeps and hands the endpoint back.
  const auto adopted = OpcuaPlugin::rescan_step(30, now, &last_end, sweep);
  ASSERT_TRUE(adopted.has_value());
  EXPECT_EQ(*adopted, "opc.tcp://192.168.1.10:4840");
  EXPECT_EQ(sweeps, 1);
}

// ---------------------------------------------------------------------------
// Reconnect backoff ceiling while the reconnect arm also rescans
// ---------------------------------------------------------------------------

TEST(EffectiveMaxReconnectWait, CapsTheBackoffAtTheRescanCadence) {
  using namespace std::chrono_literals;
  // No rescan: the plain 60 s ceiling.
  EXPECT_EQ(OpcuaPlugin::effective_max_reconnect_wait(5000ms, 60000ms, /*rescan_interval_s=*/0), 60000ms);
  // Rescanning every 30 s: an uncapped backoff would make the real adoption
  // cadence max(30 s, 60 s), not the documented 30 s.
  EXPECT_EQ(OpcuaPlugin::effective_max_reconnect_wait(5000ms, 60000ms, 30), 30000ms);
  // A cadence longer than the ceiling does not raise the ceiling.
  EXPECT_EQ(OpcuaPlugin::effective_max_reconnect_wait(5000ms, 60000ms, 900), 60000ms);
  // A cadence shorter than the configured reconnect interval does not turn the
  // backoff into a hot retry loop.
  EXPECT_EQ(OpcuaPlugin::effective_max_reconnect_wait(5000ms, 60000ms, 1), 5000ms);
}

TEST(NextReconnectWait, DoublesUpToTheCeiling) {
  using namespace std::chrono_literals;
  EXPECT_EQ(OpcuaPoller::next_reconnect_wait(5000ms, 60000ms), 10000ms);
  EXPECT_EQ(OpcuaPoller::next_reconnect_wait(40000ms, 60000ms), 60000ms);
  EXPECT_EQ(OpcuaPoller::next_reconnect_wait(60000ms, 60000ms), 60000ms);
  // Capped at a 30 s rescan cadence: the wait never exceeds it, so the rescan is
  // consulted once per cadence, which is what the cap is for.
  EXPECT_EQ(OpcuaPoller::next_reconnect_wait(20000ms, 30000ms), 30000ms);
  EXPECT_EQ(OpcuaPoller::next_reconnect_wait(30000ms, 30000ms), 30000ms);
}

TEST(SubscriptionPumpInterval, FollowsTheSubscriptionIntervalWithinThePoll) {
  using namespace std::chrono_literals;
  // The usual case: a slow poll is cut into subscription-interval steps.
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(250.0, 60000ms), 250ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(500.0, 1000ms), 500ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(99.6, 1000ms), 100ms);
  // Never longer than the poll itself.
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(5000.0, 1000ms), 1000ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(1000.0, 1000ms), 1000ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(1e300, 1000ms), 1000ms);
  // A tiny interval is floored so the poll thread does not spin.
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(1.0, 1000ms), OpcuaPoller::kMinSubscriptionPumpInterval);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(0.4, 1000ms), OpcuaPoller::kMinSubscriptionPumpInterval);
}

TEST(SubscriptionPumpInterval, BadIntervalKeepsOneIteratePerPoll) {
  using namespace std::chrono_literals;
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(0.0, 1000ms), 1000ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(-250.0, 1000ms), 1000ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(std::nan(""), 1000ms), 1000ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(std::numeric_limits<double>::infinity(), 1000ms), 1000ms);
  EXPECT_EQ(OpcuaPoller::subscription_pump_interval(-std::numeric_limits<double>::infinity(), 1000ms), 1000ms);
}

// ---------------------------------------------------------------------------
// Discovery report: quiet while the outcome does not change
// ---------------------------------------------------------------------------

TEST(DiscoverEndpoint, AnUnchangedRescanReportsAtDebugInsteadOfRepeatingItself) {
  // A secured-only site rescans for the life of the process and would otherwise
  // log the whole report - scan line, per-server line, summary and the
  // "no auto-connectable server" WARN - every interval_s.
  IdentifyResult secured = plc_identity();
  secured.anonymous_none_available = false;

  std::vector<std::string> info;
  std::vector<std::string> warn;
  std::vector<std::string> debug;
  std::string outcome;
  OpcuaPlugin::DiscoveryReporter reporter;
  reporter.info = [&info](const std::string & m) {
    info.push_back(m);
  };
  reporter.warn = [&warn](const std::string & m) {
    warn.push_back(m);
  };
  reporter.debug = [&debug](const std::string & m) {
    debug.push_back(m);
  };
  reporter.previous_outcome = &outcome;

  const auto pass = [&]() {
    return OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, fake_scan({"192.168.1.10:4840"}),
                                          fake_identify({{"opc.tcp://192.168.1.10:4840", secured}}), reporter);
  };

  EXPECT_FALSE(pass().has_value());
  const size_t first_info = info.size();
  const size_t first_warn = warn.size();
  EXPECT_GT(first_info, 0u);
  EXPECT_EQ(first_warn, 1u) << "the first pass always reports the secured-only outcome";
  EXPECT_TRUE(debug.empty());

  // Same network, same outcome: nothing new at INFO/WARN, the report goes to
  // the debug logger instead.
  EXPECT_FALSE(pass().has_value());
  EXPECT_EQ(info.size(), first_info) << "an unchanged rescan repeated its report at INFO";
  EXPECT_EQ(warn.size(), first_warn) << "an unchanged rescan repeated its WARN";
  EXPECT_EQ(debug.size(), first_info + first_warn) << "the repeated report must still be traceable at DEBUG";

  // The server opens up an anonymous endpoint: the outcome changed, so the
  // operator hears about it at INFO again.
  const auto chosen =
      OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, fake_scan({"192.168.1.10:4840"}),
                                     fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}), reporter);
  ASSERT_TRUE(chosen.has_value());
  EXPECT_GT(info.size(), first_info) << "a changed outcome must be reported at INFO";
}

TEST(DiscoverEndpoint, APredicateThatFlipsMidSweepEndsThePass) {
  // What a stop signal does to a sweep in progress. This predicate is the
  // test's own, standing in for the one the plugin passes: it flips after a
  // handful of probes, as either of the plugin's two stop signals would
  // mid-sweep. The plugin's own predicate is pinned separately, by
  // DiscoveryCancelledFor.
  std::atomic<int> probes{0};
  std::atomic<bool> stop{false};
  auto stopping_scan = [&probes, &stop](const std::string & ip, uint16_t port, int) {
    if (probes.fetch_add(1) + 1 >= 5) {
      stop.store(true);
    }
    return ip == "192.168.1.10" && port == 4840;  // the PLC IS there to be found
  };

  OpcuaDiscoveryConfig cfg = rescan_cfg();
  cfg.scan_concurrency = 1;  // sequential, so the probe count is the predicate's doing
  const auto chosen = OpcuaPlugin::discover_endpoint(cfg, /*endpoint_configured=*/false, stopping_scan,
                                                     fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}),
                                                     silent_reporter(), [&stop]() {
                                                       return stop.load();
                                                     });

  EXPECT_FALSE(chosen.has_value()) << "a cancelled pass must not hand back a partial result";
  EXPECT_LE(probes.load(), 6) << "the sweep ran on after the stop signal";

  // Positive control on the same fakes: without the predicate the very same
  // sweep visits all 254 hosts and selects the PLC.
  probes.store(0);
  stop.store(false);
  const auto uncancelled = OpcuaPlugin::discover_endpoint(
      cfg, /*endpoint_configured=*/false,
      [&probes](const std::string & ip, uint16_t port, int) {
        probes.fetch_add(1);
        return ip == "192.168.1.10" && port == 4840;
      },
      fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}), silent_reporter());
  ASSERT_TRUE(uncancelled.has_value());
  EXPECT_EQ(*uncancelled, "opc.tcp://192.168.1.10:4840");
  EXPECT_EQ(probes.load(), 254);
}

TEST(DiscoverEndpoint, TheScanIsAnnouncedBeforeTheSweepRuns) {
  // A /16 sweep runs for minutes. If the announcement waited for the report at
  // the end of the pass, start-up would log nothing while it swept and an
  // operator would read that as a hung gateway.
  std::vector<std::string> info;
  std::vector<std::string> debug;
  std::string announced_before_first_probe;
  std::string outcome;
  OpcuaPlugin::DiscoveryReporter reporter;
  reporter.info = [&info](const std::string & m) {
    info.push_back(m);
  };
  reporter.warn = kSilent;
  reporter.debug = [&debug](const std::string & m) {
    debug.push_back(m);
  };
  reporter.previous_outcome = &outcome;

  // The scan runs on the sweep's worker threads, so the probes share this lock.
  std::mutex probe_mutex;
  auto scan_recording_the_log = [&info, &announced_before_first_probe, &probe_mutex](const std::string &, uint16_t,
                                                                                     int) {
    std::lock_guard<std::mutex> lock(probe_mutex);
    if (announced_before_first_probe.empty() && !info.empty()) {
      announced_before_first_probe = info.front();
    }
    return false;
  };
  OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, scan_recording_the_log, fake_identify({}),
                                 reporter);
  EXPECT_NE(announced_before_first_probe.find("read-only active scan of"), std::string::npos)
      << "the sweep started before the operator was told anything (first INFO line: '"
      << (info.empty() ? std::string("<none>") : info.front()) << "')";

  // On a rescan the announcement drops to DEBUG: the sweep repeats every
  // interval_s for the life of the outage and must not narrate every pass.
  const size_t info_after_first = info.size();
  OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, fake_scan({}), fake_identify({}),
                                 reporter);
  EXPECT_EQ(info.size(), info_after_first) << "the rescan announced itself at INFO again";
  EXPECT_FALSE(debug.empty());
}

TEST(DiscoverEndpoint, WithNoRepeatMemoryEveryPassIsReported) {
  // Positive control for the test above: the same two identical passes with no
  // previous_outcome (the startup scan's own reporter) report in full twice, so
  // the silence above is the suppression and not a dead sink.
  std::vector<std::string> info;
  OpcuaPlugin::DiscoveryReporter reporter;
  reporter.info = [&info](const std::string & m) {
    info.push_back(m);
  };
  reporter.warn = kSilent;

  const auto pass = [&]() {
    return OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, fake_scan({"192.168.1.10:4840"}),
                                          fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}), reporter);
  };
  EXPECT_TRUE(pass().has_value());
  const size_t first = info.size();
  EXPECT_GT(first, 0u);
  EXPECT_TRUE(pass().has_value());
  EXPECT_EQ(info.size(), 2 * first);
}

// ---------------------------------------------------------------------------
// Config-less component identity across an adoption
// ---------------------------------------------------------------------------

namespace {

// The identity the plugin is serving, as the rule sees it: an id the plugin
// assigned from a read with no nameplate is a stand-in, anything else is not.
OpcuaPlugin::ComponentIdentityState serving(const std::string & current_id, bool is_placeholder = false) {
  OpcuaPlugin::ComponentIdentityState state;
  state.current_id = current_id;
  state.current_is_placeholder = is_placeholder;
  return state;
}

}  // namespace

TEST(RederivedComponentIdentity, ANameplateTakesOverFromAStandInAndFromTheDefault) {
  // The config-less race, end to end over the derivation path: the gateway
  // starts before the PLC, its start-up scan finds nothing, and the identity is
  // derived from the fallback endpoint plus an empty DeviceInfo.
  const auto startup_pass = OpcuaPlugin::discover_endpoint(rescan_cfg(), /*endpoint_configured=*/false, fake_scan({}),
                                                           fake_identify({}), silent_reporter());
  ASSERT_FALSE(startup_pass.has_value());
  const std::string fallback_endpoint = "opc.tcp://localhost:4840";  // OpcuaClientConfig's default
  const ComponentIdentity provisional = derive_component_identity(OpcuaClient::DeviceInfo{}, fallback_endpoint);
  EXPECT_EQ(provisional.id, "opcua-localhost");

  // The PLC finishes booting and the rescan adopts it.
  const auto adopted = OpcuaPlugin::discover_endpoint(
      rescan_cfg(), /*endpoint_configured=*/false, fake_scan({"192.168.1.10:4840"}),
      fake_identify({{"opc.tcp://192.168.1.10:4840", plc_identity()}}), silent_reporter());
  ASSERT_TRUE(adopted.has_value());

  OpcuaClient::DeviceInfo info;
  info.di_manufacturer = "Siemens AG";
  info.di_model = "CPU 1505SP F";
  const auto rederived =
      OpcuaPlugin::rederived_component_identity(serving(provisional.id, /*is_placeholder=*/true), info, *adopted);
  ASSERT_TRUE(rederived.has_value()) << "an adopted device with a nameplate must replace opcua-localhost";
  EXPECT_EQ(rederived->id, "siemens_ag_cpu_1505sp_f");
  EXPECT_EQ(rederived->name, "Siemens AG CPU 1505SP F");

  // The NodeMap default is not a stand-in this plugin assigned, and config-less
  // mode never serves it - the endpoint always derives an id - so the rule
  // leaves it where it is. It stays in the clear gate's id set, which is a
  // question about who reported a fault, not about renaming.
  EXPECT_FALSE(
      OpcuaPlugin::rederived_component_identity(serving(NodeMap::kDefaultComponentId), info, *adopted).has_value());
}

TEST(RederivedComponentIdentity, ANameplateDoesNotUnseatANameplate) {
  OpcuaClient::DeviceInfo info;
  info.di_manufacturer = "Siemens AG";
  info.di_model = "CPU 1505SP F";
  // Same device on a later reconnect: no rename, so no entity churn and no INFO
  // line claiming an identity change that did not happen.
  EXPECT_FALSE(
      OpcuaPlugin::rederived_component_identity(serving("siemens_ag_cpu_1505sp_f"), info, "opc.tcp://192.168.1.10:4840")
          .has_value());

  // A different device answering on the same endpoint is a question about asset
  // identity, not about a read: the served name stays put.
  OpcuaClient::DeviceInfo other;
  other.di_manufacturer = "Beckhoff";
  other.di_model = "CX5140";
  EXPECT_FALSE(OpcuaPlugin::rederived_component_identity(serving("siemens_ag_cpu_1505sp_f"), other,
                                                         "opc.tcp://192.168.1.10:4840")
                   .has_value());
}

TEST(RederivedComponentIdentity, AReadWithoutANameplateMovesOneStandInToAnother) {
  // Adoption with a nameplate-less server: the stand-in follows the endpoint,
  // because the host it names is not the host being polled any more.
  const auto host_derived = OpcuaPlugin::rederived_component_identity(
      serving("opcua-plc1", /*is_placeholder=*/true), OpcuaClient::DeviceInfo{}, "opc.tcp://192.168.1.10:4840");
  ASSERT_TRUE(host_derived.has_value());
  EXPECT_EQ(host_derived->id, "opcua-192_168_1_10");

  // The same host on a different port derives the same stand-in, so nothing
  // moves: the id is what the rule compares, not the endpoint string.
  EXPECT_FALSE(OpcuaPlugin::rederived_component_identity(serving("opcua-plc1", /*is_placeholder=*/true),
                                                         OpcuaClient::DeviceInfo{}, "opc.tcp://plc1:4841")
                   .has_value())
      << "an endpoint re-spelling that derives the same id renamed the component";
}

TEST(RederivedComponentIdentity, AnEmptyReadNeverReplacesANameplateWithTheEndpointFallback) {
  // read_device_info() answers empty or partial on the first read of a session
  // whose address space is still coming up, and the re-derivation runs on every
  // fresh session. Accepting that answer renames a device that had named itself
  // back to the endpoint stand-in, which moves the component URL and the
  // <id>_alarms entity and orphans every fault filed under the old id.
  const std::string nameplate_id = "siemens_ag_cpu_1505sp_f";
  EXPECT_FALSE(OpcuaPlugin::rederived_component_identity(serving(nameplate_id), OpcuaClient::DeviceInfo{},
                                                         "opc.tcp://192.168.1.10:4840")
                   .has_value())
      << "an empty read renamed a nameplate-derived component to the endpoint fallback";

  // A partial read - the DI nameplate answered, BuildInfo did not, or the other
  // way round - is a nameplate, so it takes over from a stand-in.
  OpcuaClient::DeviceInfo partial;
  partial.product_name = "CPU 1505SP F";
  const auto from_partial = OpcuaPlugin::rederived_component_identity(
      serving("opcua-localhost", /*is_placeholder=*/true), partial, "opc.tcp://192.168.1.10:4840");
  ASSERT_TRUE(from_partial.has_value());
  EXPECT_EQ(from_partial->id, "cpu_1505sp_f");
}

TEST(ComponentIdentityShape, ANameplateReadIsWhatSettlesASession) {
  // The rename rule turns on membership in the plugin's list of stand-in ids,
  // not on the shape of a string. What a read produced is the other input.
  EXPECT_FALSE(component_identity_has_nameplate(OpcuaClient::DeviceInfo{}));
  OpcuaClient::DeviceInfo di;
  di.di_model = "SPX-1000";
  EXPECT_TRUE(component_identity_has_nameplate(di));
  OpcuaClient::DeviceInfo build_info;
  build_info.manufacturer_name = "SelfPatch Test Manufacturer";
  EXPECT_TRUE(component_identity_has_nameplate(build_info));
}

// ---------------------------------------------------------------------------
// The stop signals a discovery sweep watches
// ---------------------------------------------------------------------------

TEST(DiscoveryCancelledFor, EitherStopSignalEndsASweep) {
  // The plugin's own predicate is this rule applied to two values it reads off
  // the process, so this is the whole of it.
  EXPECT_FALSE(OpcuaPlugin::discovery_cancelled_for(/*shutdown_requested=*/false, /*rclcpp_ok=*/true))
      << "a running process must not cancel its own sweep";
  // shutdown() ends a rescan sweep on the poll thread.
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for(/*shutdown_requested=*/true, /*rclcpp_ok=*/true));
  // SIGINT / SIGTERM ends the start-up sweep, which runs during node
  // construction where shutdown() cannot be reached at all.
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for(/*shutdown_requested=*/false, /*rclcpp_ok=*/false))
      << "a signal during the start-up sweep left it running";
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for(true, false));
}

TEST(DiscoveryCancelledForContext, ReadsTheNodesOwnContextNotTheProcessDefault) {
  // A host that constructs its GatewayNode with NodeOptions().context(...) never
  // initialises the default context, and rclcpp::ok() with no argument is false
  // for the life of such a process, which cancels every sweep before it starts.
  // The private context here is that case, and it is alive while the default one
  // in this process may be either way, so the answer can only come from the
  // context handed in.
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  ASSERT_TRUE(rclcpp::ok(context));

  EXPECT_FALSE(OpcuaPlugin::discovery_cancelled_for_context(/*shutdown_requested=*/false, context))
      << "a sweep on a live private context cancelled itself";
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for_context(/*shutdown_requested=*/true, context))
      << "shutdown() must still end a rescan sweep";

  context->shutdown("simulated SIGTERM");
  ASSERT_FALSE(rclcpp::ok(context));
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for_context(/*shutdown_requested=*/false, context))
      << "a signal on the node's own context left the sweep running";

  // Before set_context() the plugin has no node and no context, which is the
  // ordinary gateway's default-context case.
  EXPECT_EQ(OpcuaPlugin::discovery_cancelled_for_context(/*shutdown_requested=*/false, nullptr), !rclcpp::ok());
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for_context(/*shutdown_requested=*/true, nullptr));
}

TEST(DiscoveryCancelledFor, RclcppOkIsTheSignalTheStartUpSweepWatches) {
  // The second input is not hypothetical: rclcpp's shutdown is what a SIGTERM
  // turns into, and it is observable exactly this way. A private context keeps
  // the process-wide default one (which other tests here initialise) untouched.
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  ASSERT_TRUE(rclcpp::ok(context));
  EXPECT_FALSE(OpcuaPlugin::discovery_cancelled_for(/*shutdown_requested=*/false, rclcpp::ok(context)));

  context->shutdown("simulated SIGTERM");
  ASSERT_FALSE(rclcpp::ok(context)) << "rclcpp::ok did not follow the shutdown a signal performs";
  EXPECT_TRUE(OpcuaPlugin::discovery_cancelled_for(/*shutdown_requested=*/false, rclcpp::ok(context)));
}

// ---------------------------------------------------------------------------
// ClearFault: only a clear the device itself reported may cascade
// ---------------------------------------------------------------------------

TEST(ClearOriginForSignal, OnlyTheCommsLostCodeIsALinkStateClear) {
  // The poller emits its component-scoped comms-lost clear through the same
  // callback as every device alarm going inactive, so the fault code is the only
  // thing that tells the two apart on that path.
  EXPECT_EQ(OpcuaPlugin::clear_origin_for_signal(kCommsLostFaultCode), OpcuaPlugin::ClearOrigin::LinkState);
  EXPECT_EQ(OpcuaPlugin::clear_origin_for_signal("PLC_TANK_HIGH"), OpcuaPlugin::ClearOrigin::DeviceAlarm);
  EXPECT_EQ(OpcuaPlugin::clear_origin_for_signal(std::string(kCommsLostFaultCode) + "_UPSTREAM"),
            OpcuaPlugin::ClearOrigin::DeviceAlarm)
      << "the match must be the exact code, not a prefix";
}

TEST(ClearOrigin, OnlyADeviceReportedClearKeepsTheCorrelationCascade) {
  using Origin = OpcuaPlugin::ClearOrigin;
  // The link coming back is not an operator resolving a root cause, and neither
  // is an operator scoped to ONE entity: a correlation rule naming
  // PLC_COMMS_LOST as the root cause would otherwise clear symptom faults
  // reported by apps in entities that operator cannot even see. The gateway
  // applies exactly this rule on its own branch of the same DELETE route.
  EXPECT_TRUE(OpcuaPlugin::clear_skips_correlation(Origin::LinkState));
  EXPECT_TRUE(OpcuaPlugin::clear_skips_correlation(Origin::ScopedOperator));
  // Positive control on the same predicate: the device reporting its own
  // condition inactive IS a resolution at the source, so that clear cascades.
  // Without this case the rule above would be indistinguishable from a
  // hardcoded true.
  EXPECT_FALSE(OpcuaPlugin::clear_skips_correlation(Origin::DeviceAlarm));

  // The buffer's ranking is a different question from the wire flag: only the
  // link-state clear is re-derivable, the operator's scoped clear is as
  // one-shot as an alarm report.
  EXPECT_TRUE(OpcuaPlugin::clear_is_link_state(Origin::LinkState));
  EXPECT_FALSE(OpcuaPlugin::clear_is_link_state(Origin::ScopedOperator));
  EXPECT_FALSE(OpcuaPlugin::clear_is_link_state(Origin::DeviceAlarm));
}

TEST(LinkStateClearPermitted, EverySourceMustBeOneThisProcessReportedUnder) {
  const std::string mine = "siemens_ag_cpu_1505sp_f";
  const std::string placeholder = "opcua-192_168_1_10";
  const std::unordered_set<std::string> my_ids{mine, placeholder};

  // The restart case, which is why the decision cannot rest on this process's
  // own memory: the fault persisted across a gateway restart and still names
  // the component that raised it.
  EXPECT_TRUE(OpcuaPlugin::link_state_clear_permitted(/*fault_found=*/true, {mine}, my_ids));
  // A fault raised while the device had not named itself carries the stand-in
  // the plugin was serving then, and the same process is the one healing it.
  EXPECT_TRUE(OpcuaPlugin::link_state_clear_permitted(true, {placeholder}, my_ids));
  EXPECT_TRUE(OpcuaPlugin::link_state_clear_permitted(true, {placeholder, mine}, my_ids));
  // A node map without a component_id serves, and reports under, the NodeMap default.
  const std::unordered_set<std::string> default_map_ids{NodeMap::kDefaultComponentId};
  EXPECT_TRUE(OpcuaPlugin::link_state_clear_permitted(true, {NodeMap::kDefaultComponentId}, default_map_ids));
  // Any other bridge never reports under the default, so a fault carrying it is not its own.
  EXPECT_FALSE(OpcuaPlugin::link_state_clear_permitted(true, {NodeMap::kDefaultComponentId}, my_ids));

  // ClearFault carries no source and clears the whole row, so a fault another
  // bridge also holds is not this link's to clear - whether it is the only
  // source or one of several.
  EXPECT_FALSE(OpcuaPlugin::link_state_clear_permitted(true, {"beckhoff_cx5140"}, my_ids))
      << "another bridge's outage was cleared by this link coming back";
  EXPECT_FALSE(OpcuaPlugin::link_state_clear_permitted(true, {"beckhoff_cx5140", mine}, my_ids))
      << "a row two bridges hold was cleared whole";
  // A fault with no sources says nothing about who holds it.
  EXPECT_FALSE(OpcuaPlugin::link_state_clear_permitted(true, {}, my_ids));
  // Nothing standing: the normal case on a healthy start, and nothing to send.
  EXPECT_FALSE(OpcuaPlugin::link_state_clear_permitted(/*fault_found=*/false, {mine}, my_ids));
  // No ids to compare against is not a match.
  EXPECT_FALSE(OpcuaPlugin::link_state_clear_permitted(true, {mine}, {}));
}

TEST(CommsLostAnswerApplicable, AnAnswerFromAnEarlierSessionIsNotActedOn) {
  // The answer describes the store at the moment the probe was served.
  EXPECT_TRUE(OpcuaPlugin::comms_lost_answer_applicable(/*connected=*/true, /*has_answer=*/true,
                                                        /*probe_session=*/7, /*live_session=*/7));
  EXPECT_FALSE(OpcuaPlugin::comms_lost_answer_applicable(/*connected=*/false, /*has_answer=*/true, 7, 7))
      << "an answer was acted on while the link was down";
  EXPECT_FALSE(OpcuaPlugin::comms_lost_answer_applicable(/*connected=*/true, /*has_answer=*/false, 7, 7));

  // The case "the link is up" cannot see on its own: the decision is driven
  // from publish_values, which the poll loop reaches only while connected, so
  // an answer parked just before a drop is first looked at on the tick AFTER
  // the reconnect - link up, answer stale, and the outage it describes already
  // reported by the poller.
  EXPECT_FALSE(OpcuaPlugin::comms_lost_answer_applicable(/*connected=*/true, /*has_answer=*/true,
                                                         /*probe_session=*/7, /*live_session=*/8))
      << "an answer from the session before the outage decided the clear after the reconnect";
  EXPECT_FALSE(OpcuaPlugin::comms_lost_answer_applicable(true, true, 0, 1));
}

// ---------------------------------------------------------------------------
// The device-info read budget a session spends on its identity
// ---------------------------------------------------------------------------

namespace {

OpcuaClient::DeviceInfo nameplate_info() {
  OpcuaClient::DeviceInfo info;
  info.di_manufacturer = "Siemens AG";
  info.di_model = "CPU 1505SP F";
  return info;
}

}  // namespace

TEST(IdentityReads, TheBudgetStopsTheReadsAndTheSpendIsCarried) {
  int reads = 0;
  const auto empty_read = [&reads]() {
    ++reads;
    return OpcuaClient::DeviceInfo{};
  };
  const auto no_pause = [](std::chrono::milliseconds) {
    return true;
  };

  // A nameplate-less server: every attempt is spent and none of them settles.
  const auto first = OpcuaPlugin::identity_reads(/*extra_reads=*/0, /*reads_spent=*/0,
                                                 OpcuaPlugin::kMaxIdentityPollReads, empty_read, no_pause);
  EXPECT_TRUE(first.read_made);
  EXPECT_EQ(first.reads_spent, 1);
  EXPECT_EQ(reads, 1);

  int spent = first.reads_spent;
  for (int i = 1; i < OpcuaPlugin::kMaxIdentityPollReads; ++i) {
    spent = OpcuaPlugin::identity_reads(0, spent, OpcuaPlugin::kMaxIdentityPollReads, empty_read, no_pause).reads_spent;
  }
  EXPECT_EQ(spent, OpcuaPlugin::kMaxIdentityPollReads);
  EXPECT_EQ(reads, OpcuaPlugin::kMaxIdentityPollReads);

  // Past the bound the server is not asked again.
  const auto past = OpcuaPlugin::identity_reads(0, spent, OpcuaPlugin::kMaxIdentityPollReads, empty_read, no_pause);
  EXPECT_FALSE(past.read_made) << "the budget was spent and the device was asked anyway";
  EXPECT_EQ(reads, OpcuaPlugin::kMaxIdentityPollReads) << "a read was made past the bound";
  EXPECT_EQ(past.reads_spent, OpcuaPlugin::kMaxIdentityPollReads);
}

TEST(IdentityReads, TheConnectBurstPausesBetweenAttemptsAndStopsOnANameplate) {
  std::vector<std::chrono::milliseconds> pauses;
  const auto record_pause = [&pauses](std::chrono::milliseconds pause) {
    pauses.push_back(pause);
    return true;
  };

  // A server whose address space is still filling in: the burst keeps asking,
  // kIdentityConnectRetryPause apart.
  int reads = 0;
  const auto empty_read = [&reads]() {
    ++reads;
    return OpcuaClient::DeviceInfo{};
  };
  const auto burst = OpcuaPlugin::identity_reads(OpcuaPlugin::kIdentityConnectRetries, /*reads_spent=*/0,
                                                 OpcuaPlugin::kIdentityConnectRetries + 1, empty_read, record_pause);
  EXPECT_EQ(reads, OpcuaPlugin::kIdentityConnectRetries + 1);
  ASSERT_EQ(pauses.size(), static_cast<size_t>(OpcuaPlugin::kIdentityConnectRetries));
  for (const auto & pause : pauses) {
    EXPECT_EQ(pause, OpcuaPlugin::kIdentityConnectRetryPause);
  }
  EXPECT_FALSE(burst.interrupted);

  // A server that names itself on the second read costs one pause, not three.
  pauses.clear();
  int attempt = 0;
  const auto late_nameplate = [&attempt]() {
    return ++attempt >= 2 ? nameplate_info() : OpcuaClient::DeviceInfo{};
  };
  const auto settled = OpcuaPlugin::identity_reads(
      OpcuaPlugin::kIdentityConnectRetries, 0, OpcuaPlugin::kIdentityConnectRetries + 1, late_nameplate, record_pause);
  EXPECT_EQ(attempt, 2);
  EXPECT_EQ(pauses.size(), 1u);
  EXPECT_TRUE(component_identity_has_nameplate(settled.info));
}

TEST(IdentityReads, ARefusedPauseEndsTheBurst) {
  // What a shutdown does to the burst: the poll thread is what stop() joins, so
  // it must not sit out the remaining pauses.
  int reads = 0;
  const auto empty_read = [&reads]() {
    ++reads;
    return OpcuaClient::DeviceInfo{};
  };
  const auto refuse = [](std::chrono::milliseconds) {
    return false;
  };
  const auto outcome = OpcuaPlugin::identity_reads(OpcuaPlugin::kIdentityConnectRetries, 0,
                                                   OpcuaPlugin::kIdentityConnectRetries + 1, empty_read, refuse);
  EXPECT_EQ(reads, 1) << "the burst carried on after the pause was refused";
  EXPECT_TRUE(outcome.interrupted);
  EXPECT_TRUE(outcome.read_made);
}

TEST(CommsLostAnswerApplicable, AProbeGivenUpOnHasItsAnswerDropped) {
  // The generation the timeout branch moves on, read from the consume side: an
  // answer parked against a probe number the poll thread has moved past is not
  // the answer to the probe that replaced it. rclcpp takes a pending
  // entry out before it invokes the callback and outside its own mutex, so a
  // callback that won that race is still on its way in when the timeout fires.
  EXPECT_TRUE(OpcuaPlugin::comms_lost_generation_current(/*answered_generation=*/4, /*current_generation=*/4));
  EXPECT_FALSE(OpcuaPlugin::comms_lost_generation_current(/*answered_generation=*/4, /*current_generation=*/5))
      << "an answer to a probe already given up on was read as the next probe's";
}

TEST(CommsLostProbeDue, AllFourConditionsHold) {
  // A probe costs a round trip and its answer decides whether a fault is
  // cleared, so each input carries its own veto. The connected term is the one
  // that keeps a clear off a link that is down.
  EXPECT_TRUE(OpcuaPlugin::comms_lost_probe_due(/*owed=*/true, /*connected=*/true, /*probe_in_flight=*/false,
                                                /*store_ready=*/true));
  EXPECT_FALSE(OpcuaPlugin::comms_lost_probe_due(false, true, false, true)) << "nothing is owed";
  EXPECT_FALSE(OpcuaPlugin::comms_lost_probe_due(true, false, false, true))
      << "a clear decided while the link is down would clear a fault that is genuinely standing";
  EXPECT_FALSE(OpcuaPlugin::comms_lost_probe_due(true, true, true, true)) << "a probe is already outstanding";
  EXPECT_FALSE(OpcuaPlugin::comms_lost_probe_due(true, true, false, false)) << "the store cannot be asked";
}

TEST(MakeClearFaultRequest, CarriesTheSkipFlagCodeAndSourceVerbatim) {
  const auto skipping = OpcuaPlugin::make_clear_fault_request(kCommsLostFaultCode, "plc_a", true);
  EXPECT_EQ(skipping.fault_code, kCommsLostFaultCode);
  // The entity the fault was reported under, so a per_source code clears that record.
  EXPECT_EQ(skipping.source_id, "plc_a");
  EXPECT_TRUE(skipping.skip_correlation_auto_clear);

  const auto cascading = OpcuaPlugin::make_clear_fault_request("PLC_TANK_HIGH", "plc_a", false);
  EXPECT_EQ(cascading.fault_code, "PLC_TANK_HIGH");
  EXPECT_FALSE(cascading.skip_correlation_auto_clear);
}

// ---------------------------------------------------------------------------
// Pending fault dispatch buffer: only what is re-derivable may be dropped first
// ---------------------------------------------------------------------------

namespace {

OpcuaPlugin::PendingFaultDispatch report_entry(const std::string & code) {
  return {OpcuaPlugin::PendingFaultDispatch::Kind::Report, code, /*link_state=*/false, []() {}};
}

// A clear the next reconnect will send again (PLC_COMMS_LOST).
OpcuaPlugin::PendingFaultDispatch link_state_clear_entry(const std::string & code) {
  return {OpcuaPlugin::PendingFaultDispatch::Kind::Clear, code, /*link_state=*/true, []() {}};
}

// A clear nothing will re-send: the device reported its condition inactive, or
// an operator cleared through the scoped SOVD route.
OpcuaPlugin::PendingFaultDispatch device_clear_entry(const std::string & code) {
  return {OpcuaPlugin::PendingFaultDispatch::Kind::Clear, code, /*link_state=*/false, []() {}};
}

size_t count_kind(const std::vector<OpcuaPlugin::PendingFaultDispatch> & buffer,
                  OpcuaPlugin::PendingFaultDispatch::Kind kind) {
  return static_cast<size_t>(
      std::count_if(buffer.begin(), buffer.end(), [kind](const OpcuaPlugin::PendingFaultDispatch & entry) {
        return entry.kind == kind;
      }));
}

}  // namespace

TEST(EnqueuePendingDispatch, ReconnectClearsNeverEvictABufferedAlarmReport) {
  // A flapping link with no fault_manager: 300 reconnects, each enqueueing a
  // connect-time clear, while ten real alarm reports wait to be flushed. The
  // reports are one-shot edges from the PLC, the clears are re-derivable.
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  for (int i = 0; i < 10; ++i) {
    OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                          report_entry("PLC_ALARM_" + std::to_string(i)));
  }
  for (int i = 0; i < 300; ++i) {
    OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                          link_state_clear_entry(kCommsLostFaultCode));
  }

  EXPECT_EQ(count_kind(buffer, OpcuaPlugin::PendingFaultDispatch::Kind::Report), 10u)
      << "connect-time clears evicted buffered alarm reports";
  EXPECT_EQ(count_kind(buffer, OpcuaPlugin::PendingFaultDispatch::Kind::Clear), 1u)
      << "at most one clear per fault code may be pending";
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(buffer[static_cast<size_t>(i)].fault_code, "PLC_ALARM_" + std::to_string(i));
  }
}

TEST(EnqueuePendingDispatch, AFullOneShotBufferRefusesALinkStateClearInsteadOfDroppingOne) {
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  for (size_t i = 0; i < OpcuaPlugin::kMaxPendingDispatches; ++i) {
    OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                          report_entry("PLC_ALARM_" + std::to_string(i)));
  }
  ASSERT_EQ(buffer.size(), OpcuaPlugin::kMaxPendingDispatches);

  EXPECT_EQ(OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                                  link_state_clear_entry(kCommsLostFaultCode)),
            OpcuaPlugin::PendingEnqueueOutcome::Refused);
  EXPECT_EQ(count_kind(buffer, OpcuaPlugin::PendingFaultDispatch::Kind::Report), OpcuaPlugin::kMaxPendingDispatches);
  EXPECT_EQ(buffer.front().fault_code, "PLC_ALARM_0") << "the oldest report must survive an incoming link-state clear";

  // A report arriving at the same full buffer still drops the oldest entry:
  // one-shot dispatches do not outrank each other, so the bound still holds.
  EXPECT_EQ(
      OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_ALARM_NEW")),
      OpcuaPlugin::PendingEnqueueOutcome::EvictedOldest);
  EXPECT_EQ(buffer.size(), OpcuaPlugin::kMaxPendingDispatches);
  EXPECT_EQ(buffer.front().fault_code, "PLC_ALARM_1");
  EXPECT_EQ(buffer.back().fault_code, "PLC_ALARM_NEW");
}

TEST(EnqueuePendingDispatch, AFullBufferGivesUpALinkStateClearBeforeAReport) {
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                        link_state_clear_entry(kCommsLostFaultCode));
  for (size_t i = 1; i < OpcuaPlugin::kMaxPendingDispatches; ++i) {
    OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                          report_entry("PLC_ALARM_" + std::to_string(i)));
  }
  ASSERT_EQ(buffer.size(), OpcuaPlugin::kMaxPendingDispatches);

  EXPECT_EQ(
      OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_ALARM_NEW")),
      OpcuaPlugin::PendingEnqueueOutcome::EvictedLinkStateClear);
  EXPECT_EQ(count_kind(buffer, OpcuaPlugin::PendingFaultDispatch::Kind::Clear), 0u);
  EXPECT_EQ(buffer.front().fault_code, "PLC_ALARM_1") << "the re-derivable clear went, not the oldest report";
}

TEST(EnqueuePendingDispatch, ADeviceAlarmClearIsNotEvictedAheadOfAnOlderReport) {
  // The device says an alarm went inactive while the fault_manager is
  // unreachable. That edge is as one-shot as the raise: drop it and the flush
  // replays the raise with nothing behind it, so the fault stands while the
  // device reports it clear. Only the link-state clear is re-derivable.
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  for (int i = 0; i < 100; ++i) {
    OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                          report_entry("PLC_ALARM_" + std::to_string(i)));
  }
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_TANK_HIGH"));
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                        device_clear_entry("PLC_TANK_HIGH"));
  for (size_t i = buffer.size(); i < OpcuaPlugin::kMaxPendingDispatches; ++i) {
    OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                          report_entry("PLC_FILLER_" + std::to_string(i)));
  }
  ASSERT_EQ(buffer.size(), OpcuaPlugin::kMaxPendingDispatches);

  EXPECT_EQ(
      OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_ALARM_NEW")),
      OpcuaPlugin::PendingEnqueueOutcome::EvictedOldest);
  EXPECT_NE(buffer.front().fault_code, "PLC_ALARM_0") << "the oldest entry is what ages out";
  const auto device_clear =
      std::find_if(buffer.begin(), buffer.end(), [](const OpcuaPlugin::PendingFaultDispatch & entry) {
        return entry.kind == OpcuaPlugin::PendingFaultDispatch::Kind::Clear && entry.fault_code == "PLC_TANK_HIGH";
      });
  ASSERT_NE(device_clear, buffer.end()) << "a device alarm's inactive edge was evicted ahead of an older report";
  // ... and it still flushes after the raise it supersedes.
  const auto raise = std::find_if(buffer.begin(), buffer.end(), [](const OpcuaPlugin::PendingFaultDispatch & entry) {
    return entry.kind == OpcuaPlugin::PendingFaultDispatch::Kind::Report && entry.fault_code == "PLC_TANK_HIGH";
  });
  ASSERT_NE(raise, buffer.end());
  EXPECT_LT(raise - buffer.begin(), device_clear - buffer.begin());
}

TEST(EnqueuePendingDispatch, AClearBehindAReportIsAppendedSoThePlcOrderHolds) {
  // Report-then-clear for one code flushes in that order after the clear is
  // re-enqueued, or the flush leaves the fault standing.
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, link_state_clear_entry("PLC_FLAP"));
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_FLAP"));
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, link_state_clear_entry("PLC_FLAP"));

  // The stale leading clear predates the report, so it is not the newest entry
  // for this code and is not what the incoming clear supersedes. It stays, and
  // the pair the PLC produced keeps its order behind it.
  ASSERT_EQ(buffer.size(), 3u);
  EXPECT_EQ(buffer[0].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Clear);
  EXPECT_EQ(buffer[1].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Report);
  EXPECT_EQ(buffer[2].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Clear)
      << "the newest clear must flush after the report it supersedes";
  // Clears for DIFFERENT codes are independent.
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, device_clear_entry("PLC_OTHER"));
  EXPECT_EQ(count_kind(buffer, OpcuaPlugin::PendingFaultDispatch::Kind::Clear), 3u);
}

TEST(EnqueuePendingDispatch, RepeatedReconnectClearsCollapseOnlyWhileNothingWasReportedBetween) {
  // Back-to-back reconnect clears with no report between them are the same
  // statement made twice: one is enough, and each one after the first says so.
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  EXPECT_EQ(OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                                  link_state_clear_entry(kCommsLostFaultCode)),
            OpcuaPlugin::PendingEnqueueOutcome::Buffered);
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                                    link_state_clear_entry(kCommsLostFaultCode)),
              OpcuaPlugin::PendingEnqueueOutcome::ReplacedClear);
  }
  EXPECT_EQ(buffer.size(), 1u) << "repeated reconnect clears must still collapse to one";
}

TEST(EnqueuePendingDispatch, AClearNeverCoalescesPastAReportForTheSameCode) {
  // The PLC raised, cleared, raised and cleared the same code while the fault
  // manager was unreachable. Coalescing the second clear onto the first one -
  // anywhere in the buffer - flushes Report, Report, Clear, and the second
  // raise then stands CONFIRMED for good against a device reporting it
  // inactive. Each pair has to survive in the order the device produced it.
  std::vector<OpcuaPlugin::PendingFaultDispatch> buffer;
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_TANK_HIGH"));
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                        device_clear_entry("PLC_TANK_HIGH"));
  OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches, report_entry("PLC_TANK_HIGH"));
  EXPECT_EQ(OpcuaPlugin::enqueue_pending_dispatch(buffer, OpcuaPlugin::kMaxPendingDispatches,
                                                  device_clear_entry("PLC_TANK_HIGH")),
            OpcuaPlugin::PendingEnqueueOutcome::Buffered)
      << "a clear behind a newer report is a new edge, not a supersede";

  ASSERT_EQ(buffer.size(), 4u) << "the second raise/clear pair was coalesced onto the first";
  EXPECT_EQ(buffer[0].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Report);
  EXPECT_EQ(buffer[1].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Clear);
  EXPECT_EQ(buffer[2].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Report);
  EXPECT_EQ(buffer[3].kind, OpcuaPlugin::PendingFaultDispatch::Kind::Clear);
}

TEST(AdoptRediscoveredEndpoint, AdoptsOnlyADifferentNonEmptyUrl) {
  const std::string current = "opc.tcp://localhost:4840";

  // No callback bound (an explicit endpoint, or discovery off) -> keep current.
  EXPECT_FALSE(OpcuaPoller::adopt_rediscovered_endpoint(current, nullptr).has_value());

  // Rescan not due, or found nothing -> keep current.
  EXPECT_FALSE(OpcuaPoller::adopt_rediscovered_endpoint(current, [] {
                 return std::optional<std::string>{};
               }).has_value());

  // Same server as before -> nothing to adopt, so no needless reconnect churn.
  EXPECT_FALSE(OpcuaPoller::adopt_rediscovered_endpoint(current, [&current] {
                 return std::optional<std::string>{current};
               }).has_value());

  // An empty URL is not an endpoint.
  EXPECT_FALSE(OpcuaPoller::adopt_rediscovered_endpoint(current, [] {
                 return std::optional<std::string>{""};
               }).has_value());

  // A different server -> adopt it for the next connect attempt.
  const auto adopted = OpcuaPoller::adopt_rediscovered_endpoint(current, [] {
    return std::optional<std::string>{"opc.tcp://192.168.1.10:4840"};
  });
  ASSERT_TRUE(adopted.has_value());
  EXPECT_EQ(*adopted, "opc.tcp://192.168.1.10:4840");
}

// Issue #478 safety-gate: an empty scan from a source that has NEVER yielded a
// condition instance node (EventNotifier-only server, e.g. S7-1500) must NOT
// clear the still-active tracked fault. This is the single most important
// outcome of the hardening.
TEST(ReconcileShouldClearCondition, NeverClearsWhenSourceNotPositivelyModeled) {
  std::set<std::string> seen;             // condition not seen (server has no nodes)
  std::set<std::string> failed_sources;   // the browse itself succeeded (empty)
  std::set<std::string> modeled_sources;  // src-1 has never yielded a condition node
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Confirmed, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Healed, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
}

TEST(ReconcileShouldClearCondition, NeverClearsInactiveCondition) {
  std::set<std::string> seen;
  std::set<std::string> failed_sources;
  std::set<std::string> modeled_sources{"src-1"};
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Cleared, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
  EXPECT_FALSE(OpcuaPoller::should_clear_condition(SovdAlarmStatus::Suppressed, "cond-1", "src-1", seen, failed_sources,
                                                   modeled_sources));
}

// -- Issue #480: ConditionRefresh burst reconcile must clear a tracked fault
// that the server did NOT replay (it cleared while we were offline). Unlike the
// read fallback, a delivered RefreshEnd is an authoritative subscription-wide
// replay, so there is no per-source modeling gate. --------------------------

TEST(ReconcileAfterRefresh, ClearsActiveConditionNotReplayed) {
  // Active before the reconnect, absent from the RefreshStart..RefreshEnd burst
  // => the alarm cleared offline and its latched fault must reconcile away.
  std::set<std::string> seen;  // server replayed nothing (no active conditions)
  EXPECT_TRUE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Confirmed, "cond-1", seen));
  EXPECT_TRUE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Healed, "cond-1", seen));
}

TEST(ReconcileAfterRefresh, KeepsConditionReplayedInBurst) {
  // The server replayed this ConditionId during the burst => still active, keep.
  std::set<std::string> seen{"cond-1"};
  EXPECT_FALSE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Confirmed, "cond-1", seen));
  EXPECT_FALSE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Healed, "cond-1", seen));
}

TEST(ReconcileAfterRefresh, NeverClearsInactiveCondition) {
  // A condition that was never active (Suppressed/Cleared) is not a latched
  // fault and must not be touched even when absent from the burst.
  std::set<std::string> seen;
  EXPECT_FALSE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Cleared, "cond-1", seen));
  EXPECT_FALSE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Suppressed, "cond-1", seen));
}

TEST(ReconcileAfterRefresh, KeepsOtherActiveConditionsWhenOneReplayed) {
  // Peer condition (same fault_code family, different ConditionId) replayed;
  // the un-replayed one still clears. Guards the distinct-ConditionId keying.
  std::set<std::string> seen{"cond-keep"};
  EXPECT_FALSE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Confirmed, "cond-keep", seen));
  EXPECT_TRUE(OpcuaPoller::should_clear_after_refresh(SovdAlarmStatus::Confirmed, "cond-gone", seen));
}

// -- Issue #478: read-scan snapshot classification (Retain / EnabledState /
// transient-keep filter that mirrors ConditionRefresh semantics). --------------

namespace {
OpcuaClient::ConditionStateSnapshot make_snap(bool enabled, bool active, bool retain, bool read_failed = false) {
  OpcuaClient::ConditionStateSnapshot s;
  s.enabled_state = enabled;
  s.active_state = active;
  s.retain = retain;
  s.state_read_failed = read_failed;
  return s;
}
}  // namespace

TEST(ReadSnapshotClassify, RetainTrueActiveIsFed) {
  auto d = OpcuaPoller::classify_read_snapshot(make_snap(/*enabled=*/true, /*active=*/true, /*retain=*/true));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::Feed);
}

TEST(ReadSnapshotClassify, RetainTrueInactiveStillInterestingIsFed) {
  // ActiveState=false but Retain=true => unacked/unconfirmed, still of interest
  // (ConditionRefresh would replay it). Fed so the HEALED latch is preserved.
  auto d = OpcuaPoller::classify_read_snapshot(make_snap(/*enabled=*/true, /*active=*/false, /*retain=*/true));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::Feed);
}

TEST(ReadSnapshotClassify, RetainFalseIsSkipped) {
  // Retain=false => no longer interesting; not seen so a stale fault reconciles.
  auto d = OpcuaPoller::classify_read_snapshot(make_snap(/*enabled=*/true, /*active=*/false, /*retain=*/false));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::Skip);
}

TEST(ReadSnapshotClassify, DisabledIsSkippedEvenIfActiveAndRetained) {
  // EnabledState=false must never be treated as active in the read path, even
  // when ActiveState/Retain would otherwise mark it interesting.
  auto d = OpcuaPoller::classify_read_snapshot(make_snap(/*enabled=*/false, /*active=*/true, /*retain=*/true));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::Skip);
}

TEST(ReadSnapshotClassify, TransientReadFailureIsKeptNotFed) {
  // A transient read/browse failure (flagged) keeps the condition (so reconcile
  // does not clear it) but does not feed an unreliable state into the machine.
  // KeepOnly takes precedence over every other field.
  auto d = OpcuaPoller::classify_read_snapshot(
      make_snap(/*enabled=*/false, /*active=*/false, /*retain=*/false, /*read_failed=*/true));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::KeepOnly);
}

TEST(ReadSnapshotClassify, ActiveWithUnreadableRetainIsFedNotSkipped) {
  // Regression (issue #478): Retain defaults false when its optional node is
  // unreadable this scan. A reliably-active condition must be Fed (so it lands
  // in ``seen``), never Skipped on the Retain check - otherwise reconcile would
  // clear a still-active fault on a modeled source.
  auto d = OpcuaPoller::classify_read_snapshot(make_snap(/*enabled=*/true, /*active=*/true, /*retain=*/false));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::Feed);
}

TEST(ReadSnapshotClassify, ActiveButFlaggedUnreliableIsKeptNotFed) {
  // KeepOnly still wins over the active fast-path: an active condition whose
  // snapshot is flagged unreliable (e.g. a transient Retain read failure) is
  // preserved via ``seen`` but not fed an untrustworthy state.
  auto d = OpcuaPoller::classify_read_snapshot(
      make_snap(/*enabled=*/true, /*active=*/true, /*retain=*/false, /*read_failed=*/true));
  EXPECT_EQ(d, OpcuaPoller::ReadReplayDisposition::KeepOnly);
}

// -- OpcuaPlugin::map_severity (event-alarm severity resolution) -------------

TEST(MapSeverity, ConfiguredOverrideWinsOverLiveSeverity) {
  // An explicit configured severity wins regardless of the live event Severity.
  EXPECT_EQ(OpcuaPlugin::map_severity(1000, "INFO"), "INFO");
  EXPECT_EQ(OpcuaPlugin::map_severity(1, "CRITICAL"), "CRITICAL");
}

TEST(MapSeverity, LowLiveSeverityMapsToInfo) {
  // The Siemens trap: many servers emit Program_Alarm events at Severity 1, so
  // with no configured override the fault lands as INFO. This is exactly why a
  // silently dropped ``severity:`` key mattered.
  EXPECT_EQ(OpcuaPlugin::map_severity(1, ""), "INFO");
}

TEST(MapSeverity, LiveSeverityBandBoundaries) {
  // Band map: >=801 CRITICAL, >=501 ERROR, >=201 WARNING, else INFO.
  EXPECT_EQ(OpcuaPlugin::map_severity(200, ""), "INFO");
  EXPECT_EQ(OpcuaPlugin::map_severity(201, ""), "WARNING");
  EXPECT_EQ(OpcuaPlugin::map_severity(500, ""), "WARNING");
  EXPECT_EQ(OpcuaPlugin::map_severity(501, ""), "ERROR");
  EXPECT_EQ(OpcuaPlugin::map_severity(800, ""), "ERROR");
  EXPECT_EQ(OpcuaPlugin::map_severity(801, ""), "CRITICAL");
  EXPECT_EQ(OpcuaPlugin::map_severity(1000, ""), "CRITICAL");
}

// -- OpcuaPlugin::apply_auto_alarms_param (plugins.opcua.auto_alarms param) ---
// The zero-config native A&C param surface: mirrors the node-map YAML
// ``auto_alarms:`` loader field-for-field but reads the plugin's JSON/ROS
// param, overlaying on top of (or standing in for) a node map.

TEST(ApplyAutoAlarmsParam, BareBooleanTrueEnablesWithDefaults) {
  AutoAlarmsConfig cfg;
  int warns = 0;
  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json(true), cfg, [&](const std::string &) {
    ++warns;
  });
  EXPECT_TRUE(cfg.enabled);
  EXPECT_EQ(cfg.source_node_id_str, "i=2253");  // untouched default
  EXPECT_TRUE(cfg.auto_clear);
  EXPECT_EQ(cfg.severity_bands.critical_min, 801);
  EXPECT_EQ(warns, 0);
}

TEST(ApplyAutoAlarmsParam, BareBooleanFalseStaysDisabled) {
  AutoAlarmsConfig cfg;
  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json(false), cfg, [](const std::string &) {});
  EXPECT_FALSE(cfg.enabled);
}

TEST(ApplyAutoAlarmsParam, MapFormOverridesEveryField) {
  AutoAlarmsConfig cfg;
  const nlohmann::json param = {
      {"enabled", true},
      {"source_node_id", "ns=3;i=1000"},
      {"entity_id", "alarms_catchall"},
      {"auto_clear", false},
      {"severity_bands", {{"critical", 900}, {"error", 700}, {"warning", 400}}},
      {"include", {"Program_Alarm"}},
      {"exclude", {"CPU not in RUN"}},
  };
  int warns = 0;
  OpcuaPlugin::apply_auto_alarms_param(param, cfg, [&](const std::string &) {
    ++warns;
  });
  EXPECT_TRUE(cfg.enabled);
  EXPECT_EQ(cfg.source_node_id_str, "ns=3;i=1000");
  EXPECT_EQ(cfg.entity_id, "alarms_catchall");
  EXPECT_FALSE(cfg.auto_clear);
  EXPECT_EQ(cfg.severity_bands.critical_min, 900);
  EXPECT_EQ(cfg.severity_bands.error_min, 700);
  EXPECT_EQ(cfg.severity_bands.warning_min, 400);
  ASSERT_EQ(cfg.include_patterns.size(), 1u);
  EXPECT_EQ(cfg.include_patterns[0], "Program_Alarm");
  ASSERT_EQ(cfg.exclude_patterns.size(), 1u);
  EXPECT_EQ(cfg.exclude_patterns[0], "CPU not in RUN");
  EXPECT_EQ(warns, 0);
}

TEST(ApplyAutoAlarmsParam, MapPresenceImpliesEnabledWhenEnabledKeyOmitted) {
  AutoAlarmsConfig cfg;
  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json{{"entity_id", "alarms_catchall"}}, cfg,
                                       [](const std::string &) {});
  EXPECT_TRUE(cfg.enabled);
  EXPECT_EQ(cfg.entity_id, "alarms_catchall");
}

TEST(ApplyAutoAlarmsParam, PartialMapKeepsUnsetFields) {
  // A param that only sets max-ish knobs must not wipe the rest (mirrors the
  // "only overwrite keys actually present" contract of the YAML loader).
  AutoAlarmsConfig cfg;
  cfg.include_patterns = {"kept"};
  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json{{"auto_clear", false}}, cfg, [](const std::string &) {});
  EXPECT_FALSE(cfg.auto_clear);
  EXPECT_EQ(cfg.source_node_id_str, "i=2253");
  ASSERT_EQ(cfg.include_patterns.size(), 1u);
  EXPECT_EQ(cfg.include_patterns[0], "kept");  // include omitted -> untouched
}

TEST(ApplyAutoAlarmsParam, InvalidSeverityBandOrderResetsToDefaults) {
  AutoAlarmsConfig cfg;
  int warns = 0;
  OpcuaPlugin::apply_auto_alarms_param(
      nlohmann::json{{"severity_bands", {{"critical", 300}, {"error", 500}, {"warning", 700}}}}, cfg,
      [&](const std::string &) {
        ++warns;
      });
  EXPECT_EQ(cfg.severity_bands.critical_min, 801);
  EXPECT_EQ(cfg.severity_bands.error_min, 501);
  EXPECT_EQ(cfg.severity_bands.warning_min, 201);
  EXPECT_GE(warns, 1);
}

TEST(ApplyAutoAlarmsParam, UnknownKeyWarns) {
  AutoAlarmsConfig cfg;
  int warns = 0;
  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json{{"severty", 900}}, cfg, [&](const std::string &) {
    ++warns;
  });
  EXPECT_EQ(warns, 1);
}

TEST(ApplyAutoAlarmsParam, NonBooleanNonObjectIsIgnoredWithWarning) {
  AutoAlarmsConfig cfg;
  int warns = 0;
  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json("nonsense"), cfg, [&](const std::string &) {
    ++warns;
  });
  EXPECT_FALSE(cfg.enabled);
  EXPECT_EQ(warns, 1);
}

TEST(ApplyAutoAlarmsParam, JsonParamWinsOverNodeMapYamlConfigBlock) {
  // Precedence: the JSON/ROS param overlays and WINS over the node-map YAML
  // ``auto_alarms:`` block, identical to how plugins.opcua.auto_browse
  // overlays its config. (The node map still wins at the ENTRY level -
  // explicit ``event_alarms:`` mappings beat auto-derivation - but that is the
  // poller's effective_alarm_sources precedence, tested separately.)
  const std::string path = "/tmp/test_opcua_plugin_auto_alarms_overlay.yaml";
  std::ofstream f(path);
  f << R"(
area_id: test
component_id: plc_runtime
auto_alarms:
  enabled: true
  source_node_id: "ns=1;i=100"
  entity_id: yaml_entity
  auto_clear: true
)";
  f.close();

  NodeMap map;
  ASSERT_TRUE(map.load(path));
  ASSERT_EQ(map.auto_alarms().source_node_id_str, "ns=1;i=100");

  OpcuaPlugin::apply_auto_alarms_param(nlohmann::json{{"source_node_id", "ns=2;i=200"}, {"auto_clear", false}},
                                       map.mutable_auto_alarms(), [](const std::string &) {});
  ASSERT_TRUE(map.finalize_auto_alarms_overlay());

  const auto & cfg = map.auto_alarms();
  EXPECT_TRUE(cfg.enabled);
  EXPECT_EQ(cfg.source_node_id_str, "ns=2;i=200");  // param won
  EXPECT_FALSE(cfg.auto_clear);                     // param won
  EXPECT_EQ(cfg.entity_id, "yaml_entity");          // untouched by param -> YAML value survives
  std::remove(path.c_str());
}

// -- Thread-safety regression: pending_reports_ ------------------------------

// A PluginContext that hands the plugin a real rclcpp::Node so set_context()
// creates the ReportFault / ClearFault service clients. With a null node (the
// default FakePluginContext) send_clear_fault() short-circuits before touching
// the pending-reports buffer, so the race below can only be reproduced with a
// live node.
class RealNodePluginContext : public FakePluginContext {
 public:
  explicit RealNodePluginContext(rclcpp::Node * node) : node_(node) {
  }
  rclcpp::Node * node() const override {
    return node_;
  }

 private:
  rclcpp::Node * node_;
};

// RAII: pair rclcpp init with a shutdown so global ROS state never leaks into
// the rest of the process, even if an assertion returns from the test early.
// Only tears down the init this guard performed.
struct ScopedRclcpp {
  const bool owned_;
  ScopedRclcpp() : owned_(!rclcpp::ok()) {
    if (owned_) {
      rclcpp::init(0, nullptr);
    }
  }
  ~ScopedRclcpp() {
    if (owned_ && rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
  ScopedRclcpp(const ScopedRclcpp &) = delete;
  ScopedRclcpp & operator=(const ScopedRclcpp &) = delete;
  ScopedRclcpp(ScopedRclcpp &&) = delete;
  ScopedRclcpp & operator=(ScopedRclcpp &&) = delete;
};

// RAII: owns the executor and its spin thread so cleanup cannot be skipped by an
// early ASSERT return. stop() is called explicitly before the plugin/nodes are
// torn down so no entity is destroyed while the executor is still spinning it.
struct ScopedExecutorSpin {
  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread thread;
  explicit ScopedExecutorSpin(const std::vector<rclcpp::Node::SharedPtr> & nodes) {
    for (const auto & node : nodes) {
      executor.add_node(node);
    }
    thread = std::thread([this] {
      executor.spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!executor.is_spinning()) {
      std::this_thread::yield();
    }
  }
  void stop() {
    executor.cancel();
    if (thread.joinable()) {
      thread.join();
    }
  }
  ~ScopedExecutorSpin() {
    stop();
  }
  ScopedExecutorSpin(const ScopedExecutorSpin &) = delete;
  ScopedExecutorSpin & operator=(const ScopedExecutorSpin &) = delete;
  ScopedExecutorSpin(ScopedExecutorSpin &&) = delete;
  ScopedExecutorSpin & operator=(ScopedExecutorSpin &&) = delete;
};

// The plugin raises under the entity it polled, so its clear has to name the
// same owner: a record is (fault_code, source_id), and a clear carrying no
// source reaches whichever record the store resolves - on a box running a second
// plugin instance against another device, that is the other device's still-active
// fault.
TEST(OpcuaPluginFaultIdentity, ClearFaultSendsTheOwningEntityAsSourceId) {
  ScopedRclcpp rclcpp_scope;
  auto node = std::make_shared<rclcpp::Node>("opcua_clear_owner_plugin");
  auto fault_manager = std::make_shared<rclcpp::Node>("opcua_clear_owner_faultmgr");

  std::mutex seen_mutex;
  std::vector<std::pair<std::string, std::string>> cleared;  // (fault_code, source_id)
  auto report_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ReportFault>(
      "/fault_manager/report_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> &,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & res) {
        res->accepted = true;
      });
  auto clear_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ClearFault>(
      "/fault_manager/clear_fault",
      [&cleared, &seen_mutex](const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & req,
                              const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & res) {
        {
          std::lock_guard<std::mutex> lock(seen_mutex);
          cleared.emplace_back(req->fault_code, req->source_id);
        }
        res->success = true;
      });

  const std::string yaml_path = "/tmp/test_opcua_clear_owner_nodemap.yaml";
  {
    std::ofstream f(yaml_path);
    f << R"(
area_id: owner_plc
component_id: owner_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
)";
  }

  OpcuaPlugin plugin;
  nlohmann::json config;
  config["node_map_path"] = yaml_path;
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";  // nothing listening, the fault sink drives the drain
  config["poll_interval_ms"] = 100;
  plugin.configure(config);

  RealNodePluginContext ctx(node.get());
  ctx.entities["tank"] = {SovdEntityType::APP, "tank", "/owner_plc", "/owner_plc/owner_runtime/tank"};
  plugin.set_context(ctx);

  ScopedExecutorSpin spinner({node, fault_manager});

  auto probe = node->create_client<ros2_medkit_msgs::srv::ReportFault>("/fault_manager/report_fault");
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20)))
      << "stub ReportFault server never became discoverable";

  // The addressed entity is the COMPONENT, the resolved owner is the hosted app.
  // A record is (fault_code, owner), so the owner is what has to travel: sending
  // the component id addresses a record no source owns and the fault manager
  // declines it.
  // Through the FaultProvider interface, which is how the gateway reaches it: a
  // plugin that did not override clear_fault_record would land on the default,
  // which clears by code with the addressed entity and drops the owner.
  ros2_medkit_gateway::FaultProvider & provider = plugin;
  static_cast<void>(provider.clear_fault_record("owner_runtime", "SHARED_CODE", "tank"));

  // Asserted below, after the plugin has shut down.
  static_cast<void>(medkit_test::wait_until(
      [&] {
        {
          std::lock_guard<std::mutex> lock(seen_mutex);
          if (!cleared.empty()) {
            return true;
          }
        }
        static_cast<void>(provider.clear_fault_record("owner_runtime", "SHARED_CODE", "tank"));
        return false;
      },
      std::chrono::seconds(10), std::chrono::milliseconds(50)));

  spinner.stop();
  plugin.shutdown();
  std::remove(yaml_path.c_str());

  std::lock_guard<std::mutex> lock(seen_mutex);
  ASSERT_FALSE(cleared.empty()) << "no ClearFault reached the stub fault manager";
  EXPECT_EQ(cleared.front().first, "SHARED_CODE");
  EXPECT_EQ(cleared.front().second, "tank")
      << "the clear must name the record's owner the gateway resolved, not the addressed entity";
}

// The gateway wires every plugin's log sink through PluginManager, which this
// suite does not link. This subclass wires one the test owns instead.
class SinkedOpcuaPlugin : public OpcuaPlugin {
 public:
  using GatewayPlugin::set_logger;
};

// Records the warnings a plugin log sink receives. The state is shared with the
// sink it hands out, so a sink copied into a callback stays valid on its own.
class WarningLog {
 public:
  std::function<void(PluginLogLevel, const std::string &)> sink() const {
    return [state = state_](PluginLogLevel level, const std::string & msg) {
      if (level == PluginLogLevel::kWarn) {
        std::lock_guard<std::mutex> lock(state->mutex);
        state->warnings.push_back(msg);
      }
    };
  }

  /// The first warning containing `needle`, or "" when none arrives in time.
  std::string wait_for(const std::string & needle, std::chrono::milliseconds timeout) const {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
      if (auto found = find(needle); !found.empty()) {
        return found;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } while (std::chrono::steady_clock::now() < deadline);
    return find(needle);
  }

  std::string find(const std::string & needle) const {
    std::lock_guard<std::mutex> lock(state_->mutex);
    for (const auto & warning : state_->warnings) {
      if (warning.find(needle) != std::string::npos) {
        return warning;
      }
    }
    return "";
  }

 private:
  struct State {
    std::mutex mutex;
    std::vector<std::string> warnings;
  };
  std::shared_ptr<State> state_ = std::make_shared<State>();
};

// A clear the fault manager declined used to leave no trace: the dispatch never
// read its reply, so the REST route answered as though it had worked while the
// record stayed CONFIRMED. The reply is read now, and a refusal is logged as a
// warning that names the code and the owner the clear was addressed to.
TEST(OpcuaPluginFaultIdentity, ARefusedClearIsReadAndNotSilent) {
  ScopedRclcpp rclcpp_scope;
  auto node = std::make_shared<rclcpp::Node>("opcua_refused_clear_plugin");
  auto fault_manager = std::make_shared<rclcpp::Node>("opcua_refused_clear_faultmgr");

  auto report_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ReportFault>(
      "/fault_manager/report_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> &,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & res) {
        res->accepted = true;
      });
  auto clear_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ClearFault>(
      "/fault_manager/clear_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & req,
                                       const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & res) {
        res->success = false;
        res->message = "Fault not found: " + req->fault_code + " (source " + req->source_id + ")";
      });

  const std::string yaml_path = "/tmp/test_opcua_refused_clear_nodemap.yaml";
  {
    std::ofstream f(yaml_path);
    f << R"(
area_id: refused_plc
component_id: refused_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
)";
  }

  WarningLog log;
  SinkedOpcuaPlugin plugin;
  plugin.set_logger(log.sink());  // before any plugin thread starts
  nlohmann::json config;
  config["node_map_path"] = yaml_path;
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";
  config["poll_interval_ms"] = 100;
  plugin.configure(config);

  RealNodePluginContext ctx(node.get());
  ctx.entities["tank"] = {SovdEntityType::APP, "tank", "/refused_plc", "/refused_plc/refused_runtime/tank"};
  plugin.set_context(ctx);

  ScopedExecutorSpin spinner({node, fault_manager});

  auto probe = node->create_client<ros2_medkit_msgs::srv::ReportFault>("/fault_manager/report_fault");
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20)))
      << "stub ReportFault server never became discoverable";

  // Addressed to the component, owned by the app: the warning has to name the
  // owner the clear carried, which is not the entity in the request.
  std::string warning;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (warning.empty() && std::chrono::steady_clock::now() < deadline) {
    static_cast<void>(plugin.clear_fault_record("refused_runtime", "SHARED_CODE", "tank"));
    warning = log.wait_for("ClearFault refused", std::chrono::milliseconds(200));
  }

  spinner.stop();
  plugin.shutdown();
  std::remove(yaml_path.c_str());

  ASSERT_FALSE(warning.empty()) << "a refused clear left no warning in the plugin's log";
  EXPECT_NE(warning.find("'SHARED_CODE'"), std::string::npos) << warning;
  EXPECT_NE(warning.find("source 'tank'"), std::string::npos) << "the warning must name the owner: " << warning;
}

// A ClearFault reply that comes back after the plugin is gone must not reach
// the plugin. shutdown() joins the plugin's fault-client executor and drops the
// clients with their pending requests, so a reply in flight at shutdown is
// dropped. The test holds one clear in flight, shuts the plugin down, destroys
// it, then has the stub answer: the sink the plugin had receives nothing. Two
// controls: a refusal answered while the plugin lives reaches that sink, and a
// test-owned request answered after the dropped one gets its reply, so the stub
// did send it.
TEST(OpcuaPluginFaultIdentity, AClearReplyNeverReadsThePluginAgain) {
  ScopedRclcpp rclcpp_scope;
  auto node = std::make_shared<rclcpp::Node>("opcua_reply_lifetime_plugin");
  auto fault_manager = std::make_shared<rclcpp::Node>("opcua_reply_lifetime_faultmgr");

  using ClearFault = ros2_medkit_msgs::srv::ClearFault;
  struct Pending {
    std::shared_ptr<rmw_request_id_t> header;
    std::string fault_code;
  };
  std::mutex pending_mutex;
  std::vector<Pending> pending;

  auto report_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ReportFault>(
      "/fault_manager/report_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> &,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & res) {
        res->accepted = true;
      });
  // Deferred: the request is held and answered by the test.
  auto clear_srv = fault_manager->create_service<ClearFault>(
      "/fault_manager/clear_fault",
      [&pending, &pending_mutex](const std::shared_ptr<rclcpp::Service<ClearFault>> & /*service*/,
                                 const std::shared_ptr<rmw_request_id_t> & header,
                                 const std::shared_ptr<ClearFault::Request> & req) {
        std::lock_guard<std::mutex> lock(pending_mutex);
        pending.push_back(Pending{header, req->fault_code});
      });
  // A refusal for the held request of `fault_code`. The requester may be gone:
  // the response is sent all the same.
  auto answer = [&](const std::string & fault_code) {
    std::lock_guard<std::mutex> lock(pending_mutex);
    for (auto it = pending.begin(); it != pending.end(); ++it) {
      if (it->fault_code == fault_code) {
        ClearFault::Response response;
        response.success = false;
        response.message = "Fault not found: " + fault_code;
        try {
          clear_srv->send_response(*it->header, response);
        } catch (const std::exception &) {
          // A requester that is gone can make the send fail. That is a dropped reply too.
        }
        pending.erase(it);
        return true;
      }
    }
    return false;
  };
  auto wait_received = [&](const std::string & fault_code) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(pending_mutex);
        for (const auto & p : pending) {
          if (p.fault_code == fault_code) {
            return true;
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  };
  // The control requester, on the test's executor. Created before it spins.
  auto control = node->create_client<ClearFault>("/fault_manager/clear_fault");

  const std::string yaml_path = "/tmp/test_opcua_reply_lifetime_nodemap.yaml";
  {
    std::ofstream f(yaml_path);
    f << R"(
area_id: lifetime_plc
component_id: lifetime_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
)";
  }

  WarningLog log;
  auto plugin = std::make_unique<SinkedOpcuaPlugin>();
  plugin->set_logger(log.sink());  // before any plugin thread starts
  nlohmann::json config;
  config["node_map_path"] = yaml_path;
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";
  config["poll_interval_ms"] = 100;
  plugin->configure(config);

  RealNodePluginContext ctx(node.get());
  ctx.entities["tank"] = {SovdEntityType::APP, "tank", "/lifetime_plc", "/lifetime_plc/lifetime_runtime/tank"};
  plugin->set_context(ctx);

  ScopedExecutorSpin spinner({node, fault_manager});

  auto probe = node->create_client<ros2_medkit_msgs::srv::ReportFault>("/fault_manager/report_fault");
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20)))
      << "stub ReportFault server never became discoverable";

  // Control: while the plugin lives, a refusal reaches its sink.
  static_cast<void>(plugin->clear_fault_record("tank", "LIVE_CODE", "tank"));
  ASSERT_TRUE(wait_received("LIVE_CODE")) << "the live clear never reached the stub";
  ASSERT_TRUE(answer("LIVE_CODE"));
  ASSERT_FALSE(log.wait_for("'LIVE_CODE'", std::chrono::seconds(10)).empty())
      << "positive control: a refusal answered while the plugin lives never reached its sink";

  // The clear under test is in flight when the plugin goes.
  static_cast<void>(plugin->clear_fault_record("tank", "LATE_CODE", "tank"));
  ASSERT_TRUE(wait_received("LATE_CODE")) << "the late clear never reached the stub";
  plugin->shutdown();
  plugin.reset();

  // Control: a request answered after LATE_CODE's reply gets its own, so the stub
  // sent LATE_CODE's reply before this one.
  auto control_request = std::make_shared<ClearFault::Request>();
  control_request->fault_code = "CONTROL_CODE";
  control_request->source_id = "tank";
  auto control_reply = control->async_send_request(control_request);
  ASSERT_TRUE(wait_received("CONTROL_CODE")) << "the control request never reached the stub";
  ASSERT_TRUE(answer("LATE_CODE"));
  ASSERT_TRUE(answer("CONTROL_CODE"));
  ASSERT_EQ(control_reply.wait_for(std::chrono::seconds(10)), std::future_status::ready)
      << "the stub's reply to the control request never arrived";

  spinner.stop();
  std::remove(yaml_path.c_str());

  EXPECT_TRUE(log.find("'LATE_CODE'").empty())
      << "a reply that arrived after the plugin was destroyed reached the plugin's sink";
}

// The SOVD DELETE /faults/{code} route lands on FaultProvider::clear_fault_record(),
// which buffers a dispatch into pending_reports_, the SAME vector the poll
// thread drains in publish_values()/flush_pending_reports(). Before the fix the
// buffer had no lock, so a push_back that reallocated the vector while another
// thread iterated/swapped it corrupted the heap (the crash observed in
// libros2_medkit_opcua_plugin.so under UI load).
//
// The buffer has two locked paths that must BOTH be raced: the push_back/erase
// in send_or_buffer() and the batch.swap(pending_reports_) drain in
// flush_pending_reports(). The drain only runs once report->service_is_ready()
// is true, so the test stands up a real ReportFault/ClearFault server (a stub
// fault_manager) to open that gate. Only then does every clear both push
// into the buffer AND swap it out under concurrent pushes from the other worker
// threads. It must complete without heap corruption and is clean under
// ThreadSanitizer. The DDS/rclcpp machinery it drives is covered by
// tsan_suppressions.txt, the same paths the gateway service tests exercise.
TEST(OpcuaPluginConcurrency, ClearFaultBufferIsThreadSafe) {
  ScopedRclcpp rclcpp_scope;
  auto node = std::make_shared<rclcpp::Node>("opcua_pending_reports_regression");

  // Stub fault_manager on a second node. ReportFault existing is what flips the
  // plugin's report client to ready so flush_pending_reports() gets past its
  // early return; ClearFault counts the flushed dispatches so the test can prove
  // the drain (swap) path actually ran - a guard against the sink silently never
  // matching, which would drop coverage back to push-only.
  auto fault_manager = std::make_shared<rclcpp::Node>("opcua_pending_reports_faultmgr");
  std::atomic<int> cleared_received{0};
  auto report_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ReportFault>(
      "/fault_manager/report_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> &,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & res) {
        res->accepted = true;
      });
  auto clear_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ClearFault>(
      "/fault_manager/clear_fault",
      [&cleared_received](const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> &,
                          const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & res) {
        cleared_received.fetch_add(1, std::memory_order_relaxed);
        res->success = true;
      });

  const std::string yaml_path = "/tmp/test_opcua_race_nodemap.yaml";
  {
    std::ofstream f(yaml_path);
    f << R"(
area_id: race_plc
component_id: race_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
)";
  }

  OpcuaPlugin plugin;
  nlohmann::json config;
  config["node_map_path"] = yaml_path;
  // Nothing listening on the OPC-UA side: connect fails fast (ECONNREFUSED) and
  // the poll thread keeps retrying in the background. The fault sink above, not
  // the (dead) endpoint, is what drives the drain path.
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";
  config["poll_interval_ms"] = 100;
  plugin.configure(config);

  RealNodePluginContext ctx(node.get());
  ctx.entities["tank"] = {SovdEntityType::APP, "tank", "/race_plc", "/race_plc/race_runtime/tank"};
  plugin.set_context(ctx);

  // Executor spins the plugin node and the stub fault_manager so requests flow
  // and the sink is discoverable; added after set_context() so it picks up the
  // clients the plugin just created.
  ScopedExecutorSpin spinner({node, fault_manager});

  // Wait until the stub server is discoverable. A probe client on the SAME node
  // stands in for the plugin's (private) report client; service_is_ready() reads
  // the RMW graph directly, so it flips without racing the spinning executor's
  // wait set.
  auto probe = node->create_client<ros2_medkit_msgs::srv::ReportFault>("/fault_manager/report_fault");
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20)))
      << "stub ReportFault server never became discoverable";

  std::atomic<bool> stop{false};
  std::vector<std::thread> threads;
  threads.reserve(6);
  for (int t = 0; t < 6; ++t) {
    threads.emplace_back([&plugin, &stop, t] {
      int i = 0;
      while (!stop.load(std::memory_order_relaxed)) {
        // Sink is ready, so each call pushes into pending_reports_ AND drains it
        // via flush_pending_reports() -> batch.swap(): worker threads race
        // push_back against swap on the shared buffer.
        // The result is deliberately dropped: this test races the shared
        // pending-report buffer, it does not assert on any single clear.
        static_cast<void>(
            plugin.clear_fault_record("tank", "RACE_" + std::to_string(t) + "_" + std::to_string(i++ & 0x3f), "tank"));
      }
    });
  }

  std::this_thread::sleep_for(std::chrono::seconds(2));
  stop.store(true, std::memory_order_relaxed);
  for (auto & th : threads) {
    th.join();
  }

  // Stop the executor before any node/client is destroyed to avoid a teardown
  // race between the spin thread and entity destruction.
  spinner.stop();
  plugin.shutdown();

  // Proves the drain path was actually exercised (not silently skipped by an
  // unmatched sink): the buffer was swapped out and dispatched to the server.
  EXPECT_GT(cleared_received.load(std::memory_order_relaxed), 0)
      << "flush_pending_reports never dispatched - swap-vs-push path not covered";
}

TEST(OpcuaPluginConcurrency, BufferedReportsAreDispatchedInOrder) {
  // Flushes run on the poll thread, the event pump thread and the REST thread.
  // One thread buffers numbered reports (each send_or_buffer also flushes),
  // another only flushes. A flush that swapped out an older batch must not
  // dispatch it after a later flush dispatched a newer one, or a clear could
  // reach the fault manager before the raise it answers. Dispatches take an
  // uneven time, so without one flush at a time they finish out of order.
  ScopedRclcpp rclcpp_scope;
  auto node = std::make_shared<rclcpp::Node>("opcua_dispatch_order");
  auto fault_manager = std::make_shared<rclcpp::Node>("opcua_dispatch_order_faultmgr");
  auto report_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ReportFault>(
      "/fault_manager/report_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> &,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & res) {
        res->accepted = true;
      });

  const auto yaml_path = std::filesystem::temp_directory_path() / "test_opcua_dispatch_order.yaml";
  std::ofstream(yaml_path) << R"(
area_id: order_plc
component_id: order_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
)";
  OpcuaPlugin plugin;
  nlohmann::json config;
  config["node_map_path"] = yaml_path.string();
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";  // nothing listening: no PLC traffic
  config["poll_interval_ms"] = 100;
  plugin.configure(config);
  RealNodePluginContext ctx(node.get());
  ctx.entities["tank"] = {SovdEntityType::APP, "tank", "/order_plc", "/order_plc/order_runtime/tank"};
  plugin.set_context(ctx);
  ScopedExecutorSpin spinner({node, fault_manager});
  auto probe = node->create_client<ros2_medkit_msgs::srv::ReportFault>("/fault_manager/report_fault");
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20)))
      << "stub ReportFault server never became discoverable";
  std::remove(yaml_path.string().c_str());

  constexpr int kReports = 3000;
  std::mutex log_mutex;
  std::vector<int> log;
  std::atomic<bool> done{false};
  std::thread flusher([&] {
    while (!done.load()) {
      plugin.flush_pending_reports_for_test();
    }
  });
  for (int n = 0; n < kReports; ++n) {
    OpcuaPlugin::PendingFaultDispatch entry;
    entry.kind = OpcuaPlugin::PendingFaultDispatch::Kind::Report;
    entry.fault_code = "ORDER";
    entry.dispatch = [&log, &log_mutex, n] {
      std::this_thread::sleep_for(std::chrono::microseconds(n % 2 ? 80 : 5));
      std::lock_guard<std::mutex> lock(log_mutex);
      log.push_back(n);
    };
    plugin.send_or_buffer_for_test(std::move(entry));
  }
  plugin.flush_pending_reports_for_test();
  done = true;
  flusher.join();
  plugin.shutdown();

  std::lock_guard<std::mutex> lock(log_mutex);
  ASSERT_EQ(log.size(), static_cast<size_t>(kReports)) << "every buffered report is dispatched once";
  int out_of_order = 0;
  for (size_t i = 1; i < log.size(); ++i) {
    if (log[i] < log[i - 1]) {
      ++out_of_order;
    }
  }
  EXPECT_EQ(out_of_order, 0) << "of " << log.size() << " dispatches";
}

// The SOVD per-entity route DELETE /{entity}/faults/{code} lands on
// FaultProvider::clear_fault for a plugin-owned entity, which is the branch the
// gateway takes INSTEAD of its own (where it sets skip_correlation_auto_clear
// itself). So the flag has to be set here or the documented guarantee - an
// operator scoped to one entity cannot cascade-clear symptoms reported by apps
// in other entities - has a hole exactly where a PLC is involved. This drives
// the real route entry point and reads the field off the wire.
TEST(OpcuaPluginScopedClear, SovdDeleteSkipsTheCorrelationCascade) {
  ScopedRclcpp rclcpp_scope;
  auto node = std::make_shared<rclcpp::Node>("opcua_scoped_clear_flag");
  auto fault_manager = std::make_shared<rclcpp::Node>("opcua_scoped_clear_faultmgr");

  std::mutex received_mutex;
  std::vector<ros2_medkit_msgs::srv::ClearFault::Request> received;
  auto report_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ReportFault>(
      "/fault_manager/report_fault", [](const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Request> &,
                                        const std::shared_ptr<ros2_medkit_msgs::srv::ReportFault::Response> & res) {
        res->accepted = true;
      });
  auto clear_srv = fault_manager->create_service<ros2_medkit_msgs::srv::ClearFault>(
      "/fault_manager/clear_fault",
      [&received, &received_mutex](const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Request> & req,
                                   const std::shared_ptr<ros2_medkit_msgs::srv::ClearFault::Response> & res) {
        {
          std::lock_guard<std::mutex> lock(received_mutex);
          received.push_back(*req);
        }
        res->success = true;
      });

  const std::string yaml_path = "/tmp/test_opcua_scoped_clear_nodemap.yaml";
  {
    std::ofstream f(yaml_path);
    f << R"(
area_id: scoped_plc
component_id: scoped_runtime
nodes:
  - node_id: "ns=2;i=1"
    entity_id: tank
    data_name: level
    data_type: float
)";
  }

  OpcuaPlugin plugin;
  nlohmann::json config;
  config["node_map_path"] = yaml_path;
  config["endpoint_url"] = "opc.tcp://127.0.0.1:1";  // nothing listening, the fault sink is the subject
  config["poll_interval_ms"] = 100;
  plugin.configure(config);

  RealNodePluginContext ctx(node.get());
  ctx.entities["tank"] = {SovdEntityType::APP, "tank", "/scoped_plc", "/scoped_plc/scoped_runtime/tank"};
  plugin.set_context(ctx);

  ScopedExecutorSpin spinner({node, fault_manager});
  auto probe = node->create_client<ros2_medkit_msgs::srv::ClearFault>("/fault_manager/clear_fault");
  ASSERT_TRUE(medkit_test::wait_until(
      [&] {
        return probe->service_is_ready();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20)))
      << "stub ClearFault server never became discoverable";

  // The route's own entry point, not a helper it happens to call.
  const auto result = plugin.clear_fault("tank", "PLC_TANK_HIGH");
  ASSERT_TRUE(result.has_value());

  const bool delivered = medkit_test::wait_until(
      [&] {
        std::lock_guard<std::mutex> lock(received_mutex);
        return !received.empty();
      },
      std::chrono::seconds(10), std::chrono::milliseconds(20));

  spinner.stop();
  plugin.shutdown();
  std::remove(yaml_path.c_str());

  std::lock_guard<std::mutex> lock(received_mutex);
  ASSERT_FALSE(received.empty()) << "the scoped DELETE never reached the fault manager";
  EXPECT_EQ(received.front().fault_code, "PLC_TANK_HIGH");
  EXPECT_TRUE(received.front().skip_correlation_auto_clear)
      << "a per-entity DELETE served by the plugin cascade-cleared correlated symptoms";
}

}  // namespace ros2_medkit_gateway
