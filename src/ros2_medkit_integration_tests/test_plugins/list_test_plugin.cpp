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

// Test plugin with the area `list_plugin_area`, its component `list_plugin_comp` and apps under it
// that answer a data list and an operation list. The data list of `plugin_ids` carries an `id` on
// each item, the one of `plugin_noid` none; both carry an `x-medkit` with an extra `note`.
// LIST_TEST_PLUGIN_ERROR_ENTITY adds `plugin_err`, whose data list is an error that names a data point.
// LIST_TEST_PLUGIN_MAP_ENTITY adds `plugin_map`, whose data list holds `items` as an object.
// LIST_TEST_PLUGIN_ORPHAN_ENTITY adds `plugin_orphan`, whose component `list_plugin_ghost` exists nowhere.
// With LIST_TEST_PLUGIN_LIFECYCLE set, every entity reports a ready status with all five transitions
// and refuses to run one.

#include <cstdlib>
#include <memory>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <ros2_medkit_gateway/core/plugins/gateway_plugin.hpp>
#include <ros2_medkit_gateway/core/providers/data_provider.hpp>
#include <ros2_medkit_gateway/core/providers/introspection_provider.hpp>
#include <ros2_medkit_gateway/core/providers/lifecycle_provider.hpp>
#include <ros2_medkit_gateway/core/providers/operation_provider.hpp>

namespace ros2_medkit_integration_tests {

using namespace ros2_medkit_gateway;

class ListTestPlugin : public GatewayPlugin,
                       public IntrospectionProvider,
                       public DataProvider,
                       public OperationProvider,
                       public LifecycleProvider {
 public:
  std::string name() const override {
    return "list_test";
  }

  void configure(const nlohmann::json & /*config*/) override {
  }

  void set_context(PluginContext & /*context*/) override {
  }

  IntrospectionResult introspect(const IntrospectionInput & /*input*/) override {
    IntrospectionResult result;
    Area area;
    area.id = "list_plugin_area";
    area.name = "List Plugin Area";
    result.new_entities.areas.push_back(std::move(area));

    Component comp;
    comp.id = "list_plugin_comp";
    comp.name = "List Plugin Component";
    comp.area = "list_plugin_area";
    comp.external = true;
    result.new_entities.components.push_back(std::move(comp));

    // `plugin_err` exists only where the environment asks for it: a peer that listed it would fail to sync.
    std::vector<const char *> ids = {"plugin_ids", "plugin_noid"};
    if (std::getenv("LIST_TEST_PLUGIN_ERROR_ENTITY") != nullptr) {
      ids.push_back("plugin_err");
    }
    if (std::getenv("LIST_TEST_PLUGIN_MAP_ENTITY") != nullptr) {
      ids.push_back("plugin_map");
    }
    if (std::getenv("LIST_TEST_PLUGIN_ORPHAN_ENTITY") != nullptr) {
      ids.push_back("plugin_orphan");
    }
    for (const char * id : ids) {
      App app;
      app.id = id;
      app.name = id;
      app.component_id = std::string(id) == "plugin_orphan" ? "list_plugin_ghost" : "list_plugin_comp";
      app.external = true;
      app.is_online = true;
      app.source = "plugin";
      result.new_entities.apps.push_back(std::move(app));
    }
    return result;
  }

  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & entity_id) override {
    if (entity_id == "plugin_err") {
      return tl::make_unexpected(DataProviderErrorInfo{DataProviderError::Internal, "beta exploded", 502});
    }
    if (entity_id == "plugin_map") {
      nlohmann::json by_point = nlohmann::json::object();
      for (const char * point : {"alpha", "beta", "gamma"}) {
        by_point[point] = {{"id", point}, {"name", point}, {"category", "currentData"}};
      }
      return dto::DataListResult{{{"items", by_point}}};
    }
    nlohmann::json items = nlohmann::json::array();
    for (const char * point : {"alpha", "beta", "gamma"}) {
      if (entity_id == "plugin_ids") {
        items.push_back({{"id", point}, {"name", point}, {"category", "currentData"}});
      } else {
        items.push_back({{"name", point}, {"category", "currentData"}});
      }
    }
    nlohmann::json dropped = nlohmann::json::array();
    for (const char * point : {"beta", "alpha"}) {
      dropped.push_back({{"peer", ""}, {"reason", "malformed"}, {"source_id", point}});
    }
    return dto::DataListResult{
        {{"items", items},
         {"x-medkit", {{"total_count", items.size()}, {"peer_dropped_items", dropped}, {"note", "beta is broken"}}}}};
  }

  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & /*entity_id*/,
                                                                const std::string & resource_name) override {
    return dto::DataValue{{{"id", resource_name}, {"data", 1}}};
  }

  tl::expected<dto::DataWriteResult, DataProviderErrorInfo> write_data(const std::string & /*entity_id*/,
                                                                       const std::string & /*resource_name*/,
                                                                       const nlohmann::json & /*value*/) override {
    return tl::make_unexpected(DataProviderErrorInfo{DataProviderError::Internal, "read only", 405});
  }

  tl::expected<dto::Collection<dto::OperationItem>, OperationProviderErrorInfo>
  list_operations(const std::string & entity_id) override {
    dto::Collection<dto::OperationItem> collection;
    for (const char * point : {"alpha", "beta", "gamma"}) {
      dto::OperationItem item;
      item.id = point;
      item.name = point;
      collection.items.push_back(std::move(item));
    }
    dto::XMedkitCollection xm;
    xm.total_count = collection.items.size();
    xm.peer_dropped_items = std::vector<dto::DroppedItem>{{"", "malformed", "beta"}, {"", "malformed", "alpha"}};
    if (entity_id == "plugin_ids") {
      collection.x_medkit = std::move(xm);
    }
    return collection;
  }

  tl::expected<dto::OperationExecutionResult, OperationProviderErrorInfo>
  execute_operation(const std::string & /*entity_id*/, const std::string & /*operation_name*/,
                    const nlohmann::json & /*parameters*/) override {
    return tl::make_unexpected(OperationProviderErrorInfo{OperationProviderError::Rejected, "not executable", 405});
  }

  tl::expected<dto::LifecycleStatusResponse, LifecycleProviderErrorInfo>
  get_status(const std::string & /*entity_id*/) override {
    dto::LifecycleStatusResponse status;
    status.status = "ready";
    // The handler replaces each present transition with the entity's own URI.
    status.start = "";
    status.restart = "";
    status.force_restart = "";
    status.shutdown = "";
    status.force_shutdown = "";
    return status;
  }

  tl::expected<std::monostate, LifecycleProviderErrorInfo>
  request_transition(const std::string & /*entity_id*/, std::string_view /*transition*/) override {
    return tl::make_unexpected(
        LifecycleProviderErrorInfo{LifecycleProviderError::Unsupported, "no transitions run here", 501});
  }

  void shutdown() override {
  }
};

}  // namespace ros2_medkit_integration_tests

extern "C" GATEWAY_PLUGIN_EXPORT int plugin_api_version() {
  return ros2_medkit_gateway::PLUGIN_API_VERSION;
}

extern "C" GATEWAY_PLUGIN_EXPORT ros2_medkit_gateway::GatewayPlugin * create_plugin() {
  return new ros2_medkit_integration_tests::ListTestPlugin();
}

extern "C" GATEWAY_PLUGIN_EXPORT ros2_medkit_gateway::IntrospectionProvider *
get_introspection_provider(ros2_medkit_gateway::GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_integration_tests::ListTestPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT ros2_medkit_gateway::DataProvider *
get_data_provider(ros2_medkit_gateway::GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_integration_tests::ListTestPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT ros2_medkit_gateway::OperationProvider *
get_operation_provider(ros2_medkit_gateway::GatewayPlugin * plugin) {
  return static_cast<ros2_medkit_integration_tests::ListTestPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT ros2_medkit_gateway::LifecycleProvider *
get_lifecycle_provider(ros2_medkit_gateway::GatewayPlugin * plugin) {
  // Without the variable the gateway builds the status of these entities from its cache.
  if (std::getenv("LIST_TEST_PLUGIN_LIFECYCLE") == nullptr) {
    return nullptr;
  }
  return static_cast<ros2_medkit_integration_tests::ListTestPlugin *>(plugin);
}
