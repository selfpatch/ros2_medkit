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

#include <atomic>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/condition_evaluator.hpp"
#include "ros2_medkit_gateway/core/plugins/gateway_plugin.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_context.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_types.hpp"
#include "ros2_medkit_gateway/core/providers/data_provider.hpp"
#include "ros2_medkit_gateway/core/providers/fault_provider.hpp"
#include "ros2_medkit_gateway/core/providers/introspection_provider.hpp"
#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"

using namespace ros2_medkit_gateway;

/**
 * @brief Demo plugin mimicking a PLC protocol bridge (.so for integration tests).
 *
 * Introspects one external app entity ("test_plc_app") whose current values are
 * served by DataProvider::list_data with per-item "value" fields, like the
 * OPC-UA plugin. Used by test_entity_freeze_frame.test.py to prove a fault
 * reported under the app's bare id carries a zero-config freeze-frame of the
 * entity's own values.
 *
 * With `cross_type_duplicate: true` in its config it also introspects a
 * Function under the Component's id, an entity the gateway refuses: the id a
 * provider is called with has to name one of the plugin's entities.
 *
 * It registers two capabilities on its App: x-test-plc-typed through the typed
 * call, and x-test-plc-by-id through the id-only one, which the gateway applies
 * only while one entity holds the id.
 *
 * `app_id` and `app_component_id` in its config rename its App and the
 * Component it sits on (defaults "test_plc_app" and "test_plc"), so the App can
 * sit on a manifest Component of its own id. It registers the trigger condition
 * x-test-every-change, which fires on every evaluation, also of an unchanged
 * value: a trigger with it gets one event per change it matches.
 *
 * With `record_fault_changes: true` it subscribes to the "faults" changes of
 * the notifier with a filter without a type and one per App, Component and
 * Function, and serves what each got on GET x-test/fault-changes.
 */
class TestDataProviderPlugin : public GatewayPlugin,
                               public IntrospectionProvider,
                               public DataProvider,
                               public ManagerBackedFaultProvider {
 public:
  static constexpr const char * kAppId = "test_plc_app";
  static constexpr const char * kEveryChangeCondition = "x-test-every-change";

  std::string name() const override {
    return "test_data_provider";
  }

  void configure(const nlohmann::json & config) override {
    cross_type_duplicate_ = config.value("cross_type_duplicate", false);
    app_id_ = config.value("app_id", std::string(kAppId));
    app_component_id_ = config.value("app_component_id", std::string("test_plc"));
    record_fault_changes_ = config.value("record_fault_changes", false);
    fault_code_ = config.value("fault_code", std::string{});
    auto_cleared_codes_ = config.value("auto_cleared_codes", std::vector<std::string>{});
  }

  std::vector<PluginRoute> get_routes() override {
    if (!record_fault_changes_) {
      return {};
    }
    return {{"GET", "x-test/fault-changes", [this](const PluginRequest &, PluginResponse & res) {
               std::lock_guard<std::mutex> lock(changes_mutex_);
               res.send_json({{"subscribed", subscribed_.load()}, {"changes", fault_changes_}});
             }}};
  }

  void shutdown() override {
    std::lock_guard<std::mutex> lock(subscribe_mutex_);
    for (auto id : fault_subscriptions_) {
      notifier_->unsubscribe(id);
    }
    fault_subscriptions_.clear();
  }

  void set_context(PluginContext & context) override {
    ctx_ = &context;
  }

  // --- IntrospectionProvider ---
  IntrospectionResult introspect(const IntrospectionInput & /*input*/) override {
    IntrospectionResult result;

    // The gateway node creates its condition registry after set_context(), so
    // the condition is registered on the first refresh that finds it.
    auto * conditions = ctx_ != nullptr ? ctx_->get_condition_registry() : nullptr;
    if (conditions != nullptr && !conditions->get(kEveryChangeCondition)) {
      conditions->register_condition(kEveryChangeCondition, std::make_shared<EveryChangeEvaluator>());
    }
    // The notifier is created after set_context() too.
    if (record_fault_changes_) {
      subscribe_to_fault_changes();
    }

    Area area;
    area.id = "test_plc_area";
    area.name = "Test PLC Cell";
    area.namespace_path = "/test_plc_area";
    area.source = "plugin";
    result.new_entities.areas.push_back(std::move(area));

    Component comp;
    comp.id = "test_plc";
    comp.name = "Test PLC Runtime";
    comp.namespace_path = "/test_plc_area";
    comp.fqn = "/test_plc_area/test_plc";
    comp.area = "test_plc_area";
    comp.source = "plugin";
    result.new_entities.components.push_back(std::move(comp));

    App app;
    app.id = app_id_;
    app.name = "Test PLC Process";
    app.component_id = app_component_id_;
    app.external = true;  // faults report under the bare app id, not a ROS FQN
    app.is_online = true;
    app.source = "plugin";
    result.new_entities.apps.push_back(std::move(app));

    if (ctx_ != nullptr) {
      ctx_->register_entity_capability(SovdEntityType::APP, app_id_, "x-test-plc-typed");
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      ctx_->register_entity_capability(app_id_, "x-test-plc-by-id");
#pragma GCC diagnostic pop
    }

    if (cross_type_duplicate_) {
      Function func;
      func.id = "test_plc";
      func.name = "Test PLC Function";
      func.hosts = {app_id_};
      func.source = "plugin";
      result.new_entities.functions.push_back(std::move(func));
    }

    return result;
  }

  // --- DataProvider ---
  tl::expected<dto::DataListResult, DataProviderErrorInfo> list_data(const std::string & entity_id) override {
    if (entity_id != app_id_) {
      return tl::make_unexpected(
          DataProviderErrorInfo{DataProviderError::EntityNotFound, "No data for entity: " + entity_id, 404});
    }
    nlohmann::json items = nlohmann::json::array();
    items.push_back({{"id", "temperature"},
                     {"name", "Temperature"},
                     {"category", "currentData"},
                     {"value", 42.5},
                     {"unit", "degC"}});
    items.push_back(
        {{"id", "pressure"}, {"name", "Pressure"}, {"category", "currentData"}, {"value", 3.2}, {"unit", "bar"}});
    // Names that need percent-encoding in a URI, like PLC symbols.
    items.push_back({{"id", "\"DB1\".temp"}, {"name", "DB1 temp"}, {"category", "currentData"}, {"value", 7.5}});
    items.push_back({{"id", "Motor Speed"}, {"name", "Motor Speed"}, {"category", "currentData"}, {"value", 1450}});
    return dto::DataListResult{nlohmann::json{{"items", std::move(items)}}};
  }

  tl::expected<dto::DataValue, DataProviderErrorInfo> read_data(const std::string & entity_id,
                                                                const std::string & resource_name) override {
    auto list = list_data(entity_id);
    if (!list) {
      return tl::make_unexpected(list.error());
    }
    for (const auto & item : list->content["items"]) {
      if (item.value("id", "") == resource_name) {
        return dto::DataValue{nlohmann::json{{"id", resource_name}, {"value", item["value"]}}};
      }
    }
    return tl::make_unexpected(
        DataProviderErrorInfo{DataProviderError::ResourceNotFound, "No such resource: " + resource_name, 404});
  }

  tl::expected<dto::DataWriteResult, DataProviderErrorInfo> write_data(const std::string & /*entity_id*/,
                                                                       const std::string & resource_name,
                                                                       const nlohmann::json & /*value*/) override {
    return tl::make_unexpected(
        DataProviderErrorInfo{DataProviderError::ReadOnly, "Resource is read-only: " + resource_name, 405});
  }

  // The audit fixture supplies its own fault. Otherwise project the manager's
  // records via PluginContext like the OPC-UA plugin.
  bool uses_fault_manager() const noexcept override {
    return fault_code_.empty();
  }

  tl::expected<dto::FaultListResult, FaultProviderErrorInfo> list_faults(const std::string & entity_id) override {
    nlohmann::json items = nlohmann::json::array();
    if (!fault_code_.empty()) {
      items.push_back({{"code", fault_code_}});
    } else if (ctx_ != nullptr) {
      auto faults = ctx_->list_entity_faults(own_entity_type(entity_id), entity_id);
      if (faults.is_object() && faults.contains("error_code")) {
        return tl::make_unexpected(
            FaultProviderErrorInfo{FaultProviderError::TransportError, "Fault storage unavailable", 503});
      }
      if (faults.is_array()) {
        for (const auto & f : faults) {
          items.push_back({{"code", f.value("fault_code", "")},
                           {"severity", f.value("severity", 0)},
                           {"status", f.value("status", "")}});
        }
      }
    }
    return dto::FaultListResult{nlohmann::json{{"items", std::move(items)}}};
  }

  tl::expected<dto::FaultDetailResult, FaultProviderErrorInfo> get_fault(const std::string & /*entity_id*/,
                                                                         const std::string & fault_code) override {
    return tl::make_unexpected(
        FaultProviderErrorInfo{FaultProviderError::FaultNotFound, "Fault not found: " + fault_code, 404});
  }

  tl::expected<dto::FaultClearResult, FaultProviderErrorInfo> clear_fault(const std::string & /*entity_id*/,
                                                                          const std::string & fault_code) override {
    nlohmann::json result = {{"code", fault_code}, {"cleared", true}};
    if (!auto_cleared_codes_.empty()) {
      result["auto_cleared_codes"] = auto_cleared_codes_;
    }
    return dto::FaultClearResult{std::move(result)};
  }

 private:
  /// Subscribes the fault filters once the notifier exists.
  void subscribe_to_fault_changes() {
    std::lock_guard<std::mutex> lock(subscribe_mutex_);
    auto * notifier = ctx_ != nullptr ? ctx_->get_resource_change_notifier() : nullptr;
    if (notifier == nullptr || !fault_subscriptions_.empty()) {
      return;
    }
    const std::vector<std::pair<std::string, SovdEntityType>> filters{{"untyped", SovdEntityType::UNKNOWN},
                                                                      {"app", SovdEntityType::APP},
                                                                      {"component", SovdEntityType::COMPONENT},
                                                                      {"function", SovdEntityType::FUNCTION}};
    {
      std::lock_guard<std::mutex> changes_lock(changes_mutex_);
      for (const auto & filter : filters) {
        fault_changes_[filter.first] = nlohmann::json::array();
      }
    }
    for (const auto & [name, type] : filters) {
      NotifierFilter filter;
      filter.collection = "faults";
      filter.entity_type = type;
      fault_subscriptions_.push_back(notifier->subscribe(filter, [this, label = name](const ResourceChange & change) {
        nlohmann::json types = nlohmann::json::array();
        for (auto holder : change.entity_types) {
          types.push_back(type_name(holder));
        }
        std::lock_guard<std::mutex> changes_lock(changes_mutex_);
        fault_changes_[label].push_back({{"entity_id", change.entity_id},
                                         {"entity_type", type_name(change.entity_type)},
                                         {"entity_types", std::move(types)},
                                         {"code", change.value.value("fault_code", "")}});
      }));
    }
    notifier_ = notifier;
    subscribed_ = true;
  }

  static std::string type_name(SovdEntityType type) {
    switch (type) {
      case SovdEntityType::AREA:
        return "Area";
      case SovdEntityType::COMPONENT:
        return "Component";
      case SovdEntityType::APP:
        return "App";
      case SovdEntityType::FUNCTION:
        return "Function";
      case SovdEntityType::SERVER:
        return "Server";
      case SovdEntityType::UNKNOWN:
        break;
    }
    return "Unknown";
  }

  /// Fires on every evaluation.
  class EveryChangeEvaluator : public ConditionEvaluator {
   public:
    bool evaluate(const std::optional<nlohmann::json> & /*previous*/, const nlohmann::json & /*current*/,
                  const nlohmann::json & /*params*/) const override {
      return true;
    }
    tl::expected<void, std::string> validate_params(const nlohmann::json & /*params*/) const override {
      return {};
    }
  };

  /// The type of this plugin's entity `entity_id`: one id names one of them.
  static SovdEntityType own_entity_type(const std::string & entity_id) {
    if (entity_id == "test_plc_area") {
      return SovdEntityType::AREA;
    }
    if (entity_id == "test_plc") {
      return SovdEntityType::COMPONENT;
    }
    return SovdEntityType::APP;
  }

  PluginContext * ctx_{nullptr};
  bool cross_type_duplicate_{false};
  std::string app_id_{kAppId};
  std::string app_component_id_{"test_plc"};
  bool record_fault_changes_{false};
  std::string fault_code_;
  std::vector<std::string> auto_cleared_codes_;
  /// Guards notifier_ and fault_subscriptions_.
  std::mutex subscribe_mutex_;
  ResourceChangeNotifier * notifier_{nullptr};
  std::vector<NotifierSubscriptionId> fault_subscriptions_;
  std::atomic<bool> subscribed_{false};
  /// What each fault filter got, by filter name.
  std::mutex changes_mutex_;
  nlohmann::json fault_changes_ = nlohmann::json::object();
};

// --- Plugin exports ---

extern "C" GATEWAY_PLUGIN_EXPORT int plugin_api_version() {
  return PLUGIN_API_VERSION;
}

extern "C" GATEWAY_PLUGIN_EXPORT GatewayPlugin * create_plugin() {
  return new TestDataProviderPlugin();
}

extern "C" GATEWAY_PLUGIN_EXPORT IntrospectionProvider * get_introspection_provider(GatewayPlugin * plugin) {
  return static_cast<TestDataProviderPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT DataProvider * get_data_provider(GatewayPlugin * plugin) {
  return static_cast<TestDataProviderPlugin *>(plugin);
}

extern "C" GATEWAY_PLUGIN_EXPORT FaultProvider * get_fault_provider(GatewayPlugin * plugin) {
  return static_cast<TestDataProviderPlugin *>(plugin);
}
