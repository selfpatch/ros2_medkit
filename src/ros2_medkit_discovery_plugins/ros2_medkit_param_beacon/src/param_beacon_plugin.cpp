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

#include "ros2_medkit_param_beacon/param_beacon_plugin.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_beacon_common/beacon_response_builder.hpp"

using ros2_medkit_beacon::BeaconEntityMapper;
using ros2_medkit_beacon::BeaconHint;
using ros2_medkit_beacon::BeaconHintStore;
using ros2_medkit_beacon::validate_beacon_hint;
using ros2_medkit_beacon::ValidationLimits;
using ros2_medkit_gateway::GatewayPlugin;
using ros2_medkit_gateway::IntrospectionInput;
using ros2_medkit_gateway::IntrospectionProvider;
using ros2_medkit_gateway::IntrospectionResult;
using ros2_medkit_gateway::PLUGIN_API_VERSION;
using ros2_medkit_gateway::PluginContext;
using ros2_medkit_gateway::SovdEntityType;

ParameterBeaconPlugin::~ParameterBeaconPlugin() noexcept {
  // shutdown() can throw std::system_error when it locks clients_mutex_. An exception leaving this
  // destructor terminates the process.
  try {
    shutdown();
  } catch (...) {
  }
}

std::string ParameterBeaconPlugin::name() const {
  return "parameter_beacon";
}

void ParameterBeaconPlugin::configure(const nlohmann::json & config) {
  parameter_prefix_ = config.value("parameter_prefix", std::string("ros2_medkit.discovery"));
  poll_interval_ = std::chrono::duration<double>(config.value("poll_interval_sec", 5.0));
  poll_budget_sec_ = config.value("poll_budget_sec", 10.0);
  param_timeout_sec_ = config.value("param_timeout_sec", 2.0);

  auto beacon_ttl = config.value("beacon_ttl_sec", 15.0);
  auto beacon_expiry = config.value("beacon_expiry_sec", 300.0);

  // max_hints is checked as int64 before it narrows. An integer outside 1 to kMaxHints becomes the nearer
  // bound. Any other value, a double included, is rejected and the default stays.
  auto read_max_hints = [this, &config]() -> std::size_t {
    const auto it = config.find("max_hints");
    if (it == config.end()) {
      return kDefaultMaxHints;
    }
    if (!it->is_number_integer()) {
      std::ostringstream message;
      message << std::setprecision(12) << "max_hints ";
      if (it->is_number_float()) {
        message << it->get<double>();
      } else {
        message << it->dump();
      }
      message << " is not an integer, using " << kDefaultMaxHints;
      log_warn(message.str());
      return kDefaultMaxHints;
    }
    // Only an unsigned JSON integer can exceed int64; it is above kMaxHints either way.
    constexpr auto kInt64Max = std::numeric_limits<std::int64_t>::max();
    const bool beyond_int64 =
        it->is_number_unsigned() && it->get<std::uint64_t>() > static_cast<std::uint64_t>(kInt64Max);
    const std::int64_t value = beyond_int64 ? kInt64Max : it->get<std::int64_t>();
    const std::int64_t clamped = std::clamp<std::int64_t>(value, 1, kMaxHints);
    if (clamped != value) {
      log_warn("max_hints clamped from " + it->dump() + " to " + std::to_string(clamped));
    }
    return static_cast<std::size_t>(clamped);
  };
  const std::size_t max_hints = read_max_hints();

  // A duration above kMaxSeconds, +inf included, becomes kMaxSeconds. NaN and a duration below the
  // minimum become the minimum.
  auto clamp_seconds = [this](const char * key, double value, double minimum) {
    // In-range test negated so NaN fails it. Do not apply clang-tidy's De Morgan rewrite: it lets NaN through.
    // NOLINTNEXTLINE(readability-simplify-boolean-expr)
    if (!(std::isfinite(value) && value >= minimum && value <= kMaxSeconds)) {
      const double clamped = value > kMaxSeconds ? kMaxSeconds : minimum;
      std::ostringstream message;
      message << std::setprecision(12) << key << " clamped from " << value << " to " << clamped;
      log_warn(message.str());
      return clamped;
    }
    return value;
  };
  poll_interval_ = std::chrono::duration<double>(clamp_seconds("poll_interval_sec", poll_interval_.count(), 0.1));
  poll_budget_sec_ = clamp_seconds("poll_budget_sec", poll_budget_sec_, 0.1);
  param_timeout_sec_ = clamp_seconds("param_timeout_sec", param_timeout_sec_, 0.1);
  beacon_ttl = clamp_seconds("beacon_ttl_sec", beacon_ttl, 0.1);
  beacon_expiry = clamp_seconds("beacon_expiry_sec", beacon_expiry, 1.0);

  // Config validation
  if (beacon_ttl <= poll_interval_.count()) {
    log_warn(
        "beacon_ttl_sec <= poll_interval_sec: hints will stale between polls. Auto-setting ttl = 3 "
        "* poll_interval");
    beacon_ttl = poll_interval_.count() * 3.0;
  }
  if (beacon_expiry <= beacon_ttl) {
    log_warn("beacon_expiry_sec <= beacon_ttl_sec. Auto-setting expiry = 10 * ttl");
    beacon_expiry = beacon_ttl * 10.0;
  }
  if (poll_budget_sec_ <= param_timeout_sec_) {
    log_warn("poll_budget_sec <= param_timeout_sec: at most one node polled per cycle");
  }

  BeaconHintStore::Config store_config;
  store_config.beacon_ttl_sec = beacon_ttl;
  store_config.beacon_expiry_sec = beacon_expiry;
  store_config.max_hints = max_hints;
  store_ = std::make_unique<BeaconHintStore>(store_config);

  BeaconEntityMapper::Config mapper_config;
  mapper_config.allow_new_entities = config.value("allow_new_entities", false);
  mapper_ = BeaconEntityMapper(mapper_config);
}

void ParameterBeaconPlugin::set_context(PluginContext & context) {
  ctx_ = as_ros_plugin_context(context);
  gateway_fqn_ = ctx_->node()->get_fully_qualified_name();

  if (!store_) {
    store_ = std::make_unique<BeaconHintStore>();
  }

  // Create dedicated node for parameter client operations
  rclcpp::NodeOptions options;
  // The gateway's context: a host that runs the gateway on a private context never
  // initialises the default one.
  options.context(ctx_->node()->get_node_base_interface()->get_context());
  options.start_parameter_services(false);
  options.start_parameter_event_publisher(false);
  options.use_global_arguments(false);
  param_node_ = std::make_shared<rclcpp::Node>(ros2_medkit_gateway::ros2_common::kParamBeaconNodeName, options);
  // Join rclcpp's graph listener now. wait_for_service() would join it on first use, and a join
  // after rclcpp shuts down fails half-way, so ~NodeGraph later throws and terminates the process.
  param_node_->get_node_graph_interface()->get_graph_event();

  // Set default client factory if not injected (tests inject mock factory)
  if (!client_factory_) {
    auto node = param_node_;
    const std::chrono::duration<double> timeout(param_timeout_sec_);
    client_factory_ = [node, timeout](const std::string & target) {
      return std::make_shared<ros2_medkit_param_beacon::RealParameterClient>(node, target, timeout);
    };
  }

  // Register vendor extension capability
  ctx_->register_capability(SovdEntityType::APP, "x-medkit-param-beacon");
  ctx_->register_capability(SovdEntityType::COMPONENT, "x-medkit-param-beacon");

  // Start polling thread
  shutdown_requested_ = false;
  poll_thread_ = std::thread([this]() {
    poll_loop();
  });

  RCLCPP_INFO(ctx_->node()->get_logger(), "ParameterBeaconPlugin: polling '%s.*' every %.1fs",
              parameter_prefix_.c_str(), poll_interval_.count());
}

void ParameterBeaconPlugin::shutdown() {
  if (shutdown_requested_.exchange(true)) {
    return;
  }
  shutdown_cv_.notify_one();
  if (poll_thread_.joinable()) {
    poll_thread_.join();
  }
  {
    std::lock_guard<std::mutex> lock(clients_mutex_);
    clients_.clear();
    backoff_counts_.clear();
    skip_remaining_.clear();
  }
  // With the default client factory, which holds a copy of the node, ~Node runs when client_factory_ is destroyed.
  param_node_.reset();
}

std::vector<GatewayPlugin::PluginRoute> ParameterBeaconPlugin::get_routes() {
  std::vector<GatewayPlugin::PluginRoute> routes;
  for (const auto * entity_type : {"apps", "components"}) {
    std::string pattern = std::string(entity_type) + R"(/([^/]+)/x-medkit-param-beacon)";
    routes.push_back(
        {"GET", pattern,
         [this](const ros2_medkit_gateway::PluginRequest & req, ros2_medkit_gateway::PluginResponse & res) {
           auto entity_id = req.path_param(1);

           auto entity = ctx_->validate_entity_for_route(req, res, entity_id);
           if (!entity) {
             return;
           }

           auto stored = store_->get(entity_id);
           if (!stored) {
             res.send_error(404, "x-medkit-beacon-not-found", "No beacon data for entity");
             return;
           }

           res.send_json(ros2_medkit_beacon::build_beacon_response(entity_id, *stored));
         }});
  }
  return routes;
}

IntrospectionResult ParameterBeaconPlugin::introspect(const IntrospectionInput & input) {
  // Cache node list for poll thread
  {
    std::unique_lock<std::shared_mutex> lock(nodes_mutex_);
    poll_targets_.clear();
    for (const auto & app : input.apps) {
      if (app.is_online && app.bound_fqn.has_value()) {
        poll_targets_.push_back(*app.bound_fqn);
      }
    }
  }

  auto snapshot = store_->evict_and_snapshot();
  auto result = mapper_.map(snapshot, input);

  {
    std::lock_guard<std::mutex> lock(skipped_mutex_);
    for (const auto & stored : snapshot) {
      if (result.metadata.find(stored.hint.entity_id) == result.metadata.end()) {
        if (logged_skipped_entities_.size() >= 1000) {
          logged_skipped_entities_.clear();
        }
        if (logged_skipped_entities_.insert(stored.hint.entity_id).second) {
          log_info("Beacon entity '" + stored.hint.entity_id +
                   "' not in known entities (allow_new_entities=false), skipped");
        }
      }
    }
  }

  return result;
}

// --- Polling logic ---

void ParameterBeaconPlugin::poll_loop() {
  while (!shutdown_requested_.load()) {
    poll_cycle();
    std::unique_lock<std::mutex> lock(shutdown_mutex_);
    shutdown_cv_.wait_for(lock, poll_interval_, [this] {
      return shutdown_requested_.load();
    });
  }
}

void ParameterBeaconPlugin::poll_cycle() {
  if (shutdown_requested_.load()) {
    return;
  }
  // Get targets: prefer introspection-provided list, fall back to ROS graph discovery
  std::vector<std::string> targets;
  {
    std::shared_lock<std::shared_mutex> lock(nodes_mutex_);
    targets = poll_targets_;
  }

  if (targets.empty() && param_node_) {
    // No introspection targets available (e.g., not in hybrid mode).
    // Discover nodes directly from the ROS 2 graph. rclcpp throws
    // "rcl node's context is invalid" if the poll timer fires between
    // SIGINT handling and the executor stopping; swallow it so the
    // shutdown path isn't aborted by std::terminate.
    // The reader leaves out the leftovers of nodes it saw running (see GraphNodeListReader).
    std::vector<std::pair<std::string, std::string>> names_and_ns;
    try {
      names_and_ns = graph_node_reader_.read(*param_node_->get_node_graph_interface()).nodes;
    } catch (const std::runtime_error & ex) {
      RCLCPP_DEBUG(param_node_->get_logger(), "Reading the node list threw during shutdown: %s", ex.what());
      return;
    }
    for (const auto & [name, ns] : names_and_ns) {
      // Skip hidden nodes (leading underscore, the gateway's helper nodes among them) and the gateway:
      // they carry no beacon.
      if (name.empty() || name[0] == '_') {
        continue;
      }
      auto fqn = ros2_medkit_gateway::ros2_common::graph_node_fqn(name, ns);
      if (fqn == gateway_fqn_) {
        continue;
      }
      targets.push_back(std::move(fqn));
    }
  }

  evict_stale_clients(targets);
  if (targets.empty()) {
    return;
  }

  auto cycle_start = std::chrono::steady_clock::now();
  auto n = targets.size();

  for (size_t i = 0; i < n; ++i) {
    // Budget check
    auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_start).count();
    if (elapsed >= poll_budget_sec_) {
      break;
    }

    auto idx = (start_offset_ + i) % n;
    const auto & fqn = targets[idx];

    // Check backoff
    auto skip_it = skip_remaining_.find(fqn);
    if (skip_it != skip_remaining_.end() && skip_it->second > 0) {
      --skip_it->second;
      continue;
    }

    poll_node(fqn);
  }

  start_offset_ = (start_offset_ + 1) % n;
}

void ParameterBeaconPlugin::poll_node(const std::string & fqn) {
  try {
    auto client = get_or_create_client(fqn);

    // NOTE: Mutex is held across blocking RPCs (wait_for_service + list_parameters +
    // get_parameters). Nodes are polled sequentially. With param_timeout_sec=T and N nodes,
    // worst-case cycle time is N*T seconds. Acceptable for typical deployments (<50 nodes).
    std::lock_guard<std::mutex> ops_lock(param_ops_mutex_);

    if (!client->wait_for_service(std::chrono::duration<double>(param_timeout_sec_))) {
      back_off(fqn);
      return;
    }
    auto list_result = client->list_parameters({parameter_prefix_}, 0);
    std::vector<rclcpp::Parameter> params;
    if (!list_result.names.empty()) {
      params = client->get_parameters(list_result.names);
    }

    // The node answered, so it is not backed off. An answer without values stores no hint.
    backoff_counts_.erase(fqn);
    skip_remaining_.erase(fqn);

    auto hint = parse_parameters(fqn, params);
    if (hint.entity_id.empty()) {
      return;
    }

    auto result = validate_beacon_hint(hint, limits_);
    if (!result.valid) {
      log_warn("Beacon hint rejected for '" + hint.entity_id + "': " + result.reason);
      return;
    }

    if (!store_->update(hint)) {
      if (!capacity_warned_) {
        log_warn("BeaconHintStore capacity reached (max_hints=" + std::to_string(store_->size()) +
                 "). New entities will not be tracked.");
        capacity_warned_ = true;
      }
    }
  } catch (const std::exception &) {
    // No answer in time, or the node disappeared.
    back_off(fqn);
  }
}

void ParameterBeaconPlugin::back_off(const std::string & fqn) {
  auto & count = backoff_counts_[fqn];
  if (count < 100) {
    ++count;  // cap to prevent overflow
  }
  skip_remaining_[fqn] = std::min(1 << std::min(count - 1, 3), 8);
}

BeaconHint ParameterBeaconPlugin::parse_parameters(const std::string & /*fqn*/,
                                                   const std::vector<rclcpp::Parameter> & params) {
  BeaconHint hint;
  hint.received_at = std::chrono::steady_clock::now();

  std::string metadata_prefix = parameter_prefix_ + ".metadata.";

  for (const auto & param : params) {
    const auto & param_name = param.get_name();

    // Strip prefix to get the field name
    if (param_name.rfind(parameter_prefix_ + ".", 0) != 0) {
      continue;
    }
    auto field = param_name.substr(parameter_prefix_.size() + 1);

    // Handle metadata sub-parameters
    if (param_name.rfind(metadata_prefix, 0) == 0) {
      auto key = param_name.substr(metadata_prefix.size());
      if (param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
        hint.metadata[key] = param.as_string();
      }
      continue;
    }

    // Map known fields
    if (field == "entity_id" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.entity_id = param.as_string();
    } else if (field == "stable_id" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.stable_id = param.as_string();
    } else if (field == "display_name" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.display_name = param.as_string();
    } else if (field == "component_id" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.component_id = param.as_string();
    } else if (field == "transport_type" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.transport_type = param.as_string();
    } else if (field == "negotiated_format" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.negotiated_format = param.as_string();
    } else if (field == "process_name" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.process_name = param.as_string();
    } else if (field == "hostname" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
      hint.hostname = param.as_string();
    } else if (field == "process_id" && param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      auto val = param.as_int();
      if (val >= 0 && val <= static_cast<int64_t>(UINT32_MAX)) {
        hint.process_id = static_cast<uint32_t>(val);
      }
    } else if (field == "function_ids" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
      hint.function_ids = param.as_string_array();
    } else if (field == "depends_on" && param.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
      hint.depends_on = param.as_string_array();
    }
    // Unknown fields or type mismatches: silently skip
  }

  return hint;
}

std::shared_ptr<ros2_medkit_param_beacon::ParameterClientInterface>
ParameterBeaconPlugin::get_or_create_client(const std::string & fqn) {
  std::lock_guard<std::mutex> lock(clients_mutex_);
  auto it = clients_.find(fqn);
  if (it != clients_.end()) {
    return it->second;
  }
  auto client = client_factory_(fqn);
  clients_[fqn] = client;
  return client;
}

void ParameterBeaconPlugin::evict_stale_clients(const std::vector<std::string> & targets) {
  const std::unordered_set<std::string> current(targets.begin(), targets.end());
  std::lock_guard<std::mutex> clients_lock(clients_mutex_);

  for (auto it = clients_.begin(); it != clients_.end();) {
    if (current.count(it->first) == 0) {
      backoff_counts_.erase(it->first);
      skip_remaining_.erase(it->first);
      it = clients_.erase(it);
    } else {
      ++it;
    }
  }
}

// --- Plugin exports ---

extern "C" GATEWAY_PLUGIN_EXPORT int plugin_api_version() {
  return PLUGIN_API_VERSION;
}

extern "C" GATEWAY_PLUGIN_EXPORT GatewayPlugin * create_plugin() {
  return new ParameterBeaconPlugin();
}

extern "C" GATEWAY_PLUGIN_EXPORT IntrospectionProvider * get_introspection_provider(GatewayPlugin * plugin) {
  return static_cast<ParameterBeaconPlugin *>(plugin);
}
