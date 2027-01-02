// Copyright 2025 bburda, mfaferek93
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

#include "ros2_medkit_gateway/gateway_node.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "ros2_medkit_gateway/core/auth/auth_environment.hpp"
#include "ros2_medkit_gateway/core/auth/auth_requirement_policy.hpp"
#include "ros2_medkit_gateway/core/builtin_samplers.hpp"
#include "ros2_medkit_gateway/core/data/topic_data_provider.hpp"
#include "ros2_medkit_gateway/core/discovery/merge_types.hpp"
#include "ros2_medkit_gateway/core/discovery/refresh_debounce.hpp"
#include "ros2_medkit_gateway/core/entity_validation.hpp"
#include "ros2_medkit_gateway/core/faults/fault_scope.hpp"
#include "ros2_medkit_gateway/core/faults/sqlite_entity_freeze_frame_store.hpp"
#include "ros2_medkit_gateway/core/logs/log_scope.hpp"
#include "ros2_medkit_gateway/core/net/bind_address.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_entities.hpp"
#include "ros2_medkit_gateway/core/resource_switches.hpp"
#include "ros2_medkit_gateway/core/thread_pool_config.hpp"
#include "ros2_medkit_gateway/fault_manager_paths.hpp"
#include "ros2_medkit_gateway/param_utils.hpp"
#include "ros2_medkit_gateway/plugins/ros_plugin_context.hpp"
#include "ros2_medkit_gateway/ros2/ros2_log_sink.hpp"
#include "ros2_medkit_gateway/ros2/status/ros2_lifecycle_state_reader.hpp"

#include "ros2_medkit_gateway/core/http/handlers/sse_transport_provider.hpp"

using namespace std::chrono_literals;

namespace ros2_medkit_gateway {

namespace {

/// The `<resource>.enabled` parameters, read once at start.
ResourceSwitches read_resource_switches(const rclcpp::Node & node) {
  ResourceSwitches switches;
  for (const auto & resource_switch : ResourceSwitches::kSwitches) {
    if (!node.get_parameter(std::string(resource_switch.param) + ".enabled").as_bool()) {
      switches.turn_off(resource_switch.name);
    }
  }
  return switches;
}

// Parameter overrides by name, read without declaring the parameter. The map
// merges the params file, `-p` arguments and programmatic overrides.
using ParameterOverrides = std::map<std::string, rclcpp::ParameterValue>;

std::string override_string(const ParameterOverrides & overrides, const std::string & name) {
  const auto found = overrides.find(name);
  if (found == overrides.end()) {
    return std::string();
  }
  if (found->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
    throw std::invalid_argument(name + " must be a string");
  }
  return found->second.get<std::string>();
}

std::vector<std::string> override_string_array(const ParameterOverrides & overrides, const std::string & name) {
  const auto found = overrides.find(name);
  if (found == overrides.end()) {
    return {};
  }
  if (found->second.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
    throw std::invalid_argument(name + " must be a list of strings");
  }
  return found->second.get<std::vector<std::string>>();
}

// Runs before the Node base class is built. Both options make rclcpp declare the overrides, secrets
// and plugin config included, with their values, and publish them on /parameter_events.
const rclcpp::NodeOptions & checked_node_options(const rclcpp::NodeOptions & options) {
  if (options.automatically_declare_parameters_from_overrides()) {
    throw std::invalid_argument(
        "GatewayNode: NodeOptions::automatically_declare_parameters_from_overrides must be false: "
        "it would serve secrets and plugin config as parameters");
  }
  if (options.allow_undeclared_parameters()) {
    throw std::invalid_argument(
        "GatewayNode: NodeOptions::allow_undeclared_parameters must be false: "
        "it would serve secrets and plugin config as parameters");
  }
  return options;
}

}  // namespace

GatewayNode::GatewayNode(const rclcpp::NodeOptions & options)
  : Node("ros2_medkit_gateway", checked_node_options(options)) {
  log::set_sink(std::make_shared<Ros2LogSink>());
  RCLCPP_INFO(get_logger(), "Initializing ROS 2 Medkit Gateway...");

  // Declare parameters with defaults
  declare_parameter("server.host", "127.0.0.1");
  declare_parameter("server.port", 8080);

  // Thread-pool bounds (issue #440). Both pools default to a small fixed size
  // instead of scaling with the host core count, so the footprint stays the
  // same on a 4-core SBC and a 64-core server.
  //
  // executor_threads: the main executor delivers the node's own callbacks
  // (timers, graph events, subscriptions) and the service-response callbacks
  // that complete operation/action RPC futures. The RPC response callbacks
  // live in a shared Reentrant callback group (issue #575; see
  // ros2_common/callback_groups.hpp), so a second executor thread can
  // dispatch a response while a default-group callback (e.g. a discovery
  // refresh pass) is running - the default of 2 buys real RPC-response
  // parallelism. Timers and the SSE-fault / trigger-fault / rosout
  // subscriptions stay in the default MutuallyExclusive group on purpose:
  // refresh passes must stay serialized and those subscriptions rely on
  // in-order delivery. A single thread remains safe (a Reentrant group does
  // not require a second thread), and the blocking wait for an RPC runs on
  // the cpp-httplib pool thread (off the executor), never on an executor
  // thread, so it cannot deadlock the executor.
  //
  // http_thread_pool_size: each active SSE stream pins one worker for its
  // lifetime and each cold-/data wait parks one for up to
  // topic_sample_timeout_sec, so the pool defaults at or above
  // sse.max_clients + data_provider.cold_wait_cap (2 + 4 = 6) to avoid
  // starvation; main.cpp warns at startup if it is set below that sum. Both
  // values are clamped to a bounded range on read (see clamp_thread_count).
  declare_parameter("server.executor_threads", 2);
  declare_parameter("server.http_thread_pool_size", 6);

  // cpp-httplib keep-alive idle timeout (seconds). The library default (5s)
  // parks a request-pool worker on an idle keep-alive connection for that long;
  // with the small bounded pool above, a burst of short-lived client connections
  // (e.g. a client polling several endpoints per cycle) can pin every worker and
  // stall ordinary requests for up to one timeout per cycle. Defaulting to 2s
  // recovers workers quickly while retaining connection reuse for legitimate
  // clients. Clamped to [1, 3600] on read (see clamp_keep_alive_timeout).
  declare_parameter("server.keep_alive_timeout_sec", 2);
  {
    // Refused outside the range: the gateway does not start.
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description =
        "Longest wait (s) for closing connections of an earlier process to release the bind address; 0 = none";
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = 0;
    range.to_value = 300;
    range.step = 1;
    desc.integer_range.push_back(range);
    declare_parameter("server.bind_wait_sec", 70, desc);
  }
  // Safety-backstop refresh interval. Primary discovery refresh is driven
  // by rclcpp graph events; this only controls the periodic forced
  // refresh used when a graph event would otherwise be missed.
  declare_parameter("refresh_interval_ms", 30000);
  declare_parameter("discovery.refresh_debounce_ms", 1000);
  declare_parameter("fault_manager.namespace", "");
  declare_parameter("fault_manager.service_timeout_sec", 5.0);
  declare_parameter("cors.allowed_origins", std::vector<std::string>{});
  declare_parameter("cors.allowed_methods", std::vector<std::string>{"GET", "PUT", "POST", "DELETE", "OPTIONS"});
  declare_parameter("cors.allowed_headers", std::vector<std::string>{"Content-Type", "Accept"});
  declare_parameter("cors.allow_credentials", false);
  declare_parameter("cors.max_age_seconds", 86400);

  // SSE (Server-Sent Events) parameters
  // Concurrent SSE connections. Each one pins an HTTP pool worker for its
  // lifetime, so this is kept within the pool's budget: the default (2) plus
  // data_provider.cold_wait_cap (4) equals server.http_thread_pool_size (6),
  // leaving the pool able to cover the documented worst case. Raise the pool to
  // match if you raise this (main.cpp warns at startup otherwise). Clamped on
  // read.
  declare_parameter("sse.max_clients", 2);
  declare_parameter("sse.max_subscriptions", 100);  // Maximum active cyclic subscriptions across all entities
  declare_parameter("sse.max_duration_sec", 3600);  // Maximum subscription duration in seconds (1 hour default)
  // Comment interval on an idle fault stream. Transport disconnects are
  // checked separately; a TLS close_notify alone may still go undetected
  // until a later write fails.
  // Shorten it behind a proxy that drops idle connections sooner than 30 s.
  declare_parameter("sse.keepalive_interval_sec", 30);

  // Log management parameters
  declare_parameter("logs.buffer_size",
                    200);  // Ring buffer capacity per node; entries exceeding this are dropped (oldest first)

  // Entity cache capacity. Pre-reserves the cache backing stores so steady-state
  // refreshes below this entity count cause no structural reallocation.
  // Valid range: 16-1000000 (values outside this range are clamped with a warning).
  // Default: 256 (covers most production graphs with headroom).
  declare_parameter("entity_cache.capacity", 256);

  // Topic-sample default timeout used by the data-access path.
  declare_parameter("topic_sample_timeout_sec", 1.0);

  // Parameter-service tuning consumed by Ros2ParameterTransport. Declared
  // here alongside the rest of the gateway parameters; the transport reads
  // the resolved values via get_parameter() at construction time.
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = "Timeout for ROS 2 parameter service calls (configurations endpoint)";
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = 0.1;
    range.to_value = 10.0;
    desc.floating_point_range.push_back(range);
    declare_parameter("parameter_service_timeout_sec", 2.0, desc);
  }
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description = "Negative cache TTL for unavailable parameter services (0 = disabled)";
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = 0.0;
    range.to_value = 3600.0;
    desc.floating_point_range.push_back(range);
    declare_parameter("parameter_service_negative_cache_sec", 60.0, desc);
  }

  // TLS/HTTPS parameters
  declare_parameter("server.tls.enabled", false);
  declare_parameter("server.tls.cert_file", "");
  declare_parameter("server.tls.key_file", "");
  declare_parameter("server.tls.ca_file", "");
  declare_parameter("server.tls.min_version", "1.2");
  declare_parameter("server.tls.require_client_cert", false);

  // Authentication parameters (REQ_INTEROP_086, REQ_INTEROP_087)
  declare_parameter("auth.enabled", false);
  // Opt-out of protected mode: without authentication the gateway binds only a loopback address.
  declare_parameter("server.allow_unauthenticated_remote", false);
  declare_parameter("auth.jwt_public_key", "");
  declare_parameter("auth.jwt_algorithm", "HS256");
  declare_parameter("auth.token_expiry_seconds", 3600);
  declare_parameter("auth.refresh_token_expiry_seconds", 86400);
  {
    // Refused outside the range: the gateway does not start.
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.description =
        "Login refresh records kept per client, revoked ones included. A login at the cap drops the client's oldest "
        "unrevoked one; when revoked ones fill it, the login answers 429. Revocations of tokens without a login record "
        "here have a count of their own at the same cap; when it is full, a revocation answers 503.";
    rcl_interfaces::msg::IntegerRange range;
    range.from_value = AuthConfig::kMinRefreshTokensPerClient;
    range.to_value = AuthConfig::kMaxRefreshTokensPerClient;
    range.step = 1;
    desc.integer_range.push_back(range);
    declare_parameter("auth.max_refresh_tokens_per_client", 100, desc);
  }
  declare_parameter("auth.require_auth_for", "write");
  declare_parameter("auth.issuer", "ros2_medkit_gateway");
  declare_parameter("auth.public_routes", std::vector<std::string>{});

  rcl_interfaces::msg::ParameterDescriptor audit_parameters;
  audit_parameters.read_only = true;
  declare_parameter("audit.enabled", false, audit_parameters);
  declare_parameter("audit.record_for", "write", audit_parameters);
  declare_parameter("audit.exclude_paths", std::vector<std::string>{}, audit_parameters);

  // Per-role lists narrowing what the built-in role table allows. Only the
  // twelve keys below exist; any other key under `auth.roles` is refused.
  const std::array<const char *, 3> list_roles = {"viewer", "operator", "configurator"};
  const std::array<const char *, 4> list_methods = {"GET", "POST", "PUT", "DELETE"};
  const auto list_key = [](const char * role, const char * method) {
    std::string key = "auth.roles.";
    key += role;
    key += '.';
    key += method;
    return key;
  };
  std::set<std::string> list_keys;
  for (const char * role : list_roles) {
    for (const char * method : list_methods) {
      list_keys.insert(list_key(role, method));
    }
  }
  for (const auto & override_entry : get_node_parameters_interface()->get_parameter_overrides()) {
    const std::string & name = override_entry.first;
    if ((name != "auth.roles" && name.rfind("auth.roles.", 0) != 0) || list_keys.count(name) > 0) {
      continue;
    }
    const std::string hint = name.rfind("auth.roles.admin", 0) == 0
                                 ? "admin takes no entries and is never subject to the lists"
                                 : "the keys are auth.roles.<viewer|operator|configurator>.<GET|POST|PUT|DELETE>";
    std::string message = name;
    message += ": unknown key under auth.roles (";
    message += hint;
    message += ')';
    RCLCPP_FATAL(get_logger(), "%s", message.c_str());
    throw std::runtime_error(message);
  }
  auth::RoleLists role_lists;
  for (const char * role : list_roles) {
    for (const char * method : list_methods) {
      const std::string key = list_key(role, method);
      declare_parameter(key, std::vector<std::string>{"/**"});
      auto entries = get_parameter(key).as_string_array();
      if (entries != std::vector<std::string>{"/**"}) {
        role_lists.entries[string_to_role(role)][method] = std::move(entries);
      }
    }
  }
  declare_parameter("auth.hide_inaccessible", false);
  role_lists.hide_inaccessible = get_parameter("auth.hide_inaccessible").as_bool();

  // The three parameters that carry secrets are never declared with their
  // value: the parameter services serve it to every participant on the domain.
  // Their values are taken from the overrides, handed to their consumers below,
  // and the parameters are declared with a sentinel and `ignore_override`.
  const auto auth_env = resolve_auth_environment_from_process();
  const auto & secret_overrides = get_node_parameters_interface()->get_parameter_overrides();
  const std::string configured_jwt_secret = override_string(secret_overrides, "auth.jwt_secret");
  const std::vector<std::string> configured_clients = override_string_array(secret_overrides, "auth.clients");
  const std::string configured_peer_auth_header = override_string(secret_overrides, "aggregation.peer_auth_header");
  {
    const rcl_interfaces::msg::ParameterDescriptor plain;
    std::string secret_shown;
    if (!auth_env.jwt_secret.empty()) {
      secret_shown = kSecretShownFromJwtSecretVariable;
    } else if (!configured_jwt_secret.empty()) {
      secret_shown = kSecretShownSetAtStart;
    }
    declare_parameter("auth.jwt_secret", secret_shown, plain, /*ignore_override=*/true);
    const std::vector<std::string> clients_shown =
        auth_env.clients_given ? redact_client_entries(auth_env.clients, kSecretShownFromClientsVariable)
                               : redact_client_entries(configured_clients, kSecretShownSetAtStart);
    declare_parameter("auth.clients", clients_shown, plain, /*ignore_override=*/true);
    declare_parameter("aggregation.peer_auth_header",
                      configured_peer_auth_header.empty() ? std::string() : std::string(kSecretShownSetAtStart), plain,
                      /*ignore_override=*/true);
  }

  // OpenAPI documentation endpoints
  declare_parameter("docs.enabled", true);
  // One switch per resource. Defaults: what the gateway serves today.
  for (const auto & resource_switch : ResourceSwitches::kSwitches) {
    declare_parameter(std::string(resource_switch.param) + ".enabled", true);
  }

  // Rate limiting parameters
  declare_parameter("rate_limiting.enabled", false);
  declare_parameter("rate_limiting.global_requests_per_minute", 600);
  declare_parameter("rate_limiting.client_requests_per_minute", 60);
  declare_parameter("rate_limiting.endpoint_limits", std::vector<std::string>{});
  declare_parameter("rate_limiting.client_cleanup_interval_seconds", 300);
  declare_parameter("rate_limiting.client_max_idle_seconds", 600);

  // Discovery mode parameters
  declare_parameter("discovery.mode", "runtime_only");  // runtime_only, manifest_only, hybrid
  declare_parameter("discovery.manifest_path", "");
  declare_parameter("discovery.manifest_strict_validation", true);
  declare_parameter("discovery.manifest.enabled", true);
  // Directory containing manifest fragment yaml files. When non-empty, the
  // gateway scans this directory on every manifest load / reload and merges
  // apps / components / functions on top of the base manifest. Empty =
  // disabled (default). See ManifestManager::set_fragments_dir for the
  // merge semantics.
  declare_parameter("discovery.manifest.fragments_dir", "");
  // CSV file listing manually inventoried assets (columns: id, manufacturer,
  // model, serial, hardware_rev, firmware, endpoint, role, area, plus extras).
  // Each row is appended to the manifest as a Component and merged into the
  // tree by id. Requires a manifest-backed discovery mode (manifest_only /
  // hybrid with discovery.manifest_path set). Empty = disabled (default).
  declare_parameter("discovery.inventory.csv_path", "");
  declare_parameter("discovery.runtime.enabled", true);

  // Software updates parameters
  declare_parameter("updates.enabled", false);

  // Scripts parameters
  declare_parameter("scripts.scripts_dir", "");
  declare_parameter("scripts.max_file_size_mb", 10);
  declare_parameter("scripts.max_concurrent_executions", 5);
  declare_parameter("scripts.default_timeout_sec", 300);
  declare_parameter("scripts.max_execution_history", 100);
  declare_parameter("scripts.allow_uploads", true);

  // Trigger subsystem parameters
  declare_parameter("triggers.enabled", true);
  declare_parameter("triggers.max_triggers", 1000);
  declare_parameter("triggers.on_restart_behavior", "reset");
  declare_parameter("triggers.storage.path", "");
  // Period of the retry that subscribes data triggers whose topic was not
  // resolvable yet (late publisher, restored trigger). Clamped to [100, 60000] ms.
  declare_parameter("triggers.topic_retry_interval_ms", static_cast<int64_t>(5000));
  // How long a data trigger keeps trying to resolve its topic before it gives up
  // with an error. Clamped to [1, 3600] s.
  declare_parameter("triggers.topic_resolve_timeout_sec", static_cast<int64_t>(60));

  // Config-less threshold-rule (fault-trigger) engine parameters (issue #235).
  declare_parameter("fault_triggers.enabled", true);
  declare_parameter("fault_triggers.poll_interval_ms", 1000);
  declare_parameter("fault_triggers.storage.path", "");

  // Plugin framework parameters
  declare_parameter("plugins", std::vector<std::string>{});

  // Zero-config freeze-frames for plugin-backed entities (opt-out)
  declare_parameter("entity_freeze_frame.enabled", true);
  // SQLite file of the frames. Empty falls back to a file next to triggers.storage.path.
  declare_parameter("entity_freeze_frame.storage.path", "");

  // Locking parameters
  declare_parameter("locking.enabled", true);
  declare_parameter("locking.default_max_expiration", 3600);
  declare_parameter("locking.cleanup_interval", 30);
  declare_parameter("locking.defaults.components.lock_required_scopes", std::vector<std::string>{""});
  declare_parameter("locking.defaults.components.breakable", true);
  declare_parameter("locking.defaults.apps.lock_required_scopes", std::vector<std::string>{""});
  declare_parameter("locking.defaults.apps.breakable", true);

  // Aggregation parameters (peer gateway federation)
  declare_parameter("aggregation.enabled", false);
  declare_parameter("aggregation.timeout_ms", 2000);
  declare_parameter("aggregation.forward_timeout_ms", 15000);
  declare_parameter("aggregation.write_timeout_ms", 5000);
  declare_parameter("aggregation.request_deadline_ms", 30000);
  declare_parameter("aggregation.fetch_deadline_ms", 10000);
  declare_parameter("aggregation.fetch_deadline_per_entity_ms", 5);
  declare_parameter("aggregation.announce", false);
  declare_parameter("aggregation.discover", false);
  declare_parameter("aggregation.mdns_service", std::string("_medkit._tcp.local"));
  declare_parameter("aggregation.mdns_name", std::string(""));  // defaults to hostname
  // Security: forward Authorization header to peers (default: false to prevent token leakage)
  declare_parameter("aggregation.forward_auth", false);
  // Security: require TLS for all peer URLs (default: false)
  declare_parameter("aggregation.require_tls", false);
  // URL scheme for mDNS-discovered peer URLs (default: "http")
  declare_parameter("aggregation.peer_scheme", std::string("http"));
  // Maximum number of mDNS-discovered peers (prevents unbounded growth from rogue announcements)
  declare_parameter("aggregation.max_discovered_peers", 50);
  // How many names of mDNS-discovered peers are remembered for their slot in the peer order
  declare_parameter("aggregation.max_discovered_peer_slots", 1000);
  // How long an mDNS-discovered peer may stay unhealthy before it is removed
  declare_parameter("aggregation.discovered_peer_expiry_ms", 240000);
  // Static peers: parallel arrays of URLs and names.
  // Example: peer_urls=["http://localhost:8081"], peer_names=["subsystem_b"]
  declare_parameter("aggregation.peer_urls", std::vector<std::string>{""});
  declare_parameter("aggregation.peer_names", std::vector<std::string>{""});

  // Bulk data storage parameters
  const BulkDataConfig bulk_data_defaults;
  declare_parameter("bulk_data.storage_dir", bulk_data_defaults.storage_dir);
  declare_parameter("bulk_data.max_upload_size", bulk_data_defaults.max_upload_size);
  declare_parameter("bulk_data.categories", std::vector<std::string>{});

  // Runtime (heuristic) discovery options
  // These control how nodes are mapped to SOVD entities in runtime mode
  declare_parameter("discovery.runtime.default_component.enabled", true);
  declare_parameter("discovery.runtime.create_functions_from_namespaces", true);
  declare_parameter("discovery.runtime.filter_internal_nodes", true);

  // Merge pipeline configuration (hybrid mode only)
  declare_parameter("discovery.merge_pipeline.gap_fill.allow_heuristic_apps", true);
  declare_parameter("discovery.merge_pipeline.gap_fill.allow_heuristic_functions", false);
  declare_parameter("discovery.merge_pipeline.gap_fill.namespace_whitelist", std::vector<std::string>{});
  declare_parameter("discovery.merge_pipeline.gap_fill.namespace_blacklist", std::vector<std::string>{});

  // Per-layer merge policy overrides (optional, empty string = use layer default)
  for (const auto & layer : {"manifest", "runtime"}) {
    for (const auto & fg : {"identity", "hierarchy", "live_data", "status", "metadata"}) {
      declare_parameter(std::string("discovery.merge_pipeline.layers.") + layer + "." + fg, std::string(""));
    }
  }

  // Check for removed parameters and warn users with stale YAML configs.
  // ROS 2 silently ignores undeclared parameters from YAML, so we must
  // explicitly check the parameter overrides to detect stale configs.
  {
    const auto & overrides = this->get_node_options().parameter_overrides();
    // Use fully-qualified parameter names to match YAML override paths.
    // E.g., YAML key "discovery.runtime.create_synthetic_areas" becomes
    // override name "discovery.runtime.create_synthetic_areas".
    static const std::vector<std::pair<std::string, std::string>> removed_params = {
        {"discovery.runtime.create_synthetic_areas",
         "Areas now come from manifest only. Use 'discovery.mode: hybrid' with a manifest file to define Areas."},
        {"discovery.runtime.create_synthetic_components",
         "Components are now host-derived in runtime mode. A single Component is auto-created from the hostname. "
         "Use 'discovery.mode: hybrid' with a manifest file to define custom Components."},
        {"discovery.runtime.grouping_strategy",
         "Replaced by 'discovery.runtime.create_functions_from_namespaces'. "
         "Set 'discovery.runtime.create_functions_from_namespaces: true' to group nodes by namespace into Functions."},
        {"discovery.runtime.synthetic_component_name_pattern",
         "Components are now host-derived in runtime mode. A single Component is auto-created from the hostname. "
         "Use 'discovery.mode: hybrid' with a manifest file to define custom Components."},
        {"discovery.runtime.topic_only_policy",
         "Topic-only discovery has been removed. All nodes are now discovered via the ROS 2 graph API. "
         "Remove this parameter from your configuration."},
        {"discovery.runtime.min_topics_for_component",
         "Topic-only discovery has been removed. All nodes are now discovered via the ROS 2 graph API. "
         "Remove this parameter from your configuration."},
        {"discovery.merge_pipeline.gap_fill.allow_heuristic_areas",
         "Areas now come from manifest only. Use 'discovery.mode: hybrid' with a manifest file to define Areas."},
        {"discovery.merge_pipeline.gap_fill.allow_heuristic_components",
         "Components are now host-derived in runtime mode. A single Component is auto-created from the hostname. "
         "Use 'discovery.mode: hybrid' with a manifest file to define custom Components."},
    };
    for (const auto & [name, message] : removed_params) {
      for (const auto & override : overrides) {
        if (override.get_name() == name) {
          RCLCPP_WARN(get_logger(), "Parameter '%s' has been removed. %s", name.c_str(), message.c_str());
          break;
        }
      }
    }
  }

  // Get parameter values
  server_host_ = get_parameter("server.host").as_string();
  // Port and backstop interval are read as int64 and validated below, before
  // they are narrowed to int. Narrowing first would wrap a value above INT_MAX
  // back into the valid band and let it through in silence: 4294976296 narrows
  // to 9000, a legal port nobody asked for.
  const int64_t server_port_raw = get_parameter("server.port").as_int();
  const int64_t refresh_interval_raw = get_parameter("refresh_interval_ms").as_int();
  // Read as int64 and validate BEFORE narrowing to int: a value above INT_MAX
  // would otherwise wrap into the valid range and silently bypass the range
  // check (e.g. 4294967296 -> 0, disabling debounce). 0 disables debouncing
  // (refresh on every graph event, the pre-#442 behaviour); otherwise coalesce
  // graph events into at most one refresh per this interval. An out-of-range
  // value is rejected with a warning and the default (1000 ms) is used.
  const int64_t refresh_debounce_raw = get_parameter("discovery.refresh_debounce_ms").as_int();
  if (refresh_debounce_raw < 0 || refresh_debounce_raw > 60000) {
    RCLCPP_WARN(get_logger(),
                "Invalid discovery.refresh_debounce_ms %" PRId64 "ms. Must be between 0-60000ms. Using default 1000ms.",
                refresh_debounce_raw);
    refresh_debounce_ms_ = 1000;
  } else {
    refresh_debounce_ms_ = static_cast<int>(refresh_debounce_raw);
  }

  // Build CORS configuration using builder pattern
  // Throws std::invalid_argument if configuration is invalid
  cors_config_ = CorsConfigBuilder()
                     .with_origins(get_parameter("cors.allowed_origins").as_string_array())
                     .with_methods(get_parameter("cors.allowed_methods").as_string_array())
                     .with_headers(get_parameter("cors.allowed_headers").as_string_array())
                     .with_credentials(get_parameter("cors.allow_credentials").as_bool())
                     .with_max_age(static_cast<int>(get_parameter("cors.max_age_seconds").as_int()))
                     .build();

  // 0 lets the kernel pick a free port at bind time.
  if (server_port_raw != 0 && (server_port_raw < 1024 || server_port_raw > 65535)) {
    RCLCPP_ERROR(get_logger(),
                 "Invalid port %" PRId64 ". Must be 0 (any free port) or between 1024-65535. Using default 8080.",
                 server_port_raw);
    server_port_ = 8080;
  } else {
    server_port_ = static_cast<int>(server_port_raw);
  }

  // Validate host
  if (server_host_.empty()) {
    RCLCPP_WARN(get_logger(), "Empty host specified. Using default 127.0.0.1");
    server_host_ = "127.0.0.1";
  }

  // Warn if binding to all interfaces
  if (server_host_ == "0.0.0.0") {
    RCLCPP_WARN(get_logger(), "Binding to 0.0.0.0 - REST API accessible from ALL network interfaces!");
  }

  // Validate backstop interval. Discovery is primarily driven by rclcpp
  // graph events polled every 100 ms; this value only governs the
  // safety-backstop timer that periodically forces a refresh in case a
  // graph event is missed.
  if (refresh_interval_raw < 100 || refresh_interval_raw > 60000) {
    RCLCPP_WARN(get_logger(),
                "Invalid backstop refresh interval %" PRId64 "ms. Must be between 100-60000ms. Using default 30000ms.",
                refresh_interval_raw);
    refresh_interval_ms_ = 30000;
  } else {
    refresh_interval_ms_ = static_cast<int>(refresh_interval_raw);
  }

  // Log configuration
  RCLCPP_INFO(get_logger(), "Configuration: REST API at %s:%d, backstop refresh interval: %dms", server_host_.c_str(),
              server_port_, refresh_interval_ms_);

  if (cors_config_.enabled) {
    std::string origins_str;
    for (const auto & origin : cors_config_.allowed_origins) {
      if (!origins_str.empty()) {
        origins_str += ", ";
      }
      origins_str += origin;
    }

    std::string methods_str;
    for (const auto & method : cors_config_.allowed_methods) {
      if (!methods_str.empty()) {
        methods_str += ", ";
      }
      methods_str += method;
    }

    RCLCPP_INFO(get_logger(), "CORS enabled - origins: [%s], methods: [%s], credentials: %s, max_age: %ds",
                origins_str.c_str(), methods_str.c_str(), cors_config_.allow_credentials ? "true" : "false",
                cors_config_.max_age_seconds);
  } else {
    RCLCPP_INFO(get_logger(), "CORS: disabled (no configuration provided)");
  }

  // Build TLS/HTTPS configuration
  bool tls_enabled = get_parameter("server.tls.enabled").as_bool();
  if (tls_enabled) {
    try {
      tls_config_ = TlsConfigBuilder()
                        .with_enabled(true)
                        .with_cert_file(get_parameter("server.tls.cert_file").as_string())
                        .with_key_file(get_parameter("server.tls.key_file").as_string())
                        .with_ca_file(get_parameter("server.tls.ca_file").as_string())
                        .with_min_version(get_parameter("server.tls.min_version").as_string())
                        .with_require_client_cert(get_parameter("server.tls.require_client_cert").as_bool())
                        .build();
      // Note: HttpServerManager will log TLS configuration details
    } catch (const std::exception & e) {
      // Fail closed: TLS was explicitly requested but could not be built (e.g.
      // missing/invalid cert or key). Refuse to start rather than silently
      // serving plaintext HTTP. Disabling here would expose the API in the
      // clear under a configuration that asked for encryption.
      RCLCPP_FATAL(get_logger(),
                   "TLS is enabled (server.tls.enabled=true) but the TLS configuration is invalid: %s. "
                   "Refusing to start in plaintext - fix the certificate/key configuration or disable TLS.",
                   e.what());
      throw std::runtime_error(std::string("Invalid TLS configuration: ") + e.what());
    }
  } else {
    if (get_parameter("server.tls.require_client_cert").as_bool()) {
      RCLCPP_FATAL(get_logger(),
                   "server.tls.require_client_cert is true but server.tls.enabled is false: a plain-HTTP gateway "
                   "cannot require client certificates. Refusing to start.");
      throw std::runtime_error("server.tls.require_client_cert requires server.tls.enabled");
    }
    RCLCPP_INFO(get_logger(), "TLS/HTTPS: disabled");
    tls_config_ = TlsConfig{};
  }

  // Build Authentication configuration (REQ_INTEROP_086, REQ_INTEROP_087)
  //
  // The environment is read here, in the node, so the rule holds however the
  // gateway is started. Its secrets come from `configured_*` and `auth_env`.
  for (const auto & notice : auth_env.notices) {
    RCLCPP_WARN(get_logger(), "%s", notice.c_str());
  }
  if (auth_env.jwt_secret_empty) {
    // A blank value is a failed interpolation; starting open under it is the
    // outcome the variable exists to prevent.
    RCLCPP_FATAL(get_logger(),
                 "MEDKIT_JWT_SECRET is set but empty. Refusing to start: set it to a secret of at least 32 "
                 "characters, unset it, or set MEDKIT_AUTH_DISABLED=1 to run without authentication.");
    throw std::runtime_error("MEDKIT_JWT_SECRET is set but empty");
  }

  // Checked whether or not authentication is on: a typo must not silently protect a route.
  // Blank entries are stripped; positions count the entries as written.
  std::vector<std::string> public_routes;
  const auto public_route_entries = get_parameter("auth.public_routes").as_string_array();
  for (std::size_t i = 0; i < public_route_entries.size(); ++i) {
    if (is_blank_public_route_entry(public_route_entries[i])) {
      continue;
    }
    const auto parsed = parse_public_route(public_route_entries[i]);
    if (!parsed) {
      RCLCPP_FATAL(get_logger(), "auth.public_routes entry %zu (\"%s\") is invalid: %s. Refusing to start.", i + 1,
                   public_route_entries[i].c_str(), parsed.error().c_str());
      throw std::runtime_error("auth.public_routes entry " + std::to_string(i + 1) + " is invalid");
    }
    public_routes.push_back(public_route_entries[i]);
  }

  bool auth_enabled = auth_env.applies ? auth_env.enabled : get_parameter("auth.enabled").as_bool();
  // The requirement level in force; "none" while authentication is off.
  std::string effective_require_auth_for = "none";
  if (auth_enabled) {
    try {
      const std::string require_auth_for =
          auth_env.require_auth_for_all ? std::string("all") : get_parameter("auth.require_auth_for").as_string();
      effective_require_auth_for = require_auth_for;
      const bool secret_from_environment = !auth_env.jwt_secret.empty();
      const std::string jwt_secret = secret_from_environment ? auth_env.jwt_secret : configured_jwt_secret;
      const std::string jwt_algorithm = get_parameter("auth.jwt_algorithm").as_string();

      // Under RS256 `auth.jwt_secret` is a key file path, so an environment
      // secret has no valid reading.
      if (secret_from_environment && string_to_algorithm(jwt_algorithm) == JwtAlgorithm::RS256) {
        throw std::invalid_argument(
            "MEDKIT_JWT_SECRET (environment) is set and auth.jwt_algorithm is RS256 (parameters). The variable "
            "carries a shared secret, which is HS256; RS256 reads auth.jwt_secret as a private key file path. Set "
            "auth.jwt_algorithm to HS256, or unset MEDKIT_JWT_SECRET and configure the RS256 key paths.");
      }

      // An empty MEDKIT_CLIENTS is a decision and starts; a list of which no
      // entry survived leaves nobody able to log in.
      if (auth_env.clients_given && auth_env.client_entries_seen > 0 && auth_env.clients.empty()) {
        throw std::invalid_argument(
            "every MEDKIT_CLIENTS entry was refused, so no client can obtain a token. The WARN lines above name "
            "each entry by position.");
      }

      AuthConfigBuilder auth_builder;
      auth_builder.with_enabled(true)
          .with_jwt_secret(jwt_secret)
          .with_jwt_public_key(get_parameter("auth.jwt_public_key").as_string())
          .with_algorithm(string_to_algorithm(jwt_algorithm))
          .with_token_expiry(static_cast<int>(get_parameter("auth.token_expiry_seconds").as_int()))
          .with_refresh_token_expiry(static_cast<int>(get_parameter("auth.refresh_token_expiry_seconds").as_int()))
          .with_max_refresh_tokens_per_client(
              static_cast<int>(get_parameter("auth.max_refresh_tokens_per_client").as_int()))
          .with_require_auth_for(string_to_auth_requirement(require_auth_for))
          .with_public_routes(public_routes)
          .with_issuer(get_parameter("auth.issuer").as_string());

      // Parse clients from configuration
      // Format: "client_id:client_secret:role" (e.g., "admin:secret123:admin")
      const auto & clients = auth_env.clients_given ? auth_env.clients : configured_clients;
      if (clients.empty()) {
        RCLCPP_WARN(get_logger(),
                    "Authentication is on and no client is configured, so nothing can obtain a token. Set "
                    "auth.clients, or MEDKIT_CLIENTS=<id>:<secret>:admin in the environment.");
      }
      // 1-based, counting every entry as given.
      std::size_t client_position = 0;
      for (const auto & client_str : clients) {
        ++client_position;
        if (client_str.empty()) {
          continue;
        }
        // Parse "client_id:client_secret:role"
        size_t first_colon = client_str.find(':');
        size_t last_colon = client_str.rfind(':');
        if (first_colon != std::string::npos && last_colon != std::string::npos && first_colon != last_colon) {
          std::string client_id = client_str.substr(0, first_colon);
          std::string client_secret = client_str.substr(first_colon + 1, last_colon - first_colon - 1);
          std::string role_str = client_str.substr(last_colon + 1);
          // A `ros2 param dump` holds these in place of every secret; registered, anyone could log in.
          if (is_secret_placeholder(client_secret)) {
            throw std::invalid_argument("auth.clients entry " + std::to_string(client_position) +
                                        " has the placeholder " + client_secret +
                                        " as its secret, which the gateway shows in place of a secret. Set the "
                                        "real secret; a parameter dump does not hold it");
          }
          try {
            UserRole role = string_to_role(role_str);
            auth_builder.add_client(client_id, client_secret, role);
            RCLCPP_INFO(get_logger(), "Registered client '%s' with role '%s'", client_id.c_str(), role_str.c_str());
          } catch (const std::exception &) {
            // No field of a refused entry is logged; any of them may hold a secret.
            RCLCPP_WARN(get_logger(),
                        "auth.clients entry %zu names an unknown role (viewer, operator, configurator or admin) and "
                        "was dropped.",
                        client_position);
          }
        } else if (first_colon == std::string::npos) {
          RCLCPP_WARN(get_logger(), "auth.clients entry %zu has no ':' and was dropped. Expected 'id:secret:role'.",
                      client_position);
        } else {
          RCLCPP_WARN(get_logger(), "auth.clients entry %zu is not 'id:secret:role' and was dropped.", client_position);
        }
      }

      auth_config_ = auth_builder.build();
      for (const auto & route : public_routes) {
        RCLCPP_WARN(get_logger(), "auth.public_routes: %s is answered without a credential", route.c_str());
      }
      RCLCPP_INFO(get_logger(), "Authentication enabled - algorithm: %s, require_auth_for: %s",
                  algorithm_to_string(auth_config_.jwt_algorithm).c_str(), require_auth_for.c_str());
    } catch (const std::exception & e) {
      // Fail closed: authentication was requested but could not be configured.
      // The source line says which values the environment supplied, so the
      // operator is sent to the right place.
      const bool env_supplied_the_secret = !auth_env.jwt_secret.empty();
      const bool env_supplied_the_clients = auth_env.clients_given;
      std::string source = "The settings came from the parameters: auth.*.";
      if (env_supplied_the_secret || env_supplied_the_clients) {
        source = "The environment supplied ";
        source += env_supplied_the_secret ? "auth.jwt_secret (MEDKIT_JWT_SECRET)" : "";
        source += (env_supplied_the_secret && env_supplied_the_clients) ? " and " : "";
        source += env_supplied_the_clients ? "auth.clients (MEDKIT_CLIENTS)" : "";
        source += "; every other auth.* value came from the parameters.";
      }
      RCLCPP_FATAL(get_logger(),
                   "Authentication is enabled but the auth configuration is invalid: %s. %s "
                   "Refusing to start unauthenticated.",
                   e.what(), source.c_str());
      throw std::runtime_error(std::string("Invalid authentication configuration: ") + e.what());
    }
  } else {
    RCLCPP_INFO(get_logger(), "Authentication: disabled");
    auth_config_ = AuthConfig{};
  }

  auth_config_.role_lists = std::move(role_lists);

  apply_effective_auth_parameters(auth_enabled, effective_require_auth_for);

  // Protected mode: a gateway that serves anonymous requests binds only a loopback
  // address, unless the operator opts out. Decided on the posture in force, after
  // the environment is applied. `write` and `all` count as authentication;
  // `none` leaves every route open.
  // Parsed, as the middleware reads it: the case of the operator's string must not matter.
  const bool authenticated =
      auth_enabled && string_to_auth_requirement(effective_require_auth_for) != AuthRequirement::NONE;
  if (!authenticated && !is_loopback_bind_host(server_host_)) {
    const bool opted_out = auth_env.auth_disabled || get_parameter("server.allow_unauthenticated_remote").as_bool();
    if (opted_out) {
      RCLCPP_WARN(get_logger(),
                  "Authentication is %s and the REST API binds %s: it is reachable without authentication from "
                  "the network (opted out of protected mode).",
                  auth_enabled ? ("on with auth.require_auth_for " + effective_require_auth_for).c_str() : "off",
                  server_host_.c_str());
    } else {
      const std::string state = auth_enabled ? "authentication is on but auth.require_auth_for is " +
                                                   effective_require_auth_for + ", so every route is open"
                                             : "authentication is off";
      RCLCPP_FATAL(get_logger(),
                   "Refusing to start: %s and server.host is %s, which is not a loopback address. Anyone who can "
                   "reach this address controls the robot. Do one of: turn authentication on (set "
                   "MEDKIT_JWT_SECRET, or the auth.* parameters with auth.require_auth_for write or all); bind a "
                   "loopback address (server.host: 127.0.0.1); or accept the risk with "
                   "server.allow_unauthenticated_remote: true (launch argument allow_unauthenticated_remote:=true, "
                   "or MEDKIT_AUTH_DISABLED=1).",
                   state.c_str(), server_host_.c_str());
      throw std::runtime_error("Anonymous access and server.host '" + server_host_ + "' is not a loopback address");
    }
  }

  if (authenticated && !tls_config_.enabled && !is_loopback_bind_host(server_host_)) {
    RCLCPP_WARN(get_logger(),
                "Authentication is on and the REST API binds %s without TLS: client secrets and tokens travel in "
                "clear text. Set server.tls.enabled, or put a TLS proxy in front.",
                server_host_.c_str());
  }

  // Build Rate Limiting configuration
  bool rate_limit_enabled = get_parameter("rate_limiting.enabled").as_bool();
  if (rate_limit_enabled) {
    try {
      RateLimitConfigBuilder rl_builder;
      rl_builder.with_enabled(true)
          .with_global_rpm(static_cast<int>(get_parameter("rate_limiting.global_requests_per_minute").as_int()))
          .with_client_rpm(static_cast<int>(get_parameter("rate_limiting.client_requests_per_minute").as_int()))
          .with_cleanup_interval(
              static_cast<int>(get_parameter("rate_limiting.client_cleanup_interval_seconds").as_int()))
          .with_max_idle(static_cast<int>(get_parameter("rate_limiting.client_max_idle_seconds").as_int()));

      // Parse endpoint limits from "pattern:rpm" format
      auto endpoint_strs = get_parameter("rate_limiting.endpoint_limits").as_string_array();
      for (const auto & entry : endpoint_strs) {
        if (entry.empty()) {
          continue;
        }
        size_t colon = entry.rfind(':');
        if (colon != std::string::npos && colon > 0) {
          std::string pattern = entry.substr(0, colon);
          try {
            int rpm = std::stoi(entry.substr(colon + 1));
            rl_builder.add_endpoint_limit(pattern, rpm);
          } catch (...) {
            RCLCPP_WARN(get_logger(), "Non-numeric RPM in endpoint_limit: '%s'", entry.c_str());
            continue;
          }
        } else {
          RCLCPP_WARN(get_logger(), "Invalid endpoint_limit format: '%s'. Expected 'pattern:rpm'", entry.c_str());
        }
      }

      rate_limit_config_ = rl_builder.build();
      RCLCPP_INFO(get_logger(), "Rate limiting enabled - global: %d rpm, per-client: %d rpm",
                  rate_limit_config_.global_requests_per_minute, rate_limit_config_.client_requests_per_minute);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Invalid rate limiting configuration: %s. Rate limiting disabled.", e.what());
      rate_limit_config_ = RateLimitConfig{};
    }
  } else {
    RCLCPP_INFO(get_logger(), "Rate limiting: disabled");
    rate_limit_config_ = RateLimitConfig{};
  }

  // Initialize managers
  discovery_mgr_ = std::make_unique<DiscoveryManager>(this);

  // Configure and initialize discovery manager
  DiscoveryConfig discovery_config;

  auto mode_str = get_parameter("discovery.mode").as_string();
  discovery_config.mode = parse_discovery_mode(mode_str);
  if (mode_str != "runtime_only" && mode_str != "manifest_only" && mode_str != "hybrid") {
    RCLCPP_WARN(get_logger(), "Unknown discovery.mode '%s', defaulting to 'runtime_only'", mode_str.c_str());
  }

  discovery_config.manifest_path = get_parameter("discovery.manifest_path").as_string();
  discovery_config.manifest_strict_validation = get_parameter("discovery.manifest_strict_validation").as_bool();
  discovery_config.manifest_enabled = get_parameter("discovery.manifest.enabled").as_bool();
  discovery_config.manifest_fragments_dir = get_parameter("discovery.manifest.fragments_dir").as_string();
  discovery_config.inventory_csv_path = get_parameter("discovery.inventory.csv_path").as_string();
  discovery_config.runtime_enabled = get_parameter("discovery.runtime.enabled").as_bool();

  // Runtime discovery options
  discovery_config.runtime.default_component_enabled =
      get_parameter("discovery.runtime.default_component.enabled").as_bool();
  discovery_config.runtime.create_functions_from_namespaces =
      get_parameter("discovery.runtime.create_functions_from_namespaces").as_bool();
  discovery_config.runtime.filter_internal_nodes = get_parameter("discovery.runtime.filter_internal_nodes").as_bool();
  filter_internal_nodes_ = discovery_config.runtime.filter_internal_nodes;

  // Merge pipeline gap-fill configuration (hybrid mode)
  discovery_config.merge_pipeline.gap_fill.allow_heuristic_apps =
      get_parameter("discovery.merge_pipeline.gap_fill.allow_heuristic_apps").as_bool();
  discovery_config.merge_pipeline.gap_fill.allow_heuristic_functions =
      get_parameter("discovery.merge_pipeline.gap_fill.allow_heuristic_functions").as_bool();
  discovery_config.merge_pipeline.gap_fill.namespace_whitelist =
      get_parameter("discovery.merge_pipeline.gap_fill.namespace_whitelist").as_string_array();
  discovery_config.merge_pipeline.gap_fill.namespace_blacklist =
      get_parameter("discovery.merge_pipeline.gap_fill.namespace_blacklist").as_string_array();

  // Read per-layer merge policy overrides
  for (const auto & layer : {"manifest", "runtime"}) {
    for (const auto & fg : {"identity", "hierarchy", "live_data", "status", "metadata"}) {
      auto val = get_parameter(std::string("discovery.merge_pipeline.layers.") + layer + "." + fg).as_string();
      if (!val.empty()) {
        discovery_config.merge_pipeline.layer_policies[layer][fg] = val;
      }
    }
  }

  if (!discovery_mgr_->initialize(discovery_config)) {
    RCLCPP_ERROR(get_logger(), "Failed to initialize discovery manager");
    throw std::runtime_error("Discovery initialization failed");
  }

  // Validated here, at the read, rather than in the two consumers. Both
  // Ros2TopicTransport and DataAccessManager fall back to 1.0 on their own, but
  // DataAccessManager lives in the ROS-neutral core and cannot log, so a value
  // rejected there disappeared without a trace. Their fallbacks stay as
  // contract guards; this is the one place that reports.
  const auto raw_topic_sample_timeout_sec = get_parameter("topic_sample_timeout_sec").as_double();
  auto topic_sample_timeout_sec = raw_topic_sample_timeout_sec;
  // isfinite first, and the range as a positive test. Do NOT rewrite this as
  // "below 0.1 or above 30.0": every comparison against NaN is false, so that
  // form hands NaN to both consumers as a sampling timeout.
  const bool timeout_in_range =
      std::isfinite(topic_sample_timeout_sec) && topic_sample_timeout_sec >= 0.1 && topic_sample_timeout_sec <= 30.0;
  if (!timeout_in_range) {
    RCLCPP_WARN(get_logger(), "topic_sample_timeout_sec %.2f is outside 0.1-30.0. Using default 1.0.",
                raw_topic_sample_timeout_sec);
    topic_sample_timeout_sec = 1.0;
  }
  type_schemas_ = std::make_unique<ros2::Ros2TypeSchemaProvider>();
  topic_transport_ = std::make_shared<ros2::Ros2TopicTransport>(this, topic_sample_timeout_sec, *type_schemas_);
  data_access_mgr_ = std::make_unique<DataAccessManager>(topic_transport_, topic_sample_timeout_sec);
  // Shared callback groups for blocking-RPC response dispatch and action
  // status tracking (issue #575). Created once, here on the startup thread,
  // before any executor spins this node and before RESTServer threads exist
  // (see ros2_common/callback_groups.hpp for the thread-safety contract).
  callback_groups_ = ros2_common::create_gateway_callback_groups(*this);
  service_transport_ = std::make_shared<ros2::Ros2ServiceTransport>(this, callback_groups_.rpc_reentrant);
  action_transport_ =
      std::make_shared<ros2::Ros2ActionTransport>(this, callback_groups_.rpc_reentrant, callback_groups_.action_status);
  // Budget for every service call and every action RPC, including the action
  // cancel (issue #576 removed the special 15s cancel floor, making this the
  // sole cancel budget). Degenerate values are not cosmetic here: 0 or a
  // negative makes the response wait expire immediately, so every cancel
  // answers 504 unless the status stream wins the race, and an unbounded
  // value pins an HTTP worker for as long as it says. Clamp to the documented
  // range with a warning, like the sibling timeouts.
  static constexpr int64_t kMinServiceCallTimeoutSec = 1;
  static constexpr int64_t kMaxServiceCallTimeoutSec = 3600;
  const auto raw_service_call_timeout =
      declare_parameter<int64_t>("service_call_timeout_sec", static_cast<int64_t>(10));
  const auto clamped_service_call_timeout =
      std::clamp(raw_service_call_timeout, kMinServiceCallTimeoutSec, kMaxServiceCallTimeoutSec);
  if (clamped_service_call_timeout != raw_service_call_timeout) {
    RCLCPP_WARN(get_logger(), "service_call_timeout_sec %" PRId64 " clamped to %" PRId64, raw_service_call_timeout,
                clamped_service_call_timeout);
  }
  const auto service_call_timeout_sec = static_cast<int>(clamped_service_call_timeout);
  auto operation_log_sink = [this](int level, std::string_view msg) {
    if (level >= OperationManager::kLogLevelError) {
      RCLCPP_ERROR(get_logger(), "%.*s", static_cast<int>(msg.size()), msg.data());
    } else {
      RCLCPP_WARN(get_logger(), "%.*s", static_cast<int>(msg.size()), msg.data());
    }
  };
  operation_mgr_ = std::make_unique<OperationManager>(service_transport_, action_transport_, discovery_mgr_.get(),
                                                      service_call_timeout_sec, std::move(operation_log_sink));

  // Parameter-service tuning parameters were declared at construction-time
  // alongside the rest of the gateway parameters; resolve them here.
  // The FloatingPointRange descriptors on these two do not cover NaN the same
  // way everywhere: the range check compares with < and >, both false for NaN,
  // so Jazzy accepts NaN as in-range (verified on a running gateway, which
  // reported "timeout=nans") while Lyrical refuses it before main gets this
  // far. Where it gets through it reaches a duration_cast and a try_lock_for,
  // where it is undefined. isfinite here is what closes that distro gap.
  auto resolve_finite = [this](const char * name, double fallback) {
    const double value = get_parameter(name).as_double();
    if (std::isfinite(value)) {
      return value;
    }
    RCLCPP_WARN(get_logger(), "%s is not a finite number. Using default %.1f.", name, fallback);
    return fallback;
  };
  const double parameter_service_timeout_sec = resolve_finite("parameter_service_timeout_sec", 2.0);
  const double parameter_service_negative_cache_sec = resolve_finite("parameter_service_negative_cache_sec", 60.0);
  parameter_transport_ = std::make_shared<ros2::Ros2ParameterTransport>(this, parameter_service_timeout_sec,
                                                                        parameter_service_negative_cache_sec);
  config_mgr_ = std::make_unique<ConfigurationManager>(parameter_transport_);
  fault_service_transport_ = std::make_shared<ros2::Ros2FaultServiceTransport>(this);
  fault_mgr_ = std::make_unique<FaultManager>(fault_service_transport_);

  // Initialize bulk data store
  BulkDataConfig bulk_data_config;
  bulk_data_config.storage_dir = get_parameter("bulk_data.storage_dir").as_string();
  bulk_data_config.max_upload_size = get_parameter("bulk_data.max_upload_size").as_int();
  bulk_data_config.categories = get_parameter("bulk_data.categories").as_string_array();
  bulk_data_store_ = make_bulk_data_store(bulk_data_config);
  RCLCPP_INFO(get_logger(), "Bulk data store: dir=%s, max_upload=%zuB, categories=%zu",
              bulk_data_config.storage_dir.c_str(), bulk_data_store_->max_upload_bytes(),
              bulk_data_store_->list_categories().size());

  // Initialize subscription manager for cyclic subscriptions
  // Same wrap hazard as bulk_data.max_upload_size: a negative here becomes a
  // huge size_t, and the documented "HTTP 503 when this limit is reached" then
  // never fires. There is no documented ceiling for this knob, so only the
  // nonsensical low end is refused.
  const int64_t max_subscriptions_raw = get_parameter("sse.max_subscriptions").as_int();
  size_t max_subscriptions = 100;
  if (max_subscriptions_raw < 1) {
    RCLCPP_WARN(get_logger(), "sse.max_subscriptions %" PRId64 " must be >= 1. Using default 100.",
                max_subscriptions_raw);
  } else {
    max_subscriptions = static_cast<size_t>(max_subscriptions_raw);
  }
  subscription_mgr_ = std::make_unique<SubscriptionManager>(max_subscriptions);
  RCLCPP_INFO(get_logger(), "Subscription manager: max_subscriptions=%zu", max_subscriptions);

  // Create SSE client tracker (shared between SseTransportProvider and SSEFaultHandler).
  // Clamp like the pool knobs (issue #440): read raw, a negative value would wrap
  // to a huge size_t. Bounded to [1, 1024]; main.cpp warns at startup if this
  // exceeds the HTTP pool budget (pool < sse.max_clients + cold_wait_cap).
  auto requested_sse_clients = get_parameter("sse.max_clients").as_int();
  auto max_sse_clients = clamp_thread_count(requested_sse_clients, 1, 1024);
  if (static_cast<int64_t>(max_sse_clients) != requested_sse_clients) {
    RCLCPP_WARN(get_logger(), "sse.max_clients %" PRId64 " clamped to %zu", requested_sse_clients, max_sse_clients);
  }
  sse_client_tracker_ = std::make_shared<SSEClientTracker>(max_sse_clients);

  // Initialize resource sampler and transport registries
  sampler_registry_ = std::make_unique<ResourceSamplerRegistry>();
  transport_registry_ = std::make_unique<TransportRegistry>();

  // Initialize plugin manager
  plugin_mgr_ = std::make_unique<PluginManager>();
  plugin_mgr_->set_registries(*sampler_registry_, *transport_registry_);
  auto plugin_names = get_parameter("plugins").as_string_array();
  plugin_names.erase(std::remove_if(plugin_names.begin(), plugin_names.end(),
                                    [](const auto & item) {
                                      return item.empty();
                                    }),
                     plugin_names.end());
  std::vector<PluginConfig> configs;
  if (!plugin_names.empty()) {
    // Plugin name validation: alphanumeric, underscore, hyphen only (max 256 chars)
    auto is_valid_plugin_name = [](const std::string & name) -> bool {
      if (name.empty() || name.size() > 256) {
        return false;
      }
      return std::all_of(name.begin(), name.end(), [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-';
      });
    };
    std::unordered_set<std::string> seen_names;
    for (const auto & pname : plugin_names) {
      if (!seen_names.insert(pname).second) {
        RCLCPP_WARN(get_logger(), "Duplicate plugin name '%s' - skipping", pname.c_str());
        continue;
      }
      if (!is_valid_plugin_name(pname)) {
        RCLCPP_ERROR(get_logger(),
                     "Invalid plugin name '%s': must be alphanumeric, underscore, or hyphen (max 256 chars)",
                     pname.c_str());
        continue;
      }
      auto path_param = "plugins." + pname + ".path";
      rcl_interfaces::msg::ParameterDescriptor path_desc;
      path_desc.read_only = true;
      path_desc.description = "Absolute path to plugin .so file";
      declare_parameter(path_param, std::string(""), path_desc);
      auto path = get_parameter(path_param).as_string();
      if (path.empty()) {
        RCLCPP_ERROR(get_logger(), "Plugin '%s' has no path configured", pname.c_str());
        continue;
      }
      auto plugin_config = extract_plugin_config(this, pname);
      if (!plugin_config.empty()) {
        RCLCPP_INFO(get_logger(), "Plugin '%s' config: %zu key(s)", pname.c_str(), plugin_config.size());
      }
      configs.push_back({pname, path, std::move(plugin_config)});
    }
  }

  auto loaded = plugin_mgr_->load_plugins(configs);
  plugin_mgr_->configure_plugins();
  plugin_ctx_ = make_gateway_plugin_context(this, fault_mgr_.get(), sampler_registry_.get());
  plugin_mgr_->set_context(*plugin_ctx_);
  RCLCPP_INFO(get_logger(), "Loaded %zu plugin(s)", loaded);

  // Register IntrospectionProvider plugins
  auto introspection_providers = plugin_mgr_->get_named_introspection_providers();
  if (!introspection_providers.empty()) {
    if (discovery_mgr_->get_mode() == DiscoveryMode::HYBRID) {
      // Hybrid: add as pipeline layers for merge
      for (auto & [name, provider] : introspection_providers) {
        discovery_mgr_->add_plugin_layer(name, provider);
      }
      discovery_mgr_->refresh_pipeline();
    }
    // Non-hybrid modes: plugin entities are injected during refresh_cache().
    // Entity ownership is also registered during refresh_cache() (single introspect() call
    // per plugin handles both injection and ownership). No separate init-time registration
    // needed because refresh_cache() runs before the HTTP server accepts requests.
  }

  // Zero-config freeze-frames need the shared subscription executor, which is
  // built after the node (main.cpp). Its wiring is deferred to
  // init_entity_freeze_frame_capture(), called once the executor exists.

  // Initialize log manager (subscribes to /rosout, delegates to plugin if available)
  static constexpr int kMinBufferSize = 1;
  static constexpr int kMaxBufferSize = 100000;
  auto raw_buffer_size = get_parameter("logs.buffer_size").as_int();
  auto clamped =
      std::clamp(raw_buffer_size, static_cast<int64_t>(kMinBufferSize), static_cast<int64_t>(kMaxBufferSize));
  if (clamped != raw_buffer_size) {
    RCLCPP_WARN(get_logger(), "logs.buffer_size %" PRId64 " clamped to %" PRId64, raw_buffer_size, clamped);
  }
  auto log_buffer_size = static_cast<size_t>(clamped);

  // Apply entity_cache.capacity: clamp to [16, 1000000] and pre-reserve the cache.
  // Reserve is called here (in the ctor) so the backing stores are sized before
  // the first refresh_cache() call. thread_safe_cache_ is a value member so it
  // is already default-constructed at this point; reserve() only grows it.
  static constexpr int kMinCacheCapacity = 16;
  static constexpr int kMaxCacheCapacity = 1000000;
  auto raw_cache_capacity = get_parameter("entity_cache.capacity").as_int();
  auto clamped_cache_capacity =
      std::clamp(raw_cache_capacity, static_cast<int64_t>(kMinCacheCapacity), static_cast<int64_t>(kMaxCacheCapacity));
  if (clamped_cache_capacity != raw_cache_capacity) {
    RCLCPP_WARN(get_logger(), "entity_cache.capacity %" PRId64 " clamped to %" PRId64, raw_cache_capacity,
                clamped_cache_capacity);
  }
  thread_safe_cache_.reserve(static_cast<size_t>(clamped_cache_capacity));

  log_source_ = std::make_shared<ros2::Ros2LogSource>(this);
  // Inject a sink that forwards LogManager's neutral diagnostics back to the
  // gateway's rclcpp logger so plugin-provider exceptions remain visible to
  // /rosout, ros2 bag record --all, and any other standard observability path.
  auto log_sink = [this](int level, std::string_view msg) {
    if (level >= LogManager::kLogLevelError) {
      RCLCPP_ERROR(get_logger(), "%.*s", static_cast<int>(msg.size()), msg.data());
    } else {
      RCLCPP_WARN(get_logger(), "%.*s", static_cast<int>(msg.size()), msg.data());
    }
  };
  log_mgr_ = std::make_unique<LogManager>(log_source_, plugin_mgr_.get(), log_buffer_size, std::move(log_sink));

  // Initialize update manager
  auto updates_enabled = get_parameter("updates.enabled").as_bool();
  if (updates_enabled) {
    update_mgr_ = std::make_unique<UpdateManager>();
    auto * update_provider = plugin_mgr_->get_update_provider();
    if (update_provider) {
      update_mgr_->set_backend(update_provider);
      RCLCPP_INFO(get_logger(), "Update backend provided by plugin");
    } else {
      RCLCPP_WARN(get_logger(), "Updates enabled but no UpdateProvider plugin loaded");
    }
  }

  // Initialize lock manager
  auto locking_enabled = get_parameter("locking.enabled").as_bool();
  if (locking_enabled) {
    LockConfig lock_config;
    lock_config.enabled = true;
    lock_config.default_max_expiration = static_cast<int>(get_parameter("locking.default_max_expiration").as_int());
    lock_config.cleanup_interval = static_cast<int>(get_parameter("locking.cleanup_interval").as_int());

    // Helper: parse lock_required_scopes, filtering out empty-string sentinel
    auto parse_scopes = [&](const std::string & param_name) {
      auto raw = get_parameter(param_name).as_string_array();
      std::vector<std::string> scopes;
      for (const auto & s : raw) {
        if (!s.empty()) {
          scopes.push_back(s);
        }
      }
      return scopes;
    };

    EntityLockConfig comp_config;
    comp_config.required_scopes = parse_scopes("locking.defaults.components.lock_required_scopes");
    comp_config.breakable = get_parameter("locking.defaults.components.breakable").as_bool();
    lock_config.type_defaults["component"] = comp_config;

    EntityLockConfig app_config;
    app_config.required_scopes = parse_scopes("locking.defaults.apps.lock_required_scopes");
    app_config.breakable = get_parameter("locking.defaults.apps.breakable").as_bool();
    lock_config.type_defaults["app"] = app_config;

    // Apply per-entity lock overrides from manifest
    auto * manifest_mgr = discovery_mgr_->get_manifest_manager();
    if (manifest_mgr) {
      auto overrides = manifest_mgr->get_lock_overrides();
      for (auto & [entity, manifest_lock] : overrides) {
        EntityLockConfig entity_config;
        entity_config.required_scopes = manifest_lock.required_scopes;
        entity_config.breakable = manifest_lock.breakable;
        entity_config.max_expiration = manifest_lock.max_expiration;
        lock_config.entity_overrides[entity] = entity_config;
      }
      if (!overrides.empty()) {
        RCLCPP_INFO(get_logger(), "Lock manager: %zu entity overrides from manifest", overrides.size());
      }
    }

    lock_manager_ = std::make_unique<LockManager>(get_thread_safe_cache(), lock_config);

    lock_reaper_ = std::make_unique<LockReaper>(*lock_manager_, subscription_mgr_.get(), lock_config.cleanup_interval,
                                                log::Logger(get_logger().get_name()));

    RCLCPP_INFO(get_logger(), "Lock manager: enabled, max_expiration=%ds, cleanup_interval=%ds",
                lock_config.default_max_expiration, lock_config.cleanup_interval);
  } else {
    RCLCPP_INFO(get_logger(), "Lock manager: disabled");
  }

  // Scripts
  auto * plugin_script_provider = plugin_mgr_->get_script_provider();
  ScriptsConfig scripts_config;
  scripts_config.scripts_dir = get_parameter("scripts.scripts_dir").as_string();
  scripts_config.max_file_size_mb = static_cast<int>(get_parameter("scripts.max_file_size_mb").as_int());
  scripts_config.max_concurrent_executions =
      static_cast<int>(get_parameter("scripts.max_concurrent_executions").as_int());
  scripts_config.default_timeout_sec = static_cast<int>(get_parameter("scripts.default_timeout_sec").as_int());
  scripts_config.max_execution_history = static_cast<int>(get_parameter("scripts.max_execution_history").as_int());
  scripts_config.allow_uploads = get_parameter("scripts.allow_uploads").as_bool();
  // Manifest-defined scripts come from the discovery manager.
  auto * script_manifest_mgr = discovery_mgr_->get_manifest_manager();
  std::vector<ScriptEntryConfig> manifest_scripts;
  if (script_manifest_mgr) {
    manifest_scripts = script_manifest_mgr->get_scripts();
  }
  if (plugin_script_provider) {
    RCLCPP_INFO(get_logger(), "Using plugin ScriptProvider");
  } else if (!scripts_config.scripts_dir.empty()) {
    scripts_config.entries = manifest_scripts;
    if (!scripts_config.entries.empty()) {
      RCLCPP_INFO(get_logger(), "Loaded %zu manifest-defined scripts", scripts_config.entries.size());
    }
    RCLCPP_INFO(get_logger(), "Scripts enabled with directory: %s", scripts_config.scripts_dir.c_str());
  } else if (!manifest_scripts.empty()) {
    RCLCPP_WARN(get_logger(),
                "Manifest defines %zu script(s) but scripts.scripts_dir is not configured - "
                "manifest scripts will not be loaded. Set 'scripts.scripts_dir' in gateway parameters to enable.",
                manifest_scripts.size());
  }
  auto script_host = make_script_host(scripts_config, plugin_script_provider);
  default_script_provider_ = std::move(script_host.default_provider);
  script_mgr_ = std::move(script_host.manager);

  // What this gateway does not serve: the `<resource>.enabled`
  // switches, and each feature that is not running. One set, read by the
  // routes, the capabilities, both documents, the samplers and the triggers.
  // The features with a manager are added once every manager exists, below.
  ResourceSwitches resources = read_resource_switches(*this);
  // The engine itself starts later (init_fault_trigger_engine, once the
  // executor exists), but whether it will run is known now: the rule
  // make_fault_trigger_host applies is the parameter and a loaded plugin.
  if (!get_parameter("fault_triggers.enabled").as_bool() || !plugin_mgr_ || !plugin_mgr_->has_plugins()) {
    resources.turn_off("fault-triggers");
  }

  // --- Trigger infrastructure ---
  resource_change_notifier_ = std::make_unique<ResourceChangeNotifier>([this](const std::string & msg) {
    RCLCPP_WARN(get_logger(), "ResourceChangeNotifier: %s", msg.c_str());
  });

  condition_registry_ = std::make_unique<ConditionRegistry>();
  register_builtin_conditions(*condition_registry_);

  auto triggers_enabled = get_parameter("triggers.enabled").as_bool();
  if (triggers_enabled) {
    TriggerHostConfig trigger_config;
    trigger_config.max_triggers = get_parameter("triggers.max_triggers").as_int();
    trigger_config.on_restart_behavior = get_parameter("triggers.on_restart_behavior").as_string();
    trigger_config.storage_path = get_parameter("triggers.storage.path").as_string();
    // Built before the trigger manager, which is why this one set is a copy:
    // the manager's own absence is not a collection a trigger watches.
    ResourceSwitches watched = resources;
    turn_off_features_not_running(watched, *this);
    trigger_config.off_collections = watched.off();

    // Subscribe to data topics for data triggers. The adapter is created
    // before the trigger manager because the manager takes the transport
    // by shared_ptr at construction time.
    static constexpr int64_t kMinTopicRetryMs = 100;
    static constexpr int64_t kMaxTopicRetryMs = 60000;
    const auto raw_retry_ms = get_parameter("triggers.topic_retry_interval_ms").as_int();
    const auto retry_ms = std::clamp(raw_retry_ms, kMinTopicRetryMs, kMaxTopicRetryMs);
    if (retry_ms != raw_retry_ms) {
      RCLCPP_WARN(get_logger(), "triggers.topic_retry_interval_ms %" PRId64 " clamped to %" PRId64, raw_retry_ms,
                  retry_ms);
    }
    static constexpr int64_t kMinTopicResolveSec = 1;
    static constexpr int64_t kMaxTopicResolveSec = 3600;
    const auto raw_resolve_sec = get_parameter("triggers.topic_resolve_timeout_sec").as_int();
    const auto resolve_sec = std::clamp(raw_resolve_sec, kMinTopicResolveSec, kMaxTopicResolveSec);
    if (resolve_sec != raw_resolve_sec) {
      RCLCPP_WARN(get_logger(), "triggers.topic_resolve_timeout_sec %" PRId64 " clamped to %" PRId64, raw_resolve_sec,
                  resolve_sec);
    }
    trigger_topic_subscriber_ = std::make_unique<TriggerTopicSubscriber>(
        this, std::chrono::milliseconds(retry_ms), std::chrono::seconds(resolve_sec), &callback_activity_);
    trigger_topic_transport_ = std::make_shared<ros2::Ros2TopicSubscriptionTransport>(trigger_topic_subscriber_.get());

    // The deferred-resolution budget must outlive at least one full discovery
    // refresh: plugin-declared topics only reach the entity cache on a refresh
    // pass, and refresh_interval_ms is configurable up to 60 s - equal to the
    // old fixed budget, which made "resolves on a later tick" false at the
    // extreme. Two refresh cycles keeps the reasoning true for every allowed
    // configuration.
    TriggerHostWiring trigger_wiring;
    trigger_wiring.cache = &get_thread_safe_cache();
    trigger_wiring.topic_transport = trigger_topic_transport_;
    trigger_wiring.log_manager = log_mgr_.get();
    trigger_wiring.warn = [this](const std::string & message) {
      RCLCPP_WARN(get_logger(), "%s", message.c_str());
    };
    trigger_wiring.unresolved_timeout =
        std::max(std::chrono::seconds(resolve_sec), std::chrono::seconds(2 * refresh_interval_ms_ / 1000));
    trigger_host_ = make_trigger_host(trigger_config, *resource_change_notifier_, *condition_registry_, trigger_wiring);
    // Persistent triggers are restored once, inside make_trigger_host. A trigger the store holds but that pass does not
    // put back stays absent until the next restart, so the count is worth having in the log of every start that asked
    // for a restore.
    if (trigger_config.on_restart_behavior == "restore") {
      RCLCPP_INFO(get_logger(), "Restored %zu persistent trigger(s) from the trigger store", trigger_host_.restored);
    }

    // Wire notifier to managers so they emit events for trigger evaluation
    if (update_mgr_) {
      update_mgr_->set_notifier(resource_change_notifier_.get());
    }
    operation_mgr_->set_notifier(resource_change_notifier_.get());

    // Wire LogManager <-> TriggerManager for log_settings integration
    if (log_mgr_) {
      // A "logs" change names the one app whose log scope holds the logger, or
      // no entity.
      auto owners = std::make_shared<logs::LoggerOwnerIndex>();
      log_mgr_->set_logger_owner_fn([this, owners](const std::string & logger_name) {
        return owners->find_owner(get_thread_safe_cache(), logger_name);
      });
      log_mgr_->set_notifier(resource_change_notifier_.get());
    }

    // Subscribe to fault events and forward to notifier
    trigger_fault_subscriber_ = std::make_unique<TriggerFaultSubscriber>(this, *resource_change_notifier_);

    trigger_topic_subscriber_->set_retry_callback([this]() {
      trigger_host_.manager->retry_unresolved_triggers();
    });

    if (trigger_fault_subscriber_) {
      trigger_fault_subscriber_->set_fault_owner_resolver(make_fault_owner_resolver(thread_safe_cache_));
      trigger_fault_subscriber_->set_entity_types_resolver([this](const std::string & id) {
        return thread_safe_cache_.entity_types_of(id);
      });
    }

    RCLCPP_INFO(get_logger(), "Trigger subsystem: enabled (max=%d, storage=%s)", trigger_host_.max_triggers,
                trigger_config.storage_path.empty() ? ":memory:" : trigger_config.storage_path.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "Trigger subsystem: disabled");
  }

  // --- Aggregation (peer gateway federation) ---
  // The host is built after the REST API is bound: mDNS announces the bound port.
  std::optional<AggregationConfig> aggregation_config;
  if (get_parameter("aggregation.enabled").as_bool()) {
    AggregationConfig agg_config;
    agg_config.enabled = true;
    // Documented range 100-600000 ms for every budget and both deadlines, 0-1000 ms for the fetch deadline per
    // entity. A ROS parameter is int64 and `declare_parameter<int>` narrows silently, so a value above INT_MAX
    // wraps back into the legal band and passes any check made after the narrowing - clamp on the int64 first,
    // narrow second.
    auto clamp_ms = [this](const char * key, int64_t lo, int64_t hi) {
      const int64_t raw = get_parameter(key).as_int();
      const int64_t used = std::clamp<int64_t>(raw, lo, hi);
      if (used != raw) {
        RCLCPP_WARN(get_logger(), "%s %" PRId64 " clamped to %" PRId64, key, raw, used);
      }
      return static_cast<int>(used);
    };
    auto clamp_budget_ms = [&clamp_ms](const char * key) {
      constexpr int64_t kMinBudgetMs = 100;
      constexpr int64_t kMaxBudgetMs = 600000;
      return clamp_ms(key, kMinBudgetMs, kMaxBudgetMs);
    };
    agg_config.timeout_ms = clamp_budget_ms("aggregation.timeout_ms");
    agg_config.forward_timeout_ms = clamp_budget_ms("aggregation.forward_timeout_ms");
    agg_config.write_timeout_ms = clamp_budget_ms("aggregation.write_timeout_ms");
    agg_config.request_deadline_ms = clamp_budget_ms("aggregation.request_deadline_ms");
    agg_config.fetch_deadline_ms = clamp_budget_ms("aggregation.fetch_deadline_ms");
    agg_config.fetch_deadline_per_entity_ms = clamp_ms("aggregation.fetch_deadline_per_entity_ms", 0, 1000);
    // A forward budget below the metadata budget inverts what the split is for:
    // the path carrying the peer's real work would be cut off before the path
    // that only reads its description. Report it rather than serve it, because
    // the symptom is an operation failing while a listing of it succeeds.
    if (agg_config.forward_timeout_ms < agg_config.timeout_ms) {
      RCLCPP_WARN(get_logger(),
                  "aggregation.forward_timeout_ms %d is below aggregation.timeout_ms %d; raised to %d so a forwarded "
                  "request is not cut off sooner than a metadata read",
                  agg_config.forward_timeout_ms, agg_config.timeout_ms, agg_config.timeout_ms);
      agg_config.forward_timeout_ms = agg_config.timeout_ms;
    }
    agg_config.announce = get_parameter("aggregation.announce").as_bool();
    agg_config.discover = get_parameter("aggregation.discover").as_bool();
    agg_config.mdns_service = get_parameter("aggregation.mdns_service").as_string();
    agg_config.forward_auth = get_parameter("aggregation.forward_auth").as_bool();
    agg_config.peer_auth_header = configured_peer_auth_header;
    agg_config.require_tls = get_parameter("aggregation.require_tls").as_bool();
    agg_config.peer_scheme = get_parameter("aggregation.peer_scheme").as_string();
    if (agg_config.peer_scheme != "http" && agg_config.peer_scheme != "https") {
      RCLCPP_ERROR(get_logger(),
                   "Aggregation: peer_scheme '%s' is invalid (must be 'http' or 'https'). "
                   "Falling back to 'http'.",
                   agg_config.peer_scheme.c_str());
      agg_config.peer_scheme = "http";
    }
    // Documented range 1-1000. Unchecked, a negative wraps to a huge size_t and
    // the cap that exists to stop rogue mDNS announcements stops existing.
    const int64_t max_peers_raw = get_parameter("aggregation.max_discovered_peers").as_int();
    const int64_t max_peers_used = std::clamp<int64_t>(max_peers_raw, 1, 1000);
    if (max_peers_used != max_peers_raw) {
      RCLCPP_WARN(get_logger(), "aggregation.max_discovered_peers %" PRId64 " clamped to %" PRId64, max_peers_raw,
                  max_peers_used);
    }
    agg_config.max_discovered_peers = static_cast<size_t>(max_peers_used);
    // Documented range max_discovered_peers-100000: every listed discovered peer
    // holds a slot. max_discovered_peers is at most 1000 here, so the range is
    // never empty. Clamped on the int64, so a negative cannot wrap to a huge size_t.
    constexpr int64_t kMaxDiscoveredPeerSlots = 100000;
    const int64_t slots_raw = get_parameter("aggregation.max_discovered_peer_slots").as_int();
    const int64_t slots_used = std::clamp<int64_t>(slots_raw, max_peers_used, kMaxDiscoveredPeerSlots);
    if (slots_used != slots_raw) {
      RCLCPP_WARN(get_logger(), "aggregation.max_discovered_peer_slots %" PRId64 " clamped to %" PRId64, slots_raw,
                  slots_used);
    }
    agg_config.max_discovered_peer_slots = static_cast<size_t>(slots_used);
    // Documented range 1000-86400000 ms, clamped on the int64 before narrowing.
    const int64_t expiry_raw = get_parameter("aggregation.discovered_peer_expiry_ms").as_int();
    const int64_t expiry_used = std::clamp<int64_t>(expiry_raw, 1000, 86400000);
    if (expiry_used != expiry_raw) {
      RCLCPP_WARN(get_logger(), "aggregation.discovered_peer_expiry_ms %" PRId64 " clamped to %" PRId64, expiry_raw,
                  expiry_used);
    }
    agg_config.discovered_peer_expiry_ms = static_cast<int>(expiry_used);

    // Parse static peers from parallel arrays
    auto peer_urls = get_parameter("aggregation.peer_urls").as_string_array();
    auto peer_names = get_parameter("aggregation.peer_names").as_string_array();
    if (peer_urls.size() != peer_names.size()) {
      RCLCPP_ERROR(get_logger(),
                   "Aggregation: peer_urls has %zu entries but peer_names has %zu. "
                   "These parallel arrays must have the same length. "
                   "All static peers will be ignored until the configuration is fixed.",
                   peer_urls.size(), peer_names.size());
    } else {
      for (size_t i = 0; i < peer_urls.size(); ++i) {
        if (!peer_urls[i].empty() && !peer_names[i].empty()) {
          agg_config.peers.push_back({peer_urls[i], peer_names[i]});
          RCLCPP_INFO(get_logger(), "Aggregation: static peer '%s' at %s", peer_names[i].c_str(), peer_urls[i].c_str());
        }
      }
    }

    aggregation_config = std::move(agg_config);
  } else {
    RCLCPP_INFO(get_logger(), "Aggregation: disabled");
  }

  // Register built-in resource samplers
  const auto samplers = register_builtin_samplers(*this, resources);
  std::string sampler_list;
  for (const auto & name : samplers) {
    sampler_list += (sampler_list.empty() ? "" : ", ") + name;
  }
  RCLCPP_INFO(get_logger(), "Registered built-in resource samplers: %s",
              sampler_list.empty() ? "none" : sampler_list.c_str());

  // Register built-in SSE transport
  transport_registry_->register_transport(
      std::make_unique<SseTransportProvider>(*subscription_mgr_, sse_client_tracker_));

  // Wire subscription lifecycle -> transport cleanup
  subscription_mgr_->set_on_removed([this](const CyclicSubscriptionInfo & info) {
    if (auto * transport = transport_registry_->get_transport(info.protocol)) {
      transport->stop(info.id);
    }
  });

  // Connect topic sampler to discovery manager for component-topic mapping
  discovery_mgr_->set_topic_data_provider(data_access_mgr_->get_topic_data_provider());

  // Connect type introspection for operation schema enrichment
  discovery_mgr_->set_type_introspection(type_schemas_->introspection());

  // Initial discovery: the local entities, so the tree has them from the
  // first request on. Peers are not read here (peer_merge_enabled_ is still
  // false); the first merge runs on the executor, see the end of this
  // constructor.
  refresh_cache();

  // Primary refresh trigger: ROS 2 graph events.
  //
  // `get_graph_event()` returns a shared rclcpp::Event the executor signals
  // whenever the graph changes (node up/down, topic/service/action add or
  // remove). We poll `check_and_clear()` every 100 ms and only run the
  // (relatively expensive) `refresh_cache()` pipeline when the event has
  // fired. On a stable graph this keeps idle CPU near zero.
  //
  // 100 ms is a deliberate balance: spawn-detection latency stays low
  // (graph-event arrival + at most one tick), while the polling overhead is
  // a single atomic check per tick.
  graph_event_ = this->get_graph_event();
  graph_check_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
    const CallbackActivity::Scope activity(callback_activity_, "graph check timer");
    if (!graph_event_) {
      return;
    }
    // Coalesce graph events: under graph churn (nodes/topics created and
    // destroyed repeatedly) the event fires many times per second, and each
    // refresh_cache() runs the full discovery pipeline. Debounce so we run at
    // most one refresh per `refresh_debounce_ms` (default 1000 ms) - the ROS
    // graph rarely changes faster than that in practice, and coalescing
    // bounds the per-event allocation churn (issue #442). A pending event is
    // serviced within refresh_debounce_ms + one 100 ms tick, plus the length of
    // a backstop pass that runs meanwhile: both timers are in the default
    // (mutually exclusive) callback group.
    const bool event_fired = graph_event_->check_and_clear();
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last_graph_refresh_.load(std::memory_order_relaxed))
            .count();
    const auto decision = decide_graph_refresh(event_fired, graph_dirty_.load(std::memory_order_relaxed), elapsed_ms,
                                               refresh_debounce_ms_);
    graph_dirty_.store(decision.dirty, std::memory_order_relaxed);
    auto & tracker = discovery_mgr_->refresh_tracker();
    if (!decision.refresh) {
      // GET /health reports the change as pending until the pass that reads it has run.
      tracker.set_pending(decision.dirty);
      return;  // nothing pending, or still within the debounce window
    }
    last_graph_refresh_.store(now, std::memory_order_relaxed);
    // A change that came in during the pass is still pending: its event waits for the next tick.
    tracker.run_graph_pass(
        [this] {
          refresh_cache();
        },
        [this] {
          return graph_dirty_.load(std::memory_order_relaxed) || graph_event_->check();
        });
    // Note: orphan-trigger sweep is deliberately NOT run from the graph-event
    // path. Graph events fire on every node up/down at high frequency,
    // including the cold-start window where DDS discovery has only seen a
    // partial node set. Running the sweep there would treat
    // not-yet-discovered entities as orphans and incorrectly remove
    // restored persistent triggers. The backstop timer below runs at the
    // configured (slower) refresh cadence, giving DDS time to converge
    // before any orphan check.
  });

  // Safety backstop: unconditional refresh at the configured (low) cadence.
  // Guarantees liveness if a graph event is ever missed for any reason
  // (lost wakeup, rclcpp anomaly, etc.). Default 30 s is rare enough to be
  // negligible on idle CPU yet bounded enough to recover quickly. This is
  // also the only place we sweep orphan triggers, because by this cadence
  // the entity cache is guaranteed to reflect a settled DDS view.
  backstop_timer_ = create_wall_timer(std::chrono::milliseconds(refresh_interval_ms_), [this]() {
    const CallbackActivity::Scope activity(callback_activity_, "backstop refresh timer");
    refresh_cache();

    // Sweep triggers whose entities disappeared from discovery
    if (trigger_host_.manager) {
      trigger_host_.manager->sweep_orphaned_triggers();
    }
  });

  // Setup periodic cleanup of old action goals (every 60 seconds, remove goals older than 5 minutes)
  cleanup_timer_ = create_wall_timer(60s, [this]() {
    const CallbackActivity::Scope activity(callback_activity_, "goal cleanup timer");
    operation_mgr_->cleanup_old_goals(std::chrono::seconds(300));
  });

  // Setup periodic cleanup of expired cyclic subscriptions (every 30 seconds)
  subscription_cleanup_timer_ = create_wall_timer(30s, [this]() {
    const CallbackActivity::Scope activity(callback_activity_, "subscription cleanup timer");
    size_t removed = subscription_mgr_->cleanup_expired();
    if (removed > 0) {
      RCLCPP_DEBUG(get_logger(), "Cleaned up %zu expired cyclic subscriptions", removed);
    }
  });

  // Start REST server with configured host, port, CORS, auth, and TLS
  RestConfig rest_config;
  rest_config.http_thread_pool_size = get_parameter("server.http_thread_pool_size").as_int();
  rest_config.keep_alive_timeout_sec = get_parameter("server.keep_alive_timeout_sec").as_int();
  rest_config.sse_keepalive_interval_sec = get_parameter("sse.keepalive_interval_sec").as_int();
  rest_config.sse_max_duration_sec = get_parameter("sse.max_duration_sec").as_int();
  rest_config.docs_enabled = get_parameter("docs.enabled").as_bool();
  turn_off_features_not_running(resources, *this);
  for (const auto & name : resources.off()) {
    RCLCPP_INFO(get_logger(), "Resource '%s' is not supported: its routes answer 404", name.c_str());
  }
  rest_config.resources = resources;
  rest_config.audit.enabled = get_parameter("audit.enabled").as_bool();
  if (rest_config.audit.enabled) {
    const auto record_for = get_parameter("audit.record_for").as_string();
    try {
      rest_config.audit.record_for = string_to_auth_requirement(record_for);
    } catch (const std::invalid_argument &) {
      throw std::invalid_argument("Invalid audit.record_for: " + record_for + ". Supported: none, write, all");
    }
  }
  rest_config.audit.exclude_paths = get_parameter("audit.exclude_paths").as_string_array();
  rest_config.server_host = server_host_;
  rest_config.server_port = server_port_;
  rest_config.bind_wait_sec = get_parameter("server.bind_wait_sec").as_int();
  fault_event_source_ = std::make_unique<Ros2FaultEventSource>(*this, build_fault_manager_events_topic(this));
  rest_config.logger_name = get_logger().get_name();

  rest_server_ =
      std::make_unique<RESTServer>(*this, std::make_shared<Ros2LifecycleStateReader>(this), server_host_, server_port_,
                                   cors_config_, auth_config_, rate_limit_config_, rest_config, tls_config_);
  bind_rest_server();

  if (aggregation_config) {
    aggregation_host_ = std::make_unique<AggregationHost>(*aggregation_config, bound_port(),
                                                          get_parameter("aggregation.mdns_name").as_string(),
                                                          log::Logger(get_logger().get_name()));
  }

  // Wire trigger handlers into REST server
  if (trigger_host_.manager) {
    rest_server_->set_trigger_handlers(*trigger_host_.manager);
  }

  // Wire aggregation manager into REST server handler context
  if (aggregation_host_) {
    rest_server_->set_aggregation_manager(&aggregation_host_->manager());
  }

  // Sweep expired refresh records every 5 minutes. Logins and refreshes also sweep; this covers a quiet gateway.
  if (rest_server_->auth_manager() != nullptr) {
    refresh_token_cleanup_timer_ = create_wall_timer(std::chrono::minutes(5), [this]() {
      const CallbackActivity::Scope activity(callback_activity_, "refresh token cleanup timer");
      size_t removed = rest_server_->auth_manager()->cleanup_expired_tokens();
      if (removed > 0) {
        RCLCPP_DEBUG(get_logger(), "Cleaned up %zu expired refresh token records", removed);
      }
    });
  }

  start_rest_server();

  std::string protocol = tls_config_.enabled ? "HTTPS" : "HTTP";
  RCLCPP_INFO(get_logger(), "ROS 2 Medkit Gateway ready on %s://%s:%d", protocol.c_str(), server_host_.c_str(),
              bound_port());

  // One-shot discovery summary a few seconds after startup. The delay lets DDS
  // discovery settle so the counts (and any empty-graph warning) reflect a
  // converged view rather than the cold-start moment.
  startup_summary_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
    const CallbackActivity::Scope activity(callback_activity_, "startup summary timer");
    startup_summary_timer_->cancel();
    startup_summary_timer_.reset();
    log_startup_summary();
  });

  // Peers are read by the refreshes the executor runs, never by this
  // constructor: main keeps SIGINT and SIGTERM blocked until startup is done,
  // so a peer fetch run here held a shutdown requested meanwhile for as long as
  // the slowest peer took to read. The first merge is a one-shot timer that
  // fires as soon as the executor spins; peer entities follow the local ones
  // once it has read every peer.
  if (aggregation_host_) {
    peer_merge_enabled_.store(true);
    first_peer_merge_timer_ = create_wall_timer(std::chrono::milliseconds(0), [this](rclcpp::TimerBase & timer) {
      const CallbackActivity::Scope activity(callback_activity_, "first peer merge timer");
      timer.cancel();
      refresh_cache();
    });
  }

  // SIGINT or SIGTERM shuts the context down from rclcpp's signal thread while
  // the executor may be inside a refresh, and ~GatewayNode runs only after that
  // refresh returns. A refresh reading peers asks each one for every entity in
  // turn, so it would keep calling peers for as long as that takes. Shutting
  // aggregation down here stops it at its next peer call. MUST stay the last
  // statement of this constructor: the callback captures `this`, and only the
  // destructor deregisters it, which does not run if the constructor throws.
  if (aggregation_host_) {
    aggregation_shutdown_context_ = get_node_base_interface()->get_context();
    aggregation_pre_shutdown_ = aggregation_shutdown_context_->add_pre_shutdown_callback([this] {
      aggregation_host_->shutdown();
    });
  }
}

size_t GatewayNode::count_peer_nodes(const std::vector<std::pair<std::string, std::string>> & nodes_and_namespaces,
                                     const std::string & self_fqn) {
  size_t count = 0;
  for (const auto & [name, ns] : nodes_and_namespaces) {
    if (!name.empty() && name.front() == '_') {
      continue;  // hidden node, including the gateway's own helper nodes
    }
    std::string fqn = ns;
    if (ns != "/") {
      fqn += "/";
    }
    fqn += name;
    // Exact match: a peer named "<fqn>_monitor" or "<fqn>2" is still a peer.
    if (fqn == self_fqn) {
      continue;
    }
    ++count;
  }
  return count;
}

std::string GatewayNode::connectable_host(const std::string & bind_host) {
  // A bind-all address is not a valid connect target, so the sample curl must use
  // a loopback address the operator can actually reach.
  if (bind_host.empty() || bind_host == "0.0.0.0") {
    return "127.0.0.1";
  }
  if (bind_host == "::" || bind_host == "[::]") {
    return "[::1]";
  }
  // Bracket a bare IPv6 literal so "host:port" is a valid URL authority for curl.
  if (bind_host.front() != '[' && bind_host.find(':') != std::string::npos) {
    return "[" + bind_host + "]";
  }
  return bind_host;
}

void GatewayNode::apply_effective_auth_parameters(bool auth_enabled, const std::string & require_auth_for) {
  // The environment can decide the posture, so the two parameters are written
  // back to what is enforced. No secret is written back: the secret parameters
  // carry sentinels from their declaration.
  const std::vector<rclcpp::Parameter> effective = {rclcpp::Parameter("auth.enabled", auth_enabled),
                                                    rclcpp::Parameter("auth.require_auth_for", require_auth_for)};
  for (const auto & parameter : effective) {
    // One at a time, so a rejected parameter names itself.
    const auto result = set_parameter(parameter);
    if (!result.successful) {
      RCLCPP_WARN(get_logger(), "Could not write back %s: %s", parameter.get_name().c_str(), result.reason.c_str());
    }
  }

  // Registered after the write-back, its only writer. The auth and server.tls
  // configuration is consumed once at construction, so a later set would report
  // a change nobody applied.
  auth_parameter_guard_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> & parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & parameter : parameters) {
      const std::string & name = parameter.get_name();
      if (name.rfind("auth.", 0) == 0 || name.rfind("server.tls.", 0) == 0 || name == "aggregation.peer_auth_header") {
        result.successful = false;
        result.reason = name + " is read at start; restart the gateway with the new configuration";
        return result;
      }
    }
    return result;
  });
}

void GatewayNode::log_startup_summary() {
  size_t topic_count = 0;
  size_t peer_node_count = 0;
  try {
    for (const auto & entry : get_topic_names_and_types()) {
      const std::string & topic = entry.first;
      if (topic.find("/parameter_events") == std::string::npos && topic.find("/rosout") == std::string::npos) {
        ++topic_count;
      }
    }
    // Read through discovery's own reader, so a leftover discovery leaves out is not a peer either.
    peer_node_count = count_peer_nodes(discovery_mgr_->read_graph_nodes().nodes, get_fully_qualified_name());
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(get_logger(), "Startup summary: graph query failed: %s", e.what());
  }

  const size_t entity_count = thread_safe_cache_.get_areas().size() + thread_safe_cache_.get_components().size() +
                              thread_safe_cache_.get_apps().size() + thread_safe_cache_.get_functions().size();

  const std::string protocol = tls_config_.enabled ? "https" : "http";
  const std::string url = protocol + "://" + connectable_host(server_host_) + ":" + std::to_string(bound_port());

  RCLCPP_INFO(get_logger(),
              "Discovery summary: %zu peer node(s), %zu topic(s), %zu medkit entit%s. REST API: %s  Try: curl "
              "%s/api/v1/areas",
              peer_node_count, topic_count, entity_count, entity_count == 1 ? "y" : "ies", url.c_str(), url.c_str());

  if (peer_node_count == 0) {
    const char * domain = std::getenv("ROS_DOMAIN_ID");
    const char * rmw = std::getenv("RMW_IMPLEMENTATION");
    const char * localhost_only = std::getenv("ROS_LOCALHOST_ONLY");
    RCLCPP_WARN(get_logger(),
                "No application nodes are visible on the ROS graph - the gateway sees only its own nodes. "
                "Active ROS environment: ROS_DOMAIN_ID=%s, RMW_IMPLEMENTATION=%s, ROS_LOCALHOST_ONLY=%s. Check that "
                "the gateway shares the robot stack's ROS_DOMAIN_ID and RMW_IMPLEMENTATION and can reach it on the "
                "network (in containers: matching domain/RMW and DDS discovery not blocked).",
                domain ? domain : "0 (default)", rmw ? rmw : "(default)", localhost_only ? localhost_only : "(unset)");
  }
}

GatewayNode::~GatewayNode() {
  RCLCPP_INFO(get_logger(), "Shutting down ROS 2 Medkit Gateway...");
  // Deregister first: the callback captures `this`. The context takes the
  // mutex it runs the callbacks under, so this waits for one in flight, and
  // the shutdown below is then a no-op when the callback already ran.
  if (aggregation_shutdown_context_) {
    aggregation_shutdown_context_->remove_pre_shutdown_callback(aggregation_pre_shutdown_);
  }
  // 0. Stop the lock reaper: it removes subscriptions through the transports shut down below.
  if (lock_reaper_) {
    lock_reaper_->stop();
  }
  // 0b. Stop mDNS discovery (prevents new peer additions during shutdown) and cancel in-flight
  //     peer HTTP calls so REST worker threads that are mid-forward unblock promptly. Without
  //     this, stop_rest_server() below waits for those workers to finish their full peer read
  //     timeout, which under TSan / heavy load exceeds the launch_test SIGINT grace window and
  //     forces a SIGKILL with non-zero exit. The handlers still hold references to the
  //     aggregation manager, so it is not destroyed here - only its outbound calls are cancelled.
  if (aggregation_host_) {
    aggregation_host_->shutdown();
  }
  // 1. Stop REST server (kills HTTP connections, SSE streams exit)
  //    Handlers may reference the aggregation manager, so it must outlive the server.
  stop_rest_server();
  // 2. Shutdown subscriptions via transport registry (calls sub_mgr.shutdown(),
  //    which triggers on_removed -> transport->stop() for each active subscription)
  if (transport_registry_) {
    transport_registry_->shutdown_all(*subscription_mgr_);
  }
  // 3. Shutdown trigger topic subscriber (stops producing data notifications)
  if (trigger_topic_subscriber_) {
    trigger_topic_subscriber_->shutdown();
  }
  // 4. Shutdown trigger subsystem (wakes SSE trigger streams)
  if (trigger_host_.manager) {
    trigger_host_.manager->shutdown();
  }
  // 4b. Drain in-flight update tasks BEFORE the notifier is shut down and
  //     freed. Update tasks run on their own std::async threads (not the
  //     executor), and each calls ResourceChangeNotifier::notify() once the
  //     backend returns. ~UpdateManager is what joins them, but update_mgr_ is
  //     declared before resource_change_notifier_, so reverse member
  //     destruction frees the notifier FIRST - a task still inside prepare()
  //     then wrote to freed memory (ASan heap-use-after-free in notify()).
  //     Draining here makes the join order explicit instead of a consequence of
  //     declaration order.
  if (update_mgr_) {
    update_mgr_->shutdown();
  }
  // 5. Shutdown resource change notifier (stops worker thread)
  if (resource_change_notifier_) {
    resource_change_notifier_->shutdown();
  }
  // 5b. Stop the fault-trigger evaluation loop BEFORE plugin/fault shutdown:
  //     it resolves into plugin routes and the FaultManager, neither of which
  //     may be used once shutdown_all() has run.
  fault_trigger_engine_.store(nullptr, std::memory_order_release);
  fault_trigger_host_.reset();
  // 6. Drop the entity freeze-frame capture BEFORE plugin shutdown: its
  //    capture thread (joined here) resolves into plugin DataProviders and
  //    routes, which must not be reachable once shutdown_all() has run.
  entity_freeze_frame_capture_ptr_.store(nullptr, std::memory_order_release);
  entity_freeze_frame_capture_.reset();
  //    Shutdown plugins
  if (plugin_mgr_) {
    plugin_mgr_->shutdown_all();
  }
  // 7. Shutdown OperationManager (clears action status subscriptions and
  //    service clients while executor may still be spinning - prevents
  //    "terminate called without an active exception" during member destruction)
  if (operation_mgr_) {
    operation_mgr_->shutdown();
  }
  // 8. Shutdown ConfigurationManager (clears param_node_ and cached clients
  //    before rclcpp context is destroyed - prevents use-after-free)
  if (config_mgr_) {
    config_mgr_->shutdown();
  }
  // 9. Cancel the graph timers and drop our graph_event_ reference before
  //    any other member destruction begins. rclcpp's graph listener thread
  //    holds shared_ptrs to all registered graph events (graph_events_ in
  //    NodeGraph) and may concurrently iterate them via notify_graph_change()
  //    while we're tearing down. TSan flagged a Write/Read race on the
  //    Event's control block between that thread and our shared_ptr release
  //    during automatic member destruction (see TestGatewayNode TSan run).
  //    Doing the reset here gives the timer a chance to drain before its
  //    [this]-captured graph_event_ disappears, and shrinks the window where
  //    the graph listener can still see a live shared_ptr from us.
  if (graph_check_timer_) {
    graph_check_timer_->cancel();
    graph_check_timer_.reset();
  }
  if (backstop_timer_) {
    backstop_timer_->cancel();
    backstop_timer_.reset();
  }
  if (startup_summary_timer_) {
    startup_summary_timer_->cancel();
    startup_summary_timer_.reset();
  }
  if (first_peer_merge_timer_) {
    first_peer_merge_timer_->cancel();
    first_peer_merge_timer_.reset();
  }
  graph_event_.reset();
  // 10. Normal member destruction (managers safe - all transports stopped)
}

const ThreadSafeEntityCache & GatewayNode::get_thread_safe_cache() const {
  return thread_safe_cache_;
}

DataAccessManager * GatewayNode::get_data_access_manager() const {
  return data_access_mgr_.get();
}

void GatewayNode::set_topic_data_provider(std::shared_ptr<TopicDataProvider> provider) {
  topic_data_provider_ = std::move(provider);
  if (data_access_mgr_) {
    data_access_mgr_->set_topic_data_provider(topic_data_provider_.get());
  }
  if (topic_transport_) {
    topic_transport_->set_data_provider(topic_data_provider_.get());
  }
  if (discovery_mgr_) {
    // The introspection copy is a plain pointer read by refresh passes, and a
    // pass can run on an HTTP worker (a plugin route calling
    // notify_entities_changed()) while main attaches the provider. Passes hold
    // refresh_mutex_, so writing under it orders the two and keeps one pass
    // from seeing two different providers.
    std::lock_guard<std::recursive_mutex> refresh_lock(refresh_mutex_);
    discovery_mgr_->set_topic_data_provider(topic_data_provider_.get());
  }
  if (topic_data_provider_) {
    RCLCPP_INFO(get_logger(), "TopicDataProvider attached (race-free subscription pool active)");
  } else {
    RCLCPP_INFO(get_logger(), "TopicDataProvider detached");
  }
}

OperationManager * GatewayNode::get_operation_manager() const {
  return operation_mgr_.get();
}

DiscoveryManager * GatewayNode::get_discovery_manager() const {
  return discovery_mgr_.get();
}

ConfigurationManager * GatewayNode::get_configuration_manager() const {
  return config_mgr_.get();
}

FaultManager * GatewayNode::get_fault_manager() const {
  return fault_mgr_.get();
}

LogManager * GatewayNode::get_log_manager() const {
  return log_mgr_.get();
}

BulkDataStore * GatewayNode::get_bulk_data_store() const {
  return bulk_data_store_.get();
}

SubscriptionManager * GatewayNode::get_subscription_manager() const {
  return subscription_mgr_.get();
}

UpdateManager * GatewayNode::get_update_manager() const {
  return update_mgr_.get();
}

LockManager * GatewayNode::get_lock_manager() const {
  return lock_manager_.get();
}

ScriptManager * GatewayNode::get_script_manager() const {
  return script_mgr_.get();
}

PluginManager * GatewayNode::get_plugin_manager() const {
  return plugin_mgr_.get();
}

void GatewayNode::init_entity_freeze_frame_capture(ros2_common::Ros2SubscriptionExecutor & exec) {
  // Snapshot the faulting entity's current data values when its fault confirms.
  // Only useful when a plugin can own entities, so gated on loaded plugins.
  if (!get_parameter("entity_freeze_frame.enabled").as_bool() || !plugin_mgr_ || !plugin_mgr_->has_plugins()) {
    return;
  }
  auto frame_store = open_entity_freeze_frame_store();
  entity_freeze_frame_capture_ = std::make_unique<EntityFreezeFrameCapture>(
      this, exec,
      // The entity is a fault's reporting source, a bare id: a plugin entity
      // reports under its own id, and one id names one of a plugin's entities,
      // so it is the plugin's App with that id, else its Component.
      [this](const std::string & source) -> DataProvider * {
        if (!plugin_mgr_) {
          return nullptr;
        }
        auto * provider = plugin_mgr_->get_data_provider_for_entity(SovdEntityType::APP, source);
        return provider != nullptr ? provider
                                   : plugin_mgr_->get_data_provider_for_entity(SovdEntityType::COMPONENT, source);
      },
      // Plugins without a DataProvider (the commercial PLC bridges) serve live
      // values only through their own x-plc-data route - an App's - dispatch it
      // in-process as the capture fallback.
      [this](const std::string & source) -> std::optional<nlohmann::json> {
        return plugin_mgr_ ? plugin_mgr_->fetch_entity_data_via_route(SovdEntityType::APP, source) : std::nullopt;
      },
      256,  // retained-frame bound (constructor default)
      // Plugins start polling - and reporting - while this object is still
      // being wired, and a device that is in fault when the box boots confirms
      // immediately, to nobody. The capture asks for those on its own thread,
      // which it joins on destruction; should_abort lets that join interrupt
      // the service wait. One list of every status, muted faults included,
      // also judges the frames reloaded from the store. Nullopt on every give-up
      // path, so the capture retries; the reason is a WARN once, then DEBUG.
      [this, reason_logged = std::make_shared<bool>(false)](const std::function<bool()> & should_abort)
          -> std::optional<std::vector<EntityFreezeFrameCapture::StandingFault>> {
        const auto give_up = [this, &reason_logged](const std::string & reason) {
          if (*reason_logged) {
            RCLCPP_DEBUG(get_logger(), "Standing-fault freeze-frame list not read: %s", reason.c_str());
          } else {
            *reason_logged = true;
            RCLCPP_WARN(get_logger(), "Standing-fault freeze-frame list not read: %s", reason.c_str());
          }
          return std::nullopt;
        };
        if (!fault_service_transport_) {
          return give_up("fault transport not initialised");
        }
        // One deadline for the whole wait, polled in slices so shutdown can
        // abort it (wait_for_services itself shares the slice across clients).
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        const auto context = get_node_base_interface()->get_context();
        bool ready = false;
        while (!ready && !should_abort()) {
          // After rclcpp::shutdown() every wait returns at once, so the loop would spin.
          if (!rclcpp::ok(context)) {
            RCLCPP_INFO(get_logger(), "Standing-fault freeze-frame catch-up skipped: rclcpp is shutting down");
            return std::nullopt;
          }
          const std::chrono::duration<double> remaining = deadline - std::chrono::steady_clock::now();
          if (remaining <= std::chrono::duration<double>::zero()) {
            break;
          }
          ready = fault_service_transport_->wait_for_services(std::min(std::chrono::duration<double>(0.5), remaining));
        }
        if (!ready) {
          if (should_abort()) {
            return std::nullopt;
          }
          return give_up("fault services not available within 10s");
        }
        auto result = fault_service_transport_->list_faults("", true, true, true, true, true, false);
        if (!result.success) {
          return give_up("ListFaults failed: " + result.error_message);
        }
        auto parsed = EntityFreezeFrameCapture::standing_faults_from_list_reply(result.data);
        if (!parsed) {
          return give_up("malformed ListFaults reply");
        }
        const bool none_confirmed =
            std::none_of(parsed->begin(), parsed->end(), [](const EntityFreezeFrameCapture::StandingFault & fault) {
              return fault.status == ros2_medkit::fault_detection::fault_status::kConfirmed && !fault.muted;
            });
        if (none_confirmed) {
          RCLCPP_INFO(get_logger(), "Standing-fault freeze-frame catch-up: no confirmed, unmuted faults at startup");
        }
        return parsed;
      },
      std::move(frame_store),
      // A bridge reports loss of comms under its component; the frames come from the apps it hosts.
      [this](const std::string & source_id) {
        return faults::hosted_entities_of(get_thread_safe_cache(), source_id);
      });
  // Publish only once the capture is fully built. Release pairs with the acquire
  // in get_entity_freeze_frame_capture(), read by HTTP worker threads.
  entity_freeze_frame_capture_ptr_.store(entity_freeze_frame_capture_.get(), std::memory_order_release);
}

std::shared_ptr<EntityFreezeFrameStore> GatewayNode::open_entity_freeze_frame_store() {
  // An explicit path wins, else the directory an operator already gave the trigger store.
  std::string path = get_parameter("entity_freeze_frame.storage.path").as_string();
  if (path.empty()) {
    const std::string trigger_path = get_parameter("triggers.storage.path").as_string();
    if (trigger_path.empty()) {
      RCLCPP_INFO(get_logger(),
                  "Entity freeze-frames are not persisted (no entity_freeze_frame.storage.path and no "
                  "triggers.storage.path); they are lost on restart");
      return nullptr;
    }
    // An in-memory trigger store has no directory, and the operator asked for no file.
    if (trigger_path == ":memory:") {
      RCLCPP_INFO(get_logger(),
                  "Entity freeze-frames are not persisted (entity_freeze_frame.storage.path is empty and "
                  "triggers.storage.path is :memory:); they are lost on restart");
      return nullptr;
    }
    path = (std::filesystem::path(trigger_path).parent_path() / "entity_freeze_frames.db").string();
  }
  try {
    auto store = std::make_shared<SqliteEntityFreezeFrameStore>(path);
    RCLCPP_INFO(get_logger(), "Entity freeze-frames persisted in %s", path.c_str());
    return store;
  } catch (const std::exception & e) {
    // The capture still runs, with the frames in memory.
    RCLCPP_ERROR(get_logger(), "Entity freeze-frame store '%s' could not be opened, frames stay in memory: %s",
                 path.c_str(), e.what());
    return nullptr;
  }
}

EntityFreezeFrameCapture * GatewayNode::get_entity_freeze_frame_capture() const {
  return entity_freeze_frame_capture_ptr_.load(std::memory_order_acquire);
}

void GatewayNode::set_trigger_subscription_executor(ros2_common::Ros2SubscriptionExecutor & exec) {
  if (trigger_topic_subscriber_) {
    trigger_topic_subscriber_->set_subscription_executor(&exec);
  }
}

void GatewayNode::shutdown_trigger_subscriber() {
  if (trigger_topic_subscriber_) {
    trigger_topic_subscriber_->shutdown();
  }
}

void GatewayNode::init_fault_trigger_engine() {
  if (!plugin_mgr_) {
    return;
  }
  FaultTriggerHostConfig config;
  config.enabled = get_parameter("fault_triggers.enabled").as_bool();
  config.storage_path = get_parameter("fault_triggers.storage.path").as_string();
  config.poll_interval_ms = get_parameter("fault_triggers.poll_interval_ms").as_int();
  FaultTriggerHostWiring wiring;
  wiring.cache = &thread_safe_cache_;
  wiring.plugins = plugin_mgr_.get();
  wiring.faults = fault_mgr_.get();
  wiring.log = [this](const std::string & message) {
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
  };
  wiring.warn = [this](const std::string & message) {
    RCLCPP_WARN(get_logger(), "%s", message.c_str());
  };
  fault_trigger_host_ = make_fault_trigger_host(config, wiring);
  // Publish only once the host is fully built. Release pairs with the acquire
  // in get_fault_trigger_engine(), read by HTTP worker threads.
  fault_trigger_engine_.store(fault_trigger_host_ ? &fault_trigger_host_->engine() : nullptr,
                              std::memory_order_release);
}

FaultTriggerEngine * GatewayNode::get_fault_trigger_engine() const {
  return fault_trigger_engine_.load(std::memory_order_acquire);
}

ResourceSamplerRegistry * GatewayNode::get_sampler_registry() const {
  return sampler_registry_.get();
}

TransportRegistry * GatewayNode::get_transport_registry() const {
  return transport_registry_.get();
}

std::shared_ptr<SSEClientTracker> GatewayNode::get_sse_client_tracker() const {
  return sse_client_tracker_;
}

ResourceChangeNotifier * GatewayNode::get_resource_change_notifier() const {
  return resource_change_notifier_.get();
}

TriggerManager * GatewayNode::get_trigger_manager() const {
  return trigger_host_.manager.get();
}

ConditionRegistry * GatewayNode::get_condition_registry() const {
  return condition_registry_.get();
}

int GatewayNode::bound_port() const {
  return rest_server_ ? rest_server_->bound_port() : 0;
}

AggregationManager * GatewayNode::get_aggregation_manager() const {
  return aggregation_host_ ? &aggregation_host_->manager() : nullptr;
}

namespace {
// Per-thread flag set while the refresh pipeline is running on this thread.
// Used to short-circuit notify_entities_changed when a plugin calls it from
// within its own IntrospectionProvider::introspect() callback, which
// otherwise would recurse (notify -> reload_manifest -> refresh_cache ->
// introspect -> notify -> ...) until stack exhaustion.
thread_local bool s_in_entity_change_refresh_pass = false;

struct InRefreshPassGuard {
  bool owned{false};
  InRefreshPassGuard() {
    if (!s_in_entity_change_refresh_pass) {
      s_in_entity_change_refresh_pass = true;
      owned = true;
    }
  }
  ~InRefreshPassGuard() {
    if (owned) {
      s_in_entity_change_refresh_pass = false;
    }
  }
  InRefreshPassGuard(const InRefreshPassGuard &) = delete;
  InRefreshPassGuard & operator=(const InRefreshPassGuard &) = delete;
  InRefreshPassGuard(InRefreshPassGuard &&) = delete;
  InRefreshPassGuard & operator=(InRefreshPassGuard &&) = delete;
};
}  // namespace

void GatewayNode::handle_entity_change_notification(const EntityChangeScope & scope) {
  // Reentrancy guard: a plugin may invoke notify_entities_changed from
  // inside its own `IntrospectionProvider::introspect()` callback, which
  // `refresh_cache()` runs for every registered plugin. Because
  // `refresh_mutex_` is recursive, the lock itself would happily re-enter,
  // leading to an unbounded notify/reload/refresh/introspect loop. Detect
  // that we are already inside a refresh pass on the same thread and skip
  // the nested request with a warning - the outer pass will cover the
  // surface change anyway.
  if (s_in_entity_change_refresh_pass) {
    RCLCPP_WARN(get_logger(),
                "Nested notify_entities_changed from within refresh pass - skipping to prevent recursion "
                "(scope=%s). Do not call PluginContext::notify_entities_changed from "
                "IntrospectionProvider::introspect() or other provider callbacks.",
                scope.is_full_refresh() ? "full_refresh" : "scoped");
    return;
  }

  // Take the recursive refresh mutex for the whole notification so that
  // `reload_manifest()` and the subsequent `refresh_cache()` (which takes
  // the same mutex re-entrantly) see a consistent discovery state even when
  // several plugins notify concurrently or a notification overlaps with the
  // periodic refresh timer. ThreadSafeEntityCache's own mutex is not
  // sufficient because the refresh pipeline reaches beyond the cache.
  std::lock_guard<std::recursive_mutex> refresh_lock(refresh_mutex_);

  // Mark the thread as "inside a refresh pass" for the duration of the
  // notification. refresh_cache() below will find the flag already set and
  // leave it alone; plugin introspect callbacks invoked from refresh_cache
  // see the flag and short-circuit any nested notify.
  InRefreshPassGuard pass_guard;

  if (scope.is_full_refresh()) {
    RCLCPP_INFO(get_logger(), "Plugin entity-change notification: full refresh");
  } else {
    RCLCPP_INFO(get_logger(), "Plugin entity-change notification: area=%s component=%s",
                scope.area_id.value_or("<any>").c_str(), scope.component_id.value_or("<any>").c_str());
  }
  // Scope hints are informational in v7. Future versions may restrict the
  // refresh to the named area / component subtree when the discovery
  // pipeline gains that capability. For now every notification triggers a
  // single full pass, which is idempotent and cheap relative to the network
  // side-effects the caller typically just performed.
  //
  // The pass has to re-parse the manifest source (base + fragments dir)
  // BEFORE running the cache refresh, otherwise fragments added or removed
  // since the last load stay invisible to the pipeline.
  if (discovery_mgr_) {
    if (auto * manifest = discovery_mgr_->get_manifest_manager()) {
      if (!manifest->get_manifest_path().empty()) {
        // reload_manifest returns false and restores the previous in-memory
        // manifest when the base file or a fragment fails validation. Log
        // it at WARN so the operator sees "notify requested but my fragment
        // was rejected" instead of a silent no-op. The plugin itself can
        // also inspect `ManifestManager::get_validation_result()` for the
        // specific error (covered by
        // InvalidFragmentOnNotifyLeavesErrorVisibleToPlugin).
        if (!manifest->reload_manifest()) {
          RCLCPP_WARN(get_logger(),
                      "notify_entities_changed: manifest reload failed (see validation errors); "
                      "continuing refresh against the previously loaded manifest");
        } else {
          // The reloaded manifest may carry a different discovery
          // configuration. /health reads it live, so without this the served
          // unmanifested_policy would describe a policy the orphan filter is
          // not running.
          discovery_mgr_->refresh_manifest_config();
        }
      }
    }
  }
  refresh_cache();
}

void GatewayNode::trigger_reentrant_notification_for_testing(const EntityChangeScope & scope) {
  // Simulate the "plugin calls notify from inside its introspect callback"
  // scenario without needing a full plugin harness: force the thread-local
  // in-refresh flag on, invoke the normal handler, and reset the flag when
  // done. handle_entity_change_notification should observe the flag and
  // short-circuit with a warning, without reloading the manifest.
  s_in_entity_change_refresh_pass = true;
  struct ResetGuard {
    ResetGuard() = default;
    ~ResetGuard() {
      s_in_entity_change_refresh_pass = false;
    }
    ResetGuard(const ResetGuard &) = delete;
    ResetGuard & operator=(const ResetGuard &) = delete;
    ResetGuard(ResetGuard &&) = delete;
    ResetGuard & operator=(ResetGuard &&) = delete;
  } reset_guard;
  handle_entity_change_notification(scope);
}

void GatewayNode::stop_discovery_refresh_for_testing() {
  // Cancel the refresh drivers and drop the graph event so no further
  // refresh_cache() pass can clobber a test-injected entity cache. Safe to
  // call right after construction (the constructor already ran one refresh).
  //
  // Mirror the destructor's teardown order: cancel AND reset all the refresh
  // timers before releasing graph_event_. The racing party is rclcpp's
  // graph-listener thread (started by get_graph_event() in the constructor,
  // independent of the executor), which may concurrently iterate the
  // registered graph events.
  // Resetting the timers first drops their [this]-captured graph_event_ copies,
  // so the reset below shrinks the window on the Event control block exactly as
  // ~GatewayNode does.
  if (graph_check_timer_) {
    graph_check_timer_->cancel();
    graph_check_timer_.reset();
  }
  if (backstop_timer_) {
    backstop_timer_->cancel();
    backstop_timer_.reset();
  }
  if (startup_summary_timer_) {
    startup_summary_timer_->cancel();
    startup_summary_timer_.reset();
  }
  if (first_peer_merge_timer_) {
    first_peer_merge_timer_->cancel();
    first_peer_merge_timer_.reset();
  }
  graph_event_.reset();
}

void GatewayNode::refresh_cache() {
  // Also runs outside the timers (plugin notifications), so it marks itself too.
  const CallbackActivity::Scope activity(callback_activity_, "refresh_cache");
  const auto passes = discovery_mgr_->refresh_tracker().run_pass([this] {
    refresh_cache_pass();
  });
  // After the count moved, also for a failed pass: a test that sees this line
  // reads the cache this pass wrote. Each pass prints its own number.
  RCLCPP_DEBUG(refresh_logger_, "refresh pass %llu done", static_cast<unsigned long long>(passes));
}

void GatewayNode::refresh_cache_pass() {
  // Serialize refresh passes across the refresh timer, plugin
  // `notify_entities_changed` notifications, and any other caller. The
  // discovery pipeline cached inside DiscoveryManager is not thread-safe on
  // its own - holding this lock for the full pass is cheap compared with
  // the network I/O the caller typically just performed.
  std::lock_guard<std::recursive_mutex> refresh_lock(refresh_mutex_);

  // Mark the thread as "inside a refresh pass" so that a plugin calling
  // PluginContext::notify_entities_changed from within its introspect
  // callback is detected and skipped rather than recursing back into
  // refresh_cache. If the flag is already set (we were invoked from
  // handle_entity_change_notification) this is a no-op; the outer frame
  // owns the lifetime.
  InRefreshPassGuard pass_guard;

  RCLCPP_DEBUG(get_logger(), "Refreshing entity cache...");

  try {
    // Refresh topic map first (rebuilds the cached map, triggers pipeline in hybrid mode)
    discovery_mgr_->refresh_topic_map();

    // Discover entities - in HYBRID mode the pipeline merges all sources,
    // in RUNTIME_ONLY mode we manually merge node + topic components
    auto areas = discovery_mgr_->discover_areas();
    auto apps = discovery_mgr_->discover_apps();
    auto functions = discovery_mgr_->discover_functions(apps);
    // Functions only runtime introspection created. A peer or a plugin that
    // contributes the same id below removes it.
    auto introspection_only_ids = discovery_mgr_->introspection_only_function_ids(functions);

    // In RUNTIME_ONLY mode: HostInfoProvider component or empty.
    // In HYBRID/MANIFEST_ONLY: pipeline-merged or manifest components.
    auto all_components = discovery_mgr_->discover_components();

    // Link Apps to default Component (is-located-on relationship)
    // In RUNTIME_ONLY mode with host info provider, ALL apps belong to
    // the single host-derived Component. Override any namespace-derived
    // component_id since those synthetic components no longer exist.
    // In MANIFEST_ONLY and HYBRID modes, apps keep their manifest-assigned
    // component_id (is_located_on relationship).
    if (discovery_mgr_->get_mode() == DiscoveryMode::RUNTIME_ONLY && discovery_mgr_->has_host_info_provider()) {
      auto default_comp = discovery_mgr_->get_default_component();
      if (default_comp) {
        for (auto & app : apps) {
          app.component_id = default_comp->id;
        }
      }
    }

    // Inject plugin entities (non-hybrid) and refresh entity ownership (all modes).
    // Single introspect() call per plugin handles both concerns. This runs before
    // the peer merge so the merge sees plugin entities as local ones: a peer entity
    // that shares a plugin entity's id is then merged or renamed like one that shares
    // any other local id, instead of being listed beside it and routed by that id.
    if (plugin_mgr_ && plugin_mgr_->has_plugins()) {
      bool inject_entities = (discovery_mgr_->get_mode() != DiscoveryMode::HYBRID);
      auto providers = plugin_mgr_->get_named_introspection_providers();
      std::unordered_set<std::string> plugin_duplicates;
      for (auto & [name, provider] : providers) {
        IntrospectionInput input;
        IntrospectionResult result;
        try {
          result = provider->introspect(input);
        } catch (const std::exception & e) {
          RCLCPP_ERROR(get_logger(), "Plugin '%s' introspect() threw during refresh: %s", name.c_str(), e.what());
          plugin_mgr_->clear_entity_ownership(name);
          continue;
        }

        // One id names one of a plugin's entities: a later entity of another
        // type under it is left out, here and in the hybrid PluginLayer alike.
        // Logged when it first appears, and again only after it has gone away.
        for (const auto & duplicate : drop_cross_type_duplicates(result.new_entities)) {
          auto line = describe_cross_type_duplicate(name, duplicate);
          if (logged_plugin_duplicates_.count(line) == 0u) {
            RCLCPP_WARN(get_logger(), "%s", line.c_str());
          }
          plugin_duplicates.insert(std::move(line));
        }

        // In non-hybrid modes, inject plugin entities directly (with validation).
        // Collect validated entities for ownership registration, by type and id.
        std::vector<MemberRef> entity_ids;
        if (inject_entities) {
          for (auto & area : result.new_entities.areas) {
            if (!validate_entity_id(area.id)) {
              RCLCPP_WARN(get_logger(), "Plugin '%s': dropping area with invalid ID '%s'", name.c_str(),
                          area.id.c_str());
              continue;
            }
            entity_ids.push_back({SovdEntityType::AREA, area.id});
            if (area.source.empty()) {
              area.source = "plugin";
            }
            areas.push_back(std::move(area));
          }
          for (auto & comp : result.new_entities.components) {
            if (!validate_entity_id(comp.id)) {
              RCLCPP_WARN(get_logger(), "Plugin '%s': dropping component with invalid ID '%s'", name.c_str(),
                          comp.id.c_str());
              continue;
            }
            entity_ids.push_back({SovdEntityType::COMPONENT, comp.id});
            if (comp.source.empty()) {
              comp.source = "plugin";
            }
            all_components.push_back(std::move(comp));
          }
          for (auto & app : result.new_entities.apps) {
            if (!validate_entity_id(app.id)) {
              RCLCPP_WARN(get_logger(), "Plugin '%s': dropping app with invalid ID '%s'", name.c_str(), app.id.c_str());
              continue;
            }
            entity_ids.push_back({SovdEntityType::APP, app.id});
            if (app.source.empty()) {
              app.source = "plugin";
            }
            apps.push_back(std::move(app));
          }
          for (auto & func : result.new_entities.functions) {
            if (!validate_entity_id(func.id)) {
              RCLCPP_WARN(get_logger(), "Plugin '%s': dropping function with invalid ID '%s'", name.c_str(),
                          func.id.c_str());
              continue;
            }
            entity_ids.push_back({SovdEntityType::FUNCTION, func.id});
            introspection_only_ids.erase(func.id);
            if (func.source.empty()) {
              func.source = "plugin";
            }
            functions.push_back(std::move(func));
          }
        } else {
          // Hybrid mode: PluginLayer validates in discover(). Collect IDs
          // with validation for ownership (entities are not injected here).
          for (const auto & area : result.new_entities.areas) {
            if (validate_entity_id(area.id)) {
              entity_ids.push_back({SovdEntityType::AREA, area.id});
            }
          }
          for (const auto & comp : result.new_entities.components) {
            if (validate_entity_id(comp.id)) {
              entity_ids.push_back({SovdEntityType::COMPONENT, comp.id});
            }
          }
          for (const auto & app : result.new_entities.apps) {
            if (validate_entity_id(app.id)) {
              entity_ids.push_back({SovdEntityType::APP, app.id});
            }
          }
          for (const auto & func : result.new_entities.functions) {
            if (validate_entity_id(func.id)) {
              entity_ids.push_back({SovdEntityType::FUNCTION, func.id});
            }
          }
        }

        // Refresh ownership with validated IDs only
        plugin_mgr_->clear_entity_ownership(name);
        plugin_mgr_->register_entity_ownership(name, entity_ids);
      }
      logged_plugin_duplicates_ = std::move(plugin_duplicates);
    }

    // Merge remote peer entities if aggregation is active, once the
    // constructor is done (peer_merge_enabled_).
    // Keep the routing table accessible for the internal-node filter below.
    std::unordered_map<std::string, std::string> peer_routing_table;
    std::unordered_map<std::string, PeerDrops> peer_drops;
    if (aggregation_host_ && peer_merge_enabled_.load()) {
      if (auto merged_peers = aggregation_host_->merge_peers(areas, all_components, apps, functions)) {
        peer_routing_table = std::move(merged_peers->routing_table);
        peer_drops = std::move(merged_peers->drops);
        for (const auto & func : functions) {
          for (const auto & contributor : func.contributors) {
            if (contributor.rfind("peer:", 0) == 0) {
              introspection_only_ids.erase(func.id);
              break;
            }
          }
        }
      }
    }

    // Filter ROS 2 internal nodes (underscore prefix convention) and this
    // gateway's own helper nodes.
    // Controlled by discovery.runtime.filter_internal_nodes parameter (default: true).
    // Covers local heuristic apps (which bypass the merge pipeline orphan filter
    // in runtime_only mode) and any peer apps that slipped through fetch_entities.
    if (filter_internal_nodes_) {
      std::vector<std::string> dropped_declared_apps;
      auto removed =
          filter_internal_node_apps(apps, peer_routing_table, get_fully_qualified_name(), &dropped_declared_apps);
      if (removed > 0) {
        RCLCPP_DEBUG(get_logger(), "Filtered %zu internal node apps (_ prefix or own helper node)", removed);
      }
      // Warn on the set, not on the refresh. The condition is a static
      // misconfiguration - an app declared against a helper node stays declared
      // - while this function runs on every graph event and again on the
      // backstop cadence, which the integration fixtures set to one second. The
      // same one-shot discipline as the entity-cache WARN below, widened to
      // re-fire when the set of offending apps actually changes.
      if (remember_dropped_declared_apps(dropped_declared_apps, warned_helper_bound_apps_)) {
        for (const auto & dropped : dropped_declared_apps) {
          RCLCPP_WARN(get_logger(),
                      "Declared app '%s' is bound to one of this gateway's own in-process helper nodes and is not "
                      "served. Those nodes carry no parameters, services or actions to diagnose. Bind the app to the "
                      "node you meant, or drop the declaration.",
                      dropped.c_str());
        }
      }
    }

    // Every filter and merge has run: a Function hosts only what is served.
    keep_served_function_hosts(functions, apps, all_components, introspection_only_ids);

    // Capture sizes for logging
    const size_t area_count = areas.size();
    const size_t component_count = all_components.size();
    const size_t app_count = apps.size();
    const size_t function_count = functions.size();

    // Populate node_to_app mapping for trigger entity resolution (#305)
    std::unordered_map<std::string, std::string> node_to_app;
    auto linking = discovery_mgr_->get_linking_result();
    if (linking) {
      node_to_app = std::move(linking->node_to_app);
    }

    // What the merge renamed and dropped of each peer's entities, from the
    // entities served after every filter, published with them so a reader of
    // the cache sees one generation of both.
    std::shared_ptr<const PeerIdIndex> peer_ids;
    if (aggregation_host_) {
      peer_ids =
          std::make_shared<const PeerIdIndex>(make_peer_id_index(areas, all_components, apps, functions, peer_drops));
    }

    // Update ThreadSafeEntityCache atomically (entities + node_to_app + peer ids under single lock)
    thread_safe_cache_.update_all(std::move(areas), std::move(all_components), std::move(apps), std::move(functions),
                                  std::move(node_to_app), std::move(peer_ids));

    // Emit a one-shot WARN when the entity cache grew beyond its reserved capacity.
    // Growing is harmless but causes structural reallocation; embedded / memory-
    // constrained deployments should raise entity_cache.capacity to prevent it.
    if (!warned_cache_grow_) {
      const auto stats = thread_safe_cache_.get_stats();
      if (stats.grew) {
        RCLCPP_WARN(get_logger(),
                    "entity_cache capacity %zu exceeded (grew); raise entity_cache.capacity "
                    "for embedded determinism",
                    stats.capacity);
        warned_cache_grow_ = true;
      }
    }

    // Update topic type cache (avoids expensive ROS graph queries on /data requests)
    if (data_access_mgr_) {
      std::vector<TopicInfo> all_topics;
      if (auto * provider = data_access_mgr_->get_topic_data_provider()) {
        all_topics = provider->discover_all();
      }
      std::unordered_map<std::string, std::string> topic_types;
      topic_types.reserve(all_topics.size());
      for (const auto & topic : all_topics) {
        if (!topic.type.empty()) {
          topic_types[topic.name] = topic.type;
        }
      }
      thread_safe_cache_.update_topic_types(std::move(topic_types));
    }

    RCLCPP_DEBUG(get_logger(), "Cache refreshed: %zu areas, %zu components, %zu apps, %zu functions", area_count,
                 component_count, app_count, function_count);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to refresh cache: %s", e.what());
  } catch (...) {
    RCLCPP_ERROR(get_logger(), "Failed to refresh cache: unknown exception");
  }
}

void GatewayNode::bind_rest_server() {
  // Bound before the mDNS announcement and the ready line, so a failure ends the gateway before it announces itself.
  std::string bind_error;
  const BindResult bound = rest_server_->bind(bind_error);
  if (bound == BindResult::kStopped) {
    throw StartStopped();
  }
  if (bound == BindResult::kFailed) {
    RCLCPP_FATAL(get_logger(), "Refusing to start: cannot bind the REST API to %s:%d: %s.", server_host_.c_str(),
                 server_port_, bind_error.c_str());
    throw std::runtime_error("Cannot bind the REST API to " + server_host_ + ":" + std::to_string(server_port_) + ": " +
                             bind_error);
  }
}

void GatewayNode::start_rest_server() {
  server_thread_ = std::make_unique<std::thread>([this]() {
    try {
      rest_server_->start();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "REST server failed to start: %s", e.what());
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "REST server failed to start: unknown exception");
    }
  });

  // Wait for the server to actually reach cpp-httplib's accept loop before
  // returning. is_running() becomes true only after listen() has passed
  // bind and entered its select/poll loop; using a "thread started" flag
  // here is not enough because stop() called before listen() entered its
  // loop could be missed, leaving listen() blocking forever and the
  // subsequent join() hanging indefinitely.
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!rest_server_->is_running() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }
  if (!rest_server_->is_running()) {
    RCLCPP_ERROR(get_logger(), "REST server did not become ready within 5s");
  }
}

void GatewayNode::stop_rest_server() {
  if (rest_server_) {
    rest_server_->stop();
  }
  if (server_thread_ && server_thread_->joinable()) {
    server_thread_->join();
  }
}

void keep_served_function_hosts(std::vector<Function> & functions, const std::vector<App> & apps,
                                const std::vector<Component> & components,
                                const std::unordered_set<std::string> & introspection_only_ids) {
  std::unordered_set<std::string> served_ids;
  for (const auto & app : apps) {
    served_ids.insert(app.id);
  }
  for (const auto & comp : components) {
    served_ids.insert(comp.id);
  }
  std::vector<Function> kept;
  kept.reserve(functions.size());
  for (auto & func : functions) {
    func.hosts.erase(std::remove_if(func.hosts.begin(), func.hosts.end(),
                                    [&served_ids](const std::string & host) {
                                      return served_ids.count(host) == 0;
                                    }),
                     func.hosts.end());
    // Introspection creates a Function only for a namespace that holds apps.
    // A Function anything else contributed to stays without hosts.
    if (func.hosts.empty() && introspection_only_ids.count(func.id) > 0) {
      continue;
    }
    kept.push_back(std::move(func));
  }
  functions = std::move(kept);
}

bool remember_dropped_declared_apps(const std::vector<std::string> & dropped, std::set<std::string> & remembered) {
  std::set<std::string> current(dropped.begin(), dropped.end());
  if (current == remembered) {
    return false;
  }
  remembered = std::move(current);
  // An empty set is remembered so the condition clearing and coming back warns
  // again, but there is nothing to say about no apps at all.
  return !remembered.empty();
}

size_t filter_internal_node_apps(std::vector<App> & apps,
                                 const std::unordered_map<std::string, std::string> & peer_routing_table,
                                 const std::string & self_fqn, std::vector<std::string> * dropped_declared_apps) {
  auto before = apps.size();
  auto end = std::remove_if(apps.begin(), apps.end(), [&](const App & app) {
    // A peer filtered its own Apps by its own rules and configuration.
    if (peer_routing_table.count(app.id) > 0) {
      return false;
    }
    const std::string node_fqn = app.effective_fqn();
    if (is_own_gateway_helper_node(node_fqn, self_fqn)) {
      // A local app bound to one of this gateway's own helper nodes. The
      // underscore rule below reads a declared app's id, which need not start
      // with '_', so only the FQN test catches every app on a helper node.
      // The gateway's own node is deliberately not covered: its ROS parameters
      // are served as that App's configurations, so callers reach them at
      // /apps/<gateway>/configurations.
      //
      // Dropping a runtime-discovered app is the whole point and stays quiet.
      // Any other app was declared by a manifest or a plugin, and dropping it
      // overrides that declaration. The caller owns the logger and reports it.
      if (dropped_declared_apps != nullptr && app.source != discovery::kRuntimeAppSource) {
        dropped_declared_apps->push_back(app.id + " -> " + node_fqn);
      }
      return true;
    }
    // ROS 2 internal nodes use the '_' prefix convention on the node name. A
    // runtime app is judged by its node name only, because a name collision
    // prefixes its id with the namespace. Every other app is judged by its id.
    if (app.source == discovery::kRuntimeAppSource) {
      const auto last_slash = node_fqn.rfind('/');
      if (last_slash != std::string::npos && last_slash + 1 < node_fqn.size()) {
        return node_fqn[last_slash + 1] == '_';
      }
    }
    return !app.id.empty() && app.id[0] == '_';
  });
  apps.erase(end, apps.end());
  return before - apps.size();
}

}  // namespace ros2_medkit_gateway
