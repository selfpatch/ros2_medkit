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

#pragma once

#include <stdexcept>

#include <atomic>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/aggregation/aggregation_manager.hpp"
#include "ros2_medkit_gateway/core/aggregation/aggregation_host.hpp"
#include "ros2_medkit_gateway/core/auth/auth_config.hpp"
#include "ros2_medkit_gateway/core/condition_evaluator.hpp"
#include "ros2_medkit_gateway/core/config.hpp"
#include "ros2_medkit_gateway/core/data/topic_data_provider.hpp"
#include "ros2_medkit_gateway/core/default_script_provider.hpp"
#include "ros2_medkit_gateway/core/fault_trigger_engine.hpp"
#include "ros2_medkit_gateway/core/fault_trigger_host.hpp"
#include "ros2_medkit_gateway/core/gateway_services.hpp"
#include "ros2_medkit_gateway/core/http/rate_limiter.hpp"
#include "ros2_medkit_gateway/core/http/rest_server.hpp"
#include "ros2_medkit_gateway/core/http/sse_client_tracker.hpp"
#include "ros2_medkit_gateway/core/managers/bulk_data_store.hpp"
#include "ros2_medkit_gateway/core/managers/configuration_manager.hpp"
#include "ros2_medkit_gateway/core/managers/data_access_manager.hpp"
#include "ros2_medkit_gateway/core/managers/fault_manager.hpp"
#include "ros2_medkit_gateway/core/managers/lock_manager.hpp"
#include "ros2_medkit_gateway/core/managers/lock_reaper.hpp"
#include "ros2_medkit_gateway/core/managers/log_manager.hpp"
#include "ros2_medkit_gateway/core/managers/operation_manager.hpp"
#include "ros2_medkit_gateway/core/managers/script_manager.hpp"
#include "ros2_medkit_gateway/core/managers/subscription_manager.hpp"
#include "ros2_medkit_gateway/core/managers/trigger_manager.hpp"
#include "ros2_medkit_gateway/core/managers/update_manager.hpp"
#include "ros2_medkit_gateway/core/models/thread_safe_entity_cache.hpp"
#include "ros2_medkit_gateway/core/plugins/entity_change_scope.hpp"
#include "ros2_medkit_gateway/core/plugins/plugin_manager.hpp"
#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"
#include "ros2_medkit_gateway/core/resource_sampler.hpp"
#include "ros2_medkit_gateway/core/subscription_transport.hpp"
#include "ros2_medkit_gateway/core/trigger_host.hpp"
#include "ros2_medkit_gateway/core/trigger_store.hpp"
#include "ros2_medkit_gateway/discovery/discovery_manager.hpp"
#include "ros2_medkit_gateway/entity_freeze_frame_capture.hpp"
#include "ros2_medkit_gateway/ros2/ros2_fault_event_source.hpp"
#include "ros2_medkit_gateway/ros2/ros2_type_schema_provider.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_action_transport.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_fault_service_transport.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_log_source.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_parameter_transport.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_service_transport.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_topic_subscription_transport.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_topic_transport.hpp"
#include "ros2_medkit_gateway/ros2/trigger_topic_subscriber.hpp"
#include "ros2_medkit_gateway/ros2_common/callback_groups.hpp"
#include "ros2_medkit_gateway/ros2_common/graph_node_list.hpp"
#include "ros2_medkit_gateway/trigger_fault_subscriber.hpp"

namespace ros2_medkit_gateway {

/// Thrown by the constructor when SIGINT or SIGTERM arrived while it waited for the bind address.
struct StartStopped : std::runtime_error {
  StartStopped() : std::runtime_error("stopped during the bind wait") {
  }
};

/**
 * @brief Run the SOVD HTTP gateway as a ROS 2 node.
 *
 * Discovery keeps the entity cache in sync with the ROS graph, manifests and
 * plugins. HTTP handlers use GatewayServices to query that cache and reach the
 * managers for topic data, operations, configuration and faults. Raw pointers
 * returned by this node are borrowed.
 *
 * After construction, the gateway executable attaches the topic provider and
 * shared subscription executor before spinning the node. During teardown, stop
 * the REST server, detach the provider and drain the trigger subscriber before
 * releasing the subscription executor.
 */
class GatewayNode : public rclcpp::Node, public GatewayServices {
 public:
  /// @brief Initialize discovery and the managers, bind the REST socket and launch the server thread.
  ///
  /// The options must leave automatically_declare_parameters_from_overrides and
  /// allow_undeclared_parameters off; either would serve secrets as parameters. Throws before the node exists
  /// otherwise.
  ///
  /// After binding, the gateway logs any exceptions from the server thread.
  /// If the server is still not ready after five seconds, the constructor
  /// logs a timeout and continues.
  ///
  /// @param options ROS 2 node options, including gateway parameter overrides.
  /// @throws std::invalid_argument If either of the parameter options above is enabled.
  /// @throws StartStopped If shutdown is requested while waiting for the bind address.
  /// @throws std::runtime_error If configuration validation, discovery initialization or the REST socket bind fails.
  explicit GatewayNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions{});

  /// @brief Stop the REST server and shut down the managers before releasing their ROS 2 resources.
  ~GatewayNode() override;

  /// @brief Count application (peer) nodes from (name, namespace) pairs: excludes hidden
  /// nodes (the gateway's helper nodes are hidden) and the node at @p self_fqn.
  /// Static and public so the startup-summary counting logic is unit-testable.
  /// @param nodes_and_namespaces Node name and namespace pairs from the ROS graph.
  /// @param self_fqn Fully qualified name of this gateway node.
  /// @return Number of visible nodes other than the gateway.
  static size_t count_peer_nodes(const std::vector<std::pair<std::string, std::string>> & nodes_and_namespaces,
                                 const std::string & self_fqn);

  /// @brief Translate a bind address into a connectable address for the sample curl
  /// (bind-all "0.0.0.0"/"::"/"" -> loopback). Static and public for testing.
  /// @param bind_host Configured REST bind address.
  /// @return The host to use in the URL, with IPv6 literals enclosed in brackets.
  static std::string connectable_host(const std::string & bind_host);
  GatewayNode(const GatewayNode &) = delete;
  GatewayNode & operator=(const GatewayNode &) = delete;
  GatewayNode(GatewayNode &&) = delete;
  GatewayNode & operator=(GatewayNode &&) = delete;

  // GatewayServices: the HTTP layer reaches the managers through these.
  /// @copydoc get_thread_safe_cache()
  const ThreadSafeEntityCache & entity_cache() const override {
    return get_thread_safe_cache();
  }
  /// @copydoc get_plugin_manager()
  PluginManager * plugin_manager() override {
    return get_plugin_manager();
  }
  /// @brief Access entity discovery through the HTTP layer's interface.
  /// @return The node's discovery manager as an EntityDiscovery.
  EntityDiscovery * discovery() override {
    return get_discovery_manager();
  }
  /// @copydoc get_script_manager()
  ScriptManager * script_manager() override {
    return get_script_manager();
  }
  /// @copydoc get_fault_manager()
  FaultManager * fault_manager() override {
    return get_fault_manager();
  }
  /// @copydoc get_lock_manager()
  LockManager * lock_manager() override {
    return get_lock_manager();
  }
  /// @copydoc get_configuration_manager()
  ConfigurationManager * configuration_manager() override {
    return get_configuration_manager();
  }
  /// @copydoc get_data_access_manager()
  DataAccessManager * data_access_manager() override {
    return get_data_access_manager();
  }
  /// @copydoc get_operation_manager()
  OperationManager * operation_manager() override {
    return get_operation_manager();
  }
  /// @copydoc get_update_manager()
  UpdateManager * update_manager() override {
    return get_update_manager();
  }
  /// @copydoc get_log_manager()
  LogManager * log_manager() override {
    return get_log_manager();
  }
  /// @copydoc get_bulk_data_store()
  BulkDataStore * bulk_data_store() override {
    return get_bulk_data_store();
  }
  /// @copydoc get_fault_trigger_engine()
  FaultTriggerEngine * fault_trigger_engine() override {
    return get_fault_trigger_engine();
  }
  /// @brief Access entity snapshots for confirmed faults.
  /// @return The freeze-frame source, or nullptr if capture has not been initialized.
  FreezeFrameSource * freeze_frames() override {
    return get_entity_freeze_frame_capture();
  }
  /// @brief Access the event stream used by fault subscriptions.
  /// @return The node's ROS 2 fault event source.
  FaultEventSource * fault_events() override {
    return fault_event_source_.get();
  }
  /// @copydoc get_topic_data_provider()
  TopicDataProvider * topic_data_provider() override {
    return get_topic_data_provider();
  }
  /// @copydoc get_trigger_manager()
  TriggerManager * trigger_manager() override {
    return get_trigger_manager();
  }
  /// @copydoc get_subscription_manager()
  SubscriptionManager * subscription_manager() override {
    return get_subscription_manager();
  }
  /// @copydoc get_sampler_registry()
  ResourceSamplerRegistry * sampler_registry() override {
    return get_sampler_registry();
  }
  /// @copydoc get_transport_registry()
  TransportRegistry * transport_registry() override {
    return get_transport_registry();
  }
  /// @brief Access ROS 2 type introspection for schema generation.
  /// @return The node's type schema provider.
  TypeSchemaProvider * type_schemas() override {
    return type_schemas_.get();
  }
  /// @copydoc get_sse_client_tracker()
  std::shared_ptr<SSEClientTracker> sse_client_tracker() override {
    return get_sse_client_tracker();
  }
  /// @brief Provide the ROS 2 node to subscription transports.
  /// @return This gateway node.
  GatewayNode * ros_node() override {
    return this;
  }

  /**
   * @brief Get the thread-safe entity cache with O(1) lookups
   * @return Reference to ThreadSafeEntityCache
   */
  const ThreadSafeEntityCache & get_thread_safe_cache() const;

  /**
   * @brief Get the DataAccessManager instance
   * @return Raw pointer to DataAccessManager (valid for lifetime of GatewayNode)
   * @note The returned pointer is valid as long as the GatewayNode exists.
   *       REST server is stopped before GatewayNode destruction to ensure safe access.
   */
  DataAccessManager * get_data_access_manager() const;

  /**
   * @brief Attach a TopicDataProvider to route topic sampling through.
   *
   * Called by main() after the rclcpp::Executor is constructed and the gateway
   * node added to it, so the provider can build its subscription node. The
   * gateway shares ownership while the provider is attached and forwards the
   * raw pointer to DataAccessManager, the topic transport and DiscoveryManager.
   * The pool-backed provider is the single sampling path (issue #375 race fix).
   * @param provider Shared sampling provider, or nullptr to detach it during teardown.
   */
  void set_topic_data_provider(std::shared_ptr<TopicDataProvider> provider);

  /// @brief Access the shared topic sampling provider.
  /// @return Non-owning pointer to the currently attached TopicDataProvider,
  ///         or nullptr before attachment or after detachment. Do not retain
  ///         the pointer across provider replacement or detachment.
  TopicDataProvider * get_topic_data_provider() const {
    return topic_data_provider_.get();
  }

  /**
   * @brief Get the OperationManager instance
   * @return Raw pointer to OperationManager (valid for lifetime of GatewayNode)
   */
  OperationManager * get_operation_manager() const;

  /**
   * @brief Get the DiscoveryManager instance
   * @return Raw pointer to DiscoveryManager (valid for lifetime of GatewayNode)
   */
  DiscoveryManager * get_discovery_manager() const;

  /**
   * @brief Get the ConfigurationManager instance
   * @return Raw pointer to ConfigurationManager (valid for lifetime of GatewayNode)
   */
  ConfigurationManager * get_configuration_manager() const;

  /**
   * @brief Get the FaultManager instance
   * @return Raw pointer to FaultManager (valid for lifetime of GatewayNode)
   */
  FaultManager * get_fault_manager() const;

  /**
   * @brief Get the BulkDataStore instance
   * @return Raw pointer to BulkDataStore (valid for lifetime of GatewayNode)
   */
  BulkDataStore * get_bulk_data_store() const;

  /**
   * @brief Get the LogManager instance
   * @return Raw pointer to LogManager (valid for lifetime of GatewayNode)
   */
  LogManager * get_log_manager() const;

  /**
   * @brief Get the SubscriptionManager instance
   * @return Raw pointer to SubscriptionManager (valid for lifetime of GatewayNode)
   */
  SubscriptionManager * get_subscription_manager() const;

  /**
   * @brief Get the UpdateManager instance
   * @return Raw pointer to UpdateManager (valid for lifetime of GatewayNode), or nullptr if disabled
   */
  UpdateManager * get_update_manager() const;

  /**
   * @brief Get the LockManager instance
   * @return Raw pointer to LockManager (valid for lifetime of GatewayNode), or nullptr if locking disabled
   */
  LockManager * get_lock_manager() const;

  /**
   * @brief Get the ScriptManager instance
   * @return Raw pointer to ScriptManager (valid for lifetime of GatewayNode), or nullptr if not initialized
   */
  ScriptManager * get_script_manager() const;

  /**
   * @brief Get the PluginManager instance
   * @return Raw pointer to PluginManager (valid for lifetime of GatewayNode)
   */
  PluginManager * get_plugin_manager() const;

  /**
   * @brief Wire the zero-config entity freeze-frame capture onto the shared
   *        subscription executor. Call once after the executor is built and
   *        plugins are loaded (main.cpp). No-op when disabled or no plugins.
   * @param exec Shared executor for the fault event subscription.
   */
  void init_entity_freeze_frame_capture(ros2_common::Ros2SubscriptionExecutor & exec);

  /**
   * @brief Get the zero-config entity freeze-frame capture
   * @return Raw pointer, or nullptr when disabled / no plugins loaded
   */
  EntityFreezeFrameCapture * get_entity_freeze_frame_capture() const;

  /**
   * @brief Route the trigger topic subscriber through the shared subscription
   *        executor (issue #548). Its per-trigger subscriptions are then
   *        created, destroyed, and dispatched on the executor's single worker
   *        thread, so callbacks drain before teardown instead of racing the
   *        main multi-threaded executor. Call once after the executor is built
   *        (main.cpp). No-op when triggers are disabled.
   * @param exec Shared executor that must remain alive until shutdown_trigger_subscriber() completes.
   */
  void set_trigger_subscription_executor(ros2_common::Ros2SubscriptionExecutor & exec);

  /**
   * @brief Shut down the trigger topic subscriber, draining and destroying its
   *        subscriptions on the executor worker. Idempotent. Must be called
   *        BEFORE the subscription executor is destroyed (the trigger
   *        subscriptions live on the executor's node and are torn down via its
   *        worker). No-op when triggers are disabled. ~GatewayNode also calls
   *        it, which becomes a no-op once this has run.
   */
  void shutdown_trigger_subscriber();

  /**
   * @brief Stop and join the REST server.
   *
   * Callable from the main teardown before the subscription executor is
   * destroyed, so no httplib handler thread can be mid-subscribe()/unsubscribe()
   * (which dereference the subscription executor) when it is freed. Idempotent;
   * ~GatewayNode also calls it.
   */
  void stop_rest_server();

  /**
   * @brief Wire the config-less threshold-rule (fault-trigger) engine and its
   *        evaluation loop. Call once after plugins are loaded (main.cpp).
   *        No-op when disabled (``fault_triggers.enabled=false``) or no plugins.
   */
  void init_fault_trigger_engine();

  /**
   * @brief Get the config-less fault-trigger (threshold-rule) engine.
   * @return Raw pointer, or nullptr when disabled / no plugins loaded
   */
  FaultTriggerEngine * get_fault_trigger_engine() const;

  /**
   * @brief Get the ResourceSamplerRegistry instance
   * @return Raw pointer to ResourceSamplerRegistry (valid for lifetime of GatewayNode)
   */
  ResourceSamplerRegistry * get_sampler_registry() const;

  /**
   * @brief Get the TransportRegistry instance
   * @return Raw pointer to TransportRegistry (valid for lifetime of GatewayNode)
   */
  TransportRegistry * get_transport_registry() const;

  /**
   * @brief Get the SSEClientTracker instance
   * @return Shared pointer to SSEClientTracker
   */
  std::shared_ptr<SSEClientTracker> get_sse_client_tracker() const;

  /**
   * @brief Get the ResourceChangeNotifier instance
   * @return Raw pointer to ResourceChangeNotifier (valid for lifetime of GatewayNode)
   */
  ResourceChangeNotifier * get_resource_change_notifier() const;

  /**
   * @brief Get the TriggerManager instance
   * @return Raw pointer to TriggerManager (valid for lifetime of GatewayNode), or nullptr if disabled
   */
  TriggerManager * get_trigger_manager() const;

  /**
   * @brief Get the ConditionRegistry instance
   * @return Raw pointer to ConditionRegistry (valid for lifetime of GatewayNode)
   */
  ConditionRegistry * get_condition_registry() const;

  /**
   * @brief Get the AggregationManager instance
   * @return Raw pointer to AggregationManager (valid for lifetime of GatewayNode), or nullptr if disabled
   */
  AggregationManager * get_aggregation_manager() const;

  /// @brief Get the bound REST port.
  /// @return The port the REST API listens on: server.port, or the port the kernel picked when server.port is 0.
  int bound_port() const;

  /**
   * @brief Handle a plugin's `PluginContext::notify_entities_changed` request.
   *
   * The gateway logs and ignores nested notifications during a refresh on
   * the same thread. Otherwise it runs a single full `refresh_cache()` pass
   * synchronously. The scope hint is logged but does not limit rediscovery
   * to the indicated area or component.
   *
   * The entry point is safe to call from any thread. Refresh passes triggered
   * by plugin notifications, the periodic refresh timer, and startup are
   * serialized by an internal mutex inside
   * `refresh_cache()` because refresh touches discovery state (e.g., the
   * merge pipeline cached inside `DiscoveryManager`) that itself assumes
   * single-threaded execution - `ThreadSafeEntityCache`'s own mutex is not
   * sufficient.
   * @param scope Area or component hint supplied by the plugin.
   */
  void handle_entity_change_notification(const EntityChangeScope & scope);

  /**
   * @brief Test hook: simulate a plugin calling notify_entities_changed
   *        from within its own IntrospectionProvider::introspect() callback.
   *
   * Sets the per-thread in-refresh flag (the same flag the real refresh
   * path uses) and invokes `handle_entity_change_notification(scope)`.
   * The gateway is expected to short-circuit the call with a warning log
   * and return without reloading the manifest.
   *
   * Exists purely to let unit tests exercise the reentrancy guard without
   * spinning up a full plugin with a real IntrospectionProvider. Do NOT
   * call this from production code.
   * @param scope Hint passed to handle_entity_change_notification() during the simulated refresh.
   */
  void trigger_reentrant_notification_for_testing(const EntityChangeScope & scope);

  /**
   * @brief Test hook: stop automatic discovery refreshes.
   *
   * Cancels the graph-event, backstop and first-peer-merge refresh timers and
   * drops the graph event. Explicit plugin notifications can still trigger
   * `refresh_cache()`.
   *
   * Tests that inject a known entity-cache state directly via
   * `get_thread_safe_cache()` must call this first. Otherwise a graph event
   * can reconcile the cache back to the live ROS graph and silently wipe
   * the injected entities. Do NOT call this from production code.
   */
  void stop_discovery_refresh_for_testing();

 private:
  /// One refresh pass, counted in GET /health's discovery.refresh.
  void refresh_cache();
  void refresh_cache_pass();
  /// Binds the REST API socket; throws when it cannot.
  void bind_rest_server();
  void start_rest_server();

  /// Opens the store at `entity_freeze_frame.storage.path`, else `entity_freeze_frames.db`
  /// next to `triggers.storage.path`. Null when no path resolves or the file cannot be opened.
  std::shared_ptr<EntityFreezeFrameStore> open_entity_freeze_frame_store();

  /// Log a one-time discovery summary shortly after startup: discovered node /
  /// topic / entity counts, the REST URL and a sample curl. When no application
  /// nodes are visible, also warn loudly with the active ROS environment
  /// (ROS_DOMAIN_ID / RMW_IMPLEMENTATION / ROS_LOCALHOST_ONLY) and likely causes,
  /// so a misconfigured bringup is not a silent empty tree.
  void log_startup_summary();

  /// Writes the enforced posture into auth.enabled and auth.require_auth_for,
  /// then refuses every later write to any auth parameter and to
  /// aggregation.peer_auth_header.
  void apply_effective_auth_parameters(bool auth_enabled, const std::string & require_auth_for);

  /// Refuses runtime writes to the auth parameters; installed by
  /// apply_effective_auth_parameters.
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr auth_parameter_guard_;

  // Configuration parameters
  std::string server_host_;
  int server_port_;
  // Safety-backstop refresh interval in milliseconds. The primary refresh
  // trigger is the rclcpp graph event polled by `graph_check_timer_`; this
  // value drives `backstop_timer_` which guarantees liveness if a graph
  // event is ever missed (lost wakeup, rclcpp anomaly, etc.).
  int refresh_interval_ms_;
  bool filter_internal_nodes_{true};
  CorsConfig cors_config_;
  AuthConfig auth_config_;
  RateLimitConfig rate_limit_config_;
  TlsConfig tls_config_;

  // ROS 2 subscription infrastructure (injected from main() after the executor
  // is constructed). Owned via shared_ptr because the provider is handed out
  // as a raw TopicDataProvider* to DataAccessManager.
  std::shared_ptr<TopicDataProvider> topic_data_provider_;

  // Message, service and action schemas. The one TypeIntrospection of the
  // gateway lives here, so it is declared before everything that uses it.
  std::unique_ptr<ros2::Ros2TypeSchemaProvider> type_schemas_;

  // Topic transport adapter shared with DataAccessManager. Held here so the
  // provider attach/detach hooks can forward into the adapter alongside the
  // manager and discovery side updates.
  std::shared_ptr<ros2::Ros2TopicTransport> topic_transport_;

  // Shared callback groups for blocking-RPC response dispatch (Reentrant)
  // and per-action status subscriptions (MutuallyExclusive) - issue #575.
  // Declared BEFORE the transports so the groups destruct after every
  // entity registered into them; the node itself only holds weak
  // references to its callback groups.
  ros2_common::GatewayCallbackGroups callback_groups_;

  // Service / action transport adapters shared with OperationManager. Held
  // here so their lifetime matches the gateway's executor (transports own
  // rclcpp clients + subscriptions and must outlive the manager).
  std::shared_ptr<ros2::Ros2ServiceTransport> service_transport_;
  std::shared_ptr<ros2::Ros2ActionTransport> action_transport_;

  // Parameter transport adapter shared with ConfigurationManager. Owns the
  // parameter-client cache + defaults cache + spin_mutex; the manager forwards
  // shutdown() into it before rclcpp::shutdown() runs.
  std::shared_ptr<ros2::Ros2ParameterTransport> parameter_transport_;

  // Fault-service transport adapter shared with FaultManager. Owns the seven
  // rclcpp service clients, the seven per-client mutexes, and the
  // ros2_medkit_msgs <-> JSON conversion helpers that previously lived inside
  // FaultManager.
  std::shared_ptr<ros2::Ros2FaultServiceTransport> fault_service_transport_;

  // /rosout source adapter shared with LogManager. Owns the
  // rclcpp::Subscription<rcl_interfaces::msg::Log> + msg-to-LogEntry
  // conversion that previously lived inside LogManager.
  std::shared_ptr<ros2::Ros2LogSource> log_source_;

  // Managers
  std::unique_ptr<DiscoveryManager> discovery_mgr_;
  std::unique_ptr<DataAccessManager> data_access_mgr_;
  std::unique_ptr<OperationManager> operation_mgr_;
  std::unique_ptr<ConfigurationManager> config_mgr_;
  std::unique_ptr<FaultManager> fault_mgr_;
  std::unique_ptr<LogManager> log_mgr_;
  std::unique_ptr<BulkDataStore> bulk_data_store_;
  std::unique_ptr<SubscriptionManager> subscription_mgr_;
  std::unique_ptr<ResourceSamplerRegistry> sampler_registry_;
  std::unique_ptr<TransportRegistry> transport_registry_;
  std::shared_ptr<SSEClientTracker> sse_client_tracker_;
  // IMPORTANT: plugin_mgr_ BEFORE update_mgr_ - C++ destroys in reverse order,
  // so update_mgr_ waits for async tasks before plugin_mgr_ destroys the plugin.
  // plugin_ctx_ is owned here (outlives plugins); plugin_mgr_ holds a non-owning ref.
  std::unique_ptr<PluginContext> plugin_ctx_;
  std::unique_ptr<PluginManager> plugin_mgr_;
  std::unique_ptr<DefaultScriptProvider> default_script_provider_;
  std::unique_ptr<ScriptManager> script_mgr_;
  std::unique_ptr<UpdateManager> update_mgr_;
  std::unique_ptr<LockManager> lock_manager_;
  // Declared after lock_manager_ and subscription_mgr_, which it uses: destroyed before both.
  std::unique_ptr<LockReaper> lock_reaper_;

  // Trigger infrastructure (destroyed after rest_server_)
  std::unique_ptr<ResourceChangeNotifier> resource_change_notifier_;
  std::unique_ptr<ConditionRegistry> condition_registry_;
  TriggerHost trigger_host_;
  std::unique_ptr<TriggerFaultSubscriber> trigger_fault_subscriber_;
  // Zero-config freeze-frames for plugin-backed entities (nullptr when disabled)
  std::unique_ptr<EntityFreezeFrameCapture> entity_freeze_frame_capture_;
  // Destroyed after rest_server_, whose SSE fault handler holds a subscription to it.
  std::unique_ptr<Ros2FaultEventSource> fault_event_source_;
  // Threshold-rule engine and its evaluation loop. Reset in ~GatewayNode
  // BEFORE plugin/fault shutdown.
  std::unique_ptr<FaultTriggerHost> fault_trigger_host_;
  std::unique_ptr<TriggerTopicSubscriber> trigger_topic_subscriber_;
  // Adapter routing manager-side subscribe() calls onto trigger_topic_subscriber_.
  std::shared_ptr<ros2::Ros2TopicSubscriptionTransport> trigger_topic_transport_;

  // Aggregation infrastructure (destroyed in order: rest_server -> aggregation)
  // The host stops its mDNS threads in ~GatewayNode, before rest_server, to avoid callbacks during shutdown.
  // AggregationManager must outlive rest_server because handlers reference it.
  std::unique_ptr<AggregationHost> aggregation_host_;
  /// Shuts aggregation_host_ down when the context shuts down (SIGINT, SIGTERM), which is before ~GatewayNode:
  /// the executor finishes the callback it is in first, and a refresh fetching from peers would otherwise read
  /// every peer to the end. Registered as the last step of the constructor, deregistered first in the destructor.
  std::shared_ptr<rclcpp::Context> aggregation_shutdown_context_;
  rclcpp::PreShutdownCallbackHandle aggregation_pre_shutdown_;

  std::unique_ptr<RESTServer> rest_server_;

  // Cache with thread safety
  ThreadSafeEntityCache thread_safe_cache_;
  // One-shot WARN when entity_cache capacity is exceeded (grew on first refresh after reserve).
  // Cleared only at construction time; never reset so the WARN fires at most once per run.
  bool warned_cache_grow_{false};
  /// Declared apps the helper-node rule last warned about, so a static
  /// misconfiguration is reported when it appears or changes, not every refresh.
  std::set<std::string> warned_helper_bound_apps_;

  // Graph-change-driven discovery refresh.
  //
  // `graph_event_` is the rclcpp::Event signalled whenever the ROS 2 graph
  // changes (node up/down, topic/service/action add or remove). It is a
  // shared_ptr handed out by `rclcpp::Node::get_graph_event()`; the executor
  // owns the underlying notification and we just poll-and-clear it.
  //
  // `graph_check_timer_` polls `graph_event_->check_and_clear()` at a fast
  // cadence (100 ms) and runs `refresh_cache()` only when the event fires.
  // On a stable graph this keeps idle CPU near zero.
  //
  // `backstop_timer_` runs `refresh_cache()` unconditionally at the slower
  // `refresh_interval_ms_` cadence. Its sole purpose is liveness in the
  // unlikely case a graph event is missed.
  rclcpp::Event::SharedPtr graph_event_;
  rclcpp::TimerBase::SharedPtr graph_check_timer_;
  rclcpp::TimerBase::SharedPtr backstop_timer_;

  // Debounce graph-event-driven refreshes (issue #442). The graph event fires
  // many times per second under graph churn; coalesce so refresh_cache() runs
  // at most once per `refresh_debounce_ms_`. `graph_dirty_` marks a pending
  // (consumed-but-not-yet-serviced) graph change; `last_graph_refresh_` is the
  // last graph-driven refresh time. Set via `discovery.refresh_debounce_ms`.
  // `graph_dirty_`/`last_graph_refresh_` are atomic: under a MultiThreadedExecutor
  // successive ticks of the graph-check timer can run on different worker threads,
  // so this cross-tick state is accessed from more than one thread.
  int refresh_debounce_ms_{1000};
  std::atomic<bool> graph_dirty_{false};
  // Explicit value: GCC 8 deletes the default constructor of std::atomic<time_point>.
  std::atomic<std::chrono::steady_clock::time_point> last_graph_refresh_{std::chrono::steady_clock::time_point{}};
  // Logs one DEBUG line per refresh pass with its number. Tests enable only this
  // logger (`--log-level <node>.refresh:=debug`) and wait for the line.
  rclcpp::Logger refresh_logger_ = get_logger().get_child("refresh");

  // Serializes `refresh_cache()` across the refresh timer, plugin
  // `notify_entities_changed` calls and any other caller. Required because
  // the refresh pipeline touches discovery state that is not itself
  // thread-safe (the merge pipeline cached inside `DiscoveryManager`).
  // Recursive so that `handle_entity_change_notification` can also cover
  // the preceding `reload_manifest()` call without deadlocking when it
  // subsequently invokes `refresh_cache()`.
  std::recursive_mutex refresh_mutex_;

  // The cross-type duplicates of plugin introspections the last refresh left
  // out, as their log lines: one is logged when it first appears and again only
  // after it has gone away. Guarded by `refresh_mutex_`.
  std::unordered_set<std::string> logged_plugin_duplicates_;

  // Timer for periodic cleanup of old action goals
  rclcpp::TimerBase::SharedPtr cleanup_timer_;

  // One-shot timer that fires the post-startup discovery summary (see
  // log_startup_summary). Reset after it runs.
  rclcpp::TimerBase::SharedPtr startup_summary_timer_;

  // Whether refresh_cache() reads peers. False while the constructor runs its
  // own refresh, which main runs with SIGINT and SIGTERM blocked, so a slow
  // peer cannot hold a shutdown requested during startup; set at the end of
  // the constructor. Atomic because a plugin may refresh from its own thread.
  std::atomic<bool> peer_merge_enabled_{false};

  // One-shot timer that runs the first peer merge as soon as the executor
  // spins. Cancelled by its own callback.
  rclcpp::TimerBase::SharedPtr first_peer_merge_timer_;

  // Timer for periodic cleanup of expired cyclic subscriptions
  rclcpp::TimerBase::SharedPtr subscription_cleanup_timer_;

  // Timer for the periodic sweep of expired refresh token records (every 5 minutes)
  rclcpp::TimerBase::SharedPtr refresh_token_cleanup_timer_;

  // REST server thread management
  std::unique_ptr<std::thread> server_thread_;
};

using ros2_common::is_own_gateway_helper_node;

/**
 * @brief Filter ROS 2 internal nodes from an app list
 *
 * Removes ROS 2 internal nodes, whose name begins with '_'. A runtime app
 * (source discovery::kRuntimeAppSource) is judged by the node name in its FQN
 * only, because a name collision prefixes its id with the namespace. Every
 * other app is judged by its id.
 *
 * Also removes local apps bound to one of the gateway's in-process helper nodes
 * (is_own_gateway_helper_node), whatever their id or source. The gateway's own
 * node is NOT removed - it is a diagnosable App whose ROS parameters are served
 * as its configurations.
 *
 * Apps with a routing-table entry came from a peer, which filtered them by its
 * own rules. They are kept.
 *
 * @param apps App vector to filter in place
 * @param peer_routing_table Maps entity_id -> peer_name for remote entities, which are kept
 * @param self_fqn The gateway node's own FQN. Empty disables the helper check
 * @param dropped_declared_apps Optional sink for "<app id> -> <node fqn>" of
 *        every app removed by the helper rule whose source is not runtime
 *        discovery. Removing a declared entity silently would override the
 *        manifest without saying so, and this function has no logger
 * @return Number of apps removed
 */
size_t filter_internal_node_apps(std::vector<App> & apps,
                                 const std::unordered_map<std::string, std::string> & peer_routing_table,
                                 const std::string & self_fqn,
                                 std::vector<std::string> * dropped_declared_apps = nullptr);

/**
 * @brief Remember which declared apps were dropped, and say whether that changed
 *
 * The condition this gates is a static misconfiguration, while the caller runs
 * on every graph event and on the refresh cadence, so warning per call would
 * repeat the same line for the life of the process. Returns true only when the
 * set differs from the remembered one and is not empty; the remembered set is
 * updated either way, so a condition that clears and returns is reported again.
 *
 * @param dropped App ids (with their bound FQNs) dropped by the helper rule
 * @param remembered In/out: the set the caller last warned about
 * @return true when the caller should warn
 */
bool remember_dropped_declared_apps(const std::vector<std::string> & dropped, std::set<std::string> & remembered);

/**
 * @brief Keep only the Function hosts that name a served App or Component
 *
 * Runs once, after every filter and merge. Removes every host id that names
 * neither an App in `apps` nor a Component in `components`. Drops a Function
 * whose id is in `introspection_only_ids` once it has no hosts. A Function
 * anything else contributed to stays, with or without hosts.
 *
 * @param functions Function vector to prune in place
 * @param apps The Apps the gateway serves
 * @param components The Components the gateway serves
 * @param introspection_only_ids Ids of the Functions only runtime
 *        introspection created
 */
void keep_served_function_hosts(std::vector<Function> & functions, const std::vector<App> & apps,
                                const std::vector<Component> & components,
                                const std::unordered_set<std::string> & introspection_only_ids);

}  // namespace ros2_medkit_gateway
