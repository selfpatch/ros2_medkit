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

#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <rclcpp/qos.hpp>
#include <rclcpp/serialized_message.hpp>

#include "ros2_medkit_gateway/core/data/topic_data_provider.hpp"
#include "ros2_medkit_gateway/ros2_common/ros2_subscription_executor.hpp"
#include "ros2_medkit_gateway/ros2_common/ros2_subscription_slot.hpp"
#include "ros2_medkit_serialization/json_serializer.hpp"

namespace ros2_medkit_gateway {

namespace ros2 {
class Ros2TopicTransport;
}

/**
 * @brief ROS 2 default implementation of TopicDataProvider.
 *
 * Provides topic discovery (via direct graph queries on the subscription node)
 * and topic sampling via a pool of long-lived subscriptions managed by
 * Ros2SubscriptionExecutor. Each pool entry keeps the always-newest message,
 * so concurrent samplers on the same topic share the latest without creating
 * additional subscriptions.
 *
 * @par Race fix (issue #375)
 * Subscription creation / destruction is serialized by the executor. The pool
 * amortizes cost across samples so hot topics reuse the same subscription.
 *
 * @par Thread safety
 * All methods may be called concurrently. Pool state is protected by
 * `pool_mtx_`; per-entry buffers by `PoolEntry::buf_mtx`.
 *
 * @par Eviction
 * - Graph change: registered callback walks the pool and drops entries whose
 *   topic has disappeared from the graph.
 * - Pool cap: on miss, if pool is at `max_pool_size`, evicts the
 *   least-recently-sampled entry and installs the new one (LRU).
 * - Shutdown: destructor signals every per-entry CV, resets all slots.
 */
class Ros2TopicDataProvider final : public TopicDataProvider {
 public:
  struct Config {
    std::size_t max_pool_size;
    std::chrono::milliseconds idle_safety_net;
    std::chrono::milliseconds idle_sweep_tick;
    std::size_t cold_wait_cap;
    /// Upper bound on concurrent sampler threads launched by sample_parallel().
    /// Prevents the provider from becoming a self-DoS vector under large topic
    /// lists: excess topics are processed in follow-up chunks instead of
    /// spawning one std::async per topic.
    std::size_t max_parallel_samples;
    /// PUT publishers live on the gateway node, not on the subscription executor.
    std::string gateway_name;
    std::string gateway_namespace;
    std::weak_ptr<ros2::Ros2TopicTransport> write_transport;

    // Explicit ctor: GCC nested-default-member-init limitation (same as
    // Ros2SubscriptionExecutor::Config).
    Config()
      : max_pool_size{256}
      , idle_safety_net{std::chrono::minutes{15}}
      , idle_sweep_tick{std::chrono::minutes{1}}
      , cold_wait_cap{4}
      , max_parallel_samples{8} {
    }
  };

  struct PoolStats {
    std::size_t pool_size;
    std::size_t pool_cap;
    std::size_t pool_hits;
    std::size_t pool_misses;
    std::size_t evictions_total;
    std::size_t type_change_events;
    std::size_t graph_events_received;
    std::size_t concurrent_cold_waits;
    std::size_t cold_wait_cap;
    std::size_t unsupported_type_count;
  };

  Ros2TopicDataProvider(std::shared_ptr<ros2_common::Ros2SubscriptionExecutor> exec,
                        std::shared_ptr<ros2_medkit_serialization::JsonSerializer> serializer, Config cfg = Config());
  ~Ros2TopicDataProvider() override;

  Ros2TopicDataProvider(const Ros2TopicDataProvider &) = delete;
  Ros2TopicDataProvider & operator=(const Ros2TopicDataProvider &) = delete;
  Ros2TopicDataProvider(Ros2TopicDataProvider &&) = delete;
  Ros2TopicDataProvider & operator=(Ros2TopicDataProvider &&) = delete;

  // ---- TopicDataProvider overrides ----

  tl::expected<TopicSampleResult, ErrorInfo> sample(const std::string & topic,
                                                    std::chrono::milliseconds timeout) override;

  tl::expected<std::vector<TopicSampleResult>, ErrorInfo> sample_parallel(const std::vector<std::string> & topics,
                                                                          std::chrono::milliseconds timeout) override;

  std::optional<TopicInfo> get_topic_info(const std::string & topic) override;
  tl::expected<std::optional<TopicInfo>, ErrorInfo> lookup_topic_info(const std::string & topic) override;
  bool has_publishers(const std::string & topic) override;
  std::vector<TopicInfo> discover(const std::string & namespace_prefix) override;
  std::vector<TopicInfo> discover_all() override;

  std::map<std::string, ComponentTopics> build_component_topic_map() override;
  ComponentTopics get_component_topics(const std::string & component_fqn) override;

  TopicDiscoveryResult discover_topics_by_namespace() override;
  std::set<std::string> discover_topic_namespaces() override;
  ComponentTopics get_topics_for_namespace(const std::string & ns_prefix) override;

  std::vector<TopicEndpoint> get_topic_publishers(const std::string & topic) override;
  std::vector<TopicEndpoint> get_topic_subscribers(const std::string & topic) override;
  TopicConnection get_topic_connection(const std::string & topic) override;

  // ---- Observability ----

  [[nodiscard]] PoolStats stats() const;
  [[nodiscard]] nlohmann::json x_medkit_stats() const override;

  /**
   * @brief Walk the pool and evict entries idle longer than cfg.idle_safety_net.
   *
   * Normally driven by an internal wall timer on the subscription node. Exposed
   * publicly so tests can trigger a deterministic sweep without relying on
   * timer cadence.
   */
  void sweep_idle_entries();

  /// Identify whether a topic is a ROS 2 system/infrastructure topic (filter target).
  [[nodiscard]] static bool is_system_topic(const std::string & topic_name);

 private:
  friend class ros2::Ros2TopicTransport;
  // Only callers creating an endpoint wait. Eviction on the subscription
  // worker must never wait for a caller doing synchronous work on it.
  struct TopicTransition {
    TopicTransition(Ros2TopicDataProvider & owner, const std::string & topic);
    ~TopicTransition();
    TopicTransition(const TopicTransition &) = delete;
    TopicTransition & operator=(const TopicTransition &) = delete;
    Ros2TopicDataProvider & owner;
    const std::string & topic;
  };
  void finish_transition(const std::string & topic);
  struct WriteTargets {
    std::vector<rclcpp::QoS> readers;
    bool sampled{false};
  };
  WriteTargets prepare_write(const std::string & topic, const std::string & type);
  size_t internal_matches(const std::string & topic, const std::string & type, const rclcpp::QoS & offered) const;

  struct PoolEntry {
    void retire();

    std::string topic;
    std::string cached_type;
    std::unique_ptr<ros2_common::Ros2SubscriptionSlot> slot;

    mutable std::mutex buf_mtx;
    std::condition_variable buf_cv;
    std::optional<rclcpp::SerializedMessage> latest;
    std::int64_t latest_ns{0};
    std::chrono::steady_clock::time_point last_sample_time;
    std::atomic<bool> shutdown{false};
  };

  rclcpp::QoS qos_for(const std::string & topic, const std::string & type) const;
  void on_graph_change();

  Config cfg_;
  std::shared_ptr<ros2_common::Ros2SubscriptionExecutor> exec_;
  std::shared_ptr<ros2_medkit_serialization::JsonSerializer> serializer_;

  // Track distinct failures for /health and warn once per type. Do not
  // use this as a negative cache: a later lookup may succeed.
  // Bounded by kMaxUnsupportedTypes so a stack advertising many distinct
  // unknown types cannot grow the cache without limit.
  static constexpr std::size_t kMaxUnsupportedTypes = 4096;
  mutable std::mutex unsupported_types_mtx_;
  std::unordered_set<std::string> unsupported_types_;

  std::atomic<bool> shutdown_{false};

  // Shared alive flag for graph callback: registered with the executor so the
  // callback can check `*alive_` before dereferencing `this`. The executor's
  // fire_graph_callbacks() snapshots callbacks and posts them to the worker
  // queue; a callback posted before ~Ros2TopicDataProvider ran must no-op
  // once this object is gone. Shared ownership keeps the flag readable even
  // after the provider is destroyed.
  std::shared_ptr<std::atomic<bool>> alive_ = std::make_shared<std::atomic<bool>>(true);

  // Guards sweep_idle_entries execution. Worker thread runs the timer
  // callback via sub_executor_.spin_some(); timer->cancel() does not wait
  // for an in-flight callback, so the destructor grabs this mutex AFTER
  // cancel to synchronise with any sweep that slipped past the cancel.
  mutable std::mutex sweep_mutex_;

  mutable std::mutex pool_mtx_;
  // One creator and any overlapping evictions, only while in flight.
  std::unordered_map<std::string, std::size_t> transitions_;
  std::condition_variable transition_cv_;
  std::unordered_map<std::string, std::shared_ptr<PoolEntry>> pool_;
  /// MRU at front, LRU at back. Only touched under pool_mtx_.
  std::list<std::string> lru_order_;
  std::unordered_map<std::string, std::list<std::string>::iterator> lru_pos_;

  std::size_t graph_listener_token_{ros2_common::Ros2SubscriptionExecutor::kMaxGraphListeners};
  rclcpp::TimerBase::SharedPtr idle_sweep_timer_;
  rclcpp::TimerBase::SharedPtr retirement_timer_;

  std::atomic<std::size_t> pool_hits_{0};
  std::atomic<std::size_t> pool_misses_{0};
  std::atomic<std::size_t> evictions_total_{0};
  std::atomic<std::size_t> type_change_events_{0};
  std::atomic<std::size_t> graph_events_received_{0};
  std::atomic<std::size_t> concurrent_cold_waits_{0};
};

}  // namespace ros2_medkit_gateway
