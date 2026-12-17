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

#include "ros2_medkit_gateway/data/ros2_topic_data_provider.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <future>
#include <stdexcept>
#include <utility>
#include <vector>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/version.h>

#include "ros2_medkit_gateway/core/exceptions.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/core/http/type_support_error.hpp"
#include "ros2_medkit_gateway/ros2/ros2_type_schema_provider.hpp"
#include "ros2_medkit_gateway/ros2/transports/ros2_topic_transport.hpp"

// Lock order (must be observed by every member function and helper):
//   1. pool_mtx_
//   2. entry->buf_mtx
// Acquire pool_mtx_ first, drop it before touching buf_mtx_; never reverse the
// pair. sample() and on_graph_change() pre-collect shared_ptrs to PoolEntry
// under pool_mtx_, release pool_mtx_, then take buf_mtx_ to operate on the
// entry. sweep_idle_entries() takes both together to evict stale entries; this
// is the only nested-lock site, so any future edit that introduces buf_mtx_
// before pool_mtx_ deadlocks against the sweep. sweep_mutex_ is independent
// and only serialises the sweep with the destructor.
namespace ros2_medkit_gateway {

namespace {

// A subscription from GET or a publisher retained after PUT can keep an
// obsolete type in the graph. Prefer external publishers, then external
// subscribers. Single-type topics need no extra graph query.
TopicInfo resolve_topic(rclcpp::Node & node, const Ros2TopicDataProvider::Config & config, const std::string & topic,
                        const std::vector<std::string> & types) {
  TopicInfo info;
  info.name = topic;
  if (types.size() <= 1) {
    info.type = types.empty() ? std::string{} : types.front();
    info.publisher_count = node.count_publishers(topic);
    info.subscriber_count = node.count_subscribers(topic);
    return info;
  }
  const auto publishers = node.get_publishers_info_by_topic(topic);
  const auto subscribers = node.get_subscriptions_info_by_topic(topic);
  const auto external_type = [&](const auto & endpoints, const std::string & name, const std::string & ns) {
    return std::find_if(types.begin(), types.end(), [&](const std::string & type) {
      return std::any_of(endpoints.begin(), endpoints.end(), [&](const auto & endpoint) {
        return (endpoint.node_name() != name || endpoint.node_namespace() != ns) && endpoint.topic_type() == type;
      });
    });
  };
  auto selected = external_type(publishers, config.gateway_name, config.gateway_namespace);
  if (selected == types.end()) {
    selected = external_type(subscribers, node.get_name(), node.get_namespace());
  }
  info.type = selected == types.end() ? types.front() : *selected;
  // A stale PUT publisher cannot supply a sample for another type.
  const auto matches = [&](const auto & endpoint) {
    return endpoint.topic_type() == info.type;
  };
  info.publisher_count = static_cast<std::size_t>(std::count_if(publishers.begin(), publishers.end(), matches));
  info.subscriber_count = static_cast<std::size_t>(std::count_if(subscribers.begin(), subscribers.end(), matches));
  return info;
}

void retain_type(std::vector<TopicEndpoint> & endpoints, const std::string & type) {
  if (!type.empty()) {
    endpoints.erase(std::remove_if(endpoints.begin(), endpoints.end(),
                                   [&](const auto & endpoint) {
                                     return endpoint.topic_type != type;
                                   }),
                    endpoints.end());
  }
}

std::string reliability_to_string(rclcpp::ReliabilityPolicy policy) {
  switch (policy) {
    case rclcpp::ReliabilityPolicy::Reliable:
      return "reliable";
    case rclcpp::ReliabilityPolicy::BestEffort:
      return "best_effort";
    case rclcpp::ReliabilityPolicy::SystemDefault:
      return "system_default";
#if RCLCPP_VERSION_MAJOR >= 21
    case rclcpp::ReliabilityPolicy::BestAvailable:
      return "best_available";
#endif
    case rclcpp::ReliabilityPolicy::Unknown:
    default:
      return "unknown";
  }
}

std::string durability_to_string(rclcpp::DurabilityPolicy policy) {
  switch (policy) {
    case rclcpp::DurabilityPolicy::Volatile:
      return "volatile";
    case rclcpp::DurabilityPolicy::TransientLocal:
      return "transient_local";
    case rclcpp::DurabilityPolicy::SystemDefault:
      return "system_default";
#if RCLCPP_VERSION_MAJOR >= 21
    case rclcpp::DurabilityPolicy::BestAvailable:
      return "best_available";
#endif
    case rclcpp::DurabilityPolicy::Unknown:
    default:
      return "unknown";
  }
}

std::string history_to_string(rclcpp::HistoryPolicy policy) {
  switch (policy) {
    case rclcpp::HistoryPolicy::KeepLast:
      return "keep_last";
    case rclcpp::HistoryPolicy::KeepAll:
      return "keep_all";
    case rclcpp::HistoryPolicy::SystemDefault:
      return "system_default";
    case rclcpp::HistoryPolicy::Unknown:
    default:
      return "unknown";
  }
}

std::string liveliness_to_string(rclcpp::LivelinessPolicy policy) {
  switch (policy) {
    case rclcpp::LivelinessPolicy::Automatic:
      return "automatic";
    case rclcpp::LivelinessPolicy::ManualByTopic:
      return "manual_by_topic";
    case rclcpp::LivelinessPolicy::SystemDefault:
      return "system_default";
#if RCLCPP_VERSION_MAJOR >= 21
    case rclcpp::LivelinessPolicy::BestAvailable:
      return "best_available";
#endif
    case rclcpp::LivelinessPolicy::Unknown:
    default:
      return "unknown";
  }
}

QosProfile qos_to_profile(const rclcpp::QoS & qos) {
  QosProfile profile;
  const auto & rmw_qos = qos.get_rmw_qos_profile();
  profile.reliability = reliability_to_string(qos.reliability());
  profile.durability = durability_to_string(qos.durability());
  profile.history = history_to_string(qos.history());
  profile.depth = rmw_qos.depth;
  profile.liveliness = liveliness_to_string(qos.liveliness());
  return profile;
}

std::int64_t now_ns_epoch() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch())
      .count();
}

}  // namespace

Ros2TopicDataProvider::Ros2TopicDataProvider(std::shared_ptr<ros2_common::Ros2SubscriptionExecutor> exec,
                                             std::shared_ptr<ros2_medkit_serialization::JsonSerializer> serializer,
                                             Config cfg)
  : cfg_{cfg}, exec_{std::move(exec)}, serializer_{std::move(serializer)} {
  if (!exec_) {
    throw std::invalid_argument{"Ros2TopicDataProvider requires a valid Ros2SubscriptionExecutor"};
  }
  if (!exec_->node()) {
    throw std::invalid_argument{"Ros2SubscriptionExecutor has no subscription node"};
  }
  // Serializer is optional for discovery-only use; sampling path will check.

  // Capture a copy of the shared alive flag so this callback stays safe to
  // read even after ~Ros2TopicDataProvider has run. Without the shared flag,
  // a callback snapshotted by fire_graph_callbacks() and posted to the worker
  // queue before remove_graph_change() would dereference dangling `this`.
  graph_listener_token_ = exec_->on_graph_change([this, alive = alive_] {
    if (!alive->load(std::memory_order_acquire)) {
      return;
    }
    on_graph_change();
  });

  // The graph listener on the subscription node need not see the main
  // node release its own publisher. Check delayed retirements even when
  // idle subscription eviction is disabled. Never capture the provider.
  if (!cfg_.write_transport.expired()) {
    retirement_timer_ = exec_->node()->create_wall_timer(std::chrono::seconds(1), [weak = cfg_.write_transport] {
      if (auto transport = weak.lock()) {
        transport->reap_retired_publishers();
      }
    });
  }
  if (cfg_.idle_sweep_tick.count() > 0 && cfg_.idle_safety_net.count() > 0) {
    // Capture `alive_` alongside `this` for the same reason the graph callback
    // does: timer->cancel() does not wait for in-flight callbacks, so a
    // callback already dispatched to the executor's queue (or already running
    // but not yet inside sweep_idle_entries' sweep_mutex_ acquire) can
    // dereference `this` after ~Ros2TopicDataProvider. The shared flag is
    // cleared first in the destructor, giving the timer callback a stable
    // liveness check.
    idle_sweep_timer_ = exec_->node()->create_wall_timer(cfg_.idle_sweep_tick, [this, alive = alive_] {
      if (!alive->load(std::memory_order_acquire)) {
        return;
      }
      sweep_idle_entries();
    });
  }
}

Ros2TopicDataProvider::~Ros2TopicDataProvider() {
  shutdown_.store(true, std::memory_order_release);
  // Mark the graph callback as dead before anything else: any already-posted
  // callback tasks sitting on the worker queue will observe this and no-op
  // instead of dereferencing `this` through the shared alive flag.
  alive_->store(false, std::memory_order_release);
  if (retirement_timer_) {
    retirement_timer_->cancel();
    retirement_timer_.reset();
  }
  if (idle_sweep_timer_) {
    idle_sweep_timer_->cancel();
    idle_sweep_timer_.reset();
  }
  // Wait for any in-flight sweep_idle_entries to finish on the worker thread.
  // Between `shutdown_.store(true)` above and the worker actually observing
  // it, a sweep callback may be mid-execution; grabbing sweep_mutex_ here
  // serialises with it so pool_/lru_* are not torn down underneath the
  // callback.
  { std::lock_guard<std::mutex> sweep_lk(sweep_mutex_); }
  if (exec_ && graph_listener_token_ < ros2_common::Ros2SubscriptionExecutor::kMaxGraphListeners) {
    exec_->remove_graph_change(graph_listener_token_);
  }
  // Drain pool: wake every waiter, then drop each entry (slot dtor posts or releases).
  std::unordered_map<std::string, std::shared_ptr<PoolEntry>> taken;
  {
    std::lock_guard<std::mutex> lk(pool_mtx_);
    taken.swap(pool_);
    lru_order_.clear();
    lru_pos_.clear();
  }
  for (auto & [topic, entry] : taken) {
    (void)topic;
    entry->retire();
  }
}

// ---- Sampling ---------------------------------------------------------------

rclcpp::QoS Ros2TopicDataProvider::qos_for(const std::string & topic, const std::string & type) const {
  // Derive a subscriber QoS that is compatible with the topic's publishers.
  // - If any publisher is Reliable, use Reliable (best-effort would still
  //   connect but is narrower on delivery semantics).
  // - If any publisher is TransientLocal, use TransientLocal so we receive
  //   the latched last-message on subscribe (typical for "status" topics).
  // - History: always keep_last depth 1. The pool only keeps the newest
  //   serialized message; a deeper queue would just allocate and discard.
  // - Deadline / Lifespan / Liveliness: copy from the FIRST publisher that
  //   declares non-default values. DDS enforces deadline contracts on Cyclone
  //   (incompatible-qos rejects the connection) and silently drops on FastDDS
  //   if the subscriber leaves them at defaults; matching them keeps both
  //   paths working. WARN on mixed publisher contracts so operators can spot
  //   the topic that needs harmonising.
  //
  // Graph query is thread-safe (read-only) and runs on the caller thread
  // rather than the worker since it is purely informational.
  bool any_reliable = false;
  bool any_transient_local = false;
  std::vector<rclcpp::TopicEndpointInfo> pubs;
  try {
    pubs = exec_->node()->get_publishers_info_by_topic(topic);
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_publishers_info_by_topic threw during shutdown: %s", ex.what());
    // Fall through with empty pubs: subscriber inherits the configured defaults.
  }
  std::optional<rclcpp::Duration> deadline;
  std::optional<rclcpp::Duration> lifespan;
  std::optional<rclcpp::LivelinessPolicy> liveliness_policy;
  std::optional<rclcpp::Duration> liveliness_lease;
  bool mixed_deadline = false;
  bool mixed_lifespan = false;
  bool mixed_liveliness = false;
  for (const auto & pub : pubs) {
    if (pub.topic_type() != type) {
      continue;
    }
    const auto & q = pub.qos_profile();
    if (q.reliability() == rclcpp::ReliabilityPolicy::Reliable) {
      any_reliable = true;
    }
    if (q.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
      any_transient_local = true;
    }
    const rclcpp::Duration pub_deadline = q.deadline();
    if (pub_deadline != rclcpp::Duration{std::chrono::nanoseconds::max()} && pub_deadline != rclcpp::Duration{0, 0}) {
      if (!deadline) {
        deadline = pub_deadline;
      } else if (*deadline != pub_deadline) {
        mixed_deadline = true;
      }
    }
    const rclcpp::Duration pub_lifespan = q.lifespan();
    if (pub_lifespan != rclcpp::Duration{std::chrono::nanoseconds::max()} && pub_lifespan != rclcpp::Duration{0, 0}) {
      if (!lifespan) {
        lifespan = pub_lifespan;
      } else if (*lifespan != pub_lifespan) {
        mixed_lifespan = true;
      }
    }
    if (q.liveliness() != rclcpp::LivelinessPolicy::Automatic &&
        q.liveliness() != rclcpp::LivelinessPolicy::SystemDefault) {
      if (!liveliness_policy) {
        liveliness_policy = q.liveliness();
        liveliness_lease = q.liveliness_lease_duration();
      } else if (*liveliness_policy != q.liveliness()) {
        mixed_liveliness = true;
      }
    }
  }
  if (mixed_deadline) {
    RCLCPP_WARN(exec_->node()->get_logger(),
                "Publishers on '%s' declare conflicting Deadline contracts; subscriber QoS uses the first observed.",
                topic.c_str());
  }
  if (mixed_lifespan) {
    RCLCPP_WARN(exec_->node()->get_logger(),
                "Publishers on '%s' declare conflicting Lifespan; subscriber QoS uses the first observed.",
                topic.c_str());
  }
  if (mixed_liveliness) {
    RCLCPP_WARN(exec_->node()->get_logger(),
                "Publishers on '%s' declare conflicting Liveliness; subscriber QoS uses the first observed.",
                topic.c_str());
  }
  rclcpp::QoS qos(1);  // keep_last depth 1 - we only need the newest
  if (any_reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  if (any_transient_local) {
    qos.transient_local();
  }
  if (deadline) {
    qos.deadline(*deadline);
  }
  if (lifespan) {
    qos.lifespan(*lifespan);
  }
  if (liveliness_policy) {
    qos.liveliness(*liveliness_policy);
    if (liveliness_lease) {
      qos.liveliness_lease_duration(*liveliness_lease);
    }
  }
  return qos;
}

Ros2TopicDataProvider::TopicTransition::TopicTransition(Ros2TopicDataProvider & provider, const std::string & name)
  : owner(provider), topic(name) {
  std::unique_lock<std::mutex> lock(owner.pool_mtx_);
  owner.transition_cv_.wait(lock, [&] {
    return owner.transitions_.count(topic) == 0;
  });
  ++owner.transitions_[topic];
}

Ros2TopicDataProvider::TopicTransition::~TopicTransition() {
  owner.finish_transition(topic);
}

void Ros2TopicDataProvider::finish_transition(const std::string & topic) {
  {
    std::lock_guard<std::mutex> lock(pool_mtx_);
    if (--transitions_.at(topic) == 0) {
      transitions_.erase(topic);
    }
  }
  transition_cv_.notify_all();
}

Ros2TopicDataProvider::WriteTargets Ros2TopicDataProvider::prepare_write(const std::string & topic,
                                                                         const std::string & type) {
  // The graph outlives the LRU entry. Neither our retained publisher nor
  // our sampling subscription is evidence for an old PUT's type.
  const auto node = exec_->node();
  const auto subs = node->get_subscriptions_info_by_topic(topic);
  const auto external_reader = [&](const auto & sub) {
    return sub.node_name() != node->get_name() || sub.node_namespace() != node->get_namespace();
  };
  WriteTargets targets;
  for (const auto & sub : subs) {
    if (sub.topic_type() == type && external_reader(sub)) {
      targets.readers.push_back(sub.qos_profile());
    }
  }
  if (targets.readers.empty()) {
    const auto pubs = node->get_publishers_info_by_topic(topic);
    const auto external = [&](const auto & pub) {
      return pub.node_name() != cfg_.gateway_name || pub.node_namespace() != cfg_.gateway_namespace;
    };
    if ((std::any_of(pubs.begin(), pubs.end(), external) || std::any_of(subs.begin(), subs.end(), external_reader)) &&
        std::none_of(pubs.begin(), pubs.end(), [&](const auto & pub) {
          return external(pub) && pub.topic_type() == type;
        })) {
      throw InvalidMessageDataException("Write type conflicts with the active endpoints",
                                        {{{"field", "type"}, {"message", "No matching external endpoint"}}});
    }
  }
  std::shared_ptr<PoolEntry> reader;
  {
    std::unique_lock<std::mutex> lock(pool_mtx_);
    transition_cv_.wait(lock, [&] {
      return transitions_.at(topic) == 1;
    });
    const auto it = pool_.find(topic);
    targets.sampled = it != pool_.end();
    if (!targets.sampled || it->second->cached_type == type) {
      return targets;
    }
    reader = std::move(it->second);
    pool_.erase(it);
    lru_order_.erase(lru_pos_.at(topic));
    lru_pos_.erase(topic);
    type_change_events_.fetch_add(1, std::memory_order_relaxed);
    evictions_total_.fetch_add(1, std::memory_order_relaxed);
  }
  reader->retire();
  return targets;
}

size_t Ros2TopicDataProvider::internal_matches(const std::string & topic, const std::string & type,
                                               const rclcpp::QoS & offered) const {
  const auto node = exec_->node();
  const auto subs = node->get_subscriptions_info_by_topic(topic);
  return static_cast<size_t>(std::count_if(subs.begin(), subs.end(), [&](const auto & sub) {
    return sub.node_name() == node->get_name() && sub.node_namespace() == node->get_namespace() &&
           sub.topic_type() == type &&
           rclcpp::qos_check_compatible(offered, sub.qos_profile()).compatibility != rclcpp::QoSCompatibility::Error;
  }));
}

void Ros2TopicDataProvider::PoolEntry::retire() {
  shutdown.store(true, std::memory_order_release);
  {
    std::lock_guard<std::mutex> bl(buf_mtx);
    buf_cv.notify_all();
  }
  // A reader may still hold the buffer. Release the incompatible DDS slot
  // now, outside both pool and buffer locks, before the next creation.
  slot.reset();
}

tl::expected<TopicSampleResult, ErrorInfo> Ros2TopicDataProvider::sample(const std::string & topic,
                                                                         std::chrono::milliseconds timeout) {
  if (shutdown_.load(std::memory_order_acquire)) {
    return tl::unexpected(
        ErrorInfo{ERR_X_MEDKIT_GATEWAY_SHUTDOWN, "gateway shutting down", 503, nlohmann::json::object()});
  }

  auto lookup = lookup_topic_info(topic);
  if (!lookup) {
    return tl::unexpected(lookup.error());
  }
  auto info = std::move(*lookup);
  TopicSampleResult result;
  result.topic_name = topic;
  result.timestamp_ns = now_ns_epoch();
  if (!info) {
    result.has_data = false;
    return result;
  }
  // The graph listener can lag the read. Retire a stale slot even when
  // the replacement is subscriber-only or has no local type support.
  std::shared_ptr<PoolEntry> entry;
  std::shared_ptr<PoolEntry> evicted;
  std::optional<TopicTransition> transition;
  bool needs_slot_change = info->publisher_count > 0;
  auto find_entry = [&] {
    std::unique_lock<std::mutex> lk(pool_mtx_);
    if (transition) {
      transition_cv_.wait(lk, [&] {
        return transitions_.at(topic) == 1;
      });
    }
    auto it = pool_.find(topic);
    if (it != pool_.end()) {
      const auto pos = lru_pos_.at(topic);
      if (it->second->cached_type == info->type) {
        entry = it->second;
        lru_order_.splice(lru_order_.begin(), lru_order_, pos);
      } else if (transition) {
        evicted = std::move(it->second);
        pool_.erase(it);
        lru_order_.erase(pos);
        lru_pos_.erase(topic);
        type_change_events_.fetch_add(1, std::memory_order_relaxed);
        evictions_total_.fetch_add(1, std::memory_order_relaxed);
      } else {
        needs_slot_change = true;
      }
    }
  };
  find_entry();
  if (!entry && needs_slot_change) {
    // Another reader may have completed a replacement since our first
    // graph lookup, even if the change lock is already free again.
    transition.emplace(*this, topic);
    auto live = lookup_topic_info(topic);
    if (!live) {
      return tl::unexpected(live.error());
    }
    info = std::move(*live);
    if (!info) {
      result.has_data = false;
      return result;
    }
    find_entry();
  }
  if (evicted) {
    evicted->retire();
    evicted.reset();
  }
  auto unsupported = [this, &topic](const std::string & type) {
    bool first_seen = false;
    {
      std::lock_guard<std::mutex> lk(unsupported_types_mtx_);
      if (unsupported_types_.size() < kMaxUnsupportedTypes) {
        first_seen = unsupported_types_.insert(type).second;
      }
    }
    if (first_seen) {
      RCLCPP_WARN(exec_->node()->get_logger(), "Missing type support for '%s' on '%s'", type.c_str(), topic.c_str());
    }
    return tl::unexpected(type_support_error(type));
  };
  // Check the graph type selected for this read, even for a subscriber-only
  // topic. Without introspection there is no metadata template to return.
  try {
    if (!ros2::has_type_support(info->type, TypeUse::Message)) {
      return unsupported(info->type);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(exec_->node()->get_logger(), "Type lookup failed on '%s': %s", topic.c_str(), e.what());
    return tl::unexpected(ErrorInfo{ERR_INTERNAL_ERROR, "Failed to load topic type support", 500});
  }
  result.message_type = info->type;
  result.publisher_count = info->publisher_count;
  result.subscriber_count = info->subscriber_count;
  result.publishers = get_topic_publishers(topic);
  result.subscribers = get_topic_subscribers(topic);
  retain_type(result.publishers, result.message_type);
  retain_type(result.subscribers, result.message_type);

  if (info->publisher_count == 0) {
    result.has_data = false;
    return result;
  }

  if (entry) {
    pool_hits_.fetch_add(1, std::memory_order_relaxed);
  } else {
    // Build the callback and create the slot outside pool_mtx_.
    auto new_entry = std::make_shared<PoolEntry>();
    new_entry->topic = topic;
    new_entry->cached_type = info->type;
    new_entry->last_sample_time = std::chrono::steady_clock::now();

    std::weak_ptr<PoolEntry> entry_weak = new_entry;
    auto cb = [entry_weak](const std::shared_ptr<const rclcpp::SerializedMessage> & msg) {
      auto e = entry_weak.lock();
      if (!e || e->shutdown.load(std::memory_order_acquire)) {
        return;
      }
      std::lock_guard<std::mutex> bl(e->buf_mtx);
      e->latest = *msg;
      e->latest_ns = now_ns_epoch();
      e->buf_cv.notify_all();
    };

    // Fast DDS cannot create a reader of another type while a PUT writer
    // for the previous type is retained on this participant.
    try {
      if (auto transport = cfg_.write_transport.lock()) {
        transport->retire_incompatible_publisher(topic, info->type);
      }
    } catch (const std::exception & e) {
      return tl::unexpected(ErrorInfo{ERR_X_MEDKIT_SUBSCRIBE_FAILED, e.what(), 500});
    }
    auto slot_or_err =
        ros2_common::Ros2SubscriptionSlot::create_generic(*exec_, topic, info->type, qos_for(topic, info->type), cb);
    if (!slot_or_err) {
      return tl::unexpected(
          ErrorInfo{ERR_X_MEDKIT_SUBSCRIBE_FAILED, slot_or_err.error(), 500, nlohmann::json::object()});
    }
    new_entry->slot = std::move(*slot_or_err);

    // No other caller can create an endpoint on this topic until release.
    {
      std::lock_guard<std::mutex> lk(pool_mtx_);
      if (pool_.size() >= cfg_.max_pool_size && !lru_order_.empty()) {
        const std::string lru_topic = lru_order_.back();
        lru_order_.pop_back();
        auto lru_it = pool_.find(lru_topic);
        if (lru_it != pool_.end()) {
          evicted = lru_it->second;
          ++transitions_[lru_topic];
          pool_.erase(lru_it);
        }
        lru_pos_.erase(lru_topic);
        evictions_total_.fetch_add(1, std::memory_order_relaxed);
      }
      pool_[topic] = new_entry;
      lru_order_.push_front(topic);
      lru_pos_[topic] = lru_order_.begin();
      entry = new_entry;
    }
    pool_misses_.fetch_add(1, std::memory_order_relaxed);
    if (evicted) {
      evicted->retire();
      finish_transition(evicted->topic);
    }
  }
  transition.reset();

  std::unique_lock<std::mutex> bl(entry->buf_mtx);
  entry->last_sample_time = std::chrono::steady_clock::now();
  const bool cold = !entry->latest.has_value();
  if (cold) {
    // Cold-wait cap (httplib liveness): if too many HTTP handler threads are
    // already blocked on cold topics, degrade the remaining callers to
    // metadata-only so discovery / health endpoints keep responding.
    //
    // Reservation is a single CAS loop: plain load+increment would let two
    // callers on different entries both pass the check and both increment,
    // overshooting the cap. Different entries hold different buf_mtx, so
    // the per-entry mutex does not serialise this shared counter.
    bool reserved = false;
    if (cfg_.cold_wait_cap > 0) {
      std::size_t current = concurrent_cold_waits_.load(std::memory_order_acquire);
      while (true) {
        if (current >= cfg_.cold_wait_cap) {
          // Return 503 so retry-on-5xx clients apply backoff instead of
          // treating this as a normal "no publishers yet" result. The
          // original metadata-only response was indistinguishable from a
          // genuinely empty topic, which suppressed retry logic and made
          // saturation invisible to callers. Fast return keeps the httplib
          // thread pool healthy (same liveness benefit as the old path).
          nlohmann::json params = {
              {"topic", topic},
              {"cold_wait_cap", cfg_.cold_wait_cap},
          };
          return tl::unexpected(ErrorInfo{ERR_X_MEDKIT_COLD_WAIT_CAP_EXCEEDED,
                                          "concurrent cold-wait cap exceeded; retry with backoff", 503,
                                          std::move(params)});
        }
        if (concurrent_cold_waits_.compare_exchange_weak(current, current + 1, std::memory_order_acq_rel,
                                                         std::memory_order_acquire)) {
          reserved = true;
          break;
        }
      }
    } else {
      concurrent_cold_waits_.fetch_add(1, std::memory_order_acq_rel);
      reserved = true;
    }
    entry->buf_cv.wait_for(bl, timeout, [&] {
      return entry->latest.has_value() || entry->shutdown.load(std::memory_order_acquire);
    });
    if (reserved) {
      concurrent_cold_waits_.fetch_sub(1, std::memory_order_acq_rel);
    }
  }
  if (!entry->latest.has_value() || entry->shutdown.load(std::memory_order_acquire)) {
    result.has_data = false;
    return result;
  }

  rclcpp::SerializedMessage serialized_copy = *entry->latest;
  const std::int64_t msg_ns = entry->latest_ns;
  bl.unlock();

  if (!serializer_) {
    result.has_data = false;
    return result;
  }
  try {
    result.data = serializer_->deserialize(result.message_type, serialized_copy);
    result.has_data = true;
    if (msg_ns != 0) {
      result.timestamp_ns = msg_ns;
    }
  } catch (const std::exception & e) {
    // Introspection succeeded. A later loader or decoding failure is a
    // gateway error, even when the serializer wraps it as TypeNotFoundError.
    RCLCPP_WARN(exec_->node()->get_logger(), "Deserialize failed on '%s': %s", topic.c_str(), e.what());
    return tl::unexpected(ErrorInfo{ERR_INTERNAL_ERROR, "Failed to decode topic sample", 500});
  }
  return result;
}

tl::expected<std::vector<TopicSampleResult>, ErrorInfo>
Ros2TopicDataProvider::sample_parallel(const std::vector<std::string> & topics, std::chrono::milliseconds timeout) {
  if (shutdown_.load(std::memory_order_acquire)) {
    return tl::unexpected(
        ErrorInfo{ERR_X_MEDKIT_GATEWAY_SHUTDOWN, "gateway shutting down", 503, nlohmann::json::object()});
  }

  std::vector<TopicSampleResult> results;
  results.reserve(topics.size());

  // Chunked parallel dispatch: an unbounded std::async fan-out on large topic
  // lists starves DDS/rcl graph queries and turns the provider into a self-DoS
  // vector. Cap concurrent samplers at `max_parallel_samples`; chunks run
  // back-to-back so order and one-result-per-topic are preserved.
  //
  // Per-topic errors (cold-wait cap, subscribe-failed) are NOT batch-fatal:
  // they get embedded into the corresponding TopicSampleResult so the rest
  // of /components/{id}/data still serves successfully. Only batch-fatal
  // errors (gateway shutdown) surface as tl::unexpected and abort the call.
  const std::size_t chunk_size = std::max<std::size_t>(1, cfg_.max_parallel_samples);
  for (std::size_t base = 0; base < topics.size(); base += chunk_size) {
    if (shutdown_.load(std::memory_order_acquire)) {
      return tl::unexpected(
          ErrorInfo{ERR_X_MEDKIT_GATEWAY_SHUTDOWN, "gateway shutting down", 503, nlohmann::json::object()});
    }
    const std::size_t end = std::min(base + chunk_size, topics.size());
    std::vector<std::future<tl::expected<TopicSampleResult, ErrorInfo>>> futures;
    futures.reserve(end - base);
    for (std::size_t i = base; i < end; ++i) {
      const auto & t = topics[i];
      futures.push_back(std::async(std::launch::async, [this, t, timeout] {
        return sample(t, timeout);
      }));
    }
    for (std::size_t i = 0; i < futures.size(); ++i) {
      auto r = futures[i].get();
      if (r) {
        results.push_back(std::move(*r));
        continue;
      }
      // Batch-fatal: shutdown invalidates further work, fail the whole call.
      if (r.error().code == ERR_X_MEDKIT_GATEWAY_SHUTDOWN) {
        return tl::unexpected(r.error());
      }
      // Per-topic error: embed in the result so the caller can distinguish
      // "no publishers yet" (has_data=false, no error_code) from "503, retry me"
      // (has_data=false, error_code set).
      TopicSampleResult per_topic;
      per_topic.topic_name = topics[base + i];
      per_topic.timestamp_ns = now_ns_epoch();
      per_topic.has_data = false;
      per_topic.error_code = r.error().code;
      per_topic.error_message = r.error().message;
      per_topic.error_http_status = r.error().http_status;
      results.push_back(std::move(per_topic));
    }
  }
  return results;
}

void Ros2TopicDataProvider::on_graph_change() {
  graph_events_received_.fetch_add(1, std::memory_order_relaxed);
  if (shutdown_.load(std::memory_order_acquire)) {
    return;
  }
  // Query current graph once, then evict entries no longer present.
  // Swallow "rcl context invalid" throws that race rclcpp::shutdown during
  // SIGINT - we either evict later or get picked up by idle sweep.
  std::map<std::string, std::vector<std::string>> current;
  try {
    current = exec_->node()->get_topic_names_and_types();
    // Resolve ambiguous names just as sample() does, before taking pool_mtx_.
    for (auto & [topic, types] : current) {
      if (types.size() > 1) {
        types = {resolve_topic(*exec_->node(), cfg_, topic, types).type};
      }
    }
  } catch (const std::runtime_error &) {
    return;
  }

  std::vector<std::shared_ptr<PoolEntry>> to_drop;
  {
    std::lock_guard<std::mutex> lk(pool_mtx_);
    for (auto it = pool_.begin(); it != pool_.end();) {
      const std::string topic = it->first;
      auto graph_it = current.find(topic);
      const bool gone = (graph_it == current.end());
      const bool type_changed = (!gone && !graph_it->second.empty() && graph_it->second[0] != it->second->cached_type);
      if (gone || type_changed) {
        ++transitions_[topic];
        if (type_changed) {
          type_change_events_.fetch_add(1, std::memory_order_relaxed);
        }
        to_drop.push_back(it->second);
        it = pool_.erase(it);
        auto pos_it = lru_pos_.find(topic);
        if (pos_it != lru_pos_.end()) {
          lru_order_.erase(pos_it->second);
          lru_pos_.erase(pos_it);
        }
        evictions_total_.fetch_add(1, std::memory_order_relaxed);
      } else {
        ++it;
      }
    }
  }
  // Release slots outside pool_mtx_ so the slot destructor's run_sync does not
  // deadlock against any sample() thread waiting on pool_mtx_.
  for (auto & entry : to_drop) {
    entry->retire();
    finish_transition(entry->topic);
  }
}

void Ros2TopicDataProvider::sweep_idle_entries() {
  // Hold sweep_mutex_ for the entire call so ~Ros2TopicDataProvider blocks
  // on it until any in-flight sweep finishes. rclcpp timer->cancel() does
  // not wait for callbacks, so this is the only barrier preventing
  // pool_mtx_ / pool_ from being destroyed while we iterate them.
  std::lock_guard<std::mutex> sweep_lk(sweep_mutex_);
  if (shutdown_.load(std::memory_order_acquire)) {
    return;
  }
  if (cfg_.idle_safety_net.count() <= 0) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto threshold = cfg_.idle_safety_net;

  std::vector<std::shared_ptr<PoolEntry>> to_drop;
  {
    std::lock_guard<std::mutex> lk(pool_mtx_);
    for (auto it = pool_.begin(); it != pool_.end();) {
      const std::string topic = it->first;
      std::chrono::steady_clock::time_point last_sample;
      {
        std::lock_guard<std::mutex> bl(it->second->buf_mtx);
        last_sample = it->second->last_sample_time;
      }
      if (now - last_sample >= threshold) {
        ++transitions_[topic];
        to_drop.push_back(it->second);
        it = pool_.erase(it);
        auto pos_it = lru_pos_.find(topic);
        if (pos_it != lru_pos_.end()) {
          lru_order_.erase(pos_it->second);
          lru_pos_.erase(pos_it);
        }
        evictions_total_.fetch_add(1, std::memory_order_relaxed);
      } else {
        ++it;
      }
    }
  }
  for (auto & entry : to_drop) {
    entry->retire();
    finish_transition(entry->topic);
  }
}

// ---- Discovery --------------------------------------------------------------

// Graph introspection APIs throw std::runtime_error ("rcl node's context is invalid")
// when called between rclcpp::shutdown() and ~GatewayNode - e.g. idle sweep timers or
// late HTTP discovery calls that race SIGINT. Callers already tolerate empty
// results, so swallow the throw rather than aborting the teardown path.
std::optional<TopicInfo> Ros2TopicDataProvider::get_topic_info(const std::string & topic) {
  auto lookup = lookup_topic_info(topic);
  return lookup ? std::move(*lookup) : std::nullopt;
}

tl::expected<std::optional<TopicInfo>, ErrorInfo> Ros2TopicDataProvider::lookup_topic_info(const std::string & topic) {
  if (!exec_->node()->get_node_base_interface()->get_context()->is_valid()) {
    return tl::unexpected(ErrorInfo{ERR_X_MEDKIT_GATEWAY_SHUTDOWN, "gateway shutting down", 503});
  }
  std::map<std::string, std::vector<std::string>> topic_names_and_types;
  try {
    topic_names_and_types = exec_->node()->get_topic_names_and_types();
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "Topic lookup failed: %s", ex.what());
    return tl::unexpected(ErrorInfo{ERR_INTERNAL_ERROR, "Failed to query the ROS graph", 500});
  }
  auto it = topic_names_and_types.find(topic);
  if (it == topic_names_and_types.end()) {
    return std::nullopt;
  }
  try {
    return resolve_topic(*exec_->node(), cfg_, topic, it->second);
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "Endpoint count failed: %s", ex.what());
    return tl::unexpected(ErrorInfo{ERR_INTERNAL_ERROR, "Failed to query the ROS graph", 500});
  }
}

bool Ros2TopicDataProvider::has_publishers(const std::string & topic) {
  const auto info = get_topic_info(topic);
  return info && info->publisher_count > 0;
}

std::vector<TopicInfo> Ros2TopicDataProvider::discover_all() {
  std::vector<TopicInfo> result;
  std::map<std::string, std::vector<std::string>> topic_names_and_types;
  try {
    topic_names_and_types = exec_->node()->get_topic_names_and_types();
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_topic_names_and_types threw during shutdown: %s", ex.what());
    return result;
  }
  result.reserve(topic_names_and_types.size());
  for (const auto & [topic_name, types] : topic_names_and_types) {
    TopicInfo info;
    try {
      info = resolve_topic(*exec_->node(), cfg_, topic_name, types);
    } catch (const std::runtime_error & ex) {
      RCLCPP_DEBUG(exec_->node()->get_logger(), "count_{publishers,subscribers} threw on '%s': %s", topic_name.c_str(),
                   ex.what());
      // Skip just this topic instead of truncating the rest of the enumeration: a
      // transient rmw fault on one topic should not hide the rest of the graph.
      continue;
    }
    result.push_back(info);
  }
  return result;
}

std::vector<TopicInfo> Ros2TopicDataProvider::discover(const std::string & namespace_prefix) {
  auto all = discover_all();
  std::vector<TopicInfo> filtered;
  std::copy_if(all.begin(), all.end(), std::back_inserter(filtered), [&namespace_prefix](const TopicInfo & topic) {
    if (topic.name.find(namespace_prefix) != 0) {
      return false;
    }
    return topic.name.length() == namespace_prefix.length() || topic.name[namespace_prefix.length()] == '/';
  });
  return filtered;
}

std::vector<TopicEndpoint> Ros2TopicDataProvider::get_topic_publishers(const std::string & topic) {
  std::vector<TopicEndpoint> endpoints;
  std::vector<rclcpp::TopicEndpointInfo> publishers_info;
  try {
    publishers_info = exec_->node()->get_publishers_info_by_topic(topic);
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_publishers_info_by_topic threw during shutdown: %s", ex.what());
    return endpoints;
  }
  endpoints.reserve(publishers_info.size());
  for (const auto & pub_info : publishers_info) {
    TopicEndpoint endpoint;
    endpoint.node_name = pub_info.node_name();
    endpoint.node_namespace = pub_info.node_namespace();
    endpoint.topic_type = pub_info.topic_type();
    endpoint.qos = qos_to_profile(pub_info.qos_profile());
    endpoints.push_back(endpoint);
  }
  return endpoints;
}

std::vector<TopicEndpoint> Ros2TopicDataProvider::get_topic_subscribers(const std::string & topic) {
  std::vector<TopicEndpoint> endpoints;
  std::vector<rclcpp::TopicEndpointInfo> subscribers_info;
  try {
    subscribers_info = exec_->node()->get_subscriptions_info_by_topic(topic);
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_subscriptions_info_by_topic threw during shutdown: %s", ex.what());
    return endpoints;
  }
  endpoints.reserve(subscribers_info.size());
  for (const auto & sub_info : subscribers_info) {
    TopicEndpoint endpoint;
    endpoint.node_name = sub_info.node_name();
    endpoint.node_namespace = sub_info.node_namespace();
    endpoint.topic_type = sub_info.topic_type();
    endpoint.qos = qos_to_profile(sub_info.qos_profile());
    endpoints.push_back(endpoint);
  }
  return endpoints;
}

TopicConnection Ros2TopicDataProvider::get_topic_connection(const std::string & topic) {
  TopicConnection conn;
  conn.topic_name = topic;
  if (const auto info = get_topic_info(topic)) {
    conn.topic_type = info->type;
  }
  conn.publishers = get_topic_publishers(topic);
  conn.subscribers = get_topic_subscribers(topic);
  return conn;
}

std::map<std::string, ComponentTopics> Ros2TopicDataProvider::build_component_topic_map() {
  std::map<std::string, ComponentTopics> component_map;
  std::map<std::string, std::vector<std::string>> all_topics;
  try {
    all_topics = exec_->node()->get_topic_names_and_types();
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_topic_names_and_types threw during shutdown: %s", ex.what());
    return component_map;
  }
  for (const auto & [topic_name, types] : all_topics) {
    (void)types;
    const auto build_fqn = [](const std::string & ns, const std::string & name) {
      std::string fqn;
      if (ns == "/" || ns.empty()) {
        fqn.reserve(1 + name.size());
        fqn += '/';
        fqn += name;
      } else {
        fqn.reserve(ns.size() + 1 + name.size());
        fqn += ns;
        fqn += '/';
        fqn += name;
      }
      return fqn;
    };
    try {
      for (const auto & pub_info : exec_->node()->get_publishers_info_by_topic(topic_name)) {
        component_map[build_fqn(pub_info.node_namespace(), pub_info.node_name())].publishes.push_back(topic_name);
      }
      for (const auto & sub_info : exec_->node()->get_subscriptions_info_by_topic(topic_name)) {
        component_map[build_fqn(sub_info.node_namespace(), sub_info.node_name())].subscribes.push_back(topic_name);
      }
    } catch (const std::runtime_error & ex) {
      RCLCPP_DEBUG(exec_->node()->get_logger(), "get_{publishers,subscriptions}_info_by_topic threw on '%s': %s",
                   topic_name.c_str(), ex.what());
      // Skip just this topic; do not truncate the component map on a per-topic
      // transient fault.
      continue;
    }
  }
  return component_map;
}

ComponentTopics Ros2TopicDataProvider::get_component_topics(const std::string & component_fqn) {
  auto map = build_component_topic_map();
  auto it = map.find(component_fqn);
  if (it != map.end()) {
    return it->second;
  }
  return ComponentTopics{};
}

bool Ros2TopicDataProvider::is_system_topic(const std::string & topic_name) {
  static const std::vector<std::string> system_topics = {"/parameter_events", "/rosout", "/clock"};
  return std::find(system_topics.begin(), system_topics.end(), topic_name) != system_topics.end();
}

TopicDiscoveryResult Ros2TopicDataProvider::discover_topics_by_namespace() {
  TopicDiscoveryResult result;
  std::map<std::string, std::vector<std::string>> all_topics;
  try {
    all_topics = exec_->node()->get_topic_names_and_types();
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_topic_names_and_types threw during shutdown: %s", ex.what());
    return result;
  }
  for (const auto & [topic_name, types] : all_topics) {
    (void)types;
    if (is_system_topic(topic_name)) {
      continue;
    }
    if (topic_name.length() > 1 && topic_name[0] == '/') {
      const std::size_t second_slash = topic_name.find('/', 1);
      if (second_slash != std::string::npos) {
        const std::string ns = topic_name.substr(1, second_slash - 1);
        if (!ns.empty()) {
          result.namespaces.insert(ns);
          std::string ns_prefix;
          ns_prefix.reserve(1 + ns.size());
          ns_prefix += '/';
          ns_prefix += ns;
          result.topics_by_ns[ns_prefix].publishes.push_back(topic_name);
        }
      }
    }
  }
  return result;
}

std::set<std::string> Ros2TopicDataProvider::discover_topic_namespaces() {
  return discover_topics_by_namespace().namespaces;
}

ComponentTopics Ros2TopicDataProvider::get_topics_for_namespace(const std::string & ns_prefix) {
  ComponentTopics topics;
  std::map<std::string, std::vector<std::string>> all_topics;
  try {
    all_topics = exec_->node()->get_topic_names_and_types();
  } catch (const std::runtime_error & ex) {
    RCLCPP_DEBUG(exec_->node()->get_logger(), "get_topic_names_and_types threw during shutdown: %s", ex.what());
    return topics;
  }
  for (const auto & [topic_name, types] : all_topics) {
    (void)types;
    if (is_system_topic(topic_name)) {
      continue;
    }
    if (topic_name.length() > ns_prefix.length() && topic_name.find(ns_prefix) == 0 &&
        topic_name[ns_prefix.length()] == '/') {
      topics.publishes.push_back(topic_name);
    }
  }
  return topics;
}

nlohmann::json Ros2TopicDataProvider::x_medkit_stats() const {
  const auto p = stats();
  nlohmann::json out;
  out["x-medkit-data-provider"] = {
      {"pool_size", p.pool_size},
      {"pool_cap", p.pool_cap},
      {"pool_hits", p.pool_hits},
      {"pool_misses", p.pool_misses},
      {"evictions_total", p.evictions_total},
      {"type_change_events", p.type_change_events},
      {"graph_events_received", p.graph_events_received},
      {"concurrent_cold_waits", p.concurrent_cold_waits},
      {"cold_wait_cap", p.cold_wait_cap},
      {"unsupported_type_count", p.unsupported_type_count},
  };
  if (exec_) {
    const auto e = exec_->stats();
    out["x-medkit-subscription-executor"] = {
        {"worker_alive", e.worker_alive},
        {"degraded", e.degraded},
        {"queue_depth", e.queue_depth},
        {"queue_max_depth_observed", e.queue_max_depth_observed},
        {"queue_dropped", e.queue_dropped},
        {"tasks_completed", e.tasks_completed},
        {"tasks_failed", e.tasks_failed},
        {"last_task_latency_us", e.last_task_latency_us},
        {"max_task_latency_us", e.max_task_latency_us},
        {"current_task_age_ms", e.current_task_age_ms},
        {"watchdog_trips", e.watchdog_trips},
        {"graph_events_received", e.graph_events_received},
    };
  }
  return out;
}

Ros2TopicDataProvider::PoolStats Ros2TopicDataProvider::stats() const {
  PoolStats s{};
  {
    std::lock_guard<std::mutex> lk(pool_mtx_);
    s.pool_size = pool_.size();
  }
  s.pool_cap = cfg_.max_pool_size;
  s.pool_hits = pool_hits_.load();
  s.pool_misses = pool_misses_.load();
  s.evictions_total = evictions_total_.load();
  s.type_change_events = type_change_events_.load();
  s.graph_events_received = graph_events_received_.load();
  s.concurrent_cold_waits = concurrent_cold_waits_.load();
  s.cold_wait_cap = cfg_.cold_wait_cap;
  {
    std::lock_guard<std::mutex> lk(unsupported_types_mtx_);
    s.unsupported_type_count = unsupported_types_.size();
  }
  return s;
}

}  // namespace ros2_medkit_gateway
