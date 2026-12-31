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
#include <functional>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialized_message.hpp>
#include <tl/expected.hpp>

#include "ros2_medkit_gateway/core/callback_activity.hpp"
#include "ros2_medkit_gateway/ros2_common/ros2_subscription_slot.hpp"
#include "ros2_medkit_serialization/json_serializer.hpp"

namespace ros2_medkit_gateway {

/**
 * @brief rclcpp-coupled topic subscription executor for the trigger subsystem.
 *
 * Each trigger that observes a "data" resource registers exactly one
 * subscription here, identified by a caller-provided handle key. The
 * subscriber owns a subscription slot on the shared subscription executor,
 * performs the CDR -> JSON
 * deserialization, and delivers each sample to the handle's callback. When
 * the topic's type cannot be resolved at subscribe time (publisher not yet
 * up), the entry is queued as "pending" and retried every 5 seconds. Pending
 * entries time out after 60 seconds.
 *
 * Threading: subscribe()/unsubscribe()/shutdown() are mutex-guarded.
 * Every subscription is created, destroyed, AND dispatched on the single
 * worker thread of the shared Ros2SubscriptionExecutor (via
 * Ros2SubscriptionSlot). Because create, destroy, and callback dispatch all
 * run on the same worker, a destroy can never race an in-flight callback, and
 * executor teardown drains any queued callback before the subscriber's state
 * (serializer, captured strings) is torn down. This closes the shutdown data
 * race in issue #548, where subscriptions created directly on the main node
 * were dispatched by the multi-threaded main executor and could fire on a
 * partially destroyed subscriber.
 *
 * @warning Ros2SubscriptionSlot creation and destruction post a task to the
 * executor worker and block until it runs (run_sync). The per-handle callback
 * acquires mutex_. Therefore slot create/destroy must NEVER happen while
 * holding mutex_: the worker could be inside a callback blocked on mutex_ while
 * the caller waits for that same worker, deadlocking. All map bookkeeping
 * happens under mutex_; all slot create/destroy happens strictly outside it.
 *
 * The lifetime of an individual subscription is tied to the corresponding
 * handle key: unsubscribe(handle_key) atomically removes both the user
 * callback and the subscription slot from the map, so any in-flight dispatch
 * sees the empty map and short-circuits; the slot is then destroyed outside
 * the lock, draining the worker.
 *
 * The retry callback (set via set_retry_callback) is fired on every retry
 * tick. The trigger manager wires this to retry_unresolved_triggers() so
 * that triggers whose resource_path was not yet resolvable to a topic at
 * creation time get a chance to convert into a real subscription.
 */
class TriggerTopicSubscriber {
 public:
  /// Callback delivering one deserialized sample as JSON. Invoked on the
  /// rclcpp executor thread.
  using SampleCallback = std::function<void(const nlohmann::json & sample)>;

  /// Default interval between retry attempts for pending subscriptions.
  static constexpr std::chrono::milliseconds kDefaultRetryInterval{5000};
  /// Default time a pending subscription waits for its topic type before giving up.
  static constexpr std::chrono::seconds kDefaultPendingTimeout{60};

  /**
   * @brief Construct the subscriber.
   * @param node Non-owning ROS node used to create rclcpp::GenericSubscription
   *             and the retry wall timer.
   * @param retry_interval Period of the retry timer that resolves pending
   *             subscriptions and unresolved data triggers
   *             (``triggers.topic_retry_interval_ms``). Must be positive.
   * @param pending_timeout How long a pending subscription waits for its
   *             topic type before it is dropped with an error
   *             (``triggers.topic_resolve_timeout_sec``). Must be positive.
   * @param activity Where the retry timer marks itself as running, so a stalled
   *             shutdown can name it. Optional; must outlive this object.
   */
  explicit TriggerTopicSubscriber(rclcpp::Node * node, std::chrono::milliseconds retry_interval = kDefaultRetryInterval,
                                  std::chrono::seconds pending_timeout = kDefaultPendingTimeout,
                                  CallbackActivity * activity = nullptr);

  ~TriggerTopicSubscriber();

  TriggerTopicSubscriber(const TriggerTopicSubscriber &) = delete;
  TriggerTopicSubscriber & operator=(const TriggerTopicSubscriber &) = delete;
  TriggerTopicSubscriber(TriggerTopicSubscriber &&) = delete;
  TriggerTopicSubscriber & operator=(TriggerTopicSubscriber &&) = delete;

  /**
   * @brief Wire the shared subscription executor used to create, destroy, and
   *        dispatch every per-handle subscription.
   *
   * Non-owning: the executor must outlive every subscription (the gateway calls
   * shutdown() before destroying it). Wired exactly once, on the main thread,
   * after construction; the value is read on httplib threads without the lock,
   * so it is stored atomically. It is enforced set-once: a null argument, or a
   * re-set to a different executor, is ignored with a warning (existing slots
   * hold the wired executor and would be orphaned by a swap). Until it is
   * wired, subscribe() queues the handle as pending; the retry timer, which
   * only fires once the executor is spinning (after wiring), creates the
   * subscription on its first tick, so no subscription is ever created on a
   * racy path.
   *
   * @param exec Shared subscription executor. Null or a later different value
   *             is ignored.
   */
  void set_subscription_executor(ros2_common::Ros2SubscriptionExecutor * exec);

  /**
   * @brief Subscribe to a topic under a unique handle key.
   *
   * Each call yields one subscription slot dedicated to the
   * caller's handle. If @p msg_type is empty the type is resolved from the
   * ROS graph; if no publisher is yet advertising the topic, the entry is
   * queued for retry.
   *
   * Idempotent: a second call with an already-registered key replaces both
   * the type and the callback for that key.
   *
   * @param topic_name Fully qualified ROS 2 topic name (e.g. "/sensor/temp").
   * @param msg_type   Fully qualified message type, or empty for auto-resolve.
   * @param handle_key Caller-allocated unique key. The transport adapter uses
   *                   this to disambiguate per-trigger subscriptions.
   * @param callback   Invoked for every successfully deserialized sample.
   */
  void subscribe(const std::string & topic_name, const std::string & msg_type, const std::string & handle_key,
                 SampleCallback callback);

  /// Drop the subscription for @p handle_key. Both the user callback and the
  /// subscription slot are released; in-flight dispatch is
  /// guaranteed not to fire after this returns.
  void unsubscribe(const std::string & handle_key);

  /// Shut down all subscriptions. Idempotent.
  void shutdown();

  /// Callback invoked on every retry tick (alongside pending-subscription
  /// resolution). The trigger manager wires this to retry_unresolved_triggers().
  using RetryCallback = std::function<void()>;
  void set_retry_callback(RetryCallback cb);

 private:
  /// Test-only access to private state and the retry hook.
  friend struct TriggerTopicSubscriberTestAccess;

  /// rclcpp generic-subscription callback delivering one serialized sample.
  using MessageCallback = std::function<void(std::shared_ptr<const rclcpp::SerializedMessage>)>;

  /// Per-handle live subscription state. The slot creates its subscription on
  /// the shared executor worker and destroys it there when reset.
  struct LiveEntry {
    std::unique_ptr<ros2_common::Ros2SubscriptionSlot> slot;
    std::string topic_name;
    std::string msg_type;
    SampleCallback callback;
  };

  /// Per-handle pending entry awaiting topic-type resolution or, before the
  /// subscription executor is wired at startup, the executor itself.
  struct PendingEntry {
    std::string topic_name;
    /// Caller-provided type, or empty to auto-resolve from the ROS graph on retry.
    std::string msg_type;
    SampleCallback callback;
    std::chrono::steady_clock::time_point created_at;
  };

  /// Build the rclcpp callback that deserializes a sample and dispatches it to
  /// the handle's user callback (looked up under mutex_). Pure builder - no
  /// locking, safe to call outside mutex_.
  MessageCallback make_message_callback(const std::string & handle_key, const std::string & topic_name,
                                        const std::string & msg_type);

  /// Create a subscription slot for @p handle_key on the shared executor.
  /// MUST be called WITHOUT holding mutex_ (create_generic posts to the worker
  /// via run_sync). Returns the slot or an error string; the caller inserts it
  /// into live_ under the lock with a fresh world-state re-check.
  tl::expected<std::unique_ptr<ros2_common::Ros2SubscriptionSlot>, std::string>
  create_slot_unlocked(const std::string & handle_key, const std::string & topic_name, const std::string & msg_type);

  /// Resolve a topic's message type from the ROS graph (read-only query; does
  /// not require mutex_). Returns empty when no publisher advertises the topic.
  std::string resolve_topic_type(const std::string & topic_name) const;

  /// Retry callback for pending subscriptions. Called by retry_timer_.
  void retry_pending_subscriptions();

  /// True when a "failed to create subscription" error for @p topic_name may be
  /// logged now: at most one line per topic per 5 s, timed on the steady clock
  /// (the node clock stays at 0 under use_sim_time with no /clock). Keyed by
  /// topic, not handle: the transport gives a new handle on every retry tick.
  /// A trigger deleted and created again on the same topic within 5 s logs its
  /// first failure only after the window ends. Takes mutex_.
  bool should_log_create_failure(const std::string & topic_name);

  rclcpp::Node * node_;
  /// Time a pending subscription waits for its topic type before giving up.
  std::chrono::seconds pending_timeout_;
  // Non-owning shared subscription executor. All slot create/destroy/dispatch
  // is serialized on its single worker thread. Must outlive every slot.
  // Atomic because it is set once on the main thread (after construction) while
  // the REST server - started in the GatewayNode constructor - can already be
  // running subscribe() on an httplib thread; the reads below are deliberately
  // outside mutex_, so acquire/release is the right tool, not the lock.
  std::atomic<ros2_common::Ros2SubscriptionExecutor *> sub_exec_{nullptr};
  std::shared_ptr<ros2_medkit_serialization::JsonSerializer> serializer_;
  std::mutex mutex_;
  std::unordered_map<std::string, LiveEntry> live_;
  std::unordered_map<std::string, PendingEntry> pending_;
  /// Steady time of the last create-failure error per topic (guarded by
  /// mutex_). Expired entries are swept at most once per log period, so the
  /// map holds only topics that failed in the last 10 s at most.
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> last_create_failure_log_;
  std::chrono::steady_clock::time_point last_create_failure_sweep_{};
  CallbackActivity * activity_;
  rclcpp::TimerBase::SharedPtr retry_timer_;
  RetryCallback retry_callback_;
  std::atomic<bool> shutdown_flag_{false};
};

}  // namespace ros2_medkit_gateway
