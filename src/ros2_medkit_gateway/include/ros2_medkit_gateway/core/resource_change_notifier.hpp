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
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <nlohmann/json.hpp>

#include "ros2_medkit_gateway/core/models/entity_types.hpp"

namespace ros2_medkit_gateway {

/// Type of resource change that occurred.
enum class ChangeType { CREATED, UPDATED, DELETED };

/// Describes a single resource change event.
struct ResourceChange {
  std::string collection;  ///< "faults", "updates", "data", "x-custom"
  /// The type of the entity the change is of. An id names an entity within
  /// its type only - an Area and a Function may share one - so a change names
  /// its entity by both. UNKNOWN for a change that names no entity type, such
  /// as an update's status by its update id, and for a change of several
  /// entities that share the id, as a filter without a type gets it.
  SovdEntityType entity_type{SovdEntityType::UNKNOWN};
  /// For a change of several entities that share the id (notify_shared_id()),
  /// the types of those entities. Empty for a change of one entity or none.
  std::vector<SovdEntityType> entity_types;
  std::string entity_id;      ///< "temp_sensor"; for "logs" the one owning app, or ""
  std::string resource_path;  ///< "fault_003" or "temperature"
  nlohmann::json value;       ///< The changed item (not full collection)
  ChangeType change_type;
  std::chrono::system_clock::time_point timestamp;
};

/// Filter for selecting which resource changes a subscriber cares about.
struct NotifierFilter {
  std::string collection;     ///< Optional - empty = all collections (catch-all)
  std::string entity_id;      ///< Optional - empty = all entities
  std::string resource_path;  ///< Optional - empty = all resources
  /// Optional - UNKNOWN = all types. Set, a change has to be of this type, or
  /// list it in `entity_types`: an `entity_id` names an entity within its type
  /// only.
  SovdEntityType entity_type{SovdEntityType::UNKNOWN};
};

using NotifierCallback = std::function<void(const ResourceChange &)>;
using NotifierSubscriptionId = uint64_t;

/// Central async notification hub for resource changes.
///
/// Producers (managers, plugins) call notify() to report resource changes.
/// Observers (TriggerManager) register callbacks with filters.
/// notify() is non-blocking - it pushes to an internal queue processed by a
/// dedicated worker thread.
class ResourceChangeNotifier {
 public:
  using ErrorLoggerFn = std::function<void(const std::string &)>;

  explicit ResourceChangeNotifier(ErrorLoggerFn error_logger = {});
  ~ResourceChangeNotifier();

  // Non-copyable, non-movable
  ResourceChangeNotifier(const ResourceChangeNotifier &) = delete;
  ResourceChangeNotifier & operator=(const ResourceChangeNotifier &) = delete;
  ResourceChangeNotifier(ResourceChangeNotifier &&) = delete;
  ResourceChangeNotifier & operator=(ResourceChangeNotifier &&) = delete;

  /// Register a callback to be invoked when a matching resource change occurs.
  /// @param filter Determines which changes trigger the callback
  /// @param callback Function called with the ResourceChange details
  /// @return A unique subscription ID for later unsubscription
  NotifierSubscriptionId subscribe(NotifierFilter filter, NotifierCallback callback);

  /// Remove a subscription by ID. No-op if ID not found.
  /// From another thread: returns once the callback is not running, and the callback is never called again.
  /// From inside a notifier callback: returns at once, the current invocation continues, and the callback is not
  /// called again after it returns. The caller must not hold a lock that the callback takes.
  void unsubscribe(NotifierSubscriptionId id);

  /// Report a resource change of the entity of `entity_type` and `entity_id`
  /// (see ResourceChange::entity_type). Non-blocking - pushes to async work
  /// queue. After shutdown(), this is a no-op.
  void notify(const std::string & collection, SovdEntityType entity_type, const std::string & entity_id,
              const std::string & resource_path, const nlohmann::json & value,
              ChangeType change_type = ChangeType::UPDATED);

  /// notify() for every subscription except `skipped`. 0 skips none.
  void notify_except(NotifierSubscriptionId skipped, const std::string & collection, SovdEntityType entity_type,
                     const std::string & entity_id, const std::string & resource_path, const nlohmann::json & value,
                     ChangeType change_type = ChangeType::UPDATED);

  /// Report one change of the entities of `entity_types` that share `entity_id`,
  /// such as a fault reported under a bare id. A subscriber whose filter names
  /// one of those types gets it once, as a change of that type. A subscriber
  /// whose filter names no type gets it once: as a change of the one type, or,
  /// for several, as a change of UNKNOWN that lists them in `entity_types`.
  /// With no type it is notify() with UNKNOWN. Non-blocking, as notify().
  void notify_shared_id(const std::string & collection, std::vector<SovdEntityType> entity_types,
                        const std::string & entity_id, const std::string & resource_path, const nlohmann::json & value,
                        ChangeType change_type = ChangeType::UPDATED);

  /// Shut down the worker thread. After this, notify() is a no-op.
  /// Safe to call multiple times.
  void shutdown();

  /// Default maximum number of pending notifications in the queue.
  static constexpr size_t kDefaultMaxQueueSize = 10000;

  /// Set the maximum queue size. When exceeded, the oldest entries are dropped.
  /// Must be called before concurrent use (typically from GatewayNode init).
  void set_max_queue_size(size_t max_size);

  /// Most changes that can wait for dispatch at once: the worker takes the
  /// whole queue as one batch, and the queue refills while it dispatches.
  size_t max_in_flight() const;

 private:
  struct SubscriptionEntry {
    NotifierFilter filter;
    NotifierCallback callback;
  };

  struct QueuedChange {
    ResourceChange change;
    NotifierSubscriptionId skipped{0};  ///< Subscription not called; 0 = none.
  };

  /// The entity type `change` reaches a subscriber of `filter` as, or nullopt when it does not match.
  static std::optional<SovdEntityType> delivered_type(const NotifierFilter & filter, const ResourceChange & change);

  /// Holds active_notify_count_ for one notify() or notify_shared_id() call,
  /// so shutdown() waits for the call to finish.
  class NotifyGuard;

  /// Queues `change` for the worker. The caller holds a NotifyGuard and saw
  /// the notifier not shut down.
  /// `skipped` is the subscription not called (0 = none).
  void push(ResourceChange change, NotifierSubscriptionId skipped = 0);

  /// Worker thread loop - processes queued changes.
  void worker_loop();

  /// Calls the callback of `id` with `change` unless it was unsubscribed.
  void deliver(NotifierSubscriptionId id, const ResourceChange & change);

  // Subscription storage (separate mutex to avoid contention with queue)
  std::mutex sub_mutex_;
  std::unordered_map<NotifierSubscriptionId, std::shared_ptr<const SubscriptionEntry>> subscriptions_;
  std::atomic<uint64_t> next_id_{1};
  /// The subscription whose callback the worker runs, empty when none. Guarded by sub_mutex_.
  std::optional<NotifierSubscriptionId> running_id_;
  /// Signalled when running_id_ clears.
  std::condition_variable running_cv_;

  // Async work queue
  mutable std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<QueuedChange> queue_;
  size_t max_queue_size_{kDefaultMaxQueueSize};
  size_t overflow_drop_count_{0};  ///< Accumulated drops since last overflow log

  // Optional error logger - must be declared before worker_thread_ so it is
  // initialized before the worker thread starts (C++ initializes members in
  // declaration order, not initializer-list order).
  ErrorLoggerFn error_logger_;

  // Worker thread lifecycle
  /// Set by the worker on start. Declared before worker_thread_ so its initialisation does not overwrite the value.
  std::atomic<std::thread::id> worker_id_{std::thread::id{}};
  std::atomic<bool> shutdown_flag_{false};
  std::atomic<int> active_notify_count_{0};
  std::mutex drain_mutex_;
  std::condition_variable drain_cv_;
  std::thread worker_thread_;
};

}  // namespace ros2_medkit_gateway
