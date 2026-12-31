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

#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace ros2_medkit_gateway {

ResourceChangeNotifier::ResourceChangeNotifier(ErrorLoggerFn error_logger)
  : error_logger_(std::move(error_logger)), worker_thread_(&ResourceChangeNotifier::worker_loop, this) {
}

ResourceChangeNotifier::~ResourceChangeNotifier() {
  shutdown();
}

NotifierSubscriptionId ResourceChangeNotifier::subscribe(NotifierFilter filter, NotifierCallback callback) {
  auto entry = std::make_shared<const SubscriptionEntry>(SubscriptionEntry{std::move(filter), std::move(callback)});
  std::lock_guard<std::mutex> lock(sub_mutex_);
  auto id = next_id_.fetch_add(1);
  subscriptions_.emplace(id, std::move(entry));
  return id;
}

void ResourceChangeNotifier::unsubscribe(NotifierSubscriptionId id) {
  // Declared before the lock, so it is released after it: the callback's captures may unsubscribe too.
  std::shared_ptr<const SubscriptionEntry> removed;
  std::unique_lock<std::mutex> lock(sub_mutex_);
  auto it = subscriptions_.find(id);
  if (it != subscriptions_.end()) {
    removed = std::move(it->second);
    subscriptions_.erase(it);
  }
  // On the worker the only call in progress is the caller's own, and waiting for it would deadlock.
  if (std::this_thread::get_id() != worker_id_.load()) {
    running_cv_.wait(lock, [this, id]() {
      return running_id_ != id;
    });
  }
}

class ResourceChangeNotifier::NotifyGuard {
 public:
  explicit NotifyGuard(ResourceChangeNotifier & self) : self_(self) {
    self_.active_notify_count_.fetch_add(1);
  }
  ~NotifyGuard() {
    if (self_.active_notify_count_.fetch_sub(1) == 1) {
      std::lock_guard<std::mutex> lk(self_.drain_mutex_);
      self_.drain_cv_.notify_one();
    }
  }
  NotifyGuard(const NotifyGuard &) = delete;
  NotifyGuard & operator=(const NotifyGuard &) = delete;
  NotifyGuard(NotifyGuard &&) = delete;
  NotifyGuard & operator=(NotifyGuard &&) = delete;

 private:
  ResourceChangeNotifier & self_;
};

void ResourceChangeNotifier::notify(const std::string & collection, SovdEntityType entity_type,
                                    const std::string & entity_id, const std::string & resource_path,
                                    const nlohmann::json & value, ChangeType change_type) {
  notify_except(0, collection, entity_type, entity_id, resource_path, value, change_type);
}

void ResourceChangeNotifier::notify_except(NotifierSubscriptionId skipped, const std::string & collection,
                                           SovdEntityType entity_type, const std::string & entity_id,
                                           const std::string & resource_path, const nlohmann::json & value,
                                           ChangeType change_type) {
  // Prevent destruction while we're inside this function. The counter is
  // incremented BEFORE checking the shutdown flag (both seq_cst) so that
  // shutdown() is guaranteed to see the increment and wait for us to finish.
  NotifyGuard guard{*this};
  if (shutdown_flag_.load()) {
    return;
  }

  ResourceChange change;
  change.collection = collection;
  change.entity_type = entity_type;
  change.entity_id = entity_id;
  change.resource_path = resource_path;
  change.value = value;
  change.change_type = change_type;
  push(std::move(change), skipped);
}

void ResourceChangeNotifier::notify_shared_id(const std::string & collection, std::vector<SovdEntityType> entity_types,
                                              const std::string & entity_id, const std::string & resource_path,
                                              const nlohmann::json & value, ChangeType change_type) {
  // Counted before the shutdown check, as in notify().
  NotifyGuard guard{*this};
  if (shutdown_flag_.load()) {
    return;
  }

  ResourceChange change;
  change.collection = collection;
  change.entity_id = entity_id;
  change.resource_path = resource_path;
  change.value = value;
  change.change_type = change_type;
  if (entity_types.size() == 1) {
    change.entity_type = entity_types.front();
  } else if (entity_types.size() > 1) {
    change.entity_types = std::move(entity_types);
  }
  push(std::move(change));
}

void ResourceChangeNotifier::push(ResourceChange change, NotifierSubscriptionId skipped) {
  change.timestamp = std::chrono::system_clock::now();

  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    queue_.push_back(QueuedChange{std::move(change), skipped});

    // Enforce bounded queue: drop oldest entries when limit is exceeded.
    // Log only once per overflow batch to avoid log flooding.
    if (queue_.size() > max_queue_size_) {
      size_t drop_count = 0;
      while (queue_.size() > max_queue_size_) {
        queue_.pop_front();
        ++drop_count;
      }
      overflow_drop_count_ += drop_count;
      if (error_logger_) {
        error_logger_("ResourceChangeNotifier: queue overflow - dropped " + std::to_string(drop_count) +
                      " notification(s) (total dropped: " + std::to_string(overflow_drop_count_) + ")");
      }
    }
  }
  queue_cv_.notify_one();
}

void ResourceChangeNotifier::shutdown() {
  bool expected = false;
  if (!shutdown_flag_.compare_exchange_strong(expected, true)) {
    return;  // Already shut down
  }

  // Wait for in-flight notify() calls to finish. Uses a CV (not a spin loop)
  // so TSan can reason about the synchronization correctly.
  {
    std::unique_lock<std::mutex> lock(drain_mutex_);
    drain_cv_.wait(lock, [this]() {
      return active_notify_count_.load() == 0;
    });
  }

  // Synchronize with worker_loop()'s predicate check. Without this, the flag
  // store above can land between the worker's predicate evaluation and its
  // wait() call, losing the subsequent notify_one(). Acquiring queue_mutex_
  // here guarantees the worker is either still outside the critical section
  // (will observe the new flag) or already enqueued on queue_cv_ (notify will
  // wake it).
  { std::lock_guard<std::mutex> sync(queue_mutex_); }
  queue_cv_.notify_one();
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }
}

std::optional<SovdEntityType> ResourceChangeNotifier::delivered_type(const NotifierFilter & filter,
                                                                     const ResourceChange & change) {
  // Empty collection = match all; non-empty = exact match
  if (!filter.collection.empty() && filter.collection != change.collection) {
    return std::nullopt;
  }
  // Empty entity_id = match all; non-empty = exact match
  if (!filter.entity_id.empty() && filter.entity_id != change.entity_id) {
    return std::nullopt;
  }
  // Empty resource_path = match all; non-empty = exact match
  if (!filter.resource_path.empty() && filter.resource_path != change.resource_path) {
    return std::nullopt;
  }
  // UNKNOWN entity_type = match all, as the change is; set = exact match, or one of the types of a change of
  // several entities, which the filter gets as a change of its type.
  if (filter.entity_type == SovdEntityType::UNKNOWN || filter.entity_type == change.entity_type) {
    return change.entity_type;
  }
  if (std::find(change.entity_types.begin(), change.entity_types.end(), filter.entity_type) !=
      change.entity_types.end()) {
    return filter.entity_type;
  }
  return std::nullopt;
}

void ResourceChangeNotifier::worker_loop() {
  worker_id_.store(std::this_thread::get_id());
  std::vector<std::pair<NotifierSubscriptionId, SovdEntityType>> targets;
  while (true) {
    std::vector<QueuedChange> batch;

    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait(lock, [this]() {
        return !queue_.empty() || shutdown_flag_.load();
      });

      if (shutdown_flag_.load() && queue_.empty()) {
        return;
      }

      // Drain the queue
      batch.assign(std::make_move_iterator(queue_.begin()), std::make_move_iterator(queue_.end()));
      queue_.clear();
    }

    for (const auto & queued : batch) {
      const auto & change = queued.change;
      targets.clear();
      {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        for (const auto & [id, entry] : subscriptions_) {
          if (id == queued.skipped) {
            continue;
          }
          if (auto type = delivered_type(entry->filter, change)) {
            targets.emplace_back(id, *type);
          }
        }
      }
      for (const auto & [id, type] : targets) {
        if (type == change.entity_type) {
          deliver(id, change);
          continue;
        }
        ResourceChange typed = change;
        typed.entity_type = type;
        deliver(id, typed);
      }
    }
  }
}

void ResourceChangeNotifier::deliver(NotifierSubscriptionId id, const ResourceChange & change) {
  std::shared_ptr<const SubscriptionEntry> entry;
  {
    std::lock_guard<std::mutex> lock(sub_mutex_);
    auto it = subscriptions_.find(id);
    if (it == subscriptions_.end()) {
      return;  // Unsubscribed after the targets were collected.
    }
    entry = it->second;
    running_id_ = id;
  }
  try {
    entry->callback(change);
  } catch (const std::exception & e) {
    if (error_logger_) {
      error_logger_(std::string("Exception in subscriber callback: ") + e.what());
    }
  } catch (...) {
    if (error_logger_) {
      error_logger_("Unknown exception in subscriber callback");
    }
  }
  // Dropped before running_id_ clears, so an unsubscribe waiting on another thread drops the last reference.
  entry.reset();
  {
    std::lock_guard<std::mutex> lock(sub_mutex_);
    running_id_.reset();
  }
  running_cv_.notify_all();
}

void ResourceChangeNotifier::set_max_queue_size(size_t max_size) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  max_queue_size_ = max_size;
}

size_t ResourceChangeNotifier::max_in_flight() const {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  return 2 * max_queue_size_;
}

}  // namespace ros2_medkit_gateway
