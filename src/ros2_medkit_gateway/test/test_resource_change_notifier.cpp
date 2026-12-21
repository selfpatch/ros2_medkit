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

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "ros2_medkit_gateway/core/resource_change_notifier.hpp"

using namespace ros2_medkit_gateway;

namespace {

// A one-shot gate. wait_for() returns true once open() was called.
class Latch {
 public:
  void open() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      open_ = true;
    }
    cv_.notify_all();
  }
  bool wait_for(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [this] {
      return open_;
    });
  }

 private:
  std::mutex mutex_;
  std::condition_variable cv_;
  bool open_{false};
};

constexpr std::chrono::milliseconds kWait{5000};

}  // namespace

// In every test below, ResourceChangeNotifier is declared AFTER all shared
// state (promises, atomics, futures) that callbacks capture by reference.
// C++ destroys locals in reverse declaration order, so the notifier (and its
// worker thread via shutdown + join) is destroyed FIRST - guaranteeing the
// worker has exited before any captured variable is destroyed.  Without this,
// a timeout on wait_for() causes the test to return and destroy the promise
// while the worker thread is still calling set_value() - undefined behavior
// that manifests as a hang on CI (see #344).

// --- Subscribe + Notify ---

// @verifies REQ_INTEROP_097
TEST(ResourceChangeNotifier, SubscribeAndNotify) {
  std::promise<ResourceChange> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"faults", "", ""}, [&promise](const ResourceChange & change) {
    promise.set_value(change);
  });

  nlohmann::json value = {{"severity", "high"}};
  notifier.notify("faults", SovdEntityType::APP, "temp_sensor", "fault_003", value, ChangeType::CREATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);

  auto result = future.get();
  EXPECT_EQ(result.collection, "faults");
  EXPECT_EQ(result.entity_id, "temp_sensor");
  EXPECT_EQ(result.resource_path, "fault_003");
  EXPECT_EQ(result.value, value);
  EXPECT_EQ(result.change_type, ChangeType::CREATED);
}

// --- Filter by collection ---

TEST(ResourceChangeNotifier, FilterByCollection) {
  std::promise<ResourceChange> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  // Subscribe to "data" collection only
  notifier.subscribe({"data", "", ""}, [&promise](const ResourceChange & change) {
    promise.set_value(change);
  });

  // Notify on "faults" - should NOT trigger callback
  notifier.notify("faults", SovdEntityType::APP, "sensor", "f1", {{"x", 1}}, ChangeType::CREATED);

  // Notify on "data" - should trigger callback
  nlohmann::json data_value = {{"temperature", 42.5}};
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", data_value, ChangeType::UPDATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);

  auto result = future.get();
  EXPECT_EQ(result.collection, "data");
  EXPECT_EQ(result.resource_path, "temp");
}

// --- Filter by entity_id: empty = all entities ---

TEST(ResourceChangeNotifier, EmptyEntityIdMatchesAll) {
  std::atomic<int> call_count{0};
  std::promise<void> done;
  auto future = done.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "", ""}, [&](const ResourceChange & /*change*/) {
    if (call_count.fetch_add(1) + 1 == 2) {
      done.set_value();
    }
  });

  notifier.notify("data", SovdEntityType::APP, "sensor_a", "temp", {}, ChangeType::UPDATED);
  notifier.notify("data", SovdEntityType::APP, "sensor_b", "temp", {}, ChangeType::UPDATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_EQ(call_count.load(), 2);
}

// --- Filter by entity_id: specific = only that entity ---

TEST(ResourceChangeNotifier, SpecificEntityIdFilters) {
  std::promise<ResourceChange> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "sensor_b", ""}, [&promise](const ResourceChange & change) {
    promise.set_value(change);
  });

  // Should NOT match - different entity
  notifier.notify("data", SovdEntityType::APP, "sensor_a", "temp", {{"v", 1}}, ChangeType::UPDATED);

  // Should match
  nlohmann::json expected_val = {{"v", 2}};
  notifier.notify("data", SovdEntityType::APP, "sensor_b", "temp", expected_val, ChangeType::UPDATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);

  auto result = future.get();
  EXPECT_EQ(result.entity_id, "sensor_b");
  EXPECT_EQ(result.value, expected_val);
}

// --- Filter by entity_type: an id held by two types ---

// An App and a Component share the id "x": a filter set to the App receives the
// App's change and not the Component's.
TEST(ResourceChangeNotifier, EntityTypeFilterSelectsOneOfTwoEntitiesSharingAnId) {
  std::promise<ResourceChange> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "x", "", SovdEntityType::APP}, [&promise](const ResourceChange & change) {
    promise.set_value(change);
  });

  // Should NOT match - same id, other type
  notifier.notify("data", SovdEntityType::COMPONENT, "x", "temp", {{"v", 1}}, ChangeType::UPDATED);

  // Should match
  nlohmann::json expected_val = {{"v", 2}};
  notifier.notify("data", SovdEntityType::APP, "x", "temp", expected_val, ChangeType::UPDATED);

  ASSERT_EQ(future.wait_for(std::chrono::seconds(2)), std::future_status::ready);
  auto result = future.get();
  EXPECT_EQ(result.entity_type, SovdEntityType::APP);
  EXPECT_EQ(result.value, expected_val);
}

// --- Filter by resource_path: empty = all resources ---

TEST(ResourceChangeNotifier, EmptyResourcePathMatchesAll) {
  std::atomic<int> call_count{0};
  std::promise<void> done;
  auto future = done.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "sensor", ""}, [&](const ResourceChange & /*change*/) {
    if (call_count.fetch_add(1) + 1 == 2) {
      done.set_value();
    }
  });

  notifier.notify("data", SovdEntityType::APP, "sensor", "temperature", {}, ChangeType::UPDATED);
  notifier.notify("data", SovdEntityType::APP, "sensor", "humidity", {}, ChangeType::UPDATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_EQ(call_count.load(), 2);
}

// --- Filter by resource_path: specific = only that resource ---

TEST(ResourceChangeNotifier, SpecificResourcePathFilters) {
  std::promise<ResourceChange> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "sensor", "humidity"}, [&promise](const ResourceChange & change) {
    promise.set_value(change);
  });

  // Should NOT match - different resource_path
  notifier.notify("data", SovdEntityType::APP, "sensor", "temperature", {{"v", 1}}, ChangeType::UPDATED);

  // Should match
  nlohmann::json expected_val = {{"v", 2}};
  notifier.notify("data", SovdEntityType::APP, "sensor", "humidity", expected_val, ChangeType::UPDATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);

  auto result = future.get();
  EXPECT_EQ(result.resource_path, "humidity");
  EXPECT_EQ(result.value, expected_val);
}

// --- Unsubscribe ---

TEST(ResourceChangeNotifier, Unsubscribe) {
  std::atomic<int> call_count{0};

  ResourceChangeNotifier notifier;

  auto id = notifier.subscribe({"data", "", ""}, [&](const ResourceChange & /*change*/) {
    call_count.fetch_add(1);
  });

  // First notify - should trigger
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ChangeType::UPDATED);

  // Wait a bit for async delivery
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(call_count.load(), 1);

  // Unsubscribe
  notifier.unsubscribe(id);

  // Second notify - should NOT trigger
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ChangeType::UPDATED);

  // Wait to confirm no additional callback
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(call_count.load(), 1);
}

// --- Async dispatch: notify() returns quickly even with slow callback ---

// @verifies REQ_INTEROP_097
TEST(ResourceChangeNotifier, AsyncDispatchNonBlocking) {
  std::promise<void> callback_started;
  auto started_future = callback_started.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "", ""}, [&](const ResourceChange & /*change*/) {
    callback_started.set_value();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  });

  auto start = std::chrono::steady_clock::now();
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ChangeType::UPDATED);
  auto elapsed = std::chrono::steady_clock::now() - start;

  // notify() should return almost immediately (well under 10ms)
  EXPECT_LT(std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count(), 10);

  // Wait for the callback to actually start (proves it runs asynchronously)
  auto status = started_future.wait_for(std::chrono::seconds(2));
  EXPECT_EQ(status, std::future_status::ready);
}

// --- Multiple subscribers ---

TEST(ResourceChangeNotifier, MultipleSubscribersAllCalled) {
  std::atomic<int> count_a{0};
  std::atomic<int> count_b{0};
  std::atomic<int> total{0};
  std::promise<void> done;
  auto future = done.get_future();

  ResourceChangeNotifier notifier;

  auto check_done = [&]() {
    if (total.fetch_add(1) + 1 == 2) {
      done.set_value();
    }
  };

  notifier.subscribe({"faults", "", ""}, [&](const ResourceChange & /*change*/) {
    count_a.fetch_add(1);
    check_done();
  });

  notifier.subscribe({"faults", "", ""}, [&](const ResourceChange & /*change*/) {
    count_b.fetch_add(1);
    check_done();
  });

  notifier.notify("faults", SovdEntityType::APP, "sensor", "f1", {}, ChangeType::CREATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_EQ(count_a.load(), 1);
  EXPECT_EQ(count_b.load(), 1);
}

// --- Exception in callback: other subscribers still called ---

TEST(ResourceChangeNotifier, ExceptionInCallbackDoesNotBlockOthers) {
  std::promise<ResourceChange> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  // First subscriber throws
  notifier.subscribe({"data", "", ""}, [](const ResourceChange & /*change*/) {
    throw std::runtime_error("callback exploded");
  });

  // Second subscriber should still be called
  notifier.subscribe({"data", "", ""}, [&promise](const ResourceChange & change) {
    promise.set_value(change);
  });

  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {{"v", 42}}, ChangeType::UPDATED);

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);

  auto result = future.get();
  EXPECT_EQ(result.entity_id, "sensor");
}

// --- ChangeType propagation ---

TEST(ResourceChangeNotifier, ChangeTypePropagation) {
  for (auto ct : {ChangeType::CREATED, ChangeType::UPDATED, ChangeType::DELETED}) {
    std::promise<ChangeType> promise;
    auto future = promise.get_future();

    // Notifier declared after promise - destroyed first, guaranteeing the
    // worker thread has exited before the promise goes out of scope.
    ResourceChangeNotifier notifier;

    notifier.subscribe({"data", "", ""}, [&promise](const ResourceChange & change) {
      promise.set_value(change.change_type);
    });

    notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ct);

    auto status = future.wait_for(std::chrono::seconds(2));
    ASSERT_EQ(status, std::future_status::ready);
    EXPECT_EQ(future.get(), ct);
  }
}

// --- Timestamp set correctly ---

TEST(ResourceChangeNotifier, TimestampWithinTolerance) {
  std::promise<std::chrono::system_clock::time_point> promise;
  auto future = promise.get_future();

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "", ""}, [&promise](const ResourceChange & change) {
    promise.set_value(change.timestamp);
  });

  auto before = std::chrono::system_clock::now();
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ChangeType::UPDATED);
  auto after = std::chrono::system_clock::now();

  auto status = future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(status, std::future_status::ready);

  auto ts = future.get();
  EXPECT_GE(ts, before);
  EXPECT_LE(ts, after + std::chrono::milliseconds(10));
}

// --- Notify after shutdown is a no-op ---

TEST(ResourceChangeNotifier, NotifyAfterShutdownIsNoop) {
  std::atomic<int> call_count{0};

  ResourceChangeNotifier notifier;

  notifier.subscribe({"data", "", ""}, [&](const ResourceChange & /*change*/) {
    call_count.fetch_add(1);
  });

  notifier.shutdown();

  // Should be a no-op
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ChangeType::UPDATED);

  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(call_count.load(), 0);
}

// --- Double shutdown is safe ---

TEST(ResourceChangeNotifier, DoubleShutdownIsSafe) {
  ResourceChangeNotifier notifier;
  notifier.shutdown();
  EXPECT_NO_THROW(notifier.shutdown());
}

// --- Unsubscribe with invalid ID is safe ---

TEST(ResourceChangeNotifier, UnsubscribeInvalidIdIsSafe) {
  ResourceChangeNotifier notifier;
  EXPECT_NO_THROW(notifier.unsubscribe(999));
}

namespace {

/// Releases a blocked worker on every exit path. A failed assert otherwise
/// leaves the worker waiting, and ~ResourceChangeNotifier joins it forever.
class BlockerRelease {
 public:
  explicit BlockerRelease(std::promise<void> & unblock) : unblock_(&unblock) {
  }
  ~BlockerRelease() {
    release();
  }
  BlockerRelease(const BlockerRelease &) = delete;
  BlockerRelease & operator=(const BlockerRelease &) = delete;
  BlockerRelease(BlockerRelease &&) = delete;
  BlockerRelease & operator=(BlockerRelease &&) = delete;

  void release() {
    if (!released_) {
      released_ = true;
      unblock_->set_value();
    }
  }

 private:
  std::promise<void> * unblock_;
  bool released_{false};
};

}  // namespace

// --- Bounded queue: overflow drops oldest notifications ---

TEST(ResourceChangeNotifier, QueueOverflow_DropsOldest) {
  // All shared state declared before notifier so it outlives the worker thread.
  std::promise<void> unblock;
  auto unblock_future = unblock.get_future();
  std::promise<void> worker_blocked;
  auto worker_blocked_future = worker_blocked.get_future();
  std::vector<int> received_indices;
  std::mutex recv_mutex;
  std::promise<void> all_done;
  auto done_future = all_done.get_future();
  bool promise_set = false;

  ResourceChangeNotifier notifier;
  notifier.set_max_queue_size(5);
  // Declared after the notifier, so it releases the worker before the notifier joins it.
  BlockerRelease release_blocker(unblock);

  // Subscribe with a blocking callback to hold the worker while we fill the queue.
  notifier.subscribe({"data", "blocker", ""}, [&](const ResourceChange & /*change*/) {
    worker_blocked.set_value();
    unblock_future.wait();
  });

  // Trigger the blocking callback.
  notifier.notify("data", SovdEntityType::APP, "blocker", "block", {}, ChangeType::UPDATED);

  // Wait for the worker to enter the blocking callback.
  auto blocked_status = worker_blocked_future.wait_for(std::chrono::seconds(2));
  ASSERT_EQ(blocked_status, std::future_status::ready);

  // Now queue 10 notifications (indices 0..9). With max_queue_size=5, the
  // 5 oldest should be discarded, leaving only the 5 newest (indices 5..9).
  for (int i = 0; i < 10; ++i) {
    notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {{"index", i}}, ChangeType::UPDATED);
  }

  // Collect all delivered notifications.
  notifier.subscribe({"data", "sensor", ""}, [&](const ResourceChange & change) {
    std::lock_guard<std::mutex> lk(recv_mutex);
    received_indices.push_back(change.value.at("index").get<int>());
    if (received_indices.size() >= 5 && !promise_set) {
      promise_set = true;
      all_done.set_value();
    }
  });

  // Unblock the worker thread so it processes the queued notifications.
  release_blocker.release();

  auto status = done_future.wait_for(std::chrono::seconds(5));
  ASSERT_EQ(status, std::future_status::ready);

  std::lock_guard<std::mutex> lk(recv_mutex);
  // Exactly 5 notifications should have been delivered (the 5 newest).
  ASSERT_EQ(received_indices.size(), 5u);
  // The delivered indices should be the 5 newest: 5, 6, 7, 8, 9.
  for (int expected : {5, 6, 7, 8, 9}) {
    EXPECT_NE(std::find(received_indices.begin(), received_indices.end(), expected), received_indices.end())
        << "Expected index " << expected << " to be delivered";
  }
}

// --- Unsubscribe ends delivery ---

TEST(ResourceChangeNotifier, UnsubscribeWaitsForRunningCallback) {
  Latch entered;
  Latch release;
  std::atomic<bool> callback_returned{false};
  std::atomic<bool> unsubscribe_returned{false};
  std::atomic<bool> callback_done_at_return{false};

  ResourceChangeNotifier notifier;
  const auto id = notifier.subscribe({"data", "", ""}, [&](const ResourceChange & /*change*/) {
    entered.open();
    release.wait_for(kWait);
    callback_returned = true;
  });
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {}, ChangeType::UPDATED);
  EXPECT_TRUE(entered.wait_for(kWait));

  std::thread unsubscriber([&] {
    notifier.unsubscribe(id);
    callback_done_at_return = callback_returned.load();
    unsubscribe_returned = true;
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_FALSE(unsubscribe_returned.load()) << "unsubscribe returned while the callback was running";
  release.open();
  unsubscriber.join();
  EXPECT_TRUE(callback_done_at_return.load()) << "the callback was still running when unsubscribe returned";
}

TEST(ResourceChangeNotifier, UnsubscribedCallbackGetsNoRestOfBatch) {
  Latch blocker_entered;
  Latch release_blocker;
  Latch observer_done;
  std::atomic<int> removed_calls{0};
  std::atomic<int> observer_calls{0};
  std::atomic<NotifierSubscriptionId> removed_id{0};

  ResourceChangeNotifier notifier;
  notifier.subscribe({"data", "blocker", ""}, [&](const ResourceChange & /*change*/) {
    blocker_entered.open();
    release_blocker.wait_for(kWait);
  });
  removed_id = notifier.subscribe({"data", "sensor", ""}, [&](const ResourceChange & /*change*/) {
    removed_calls.fetch_add(1);
  });
  notifier.subscribe({"data", "sensor", ""}, [&](const ResourceChange & /*change*/) {
    if (observer_calls.fetch_add(1) + 1 == 2) {
      observer_done.open();
    }
  });
  notifier.subscribe({"data", "remover", ""}, [&](const ResourceChange & /*change*/) {
    notifier.unsubscribe(removed_id.load());
  });

  // The worker holds in the blocker while the next three changes queue up, so they form one batch.
  notifier.notify("data", SovdEntityType::APP, "blocker", "hold", {}, ChangeType::UPDATED);
  EXPECT_TRUE(blocker_entered.wait_for(kWait));
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {{"n", 1}}, ChangeType::UPDATED);
  notifier.notify("data", SovdEntityType::APP, "remover", "go", {}, ChangeType::UPDATED);
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {{"n", 2}}, ChangeType::UPDATED);
  release_blocker.open();

  EXPECT_TRUE(observer_done.wait_for(kWait));
  // Finishes the batch and joins the worker.
  notifier.shutdown();
  EXPECT_EQ(removed_calls.load(), 1) << "the removed callback got a change queued after its removal";
  EXPECT_EQ(observer_calls.load(), 2) << "the other subscriber missed a change of the batch";
}

TEST(ResourceChangeNotifier, UnsubscribeFromOwnCallbackDoesNotDeadlock) {
  Latch blocker_entered;
  Latch release_blocker;
  Latch unsubscribe_returned;
  std::atomic<int> calls{0};
  std::atomic<NotifierSubscriptionId> self_id{0};

  auto notifier = std::make_unique<ResourceChangeNotifier>();
  ResourceChangeNotifier * raw = notifier.get();
  notifier->subscribe({"data", "blocker", ""}, [&](const ResourceChange & /*change*/) {
    blocker_entered.open();
    release_blocker.wait_for(kWait);
  });
  self_id = notifier->subscribe({"data", "sensor", ""}, [&, raw](const ResourceChange & /*change*/) {
    calls.fetch_add(1);
    raw->unsubscribe(self_id.load());
    unsubscribe_returned.open();
  });

  // Two changes in one batch, then one in a later batch.
  notifier->notify("data", SovdEntityType::APP, "blocker", "hold", {}, ChangeType::UPDATED);
  EXPECT_TRUE(blocker_entered.wait_for(kWait));
  notifier->notify("data", SovdEntityType::APP, "sensor", "temp", {{"n", 1}}, ChangeType::UPDATED);
  notifier->notify("data", SovdEntityType::APP, "sensor", "temp", {{"n", 2}}, ChangeType::UPDATED);
  release_blocker.open();

  const bool returned = unsubscribe_returned.wait_for(kWait);
  EXPECT_TRUE(returned) << "unsubscribe from its own callback did not return";
  if (!returned) {
    // The worker is stuck inside the callback and would never join. Leave it so the test fails instead of hanging.
    (void)notifier.release();
    return;
  }
  notifier->notify("data", SovdEntityType::APP, "sensor", "temp", {{"n", 3}}, ChangeType::UPDATED);
  notifier->shutdown();
  EXPECT_EQ(calls.load(), 1) << "the callback was called again after it unsubscribed";
}

TEST(ResourceChangeNotifier, UnsubscribeOfIdZeroIsNoOp) {
  // The call runs on a detached thread that owns the notifier, so a hang fails the test instead of blocking it.
  // The thread starts before shutdown(), so it cannot reuse the thread id of the joined worker.
  const auto unsubscribe_zero_returns = [](bool shut_down_first) {
    auto notifier = std::make_shared<ResourceChangeNotifier>();
    auto go = std::make_shared<Latch>();
    auto done = std::make_shared<Latch>();
    std::thread([notifier, go, done]() mutable {
      go->wait_for(kWait);
      notifier->unsubscribe(0);
      notifier.reset();
      done->open();
    }).detach();
    if (shut_down_first) {
      notifier->shutdown();
    }
    notifier.reset();
    go->open();
    return done->wait_for(kWait);
  };

  EXPECT_TRUE(unsubscribe_zero_returns(false)) << "unsubscribe(0) on a fresh notifier did not return";
  EXPECT_TRUE(unsubscribe_zero_returns(true)) << "unsubscribe(0) after shutdown() did not return";
}

TEST(ResourceChangeNotifier, QueueOverflow_DefaultCapacityKeepsNewest10000) {
  // The documented bound: 10000 pending changes, the oldest dropped past it.
  constexpr int kDocumentedBound = 10000;
  constexpr int kSent = kDocumentedBound + 500;
  constexpr int kSentinel = -1;

  // Shared state is declared before the notifier so it outlives the worker thread.
  std::promise<void> unblock;
  auto unblock_future = unblock.get_future();
  std::promise<void> worker_blocked;
  auto worker_blocked_future = worker_blocked.get_future();
  std::mutex recv_mutex;
  std::vector<int> received;
  std::promise<void> bound_delivered;
  auto bound_future = bound_delivered.get_future();
  std::promise<void> sentinel_delivered;
  auto sentinel_future = sentinel_delivered.get_future();
  std::atomic<size_t> logged_drops{0};

  ResourceChangeNotifier notifier([&logged_drops](const std::string & message) {
    if (message.find("queue overflow") != std::string::npos) {
      logged_drops.fetch_add(1);
    }
  });
  // Declared after the notifier, so it releases the worker before the notifier joins it.
  BlockerRelease release_blocker(unblock);

  notifier.subscribe({"data", "blocker", ""}, [&](const ResourceChange & /*change*/) {
    worker_blocked.set_value();
    unblock_future.wait();
  });
  notifier.notify("data", SovdEntityType::APP, "blocker", "block", {}, ChangeType::UPDATED);
  ASSERT_EQ(worker_blocked_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  for (int i = 0; i < kSent; ++i) {
    notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {{"index", i}}, ChangeType::UPDATED);
  }

  notifier.subscribe({"data", "sensor", ""}, [&](const ResourceChange & change) {
    const int index = change.value.at("index").get<int>();
    std::lock_guard<std::mutex> lk(recv_mutex);
    if (index == kSentinel) {
      sentinel_delivered.set_value();
      return;
    }
    received.push_back(index);
    if (received.size() == static_cast<size_t>(kDocumentedBound)) {
      bound_delivered.set_value();
    }
  });
  release_blocker.release();

  ASSERT_EQ(bound_future.wait_for(std::chrono::seconds(30)), std::future_status::ready);
  // Queued after the drain, so everything still pending arrives before it.
  notifier.notify("data", SovdEntityType::APP, "sensor", "temp", {{"index", kSentinel}}, ChangeType::UPDATED);
  ASSERT_EQ(sentinel_future.wait_for(std::chrono::seconds(5)), std::future_status::ready);

  std::lock_guard<std::mutex> lk(recv_mutex);
  ASSERT_EQ(received.size(), static_cast<size_t>(kDocumentedBound));
  EXPECT_EQ(received.front(), kSent - kDocumentedBound);
  EXPECT_EQ(received.back(), kSent - 1);
  EXPECT_TRUE(std::is_sorted(received.begin(), received.end()));
  EXPECT_EQ(std::adjacent_find(received.begin(), received.end()), received.end());
  EXPECT_EQ(logged_drops.load(), static_cast<size_t>(kSent - kDocumentedBound));
}

// --- notify_except ---

TEST(ResourceChangeNotifier, NotifyExceptSkipsOnlyTheNamedSubscription) {
  std::mutex mutex;
  std::vector<std::string> skipped_got;
  std::vector<std::string> other_got;

  ResourceChangeNotifier notifier;

  const auto skipped = notifier.subscribe({"logs", "", ""}, [&](const ResourceChange & change) {
    std::lock_guard<std::mutex> lock(mutex);
    skipped_got.push_back(change.resource_path);
  });
  notifier.subscribe({"logs", "", ""}, [&](const ResourceChange & change) {
    std::lock_guard<std::mutex> lock(mutex);
    other_got.push_back(change.resource_path);
  });

  notifier.notify_except(skipped, "logs", SovdEntityType::UNKNOWN, "", "marker", nlohmann::json::object(),
                         ChangeType::CREATED);
  notifier.notify_except(0, "logs", SovdEntityType::UNKNOWN, "", "all", nlohmann::json::object(), ChangeType::CREATED);
  notifier.notify("logs", SovdEntityType::UNKNOWN, "", "plain", nlohmann::json::object(), ChangeType::CREATED);
  // Dispatches what is queued, then joins the worker.
  notifier.shutdown();

  std::lock_guard<std::mutex> lock(mutex);
  EXPECT_EQ(skipped_got, (std::vector<std::string>{"all", "plain"}));
  EXPECT_EQ(other_got, (std::vector<std::string>{"marker", "all", "plain"}));
}

// Past the queue bound, each surviving change keeps the subscription it skips.
TEST(ResourceChangeNotifier, NotifyExceptKeepsItsSkipThroughQueueOverflow) {
  std::promise<void> unblock;
  auto unblock_future = unblock.get_future();
  std::promise<void> worker_blocked;
  auto worker_blocked_future = worker_blocked.get_future();
  std::mutex mutex;
  std::map<char, std::vector<int>> got;

  ResourceChangeNotifier notifier;
  notifier.set_max_queue_size(5);
  // Declared after the notifier, so it releases the worker before the notifier joins it.
  BlockerRelease release_blocker(unblock);

  notifier.subscribe({"gate", "", ""}, [&](const ResourceChange & /*change*/) {
    worker_blocked.set_value();
    unblock_future.wait();
  });
  auto record = [&](char name) {
    return [&, name](const ResourceChange & change) {
      std::lock_guard<std::mutex> lock(mutex);
      got[name].push_back(change.value.at("index").get<int>());
    };
  };
  const auto a = notifier.subscribe({"logs", "", ""}, record('a'));
  const auto c = notifier.subscribe({"logs", "", ""}, record('c'));
  notifier.subscribe({"logs", "", ""}, record('b'));

  notifier.notify("gate", SovdEntityType::UNKNOWN, "", "", {}, ChangeType::UPDATED);
  ASSERT_EQ(worker_blocked_future.wait_for(std::chrono::seconds(2)), std::future_status::ready);

  // Twelve changes into a queue of five: 0..6 are dropped, 7..11 survive.
  const std::vector<NotifierSubscriptionId> skips{a, c, 0, a, 0, c, 0, 0, a, c, a, 0};
  for (int i = 0; i < static_cast<int>(skips.size()); ++i) {
    if (skips[static_cast<size_t>(i)] == 0) {
      notifier.notify("logs", SovdEntityType::UNKNOWN, "", "", {{"index", i}}, ChangeType::CREATED);
    } else {
      notifier.notify_except(skips[static_cast<size_t>(i)], "logs", SovdEntityType::UNKNOWN, "", "", {{"index", i}},
                             ChangeType::CREATED);
    }
  }
  release_blocker.release();
  // Dispatches what is queued, then joins the worker.
  notifier.shutdown();

  std::lock_guard<std::mutex> lock(mutex);
  EXPECT_EQ(got['b'], (std::vector<int>{7, 8, 9, 10, 11})) << "the overflow did not drop 0..6";
  EXPECT_EQ(got['a'], (std::vector<int>{7, 9, 11}));
  EXPECT_EQ(got['c'], (std::vector<int>{7, 8, 10, 11}));
}
