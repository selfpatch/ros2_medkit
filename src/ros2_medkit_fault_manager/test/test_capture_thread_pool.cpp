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
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_manager/capture_thread_pool.hpp"
#include "ros2_medkit_fault_manager/ros2/ros_log_sink.hpp"

using ros2_medkit_fault_manager::CaptureThreadPool;
using ros2_medkit_fault_manager::EnqueueOutcome;
using ros2_medkit_fault_manager::EnqueueResult;
using ros2_medkit_fault_manager::FaultId;
using ros2_medkit_fault_manager::kSharedOwner;
using ros2_medkit_fault_manager::QueueFullPolicy;

namespace {

ros2_medkit_fault_manager::ros2::RosLogSink & test_logger() {
  static ros2_medkit_fault_manager::ros2::RosLogSink sink;
  return sink;
}

// The pool queues fault RECORDS. These tests are about queue mechanics, so every
// job here belongs to one owner and the code alone tells the jobs apart.
constexpr const char * kOwner = "/reporter";

FaultId job(const std::string & code) {
  return FaultId{code, kOwner};
}

// Capture_fn that records every invocation and blocks each job until released,
// so tests can deterministically hold workers busy and inspect concurrency.
class GatedCallback {
 public:
  std::function<void(const FaultId &)> fn() {
    return [this](const FaultId & id) {
      run(id.fault_code);
    };
  }

  void run(const std::string & code) {
    {
      std::lock_guard<std::mutex> lock(m_);
      ++active_;
      max_active_ = std::max(max_active_, active_);
      started_.push_back(code);
      executed_.insert(code);
    }
    entered_cv_.notify_all();
    {
      std::unique_lock<std::mutex> lock(m_);
      release_cv_.wait(lock, [this] {
        return released_;
      });
      --active_;
    }
  }

  void wait_until_active(std::size_t n) {
    std::unique_lock<std::mutex> lock(m_);
    entered_cv_.wait(lock, [&] {
      return active_ >= n;
    });
  }

  void wait_until_started(std::size_t n) {
    std::unique_lock<std::mutex> lock(m_);
    entered_cv_.wait(lock, [&] {
      return started_.size() >= n;
    });
  }

  void release() {
    {
      std::lock_guard<std::mutex> lock(m_);
      released_ = true;
    }
    release_cv_.notify_all();
  }

  std::size_t max_active() {
    std::lock_guard<std::mutex> lock(m_);
    return max_active_;
  }
  std::vector<std::string> started() {
    std::lock_guard<std::mutex> lock(m_);
    return started_;
  }
  std::set<std::string> executed() {
    std::lock_guard<std::mutex> lock(m_);
    return executed_;
  }

 private:
  std::mutex m_;
  std::condition_variable entered_cv_;
  std::condition_variable release_cv_;
  std::size_t active_{0};
  std::size_t max_active_{0};
  bool released_{false};
  std::vector<std::string> started_;
  std::set<std::string> executed_;
};

class CaptureThreadPoolTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
};

}  // namespace

// Concurrency reaches AND never exceeds pool_size.
TEST_F(CaptureThreadPoolTest, BoundsAndReachesPoolSize) {
  GatedCallback gc;
  CaptureThreadPool pool(2, 8, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn());
  for (int i = 0; i < 6; ++i) {
    pool.enqueue(job("j" + std::to_string(i)));
  }
  gc.wait_until_active(2);         // prove 2 ran concurrently
  EXPECT_EQ(gc.max_active(), 2u);  // never more than pool_size
  gc.release();
  pool.shutdown();
  EXPECT_EQ(gc.max_active(), 2u);
}

TEST_F(CaptureThreadPoolTest, PoolSizeOneSerializes) {
  GatedCallback gc;
  CaptureThreadPool pool(1, 8, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn());
  pool.enqueue(job("a"));
  pool.enqueue(job("b"));
  gc.wait_until_active(1);
  EXPECT_EQ(gc.max_active(), 1u);
  gc.release();
  pool.shutdown();
  EXPECT_EQ(gc.max_active(), 1u);
}

// Defensive clamp: pool_size/queue_depth of 0 must not UB. In particular
// queue_depth 0 + kDropOldest would call front() on an empty deque without the
// clamp. With both clamped to 1, a worker exists and drop_oldest evicts safely.
TEST_F(CaptureThreadPoolTest, ZeroSizesClampToOne) {
  GatedCallback gc;
  CaptureThreadPool pool(0, 0, QueueFullPolicy::kDropOldest, test_logger(), gc.fn());
  EXPECT_EQ(pool.enqueue(job("a")).result, EnqueueResult::kAccepted);
  gc.wait_until_active(1);                                             // a worker exists (pool_size clamped to 1)
  EXPECT_EQ(pool.enqueue(job("b")).result, EnqueueResult::kAccepted);  // queue_depth clamped to 1
  auto outcome = pool.enqueue(job("c"));                               // full -> evict oldest, no UB
  EXPECT_EQ(outcome.result, EnqueueResult::kEvictedOldest);
  ASSERT_TRUE(outcome.evicted_id.has_value());
  EXPECT_EQ(outcome.evicted_id->fault_code, "b");
  gc.release();
  pool.shutdown();
}

TEST_F(CaptureThreadPoolTest, RejectNewestDropsExcessExactly) {
  GatedCallback gc;
  CaptureThreadPool pool(2, 8, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn());
  pool.enqueue(job("blk0"));
  pool.enqueue(job("blk1"));
  gc.wait_until_active(2);       // both workers busy; queue empties
  for (int i = 0; i < 8; ++i) {  // fill pending queue (queue_depth)
    EXPECT_EQ(pool.enqueue(job("f" + std::to_string(i))).result, EnqueueResult::kAccepted);
  }
  for (int i = 0; i < 5; ++i) {  // overflow
    EXPECT_EQ(pool.enqueue(job("x" + std::to_string(i))).result, EnqueueResult::kDroppedNewest);
  }
  EXPECT_EQ(pool.dropped_captures(), 5u);
  gc.release();
  pool.shutdown();
  for (int i = 0; i < 5; ++i) {  // dropped jobs never ran
    EXPECT_EQ(gc.executed().count("x" + std::to_string(i)), 0u);
  }
}

TEST_F(CaptureThreadPoolTest, DropOldestEvictsOldestPending) {
  GatedCallback gc;
  CaptureThreadPool pool(2, 8, QueueFullPolicy::kDropOldest, test_logger(), gc.fn());
  pool.enqueue(job("blk0"));
  pool.enqueue(job("blk1"));
  gc.wait_until_active(2);
  for (int i = 0; i < 8; ++i) {
    EXPECT_EQ(pool.enqueue(job("f" + std::to_string(i))).result, EnqueueResult::kAccepted);
  }
  for (int i = 0; i < 5; ++i) {  // each overflow evicts current oldest f0..f4
    auto outcome = pool.enqueue(job("x" + std::to_string(i)));
    EXPECT_EQ(outcome.result, EnqueueResult::kEvictedOldest);
    ASSERT_TRUE(outcome.evicted_id.has_value());
    EXPECT_EQ(outcome.evicted_id->fault_code, "f" + std::to_string(i));
  }
  EXPECT_EQ(pool.dropped_captures(), 5u);
  gc.release();
  gc.wait_until_started(10);  // blk0, blk1 + f5,f6,f7 + x0..x4 (evicted f0..f4 never queued)
  pool.shutdown();
  auto ran = gc.executed();
  for (int i = 0; i < 5; ++i) {  // evicted absent
    EXPECT_EQ(ran.count("f" + std::to_string(i)), 0u);
  }
  for (int i = 0; i < 5; ++i) {  // newest present
    EXPECT_EQ(ran.count("x" + std::to_string(i)), 1u);
  }
}

TEST_F(CaptureThreadPoolTest, FifoOrder) {
  GatedCallback gc;
  CaptureThreadPool pool(1, 8, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn());
  pool.enqueue(job("A"));
  gc.wait_until_active(1);
  pool.enqueue(job("B"));
  pool.enqueue(job("C"));
  gc.release();
  gc.wait_until_started(3);  // A, B, C must all run before shutdown discards queue
  pool.shutdown();
  std::vector<std::string> expected{"A", "B", "C"};
  EXPECT_EQ(gc.started(), expected);
}

TEST_F(CaptureThreadPoolTest, CallbackThrowKeepsWorkerAlive) {
  std::mutex m;
  std::condition_variable cv;
  int ran = 0;
  auto fn = [&](const FaultId & id) {
    if (id.fault_code == "boom") {
      throw std::runtime_error("boom");
    }
    {
      std::lock_guard<std::mutex> lock(m);
      ++ran;
    }
    cv.notify_all();
  };
  CaptureThreadPool pool(1, 8, QueueFullPolicy::kRejectNewest, test_logger(), fn);
  pool.enqueue(job("boom"));
  pool.enqueue(job("ok1"));
  pool.enqueue(job("ok2"));
  {
    std::unique_lock<std::mutex> lock(m);
    cv.wait(lock, [&] {
      return ran >= 2;
    });
  }
  pool.shutdown();
  EXPECT_EQ(ran, 2);
}

TEST_F(CaptureThreadPoolTest, EnqueueAfterShutdownRejected) {
  CaptureThreadPool pool(1, 8, QueueFullPolicy::kRejectNewest, test_logger(), [](const FaultId &) {});
  pool.shutdown();
  auto outcome = pool.enqueue(job("x"));
  EXPECT_EQ(outcome.result, EnqueueResult::kRejectedShuttingDown);
  EXPECT_EQ(pool.dropped_captures(), 0u);
}

TEST_F(CaptureThreadPoolTest, ShutdownDiscardsPendingCompletesInFlight) {
  GatedCallback gc;
  CaptureThreadPool pool(1, 8, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn());
  EXPECT_EQ(pool.enqueue(job("inflight")).result, EnqueueResult::kAccepted);
  gc.wait_until_active(1);
  EXPECT_EQ(pool.enqueue(job("pending")).result, EnqueueResult::kAccepted);
  EXPECT_EQ(pool.pending_size(), 1u);

  std::thread shut([&] {
    pool.shutdown();
  });
  while (pool.pending_size() != 0u) {  // wait until shutdown set stop_ and cleared the queue
    std::this_thread::yield();
  }
  gc.release();  // now safe: stop_ is set, worker discards "pending" on re-loop
  shut.join();

  auto ran = gc.executed();
  EXPECT_EQ(ran.count("inflight"), 1u);
  EXPECT_EQ(ran.count("pending"), 0u);
}

TEST_F(CaptureThreadPoolTest, ShutdownIsIdempotent) {
  CaptureThreadPool pool(2, 8, QueueFullPolicy::kRejectNewest, test_logger(), [](const FaultId &) {});
  pool.shutdown();
  pool.shutdown();  // must not throw, hang, or double-join
  SUCCEED();
}

// Hammer enqueue() from a producer thread while shutdown() runs concurrently -
// the exact interleaving the kRejectedShuttingDown guard exists for (a fault
// arriving as the destructor sets stop_). Must be race-clean under TSan: every
// enqueue is cleanly accepted or rejected, never UB, and no job runs that was
// never accepted.
TEST_F(CaptureThreadPoolTest, ConcurrentEnqueueDuringShutdownIsClean) {
  std::atomic<int> ran{0};
  std::atomic<int> accepted{0};
  CaptureThreadPool pool(4, 64, QueueFullPolicy::kRejectNewest, test_logger(), [&ran](const FaultId &) {
    ran.fetch_add(1, std::memory_order_relaxed);
  });

  std::atomic<bool> saw_shutdown{false};
  std::thread producer([&] {
    for (int i = 0; i < 100000; ++i) {
      const EnqueueResult r = pool.enqueue(job("j" + std::to_string(i))).result;
      if (r == EnqueueResult::kAccepted) {
        accepted.fetch_add(1, std::memory_order_relaxed);
      } else if (r == EnqueueResult::kRejectedShuttingDown) {
        saw_shutdown.store(true);
        break;  // pool is down; further enqueues would only ever reject
      }
    }
  });

  // Race the producer: tear the pool down while it is still hammering enqueue().
  pool.shutdown();
  producer.join();

  // The producer must have crossed the shutdown transition (else the race was not
  // exercised), and every post-shutdown enqueue must reject cleanly.
  EXPECT_TRUE(saw_shutdown.load());
  EXPECT_EQ(pool.enqueue(job("after")).result, EnqueueResult::kRejectedShuttingDown);
  // shutdown() discards pending work, so some accepted jobs may not run - but no
  // job may run that was never accepted.
  EXPECT_LE(ran.load(), accepted.load());
}

// shutdown() releases the captured callback (and the shared_ptrs it holds) after
// joining - the load-bearing invariant behind the #441 destructor reorder.
TEST_F(CaptureThreadPoolTest, ReleasesCaptureFnAfterShutdown) {
  auto sentinel = std::make_shared<int>(42);
  {
    std::weak_ptr<int> weak = sentinel;
    CaptureThreadPool pool(2, 8, QueueFullPolicy::kRejectNewest, test_logger(), [held = sentinel](const FaultId &) {
      (void)held;
    });
    sentinel.reset();  // pool's capture_fn now holds the only strong ref
    EXPECT_FALSE(weak.expired());
    pool.shutdown();
    EXPECT_TRUE(weak.expired());  // capture_fn released after join -> ref dropped
  }
}

// The lock is not observable from outside the process. A priority read that blocks holds no queue
// mutex: pending_size() from another thread returns, for the full-queue read and for the pick.
TEST(CaptureThreadPool, PriorityReadsRunOutsideTheQueueMutex) {
  constexpr auto kDeadline = std::chrono::seconds(30);
  std::mutex m;
  std::condition_variable cv;
  bool armed = false;
  bool entered = false;
  bool released = false;
  auto priority_of = [&](const std::vector<FaultId> & codes, const std::vector<uint8_t> & /*severities*/) {
    std::unique_lock<std::mutex> lock(m);
    if (armed) {
      armed = false;
      entered = true;
      cv.notify_all();
      cv.wait(lock, [&] {
        return released;
      });
    }
    return std::vector<int64_t>(codes.size(), 0);
  };
  const auto arm = [&] {
    std::lock_guard<std::mutex> lock(m);
    armed = true;
    entered = false;
    released = false;
  };
  const auto wait_entered = [&] {
    std::unique_lock<std::mutex> lock(m);
    return cv.wait_for(lock, kDeadline, [&] {
      return entered;
    });
  };
  const auto release = [&] {
    {
      std::lock_guard<std::mutex> lock(m);
      released = true;
    }
    cv.notify_all();
  };

  GatedCallback gc;
  CaptureThreadPool pool(1, 2, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn(), "test", priority_of);
  pool.enqueue(FaultId{"blk", kSharedOwner});
  gc.wait_until_active(1);
  EXPECT_EQ(pool.enqueue(FaultId{"p1", kSharedOwner}).result, EnqueueResult::kAccepted);
  EXPECT_EQ(pool.enqueue(FaultId{"p2", kSharedOwner}).result, EnqueueResult::kAccepted);

  // The full-queue read of enqueue().
  arm();
  EnqueueOutcome outcome{EnqueueResult::kAccepted, std::nullopt};
  std::thread producer([&] {
    outcome = pool.enqueue(FaultId{"p3", kSharedOwner});
  });
  const bool read_at_enqueue = wait_entered();
  auto pending = std::async(std::launch::async, [&] {
    return pool.pending_size();
  });
  const bool returned = pending.wait_for(kDeadline) == std::future_status::ready;
  release();
  producer.join();
  ASSERT_TRUE(read_at_enqueue) << "enqueue() on a full queue read no priority";
  EXPECT_TRUE(returned) << "pending_size() waited for the priority read of enqueue()";
  EXPECT_EQ(pending.get(), 2u);
  EXPECT_EQ(outcome.result, EnqueueResult::kDroppedNewest);

  // The read of the pick, on the worker.
  arm();
  gc.release();
  ASSERT_TRUE(wait_entered());
  pending = std::async(std::launch::async, [&] {
    return pool.pending_size();
  });
  const bool returned_at_pick = pending.wait_for(kDeadline) == std::future_status::ready;
  release();
  EXPECT_TRUE(returned_at_pick) << "pending_size() waited for the priority read of the pick";
  EXPECT_EQ(pending.get(), 2u);
  gc.wait_until_started(3);
  pool.shutdown();
  const std::vector<std::string> expected{"blk", "p1", "p2"};
  EXPECT_EQ(gc.started(), expected);
}

// One drop decision and one pick decision: each reads every code it compares in one call, so one
// decision never mixes two policy generations.
TEST(CaptureThreadPool, OneDecisionReadsPrioritiesInOneCall) {
  std::mutex m;
  std::vector<std::vector<std::string>> calls;
  auto priority_of = [&](const std::vector<FaultId> & codes, const std::vector<uint8_t> & /*severities*/) {
    std::lock_guard<std::mutex> lock(m);
    std::vector<std::string> call;
    for (const auto & id : codes) {
      call.push_back(id.fault_code);
    }
    calls.push_back(call);
    return std::vector<int64_t>(codes.size(), 0);
  };
  GatedCallback gc;
  CaptureThreadPool pool(1, 2, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn(), "test", priority_of);
  pool.enqueue(FaultId{"blk", kSharedOwner});
  gc.wait_until_active(1);
  EXPECT_EQ(pool.enqueue(FaultId{"p1", kSharedOwner}).result, EnqueueResult::kAccepted);
  EXPECT_EQ(pool.enqueue(FaultId{"p2", kSharedOwner}).result, EnqueueResult::kAccepted);
  EXPECT_EQ(pool.enqueue(FaultId{"p3", kSharedOwner}).result, EnqueueResult::kDroppedNewest);
  gc.release();
  gc.wait_until_started(3);
  pool.shutdown();
  const std::vector<std::vector<std::string>> expected{{"p1", "p2", "p3"}, {"p1", "p2"}};
  std::lock_guard<std::mutex> lock(m);
  EXPECT_EQ(calls, expected);
}

// Two workers read the priorities of the same pending jobs at once and take the mutex back one
// after the other. The second sees that the first took a job and reads again: every job runs once.
TEST(CaptureThreadPool, ATakenJobIsNeitherRunTwiceNorLost) {
  constexpr auto kDeadline = std::chrono::seconds(30);
  std::mutex m;
  std::condition_variable cv;
  bool armed = false;
  bool released = false;
  std::vector<std::vector<std::string>> held;
  // The last pending job has the highest priority, so a stale pick points past the shrunk queue.
  auto priority_of = [&](const std::vector<FaultId> & codes, const std::vector<uint8_t> & /*severities*/) {
    std::unique_lock<std::mutex> lock(m);
    if (armed) {
      std::vector<std::string> call;
      for (const auto & id : codes) {
        call.push_back(id.fault_code);
      }
      held.push_back(call);
      cv.notify_all();
      cv.wait(lock, [&] {
        return released;
      });
    }
    std::vector<int64_t> priorities;
    priorities.reserve(codes.size());
    for (const auto & code : codes) {
      priorities.push_back(code.fault_code == "c" ? 5 : 1);
    }
    return priorities;
  };
  GatedCallback gc;
  CaptureThreadPool pool(2, 8, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn(), "test", priority_of);
  pool.enqueue(FaultId{"blk0", kSharedOwner});
  pool.enqueue(FaultId{"blk1", kSharedOwner});
  gc.wait_until_active(2);
  for (const char * code : {"a", "b", "c"}) {
    EXPECT_EQ(pool.enqueue(FaultId{code, kSharedOwner}).result, EnqueueResult::kAccepted);
  }
  {
    std::lock_guard<std::mutex> lock(m);
    armed = true;
  }
  gc.release();
  bool both_held = false;
  {
    std::unique_lock<std::mutex> lock(m);
    both_held = cv.wait_for(lock, kDeadline, [&] {
      return held.size() == 2;
    });
    armed = false;
    released = true;
  }
  cv.notify_all();
  ASSERT_TRUE(both_held) << "the two workers were not inside the priority read together";
  const std::vector<std::string> pending{"a", "b", "c"};
  EXPECT_EQ(held[0], pending);
  EXPECT_EQ(held[1], pending);

  const auto deadline = std::chrono::steady_clock::now() + kDeadline;
  while (gc.started().size() < 5 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  pool.shutdown();
  std::map<std::string, int> runs;
  for (const auto & code : gc.started()) {
    ++runs[code];
  }
  const std::map<std::string, int> expected{{"a", 1}, {"b", 1}, {"blk0", 1}, {"blk1", 1}, {"c", 1}};
  EXPECT_EQ(runs, expected);
  EXPECT_EQ(pool.dropped_captures(), 0u);
}

// The interleaving is not reachable from outside the process. Every priority read of one pick
// sees a new pending job, so the pick runs out of reads: it takes the highest job of the last read.
TEST(CaptureThreadPool, PickAfterChangedReadsTakesTheHighestOfTheLastRead) {
  std::mutex m;
  int storm = 0;
  CaptureThreadPool * target = nullptr;
  auto priority_of = [&](const std::vector<FaultId> & codes, const std::vector<uint8_t> & /*severities*/) {
    std::vector<int64_t> priorities;
    priorities.reserve(codes.size());
    for (const auto & code : codes) {
      priorities.push_back(code.fault_code == "critical" ? 900 : 5);
    }
    int pushed = 0;
    {
      std::lock_guard<std::mutex> lock(m);
      pushed = storm > 0 ? storm-- : 0;
    }
    if (pushed > 0) {
      target->enqueue(FaultId{"storm" + std::to_string(pushed), kSharedOwner});
    }
    return priorities;
  };
  GatedCallback gc;
  CaptureThreadPool pool(1, 16, QueueFullPolicy::kRejectNewest, test_logger(), gc.fn(), "test", priority_of);
  target = &pool;
  pool.enqueue(FaultId{"blk", kSharedOwner});
  gc.wait_until_active(1);
  EXPECT_EQ(pool.enqueue(FaultId{"old_info", kSharedOwner}).result, EnqueueResult::kAccepted);
  EXPECT_EQ(pool.enqueue(FaultId{"critical", kSharedOwner}).result, EnqueueResult::kAccepted);
  {
    std::lock_guard<std::mutex> lock(m);
    storm = CaptureThreadPool::kMaxPriorityReads;
  }
  gc.release();
  gc.wait_until_started(3 + CaptureThreadPool::kMaxPriorityReads);
  pool.shutdown();
  const std::vector<std::string> started = gc.started();
  ASSERT_GE(started.size(), 2u);
  EXPECT_EQ(started[1], "critical");
  std::map<std::string, int> runs;
  for (const auto & code : started) {
    ++runs[code];
  }
  const std::map<std::string, int> expected{{"blk", 1},    {"critical", 1}, {"old_info", 1},
                                            {"storm1", 1}, {"storm2", 1},   {"storm3", 1}};
  EXPECT_EQ(runs, expected);
}
