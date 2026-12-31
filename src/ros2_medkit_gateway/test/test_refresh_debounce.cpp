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

#include "ros2_medkit_gateway/core/discovery/refresh_debounce.hpp"

#include <chrono>
#include <cstdint>
#include <stdexcept>
#include <thread>

using ros2_medkit_gateway::decide_graph_refresh;

// No graph event and nothing pending -> idle, no refresh, latch stays clear.
TEST(RefreshDebounce, IdleDoesNotRefresh) {
  auto d = decide_graph_refresh(/*event_fired=*/false, /*currently_dirty=*/false, /*elapsed_ms=*/100000, 1000);
  EXPECT_FALSE(d.refresh);
  EXPECT_FALSE(d.dirty);
}

// An event inside the debounce window latches dirty but does not refresh yet.
TEST(RefreshDebounce, EventWithinWindowLatchesButDefers) {
  auto d = decide_graph_refresh(/*event_fired=*/true, /*currently_dirty=*/false, /*elapsed_ms=*/10, 1000);
  EXPECT_FALSE(d.refresh);
  EXPECT_TRUE(d.dirty);
}

// A burst of events inside the window coalesces: still pending, still no refresh.
TEST(RefreshDebounce, CoalescesPendingWithinWindow) {
  auto d = decide_graph_refresh(/*event_fired=*/true, /*currently_dirty=*/true, /*elapsed_ms=*/500, 1000);
  EXPECT_FALSE(d.refresh);
  EXPECT_TRUE(d.dirty);
}

// Once the window elapses, a pending change is serviced and the latch clears.
TEST(RefreshDebounce, PendingPastWindowRefreshesAndClears) {
  auto d = decide_graph_refresh(/*event_fired=*/false, /*currently_dirty=*/true, /*elapsed_ms=*/1500, 1000);
  EXPECT_TRUE(d.refresh);
  EXPECT_FALSE(d.dirty);
}

// debounce_ms == 0 disables debouncing: any pending change refreshes immediately.
TEST(RefreshDebounce, ZeroDebounceRefreshesImmediately) {
  auto d = decide_graph_refresh(/*event_fired=*/true, /*currently_dirty=*/false, /*elapsed_ms=*/0, 0);
  EXPECT_TRUE(d.refresh);
  EXPECT_FALSE(d.dirty);
}

// Cold start (last refresh seeded to the epoch) yields a huge elapsed, so the
// first event refreshes immediately rather than waiting out a window.
TEST(RefreshDebounce, ColdStartRefreshesOnFirstEvent) {
  auto d = decide_graph_refresh(/*event_fired=*/true, /*currently_dirty=*/false, /*elapsed_ms=*/9'000'000'000LL, 1000);
  EXPECT_TRUE(d.refresh);
  EXPECT_FALSE(d.dirty);
}

// A spurious tick (no event) past the window with nothing pending does nothing.
TEST(RefreshDebounce, NoEventPastWindowStaysIdle) {
  auto d = decide_graph_refresh(/*event_fired=*/false, /*currently_dirty=*/false, /*elapsed_ms=*/5000, 1000);
  EXPECT_FALSE(d.refresh);
  EXPECT_FALSE(d.dirty);
}

using ros2_medkit_gateway::RefreshTracker;

// A client that sees the count grow must read the new cache: the count moves after the pass.
TEST(RefreshTracker, CountsAPassOnlyAfterItRan) {
  RefreshTracker tracker;
  std::uint64_t seen_during = 99;
  tracker.run_pass([&] {
    seen_during = tracker.status().passes;
  });
  EXPECT_EQ(seen_during, 0u);
  EXPECT_EQ(tracker.status().passes, 1u);
}

TEST(RefreshTracker, CountsAPassThatThrew) {
  RefreshTracker tracker;
  EXPECT_THROW(tracker.run_pass([] {
    throw std::runtime_error("pass failed");
  }),
               std::runtime_error);
  EXPECT_EQ(tracker.status().passes, 1u);
}

TEST(RefreshTracker, GraphChangeStaysPendingWhileItsPassRuns) {
  RefreshTracker tracker;
  bool pending_during = false;
  tracker.run_graph_pass(
      [&] {
        tracker.run_pass([&] {
          pending_during = tracker.status().pending;
        });
      },
      [] {
        return false;
      });
  EXPECT_TRUE(pending_during);
  EXPECT_FALSE(tracker.status().pending);
  EXPECT_EQ(tracker.status().passes, 1u);
}

// An event that came in during the pass waits for the next one: still pending.
TEST(RefreshTracker, ChangeSeenDuringThePassStaysPending) {
  RefreshTracker tracker;
  tracker.run_graph_pass([] {},
                         [] {
                           return true;
                         });
  EXPECT_TRUE(tracker.status().pending);
}

TEST(RefreshTracker, PendingIsSetAndClearedByTheDebounceTick) {
  RefreshTracker tracker;
  tracker.set_pending(true);
  EXPECT_TRUE(tracker.status().pending);
  EXPECT_EQ(tracker.status().passes, 0u);
  tracker.set_pending(false);
  EXPECT_FALSE(tracker.status().pending);
}

// Each pass gets its own number: the gateway logs it, and tests wait for that line.
TEST(RefreshTracker, RunPassReturnsTheCountItSet) {
  RefreshTracker tracker;
  EXPECT_EQ(tracker.run_pass([] {}), 1u);
  EXPECT_EQ(tracker.run_pass([] {}), 2u);
}

// A waiter in another thread wakes when a pass ends, without polling.
TEST(RefreshTracker, WaitUntilWakesWhenAPassEnds) {
  RefreshTracker tracker;
  std::thread pass([&] {
    tracker.run_pass([] {});
  });
  const bool done = tracker.wait_until(std::chrono::steady_clock::now() + std::chrono::seconds(30),
                                       [](const ros2_medkit_gateway::DiscoveryRefreshStatus & s) {
                                         return s.passes >= 1;
                                       });
  pass.join();
  EXPECT_TRUE(done);
}

TEST(RefreshTracker, WaitUntilReturnsFalseAtTheDeadline) {
  RefreshTracker tracker;
  EXPECT_FALSE(
      tracker.wait_until(std::chrono::steady_clock::now(), [](const ros2_medkit_gateway::DiscoveryRefreshStatus & s) {
        return s.passes >= 1;
      }));
}
