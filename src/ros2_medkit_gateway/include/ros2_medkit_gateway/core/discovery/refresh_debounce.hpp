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

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>

namespace ros2_medkit_gateway {

/// Outcome of one graph-check tick's debounce decision.
struct GraphRefreshDecision {
  bool refresh;  ///< run the (expensive) refresh_cache() pipeline now
  bool dirty;    ///< next value of the pending-change latch
};

/// Pure debounce decision for graph-event-driven cache refresh (issue #442).
///
/// The graph event fires many times per second under graph churn; each refresh
/// runs the full discovery pipeline, so graph changes are coalesced into at most
/// one refresh per `debounce_ms`. Kept free of ROS/clock state so the coalescing,
/// 0 ms (disabled), and cold-start cases are unit-testable.
///
/// @param event_fired    a graph event was observed on this tick
/// @param currently_dirty a graph change is pending (latched, not yet serviced)
/// @param elapsed_ms      milliseconds since the last graph-driven refresh
/// @param debounce_ms     minimum interval between refreshes; 0 disables debouncing
///
/// Cold start: callers seed the last-refresh time to the clock epoch, so the
/// first pending change sees a large `elapsed_ms` and refreshes immediately.
inline GraphRefreshDecision decide_graph_refresh(bool event_fired, bool currently_dirty, std::int64_t elapsed_ms,
                                                 int debounce_ms) {
  const bool dirty = currently_dirty || event_fired;
  if (!dirty) {
    return {false, false};  // nothing pending
  }
  if (elapsed_ms < static_cast<std::int64_t>(debounce_ms)) {
    return {false, true};  // pending, but still inside the debounce window
  }
  return {true, false};  // service the pending change and clear the latch
}

/// How far the entity cache has caught up with the ROS graph.
struct DiscoveryRefreshStatus {
  /// Refresh passes completed since start. Every pass counts: graph change, backstop timer,
  /// plugin notification, manifest reload.
  std::uint64_t passes{0};
  /// A graph change was seen and its refresh pass has not completed yet.
  bool pending{false};
};

/// Keeps GET /health's discovery.refresh. Free of ROS so the order of its
/// updates is unit-tested: a client waits on these two values, so an update
/// one step early would let it read the cache before the pass wrote it.
/// A client in the gateway's process (a gtest) can block on a change with
/// wait_until() instead of polling.
class RefreshTracker {
 public:
  DiscoveryRefreshStatus status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
  }

  /// A graph change was seen; its pass waits for the debounce window.
  void set_pending(bool pending) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (status_.pending == pending) {
        return;  // called on every graph tick: wake waiters only on a change
      }
      status_.pending = pending;
    }
    changed_.notify_all();
  }

  /// Runs one refresh pass. `pass` writes the cache; the count moves only
  /// after it returns, also when it throws, so a client that sees the count
  /// grow reads the cache that pass wrote. Returns the count this pass set:
  /// each pass gets its own number, also when two passes end together.
  template <class Pass>
  std::uint64_t run_pass(Pass && pass) {
    try {
      pass();
    } catch (...) {
      count_pass();
      throw;
    }
    return count_pass();
  }

  /// The graph-event path: the change stays pending while its pass runs.
  /// After it, `still_pending()` decides: true when another change came in
  /// during the pass and waits for the next one.
  template <class Pass, class StillPending>
  void run_graph_pass(Pass && pass, StillPending && still_pending) {
    set_pending(true);
    pass();
    set_pending(still_pending());
  }

  /// Blocks until `done(status)` holds or `deadline` passes; returns the last
  /// value of `done`. `done` runs under the tracker's lock: keep it short.
  template <class Done>
  bool wait_until(std::chrono::steady_clock::time_point deadline, Done && done) const {
    std::unique_lock<std::mutex> lock(mutex_);
    return changed_.wait_until(lock, deadline, [&] {
      return done(status_);
    });
  }

 private:
  std::uint64_t count_pass() {
    std::uint64_t passes = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      passes = ++status_.passes;
    }
    changed_.notify_all();
    return passes;
  }

  mutable std::mutex mutex_;
  mutable std::condition_variable changed_;
  DiscoveryRefreshStatus status_;
};

}  // namespace ros2_medkit_gateway
