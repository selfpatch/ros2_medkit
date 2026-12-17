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
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <rmw/rmw.h>

#include "ros2_medkit_integration_tests/crash_backtrace.hpp"

namespace ros2_medkit_integration_tests {

/**
 * @brief Says where a demo node's shutdown is stuck.
 *
 * Once the signal thread has taken SIGINT, nothing handles a second signal, so a
 * demo node stuck in teardown ignores launch's SIGTERM and dies only by SIGKILL,
 * silently. If teardown has not finished `after` the signal, this prints the step
 * it is in and each thread's state to stderr, then ends the process: with status
 * 0 only on Fast DDS in the node destructor step, else 1 (see watch() for why). A
 * normal shutdown prints nothing.
 */
class TeardownReport {
 public:
  /// The one step whose hang on Fast DDS is a known Fast DDS bug, not ours.
  static constexpr const char * kNodeDestructor = "node destructor";

  explicit TeardownReport(std::chrono::seconds after) : after_(after) {
  }

  /// `base` times MEDKIT_TEST_TIME_SCALE (the factor the sanitizer jobs set);
  /// unset, unparseable or below 1 means no scaling, as in the Python tests.
  static std::chrono::seconds scaled(std::chrono::seconds base) {
    const char * env = std::getenv("MEDKIT_TEST_TIME_SCALE");
    char * end = nullptr;
    const double scale = env ? std::strtod(env, &end) : 1.0;
    if (!env || end == env || !(scale >= 1.0)) {
      return base;
    }
    return std::chrono::seconds(static_cast<long long>(static_cast<double>(base.count()) * scale + 0.5));
  }
  ~TeardownReport() {
    finish();
  }
  TeardownReport(const TeardownReport &) = delete;
  TeardownReport & operator=(const TeardownReport &) = delete;
  TeardownReport(TeardownReport &&) = delete;
  TeardownReport & operator=(TeardownReport &&) = delete;

  /// Called by the signal thread when the signal arrives.
  void start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!done_ && !thread_.joinable()) {
      thread_ = std::thread([this]() {
        watch();
      });
    }
  }

  /// `name` must be a string literal.
  void step(const char * name) {
    step_.store(name);
  }

  void finish() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      done_ = true;
    }
    cv_.notify_all();
    std::thread thread;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      thread.swap(thread_);
    }
    if (thread.joinable()) {
      thread.join();
    }
  }

 private:
  void watch() {
    std::unique_lock<std::mutex> lock(mutex_);
    if (cv_.wait_for(lock, after_, [this]() {
          return done_;
        })) {
      return;
    }
    lock.unlock();
    try {
      print();
    } catch (...) {
      fprintf(stderr, "[demo_node] teardown report failed\n");
    }
    // The node's work ended with the signal; only DDS teardown is left. Fast DDS 3.6
    // can deadlock there for good (eProsima/Fast-DDS#6502: a receive thread holds the
    // PDP mutex while it waits for the event thread, which waits for the PDP mutex), and
    // the node would then sit until launch's SIGKILL 75 s later, failing the test. Waiting
    // longer cannot help, so end the process here. The lines above stay in the log.
    // Only that known Fast DDS hang ends with status 0, so status 0 hides it: the stacks
    // in PR 975 show it in the node destructor. A stuck spin, executor.remove_node or any
    // other step, or a stuck teardown on another RMW, is a hang of our own (or a new one)
    // and must fail the test.
    const int status = fast_dds() && std::string_view(step_.load()) == kNodeDestructor ? 0 : 1;
    fprintf(stderr, "[demo_node] exiting without finishing teardown (status %d)\n", status);
    fflush(stderr);
    _exit(status);
  }

  static bool fast_dds() {
    const char * id = rmw_get_implementation_identifier();
    return id != nullptr && std::string_view(id).rfind("rmw_fastrtps", 0) == 0;
  }

  void print() const {
    fprintf(stderr, "[demo_node] teardown stuck in %s %lld s after the shutdown signal\n", step_.load(),
            static_cast<long long>(after_.count()));
    std::error_code ec;
    for (const auto & task : std::filesystem::directory_iterator("/proc/self/task", ec)) {
      std::string comm;
      std::string state;
      std::string wchan;
      std::ifstream(task.path() / "comm") >> comm;
      std::ifstream status(task.path() / "status");
      for (std::string line; std::getline(status, line);) {
        if (line.rfind("State:", 0) == 0) {
          const auto start = line.find_first_not_of(" \t", 6);
          state = start == std::string::npos ? "" : line.substr(start);
          break;
        }
      }
      std::ifstream(task.path() / "wchan") >> wchan;
      fprintf(stderr, "[demo_node]   thread %s %s: %s wchan=%s\n", task.path().filename().c_str(), comm.c_str(),
              state.c_str(), wchan.c_str());
    }
    fflush(stderr);
  }

  const std::chrono::seconds after_;
  std::atomic<const char *> step_{"spin"};
  std::mutex mutex_;
  std::condition_variable cv_;
  bool done_{false};
  std::thread thread_;
};

/**
 * @brief Run a demo node with a graceful, race-free shutdown.
 *
 * Integration-test shutdowns used to flake on a rotating cast of demo
 * binaries with errors like:
 *
 *   "Unexpected condition: string capacity was zero for allocated data!
 *    Exiting."  (rosidl_runtime_c / exit 255)
 *
 * Root cause: rclcpp's default SIGINT handler calls rclcpp::shutdown()
 * asynchronously from a signal context, which invalidates the shared
 * rcl context mid-run. An in-flight timer callback can then be holding
 * a rosidl message whose string fields point at allocator state that is
 * already partially torn down; destruction aborts.
 *
 * Pattern used here (following "signalfd / sigwait thread" best practice):
 *
 *   1. Block SIGINT / SIGTERM in the main thread before any rclcpp work.
 *   2. Call rclcpp::init with `SignalHandlerOptions::None` so rclcpp does
 *      NOT install its own handlers on top.
 *   3. Construct the node + executor with signals still blocked.
 *   4. Spawn a dedicated sigwait thread that blocks on sigwait() for
 *      SIGINT / SIGTERM and, on arrival, sets a stop flag and calls
 *      executor.cancel() to wake the spin loop from a known-good thread
 *      context.
 *   5. The main thread spins in bounded steps until the flag is set. A
 *      signal that arrives while the node is still being built is not lost:
 *      cancel() before spinning starts does nothing, the flag stays set.
 *      The main thread then removes the node from the executor and resets
 *      the shared_ptr while the rcl context is still valid. Message /
 *      publisher destructors therefore run against a consistent allocator
 *      and cannot trip the rosidl sequence-invariant abort.
 *   6. rclcpp::shutdown() is called last, AFTER everything is destroyed.
 *
 * Usage:
 *
 *   int main(int argc, char ** argv) {
 *     return ros2_medkit_integration_tests::run_demo_node(argc, argv, [] {
 *       return std::make_shared<MyDemoNode>();
 *     });
 *   }
 *
 * The factory is called with signals already blocked and rclcpp::init
 * already complete, so node constructors can create publishers / timers
 * freely.
 */
inline int run_demo_node(int argc, char ** argv, const std::function<std::shared_ptr<rclcpp::Node>()> & node_factory) {
  // Installed first: a fatal signal anywhere below, including inside the DDS
  // stack while the participant is being created, then names its frames instead
  // of leaving an exit status and no output.
  install_crash_backtrace();

  sigset_t mask;
  sigset_t old;
  sigemptyset(&mask);
  sigaddset(&mask, SIGINT);
  sigaddset(&mask, SIGTERM);
  if (pthread_sigmask(SIG_BLOCK, &mask, &old) != 0) {
    return 1;
  }

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

  int exit_code = 0;
  // Below launch's SIGINT-to-SIGTERM wait (30 s in launch_helpers.py, 5 s by default).
  // Scaled for the sanitizer jobs (x3: 12 s), still below the 30 s of launch_helpers.
  TeardownReport teardown_report(TeardownReport::scaled(std::chrono::seconds(4)));
  {
    auto node = node_factory();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    std::atomic<bool> stop_requested{false};
    std::thread signal_thread([&executor, &mask, &stop_requested, &teardown_report] {
      int signum = 0;
      // sigwait blocks until SIGINT / SIGTERM arrives. Every thread inherits
      // the blocked mask from the main thread so the signal is queued until
      // this one consumes it, no matter which thread the kernel delivers it
      // to.
      while (true) {
        const int rc = sigwait(&mask, &signum);
        if (rc == 0) {
          break;
        }
        // EINTR can theoretically fire; retry.
      }
      teardown_report.start();
      stop_requested.store(true);
      executor.cancel();
    });

    while (!stop_requested.load()) {
      executor.spin_once(std::chrono::milliseconds(100));
    }

    // signal_thread has consumed the signal and is about to exit.
    if (signal_thread.joinable()) {
      signal_thread.join();
    }

    teardown_report.step("executor.remove_node");
    executor.remove_node(node);
    teardown_report.step(TeardownReport::kNodeDestructor);
    node.reset();
    teardown_report.step("executor destructor");
  }

  teardown_report.step("rclcpp::shutdown");
  rclcpp::shutdown();
  teardown_report.finish();
  // Restore the caller's signal mask for completeness.
  pthread_sigmask(SIG_SETMASK, &old, nullptr);
  return exit_code;
}

}  // namespace ros2_medkit_integration_tests
