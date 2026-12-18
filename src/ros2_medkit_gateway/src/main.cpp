// Copyright 2025-2026 bburda, mfaferek93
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

#include <poll.h>
#include <pthread.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/eventfd.h>
#else
#include <fcntl.h>
#include <sys/select.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cinttypes>
#include <condition_variable>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "ros2_medkit_gateway/core/callback_activity.hpp"
#include "ros2_medkit_gateway/core/thread_pool_config.hpp"
#include "ros2_medkit_gateway/data/ros2_topic_data_provider.hpp"
#include "ros2_medkit_gateway/gateway_node.hpp"
#include "ros2_medkit_gateway/ros2_common/ros2_subscription_executor.hpp"
#include "ros2_medkit_serialization/json_serializer.hpp"

namespace {

// Declare operator-tunable parameters for Ros2SubscriptionExecutor and
// Ros2TopicDataProvider. Every knob is clamped to a conservative range
// because a runaway value here (e.g. queue_depth=1e9) can starve the gateway
// process for memory. Defaults mirror the Config{} constructors so the stock
// deployment behaviour is unchanged.
//
// Every clamp that fires is logged. A silent coercion leaves the config file
// and the running process disagreeing with nothing in between to show it, and
// the symptom of a wrong value (a slow or jittery gateway) shows up far from
// the cause. The message shape matches the sibling clamps in gateway_node.cpp
// so every coerced parameter reads the same way in a log.
ros2_medkit_gateway::ros2_common::Ros2SubscriptionExecutor::Config declare_executor_config(rclcpp::Node & node) {
  ros2_medkit_gateway::ros2_common::Ros2SubscriptionExecutor::Config cfg;

  const auto queue_depth = node.declare_parameter<int64_t>("subscription_executor.max_queue_depth", 256);
  const auto queue_depth_used = std::clamp<int64_t>(queue_depth, 16, 4096);
  if (queue_depth_used != queue_depth) {
    RCLCPP_WARN(node.get_logger(), "subscription_executor.max_queue_depth %" PRId64 " clamped to %" PRId64, queue_depth,
                queue_depth_used);
  }
  cfg.max_queue_depth = static_cast<std::size_t>(queue_depth_used);

  const auto watchdog_ms = node.declare_parameter<int64_t>("subscription_executor.watchdog_threshold_ms", 5000);
  const auto watchdog_ms_used = std::clamp<int64_t>(watchdog_ms, 100, 60000);
  if (watchdog_ms_used != watchdog_ms) {
    RCLCPP_WARN(node.get_logger(), "subscription_executor.watchdog_threshold_ms %" PRId64 " clamped to %" PRId64,
                watchdog_ms, watchdog_ms_used);
  }
  cfg.watchdog_threshold = std::chrono::milliseconds{watchdog_ms_used};

  const auto watchdog_tick = node.declare_parameter<int64_t>("subscription_executor.watchdog_tick_ms", 1000);
  const auto watchdog_tick_used = std::clamp<int64_t>(watchdog_tick, 10, 10000);
  if (watchdog_tick_used != watchdog_tick) {
    RCLCPP_WARN(node.get_logger(), "subscription_executor.watchdog_tick_ms %" PRId64 " clamped to %" PRId64,
                watchdog_tick, watchdog_tick_used);
  }
  cfg.watchdog_tick = std::chrono::milliseconds{watchdog_tick_used};

  const auto graph_tick = node.declare_parameter<int64_t>("subscription_executor.graph_poll_tick_ms", 100);
  const auto graph_tick_used = std::clamp<int64_t>(graph_tick, 10, 10000);
  if (graph_tick_used != graph_tick) {
    RCLCPP_WARN(node.get_logger(), "subscription_executor.graph_poll_tick_ms %" PRId64 " clamped to %" PRId64,
                graph_tick, graph_tick_used);
  }
  cfg.graph_poll_tick = std::chrono::milliseconds{graph_tick_used};

  return cfg;
}

ros2_medkit_gateway::Ros2TopicDataProvider::Config declare_data_provider_config(rclcpp::Node & node) {
  ros2_medkit_gateway::Ros2TopicDataProvider::Config cfg;
  cfg.gateway_name = node.get_name();
  cfg.gateway_namespace = node.get_namespace();

  const auto pool_size = node.declare_parameter<int64_t>("data_provider.max_pool_size", 256);
  const auto pool_size_used = std::clamp<int64_t>(pool_size, 1, 4096);
  if (pool_size_used != pool_size) {
    RCLCPP_WARN(node.get_logger(), "data_provider.max_pool_size %" PRId64 " clamped to %" PRId64, pool_size,
                pool_size_used);
  }
  cfg.max_pool_size = static_cast<std::size_t>(pool_size_used);

  const auto cold_cap = node.declare_parameter<int64_t>("data_provider.cold_wait_cap", 4);
  const auto cold_cap_used = std::clamp<int64_t>(cold_cap, 0, 1024);
  if (cold_cap_used != cold_cap) {
    RCLCPP_WARN(node.get_logger(), "data_provider.cold_wait_cap %" PRId64 " clamped to %" PRId64, cold_cap,
                cold_cap_used);
  }
  cfg.cold_wait_cap = static_cast<std::size_t>(cold_cap_used);

  const auto max_parallel = node.declare_parameter<int64_t>("data_provider.max_parallel_samples", 8);
  const auto max_parallel_used = std::clamp<int64_t>(max_parallel, 1, 256);
  if (max_parallel_used != max_parallel) {
    RCLCPP_WARN(node.get_logger(), "data_provider.max_parallel_samples %" PRId64 " clamped to %" PRId64, max_parallel,
                max_parallel_used);
  }
  cfg.max_parallel_samples = static_cast<std::size_t>(max_parallel_used);

  const auto idle_safety_s = node.declare_parameter<int64_t>("data_provider.idle_safety_net_sec", 15 * 60);
  const auto idle_safety_s_used = std::clamp<int64_t>(idle_safety_s, 0, 24 * 3600);
  if (idle_safety_s_used != idle_safety_s) {
    RCLCPP_WARN(node.get_logger(), "data_provider.idle_safety_net_sec %" PRId64 " clamped to %" PRId64, idle_safety_s,
                idle_safety_s_used);
  }
  cfg.idle_safety_net = std::chrono::seconds{idle_safety_s_used};

  const auto idle_sweep_s = node.declare_parameter<int64_t>("data_provider.idle_sweep_tick_sec", 60);
  const auto idle_sweep_s_used = std::clamp<int64_t>(idle_sweep_s, 0, 3600);
  if (idle_sweep_s_used != idle_sweep_s) {
    RCLCPP_WARN(node.get_logger(), "data_provider.idle_sweep_tick_sec %" PRId64 " clamped to %" PRId64, idle_sweep_s,
                idle_sweep_s_used);
  }
  cfg.idle_sweep_tick = std::chrono::seconds{idle_sweep_s_used};

  return cfg;
}

sigset_t shutdown_signal_set() {
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  return signals;
}

// The one thread with SIGINT and SIGTERM unblocked while the gateway runs. Under TSan a signal on
// a thread parked in a mutex wait runs only once that thread gets the mutex.
class ShutdownSignalThread {
 public:
  ShutdownSignalThread() : wake_fd_(make_wake_fd(write_fd_)) {
    if (wake_fd_ < 0) {
      throw std::runtime_error(std::string("could not create the signal thread wake fd: ") + std::strerror(errno));
    }
    sigset_t wait_mask;
    pthread_sigmask(SIG_BLOCK, nullptr, &wait_mask);
    sigdelset(&wait_mask, SIGINT);
    sigdelset(&wait_mask, SIGTERM);
    try {
      thread_ = std::thread(wait_for_signals, wake_fd_, wait_mask);
    } catch (...) {
      close_wake_fds();
      throw;
    }
  }

  // Woken by a write to the wake fd, never by a signal.
  // The destroying thread then unblocks the signals, so one sent after the join still arrives.
  ~ShutdownSignalThread() {
    const uint64_t one = 1;
    if (write(write_fd_, &one, sizeof(one)) == static_cast<ssize_t>(sizeof(one))) {
      thread_.join();
      close_wake_fds();
    } else {
      thread_.detach();  // it cannot be woken; it reads only its own copies
    }
    const sigset_t signals = shutdown_signal_set();
    pthread_sigmask(SIG_UNBLOCK, &signals, nullptr);
  }

  ShutdownSignalThread(const ShutdownSignalThread &) = delete;
  ShutdownSignalThread & operator=(const ShutdownSignalThread &) = delete;
  ShutdownSignalThread(ShutdownSignalThread &&) = delete;
  ShutdownSignalThread & operator=(ShutdownSignalThread &&) = delete;

 private:
  // Linux: an eventfd, read and written through the same descriptor. Elsewhere (macOS has no
  // eventfd): a pipe, written at write_fd and waited on at the returned read end.
  static int make_wake_fd(int & write_fd) {
#ifdef __linux__
    write_fd = eventfd(0, EFD_CLOEXEC);
    return write_fd;
#else
    int fds[2];
    if (pipe(fds) != 0) {
      return -1;
    }
    fcntl(fds[0], F_SETFD, FD_CLOEXEC);
    fcntl(fds[1], F_SETFD, FD_CLOEXEC);
    write_fd = fds[1];
    return fds[0];
#endif
  }

  void close_wake_fds() {
    close(wake_fd_);
    if (write_fd_ != wake_fd_) {
      close(write_fd_);
    }
  }

  static void wait_for_signals(int wake_fd, sigset_t wait_mask) {
    // ppoll / pselect unblock the signals only while they wait, so their handler runs inside them.
#ifdef __linux__
    pollfd wake{wake_fd, POLLIN, 0};
    while (ppoll(&wake, 1, nullptr, &wait_mask) < 0) {
#else
    fd_set wake;
    FD_ZERO(&wake);
    FD_SET(wake_fd, &wake);
    while (pselect(wake_fd + 1, &wake, nullptr, nullptr, nullptr, &wait_mask) < 0) {
      FD_ZERO(&wake);
      FD_SET(wake_fd, &wake);
#endif
      if (errno != EINTR) {
        fprintf(stderr, "[ros2_medkit_gateway] signal thread: wait failed: %s\n", std::strerror(errno));
        return;
      }
    }
  }

  int write_fd_ = -1;
  int wake_fd_;
  std::thread thread_;
};

// After a shutdown, executor.spin() returns once every executor thread is back from its callback,
// then main() tears the gateway down step by step. When finish() has not been called `after` the
// shutdown began, this prints once the step main() is in, which gateway timer callbacks are still
// running and the state of every thread. It writes to stderr itself, not
// through the ROS logger: a thread stuck while logging holds the logging mutex.
class ShutdownStallReport {
 public:
  ShutdownStallReport(rclcpp::Context::SharedPtr context, const ros2_medkit_gateway::CallbackActivity & activity,
                      std::chrono::seconds after)
    : context_(std::move(context)), activity_(activity), after_(after) {
    // The thread first: if it cannot start, no callback is left holding a dangling `this`.
    thread_ = std::thread([this] {
      run();
    });
    try {
      handle_ = context_->add_pre_shutdown_callback([this] {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          shutdown_at_ = std::chrono::steady_clock::now();
          shutdown_ = true;
        }
        cv_.notify_all();
      });
    } catch (...) {
      finish();
      throw;
    }
  }

  ~ShutdownStallReport() {
    context_->remove_pre_shutdown_callback(handle_);
    finish();
  }

  /// The teardown step main() is in. `name` must be a string literal.
  void step(const char * name) {
    step_.store(name);
  }

  /// Ends the wait; the report is not printed after this.
  void finish() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      returned_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  ShutdownStallReport(const ShutdownStallReport &) = delete;
  ShutdownStallReport & operator=(const ShutdownStallReport &) = delete;
  ShutdownStallReport(ShutdownStallReport &&) = delete;
  ShutdownStallReport & operator=(ShutdownStallReport &&) = delete;

 private:
  void run() {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this] {
      return shutdown_ || returned_;
    });
    if (cv_.wait_for(lock, after_, [this] {
          return returned_;
        })) {
      return;
    }
    const auto shutdown_at = shutdown_at_;
    lock.unlock();
    try {
      print(shutdown_at);
    } catch (...) {
      fprintf(stderr, "[ros2_medkit_gateway] shutdown: the stall report failed\n");
    }
  }

  void print(std::chrono::steady_clock::time_point shutdown_at) const {
    const auto now = std::chrono::steady_clock::now();
    const auto seconds_since = [now](std::chrono::steady_clock::time_point t) {
      return std::chrono::duration<double>(now - t).count();
    };
    fprintf(stderr, "[ros2_medkit_gateway] shutdown: still in %s %.1f s after the shutdown\n", step_.load(),
            seconds_since(shutdown_at));
    const auto running = activity_.running();
    if (running.empty()) {
      fprintf(stderr,
              "[ros2_medkit_gateway] shutdown: no instrumented gateway timer is running; another timer, or a "
              "subscription, service or plugin callback, may be\n");
    }
    for (const auto & entry : running) {
      fprintf(stderr, "[ros2_medkit_gateway] shutdown: still running: %s on thread %ld for %.1f s\n", entry.name,
              entry.tid, seconds_since(entry.since));
    }
#ifdef __linux__
    std::error_code ec;
    for (const auto & task : std::filesystem::directory_iterator("/proc/self/task", ec)) {
      const auto dir = task.path();
      std::string comm;
      std::string state;
      std::string wchan;
      std::ifstream(dir / "comm") >> comm;
      std::ifstream status(dir / "status");
      for (std::string line; std::getline(status, line);) {
        if (line.rfind("State:", 0) == 0) {
          const auto start = line.find_first_not_of(" \t", 6);
          state = start == std::string::npos ? "" : line.substr(start);
          break;
        }
      }
      std::ifstream(dir / "wchan") >> wchan;
      fprintf(stderr, "[ros2_medkit_gateway] shutdown: thread %s %s: %s, wchan %s\n", dir.filename().c_str(),
              comm.c_str(), state.c_str(), wchan.empty() ? "?" : wchan.c_str());
    }
#endif
    fflush(stderr);
  }

  rclcpp::Context::SharedPtr context_;
  const ros2_medkit_gateway::CallbackActivity & activity_;
  const std::chrono::seconds after_;
  rclcpp::PreShutdownCallbackHandle handle_;
  std::mutex mutex_;
  std::condition_variable cv_;
  bool shutdown_{false};
  bool returned_{false};
  std::atomic<const char *> step_{"executor.spin()"};
  std::chrono::steady_clock::time_point shutdown_at_;
  std::thread thread_;
};

}  // namespace

int main(int argc, char ** argv) {
  // SIGINT and SIGTERM stay blocked in every thread but ShutdownSignalThread, which starts at the
  // end of startup. A signal before that is held: a shutdown while GatewayNode is built aborts,
  // because rclcpp's NodeGraph::get_graph_event clears its listener flag before add_node fails and
  // ~NodeGraph then throws.
  const sigset_t shutdown_signals = shutdown_signal_set();
  if (pthread_sigmask(SIG_BLOCK, &shutdown_signals, nullptr) != 0) {
    fprintf(stderr, "[ros2_medkit_gateway] Fatal: could not block SIGINT and SIGTERM\n");
    return 1;
  }

  bool ros_inited = false;
  try {
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    ros_inited = true;

    auto node = std::make_shared<ros2_medkit_gateway::GatewayNode>();

    // MultiThreadedExecutor for the gateway node. Issue #440: the thread count
    // is bounded by the server.executor_threads parameter (default 2) instead of
    // rclcpp's default (host cores, minimum 2), so the footprint does not grow
    // with the host core count.
    //
    // What the count buys (issue #575): the response callbacks of the blocking
    // RPC clients (generic service clients + the per-action client trio) live
    // in a shared Reentrant callback group (ros2_common/callback_groups.hpp),
    // so with 2+ threads a service/action response is dispatched even while a
    // default-group callback (e.g. a discovery refresh pass) is running. The
    // node's timers, graph events and the SSE-fault / trigger-fault / rosout
    // subscriptions stay in the default MutuallyExclusive group by design -
    // refresh passes must stay serialized and those subscriptions rely on
    // in-order delivery; per-action status subscriptions sit in their own
    // MutuallyExclusive group, ordered but decoupled from the default group.
    // A single thread is still safe: a Reentrant group does not require a
    // second thread, and the blocking wait for an RPC runs on the cpp-httplib
    // pool thread (a separate server_thread_), never on an executor thread,
    // so it cannot deadlock the executor; the fault transport additionally
    // uses its own private executor. The Ros2SubscriptionExecutor built below
    // owns its own internal single-threaded executor (spun from its worker
    // thread); the subscription node is intentionally not added here.
    const auto requested_executor_threads = node->get_parameter("server.executor_threads").as_int();
    const auto executor_threads = ros2_medkit_gateway::clamp_thread_count(requested_executor_threads, 1, 256);
    if (static_cast<int64_t>(executor_threads) != requested_executor_threads) {
      RCLCPP_WARN(node->get_logger(), "server.executor_threads %" PRId64 " clamped to %zu", requested_executor_threads,
                  executor_threads);
    }
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), executor_threads);
    executor.add_node(node);
    RCLCPP_INFO(node->get_logger(), "Main executor bounded to %zu threads", executor_threads);

    // Stand up the ROS 2 subscription executor + topic data provider.
    // Issue #375: all subscription create/destroy calls are funneled through the
    // serial worker owned by sub_exec, eliminating the rcl hash-map race that
    // previously killed /data on Rolling (now Lyrical) when concurrent HTTP handler threads
    // created subscriptions on the same node.
    const auto exec_cfg = declare_executor_config(*node);
    auto dp_cfg = declare_data_provider_config(*node);
    dp_cfg.write_transport = node->get_topic_transport();

    // Issue #440: warn if the HTTP pool cannot cover the documented worst case.
    // Every SSE stream pins a worker for its lifetime and every cold-/data wait
    // parks one for up to topic_sample_timeout_sec, so a pool below
    // sse.max_clients + data_provider.cold_wait_cap can be fully starved (slow
    // bulk-data downloads also hold a worker, uncounted, so leave extra headroom
    // if you serve those concurrently). This is a misconfiguration warning, not a
    // hard error - an operator who knows their traffic stays under the cap may
    // run a smaller pool. Values are clamped the same way their consumers clamp
    // them, so the comparison reflects effective sizes. cold_wait_cap is read
    // from dp_cfg (already clamped above).
    //
    // Both re-reads below use the silent clamp on purpose. Each of these two
    // parameters is already reported by the site that owns it -
    // http_thread_pool_size by RESTServer, sse.max_clients by GatewayNode - and
    // logging the same coercion a second time here would train operators to
    // skim past the warning that matters.
    {
      const auto http_pool = ros2_medkit_gateway::clamp_thread_count(
          node->get_parameter("server.http_thread_pool_size").as_int(), 1, 1024);
      const auto sse_clients =
          ros2_medkit_gateway::clamp_thread_count(node->get_parameter("sse.max_clients").as_int(), 1, 1024);
      const auto needed = sse_clients + dp_cfg.cold_wait_cap;
      if (http_pool < needed) {
        RCLCPP_WARN(node->get_logger(),
                    "server.http_thread_pool_size (%zu) is below sse.max_clients (%zu) + "
                    "data_provider.cold_wait_cap (%zu) = %zu: a burst of SSE streams and cold /data "
                    "requests can starve the HTTP worker pool. Raise http_thread_pool_size, or lower "
                    "sse.max_clients / data_provider.cold_wait_cap, so the pool covers their sum.",
                    http_pool, sse_clients, dp_cfg.cold_wait_cap, needed);
      }
    }

    auto sub_exec = std::make_shared<ros2_medkit_gateway::ros2_common::Ros2SubscriptionExecutor>(node, exec_cfg);
    auto serializer = std::make_shared<ros2_medkit_serialization::JsonSerializer>();
    auto data_provider = std::make_shared<ros2_medkit_gateway::Ros2TopicDataProvider>(sub_exec, serializer, dp_cfg);
    node->set_topic_data_provider(data_provider);

    // Zero-config entity freeze-frames subscribe through the same serial worker
    // (issue #375). Wired here because the executor is built after the node; the
    // slot is dropped in ~GatewayNode, which runs after sub_exec.reset() below
    // and so takes the executor's shutdown fast path.
    node->init_entity_freeze_frame_capture(*sub_exec);

    // Route per-trigger topic subscriptions through the same serial worker
    // (issue #548): their callbacks are then dispatched on - and drained by -
    // the executor at teardown, so a subscription cannot fire on a partially
    // destroyed subscriber. shutdown_trigger_subscriber() below drops those
    // subscriptions while sub_exec is still alive.
    node->set_trigger_subscription_executor(*sub_exec);
    // Config-less threshold-rule (fault-trigger) engine (issue #235). Started
    // here so its evaluation loop sees loaded plugins; joined in ~GatewayNode.
    node->init_fault_trigger_engine();

    // A signal that arrived during startup is delivered once signal_thread waits, and shuts the
    // context down, so spin returns at once and the teardown below runs. init() with None already
    // counts as installed. signal_thread is joined when this scope ends, on every path.
    // Built before signal_thread, so a shutdown signal always finds it waiting. The delay must stay
    // below the time launch waits after SIGINT before it escalates: gateway.launch.py and
    // gateway_https.launch.py use launch's default, SIGTERM after 5 s (which does not stop a
    // stuck gateway) and SIGKILL 5 s later; launch_helpers.py sets sigterm_timeout to 30 s.
    constexpr std::chrono::seconds kShutdownStallReportAfter{4};
    ShutdownStallReport stall_report(node->get_node_base_interface()->get_context(), node->callback_activity(),
                                     kShutdownStallReportAfter);
    rclcpp::uninstall_signal_handlers();
    if (!rclcpp::install_signal_handlers()) {
      throw std::runtime_error("could not install the rclcpp signal handlers");
    }
    const ShutdownSignalThread signal_thread;

    // Spin in a try/catch so an uncaught handler exception falls through to the
    // explicit teardown block below. Without this, an escaping throw bypasses
    // the teardown ordering and triggers exactly the rclcpp abort described
    // there (~GatewayNode running against a dead executor, exit -6).
    try {
      executor.spin();
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(node->get_logger(), "Executor.spin() threw an unhandled exception: %s. Falling through to teardown.",
                   ex.what());
    } catch (...) {
      RCLCPP_ERROR(node->get_logger(), "Executor.spin() threw an unknown exception. Falling through to teardown.");
    }

    // Teardown order (issue #375): stack-unwind destructs executor before node
    // which leaves ~GatewayNode running against a dead executor. Newer rclcpp
    // (Lyrical; recent Jazzy patch releases) asserts 'node needs to be
    // associated with an executor' and aborts with exit -6 when the managers'
    // shutdown paths touch service clients. Explicit teardown avoids that:
    //   1. stop + join the REST server FIRST, so no httplib handler thread can
    //      be mid-subscribe()/unsubscribe() (which dereference sub_exec through
    //      the trigger subscriber, and the data provider likewise) when the
    //      subscription executor is freed in step 4 (issue #548). ~GatewayNode
    //      calls stop_rest_server() again; it is idempotent.
    //   2. detach the provider from GatewayNode so the managers stop using it
    //      before we drop it (GatewayNode otherwise holds a shared_ptr that
    //      would keep the provider alive past data_provider.reset()).
    //   3. shut down the trigger topic subscriber so its per-trigger
    //      subscriptions are destroyed on - and drained by - the subscription
    //      worker while sub_exec is still alive (issue #548).
    //   4. drop the provider (clears pool entries via the subscription worker)
    //   5. reset sub_exec (joins worker, tears down internal subscription executor)
    //   6. remove the gateway node from the executor and drop our ref so
    //      ~GatewayNode runs with the executor still alive.
    // Each step is named for the stall report: the gateway can also hang after spin() returned.
    stall_report.step("node->stop_rest_server()");
    node->stop_rest_server();
    stall_report.step("node->set_topic_data_provider(nullptr)");
    node->set_topic_data_provider(nullptr);
    stall_report.step("node->shutdown_trigger_subscriber()");
    node->shutdown_trigger_subscriber();
    stall_report.step("data_provider.reset()");
    data_provider.reset();
    stall_report.step("sub_exec.reset()");
    sub_exec.reset();
    stall_report.step("executor.remove_node()");
    executor.remove_node(node);
    stall_report.step("node destructor");
    node.reset();

    stall_report.step("rclcpp::shutdown()");
    rclcpp::shutdown();
    stall_report.finish();
  } catch (const ros2_medkit_gateway::StartStopped &) {
    // A stop during the bind wait ends the start the way a stop during startup ends it: exit 0.
    if (ros_inited && rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 0;
  } catch (const std::exception & ex) {
    fprintf(stderr, "[ros2_medkit_gateway] Fatal exception in main: %s\n", ex.what());
    if (ros_inited && rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  } catch (...) {
    fprintf(stderr, "[ros2_medkit_gateway] Fatal unknown exception in main\n");
    if (ros_inited && rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  return 0;
}
