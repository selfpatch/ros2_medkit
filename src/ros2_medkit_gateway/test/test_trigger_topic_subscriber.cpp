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

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <std_msgs/msg/int32.hpp>

#include "ros2_medkit_gateway/ros2/trigger_topic_subscriber.hpp"
#include "ros2_medkit_gateway/ros2_common/ros2_subscription_executor.hpp"

using namespace std::chrono_literals;
using ros2_medkit_gateway::TriggerTopicSubscriber;
using ros2_medkit_gateway::ros2_common::Ros2SubscriptionExecutor;

namespace ros2_medkit_gateway {

// Friend shim: reach the private retry hook and the pending_/live_ maps so a
// test can drive the retry path deterministically (the retry timer would take
// triggers.topic_retry_interval_ms) and assert the pending -> live transition.
struct TriggerTopicSubscriberTestAccess {
  static void run_retry(TriggerTopicSubscriber & s) {
    s.retry_pending_subscriptions();
  }

  static std::size_t pending_count(TriggerTopicSubscriber & s) {
    std::lock_guard<std::mutex> lock(s.mutex_);
    return s.pending_.size();
  }
  static std::size_t live_count(TriggerTopicSubscriber & s) {
    std::lock_guard<std::mutex> lock(s.mutex_);
    return s.live_.size();
  }
  static std::chrono::nanoseconds time_until_retry(TriggerTopicSubscriber & s) {
    return s.retry_timer_->time_until_trigger();
  }
  static Ros2SubscriptionExecutor * executor(TriggerTopicSubscriber & s) {
    return s.sub_exec_.load(std::memory_order_acquire);
  }
  // Move the creation time of a pending handle back, so a test can put it on
  // either side of the pending timeout without waiting.
  static void age_pending(TriggerTopicSubscriber & s, const std::string & handle_key,
                          std::chrono::steady_clock::duration by) {
    std::lock_guard<std::mutex> lock(s.mutex_);
    s.pending_.at(handle_key).created_at -= by;
  }
};

}  // namespace ros2_medkit_gateway

using ros2_medkit_gateway::TriggerTopicSubscriberTestAccess;

class TriggerTopicSubscriberTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {
    node_ = std::make_shared<rclcpp::Node>("trigger_sub_test_gateway");
    // Publishers live on a separate node kept OFF the executor (same reason as
    // the data-provider test: a publisher-owning node iterated by a spinning
    // MultiThreadedExecutor races its internal hash map under TSan).
    publisher_node_ = std::make_shared<rclcpp::Node>("trigger_sub_test_publisher");
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this] {
      executor_->spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!executor_->is_spinning()) {
      std::this_thread::yield();
    }
    sub_exec_ = std::make_shared<Ros2SubscriptionExecutor>(node_);
    subscriber_ = std::make_unique<TriggerTopicSubscriber>(node_.get());
  }

  // Stop spinning node_ before a test replaces the subscriber. Creating a timer
  // makes the executor collect entities, and during that it holds a copy of
  // the timer. If shutdown() resets our copy then, the executor frees the timer
  // inside librclcpp, which TSan cannot see, and TSan reports a race on our
  // reset(). The tests that rebuild the subscriber do not need the spin.
  void stop_spin() {
    executor_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
  }

  void TearDown() override {
    // Stop the main executor first: a short test reaches here right after
    // SetUp created the retry timer, so shutdown() would hit the same window
    // stop_spin() describes. Then drain the subscriber's slots on the
    // still-live subscription worker before it is destroyed, then tear down.
    stop_spin();
    subscriber_->shutdown();
    subscriber_.reset();
    sub_exec_.reset();
    executor_.reset();
    publisher_node_.reset();
    node_.reset();
  }

  // Wait until node_ has discovered a publisher for `topic` (so the retry path
  // can resolve its type from the graph). Returns false on timeout.
  bool wait_for_topic_discovered(const std::string & topic) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      auto names = node_->get_topic_names_and_types();
      if (names.count(topic) != 0) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::Node> publisher_node_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::shared_ptr<Ros2SubscriptionExecutor> sub_exec_;
  std::unique_ptr<TriggerTopicSubscriber> subscriber_;
};

// A subscribe() that arrives before the subscription executor is wired (the
// startup window: persistent restore in the ctor, or an early POST) must NOT
// throw. It is queued as pending, and once the executor is wired the retry
// path creates the real slot, which then delivers samples.
TEST_F(TriggerTopicSubscriberTest, DefersBeforeWiringThenResolvesAfterRetry) {
  const std::string topic = "/trigger_sub_test_topic";
  auto pub = publisher_node_->create_publisher<std_msgs::msg::Int32>(topic, 10);
  ASSERT_TRUE(wait_for_topic_discovered(topic));

  std::atomic<int> hits{0};
  auto cb = [&hits](const nlohmann::json & /*sample*/) {
    hits.fetch_add(1, std::memory_order_relaxed);
  };

  // Subscribe with the executor still unwired: must not throw, and the handle
  // is parked in pending_ (no live slot yet).
  ASSERT_NO_THROW(subscriber_->subscribe(topic, /*msg_type=*/"", "handle_1", cb));
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::pending_count(*subscriber_), 1u);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::live_count(*subscriber_), 0u);

  // Wire the executor and run one retry tick: the pending handle resolves its
  // type from the graph and becomes a live slot.
  subscriber_->set_subscription_executor(sub_exec_.get());
  TriggerTopicSubscriberTestAccess::run_retry(*subscriber_);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::pending_count(*subscriber_), 0u);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::live_count(*subscriber_), 1u);

  // The live slot delivers: publish until the callback fires (bounded).
  std_msgs::msg::Int32 msg;
  msg.data = 42;
  for (int i = 0; i < 60 && hits.load(std::memory_order_relaxed) == 0; ++i) {
    pub->publish(msg);
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_GT(hits.load(std::memory_order_relaxed), 0);
}

// The executor is wired exactly once. A null argument is ignored, and a later
// re-set to a different executor is ignored (existing slots hold the first one
// and would be orphaned by a swap).
TEST_F(TriggerTopicSubscriberTest, SetSubscriptionExecutorIsSetOnceAndIgnoresNull) {
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::executor(*subscriber_), nullptr);

  subscriber_->set_subscription_executor(nullptr);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::executor(*subscriber_), nullptr);

  subscriber_->set_subscription_executor(sub_exec_.get());
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::executor(*subscriber_), sub_exec_.get());

  // A second, different executor is rejected; the first stays wired. Built on
  // publisher_node_ so its internal subscription node does not collide with the
  // one sub_exec_ created on node_.
  auto other = std::make_shared<Ros2SubscriptionExecutor>(publisher_node_);
  subscriber_->set_subscription_executor(other.get());
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::executor(*subscriber_), sub_exec_.get());
}

// The retry timer runs at the interval it is given, not at the 5 s default:
// right after construction the next tick is at most one interval away.
TEST_F(TriggerTopicSubscriberTest, RetryTimerUsesTheGivenInterval) {
  stop_spin();
  subscriber_->shutdown();
  subscriber_ = std::make_unique<TriggerTopicSubscriber>(node_.get(), 200ms, 60s);
  const auto until = TriggerTopicSubscriberTestAccess::time_until_retry(*subscriber_);
  EXPECT_LE(until, std::chrono::nanoseconds(200ms));

  subscriber_->shutdown();
  subscriber_ = std::make_unique<TriggerTopicSubscriber>(node_.get());
  EXPECT_GT(TriggerTopicSubscriberTestAccess::time_until_retry(*subscriber_), std::chrono::nanoseconds(1s));
}

// A pending subscription whose topic never appears is dropped after the given
// timeout, not after the 60 s default, and not before it. The entry is aged by
// hand, so the test does not wait. The timeout is 10 s, so the "not before"
// check keeps a 1 s margin for a slow run between aging and the retry.
TEST_F(TriggerTopicSubscriberTest, PendingGivesUpAfterTheGivenTimeout) {
  stop_spin();
  subscriber_->shutdown();
  subscriber_ =
      std::make_unique<TriggerTopicSubscriber>(node_.get(), TriggerTopicSubscriber::kDefaultRetryInterval, 10s);
  subscriber_->set_subscription_executor(sub_exec_.get());

  ASSERT_NO_THROW(subscriber_->subscribe("/trigger_sub_test_never_published", /*msg_type=*/"", "handle_never",
                                         [](const nlohmann::json & /*sample*/) {}));
  ASSERT_EQ(TriggerTopicSubscriberTestAccess::pending_count(*subscriber_), 1u);

  // 9 s old: under the timeout, the retry keeps it pending.
  TriggerTopicSubscriberTestAccess::age_pending(*subscriber_, "handle_never", 9s);
  TriggerTopicSubscriberTestAccess::run_retry(*subscriber_);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::pending_count(*subscriber_), 1u);

  // Past 10 s (and far below the 60 s default): the retry drops it.
  TriggerTopicSubscriberTestAccess::age_pending(*subscriber_, "handle_never", 1100ms);
  TriggerTopicSubscriberTestAccess::run_retry(*subscriber_);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::pending_count(*subscriber_), 0u);
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::live_count(*subscriber_), 0u);
}

// A zero interval or timeout is refused at construction (the gateway clamps
// the parameters before it gets here).
TEST_F(TriggerTopicSubscriberTest, RejectsNonPositiveIntervalOrTimeout) {
  EXPECT_THROW(TriggerTopicSubscriber(node_.get(), 0ms, 60s), std::invalid_argument);
  EXPECT_THROW(TriggerTopicSubscriber(node_.get(), 200ms, 0s), std::invalid_argument);
}

namespace {
// Create-failure errors per topic, read from the formatted log line.
std::mutex g_create_failure_mutex;
std::map<std::string, int> g_create_failure_errors;
rcutils_logging_output_handler_t g_previous_handler = nullptr;

void count_create_failures(const rcutils_log_location_t * location, int severity, const char * name,
                           rcutils_time_point_value_t timestamp, const char * format, va_list * args) {
  if (severity == RCUTILS_LOG_SEVERITY_ERROR && format != nullptr &&
      std::string(format).find("failed to create subscription") != std::string::npos) {
    char buf[512];
    va_list copy;
    va_copy(copy, *args);
    // The format comes from the logging call site. clang reports -Wformat-nonliteral here, GCC does not.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-nonliteral"
    std::vsnprintf(buf, sizeof(buf), format, copy);
#pragma GCC diagnostic pop
    va_end(copy);
    const std::string line(buf);
    const auto start = line.find("subscription for '");
    const auto key_start = start == std::string::npos ? start : start + 18;
    const auto key_end = key_start == std::string::npos ? key_start : line.find('\'', key_start);
    std::lock_guard<std::mutex> lock(g_create_failure_mutex);
    ++g_create_failure_errors[key_end == std::string::npos ? line : line.substr(key_start, key_end - key_start)];
  }
  if (g_previous_handler != nullptr) {
    g_previous_handler(location, severity, name, timestamp, format, args);
  }
}

// Installs count_create_failures for the scope of a test.
struct CreateFailureLogCapture {
  CreateFailureLogCapture() {
    std::lock_guard<std::mutex> lock(g_create_failure_mutex);
    g_create_failure_errors.clear();
    g_previous_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(count_create_failures);
  }
  ~CreateFailureLogCapture() {
    rcutils_logging_set_output_handler(g_previous_handler);
  }
  CreateFailureLogCapture(const CreateFailureLogCapture &) = delete;
  CreateFailureLogCapture & operator=(const CreateFailureLogCapture &) = delete;
  CreateFailureLogCapture(CreateFailureLogCapture &&) = delete;
  CreateFailureLogCapture & operator=(CreateFailureLogCapture &&) = delete;
  std::map<std::string, int> counts() const {
    std::lock_guard<std::mutex> lock(g_create_failure_mutex);
    return g_create_failure_errors;
  }
};

constexpr const char * kBadType = "medkit_no_such_pkg/msg/Missing";
}  // namespace

// A topic whose type cannot be loaded fails on every attempt. The trigger
// manager retries it on every tick, with a new handle each time, and the tick
// can be 100 ms, so the error is throttled per topic: many failures in well
// under 5 s log one line for EACH failing topic, so a second failing trigger
// is not hidden by the first, and a new handle per attempt is not a new line.
TEST_F(TriggerTopicSubscriberTest, CreateFailuresAreLoggedOncePerTopicPerFiveSeconds) {
  CreateFailureLogCapture capture;

  // Retry path: three handles on three topics queued before the executor is
  // wired, then five ticks.
  for (int i = 0; i < 3; ++i) {
    ASSERT_NO_THROW(subscriber_->subscribe("/pending_" + std::to_string(i), kBadType, "pending_" + std::to_string(i),
                                           [](const nlohmann::json &) {}));
  }
  subscriber_->set_subscription_executor(sub_exec_.get());
  for (int tick = 0; tick < 5; ++tick) {
    TriggerTopicSubscriberTestAccess::run_retry(*subscriber_);
  }
  EXPECT_EQ(TriggerTopicSubscriberTestAccess::pending_count(*subscriber_), 3u);

  // subscribe() path, as the transport calls it: two topics, ten attempts each,
  // a new handle on every attempt, each rejected.
  int next_handle = 0;
  for (int i = 0; i < 10; ++i) {
    for (const std::string topic : {"/direct_a", "/direct_b"}) {
      EXPECT_THROW(subscriber_->subscribe(topic, kBadType, "trig_handle_" + std::to_string(next_handle++),
                                          [](const nlohmann::json &) {}),
                   std::runtime_error);
    }
  }

  const std::map<std::string, int> expected{
      {"/pending_0", 1}, {"/pending_1", 1}, {"/pending_2", 1}, {"/direct_a", 1}, {"/direct_b", 1}};
  EXPECT_EQ(capture.counts(), expected);
}

// Shuts a context down when it goes out of scope.
class ContextShutdown {
 public:
  explicit ContextShutdown(rclcpp::Context::SharedPtr context) : context_(std::move(context)) {
  }
  ~ContextShutdown() {
    context_->shutdown("test done");
  }
  ContextShutdown(const ContextShutdown &) = delete;
  ContextShutdown & operator=(const ContextShutdown &) = delete;
  ContextShutdown(ContextShutdown &&) = delete;
  ContextShutdown & operator=(ContextShutdown &&) = delete;

 private:
  rclcpp::Context::SharedPtr context_;
};

// The throttle runs on the steady clock: under use_sim_time with no /clock the
// node clock stays at 0, and a node-clock throttle would never log.
TEST_F(TriggerTopicSubscriberTest, CreateFailuresAreLoggedUnderSimTimeWithoutClock) {
  // The helper node of Ros2SubscriptionExecutor copies use_sim_time, so it runs a
  // clock thread that ~NodeTimeSource joins. Some rclcpp releases lose a cancel()
  // sent before that thread enters spin(). A shut-down context ends spin() in every
  // release, so the context goes down before the nodes, as in the gateway on a signal.
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context);
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  // No clock thread: the test needs a sim clock at 0, not a /clock spinner.
  options.use_clock_thread(false);
  auto sim_node = std::make_shared<rclcpp::Node>("trigger_sub_test_sim_time", options);
  ASSERT_EQ(sim_node->get_clock()->now().nanoseconds(), 0);
  Ros2SubscriptionExecutor sim_exec(sim_node);
  TriggerTopicSubscriber sim_subscriber(sim_node.get());
  sim_subscriber.set_subscription_executor(&sim_exec);
  // Declared after the executor and the subscriber, so it runs before their destructors.
  ContextShutdown context_down_first(context);

  CreateFailureLogCapture capture;
  EXPECT_THROW(sim_subscriber.subscribe("/no_such_type_sim", kBadType, "sim", [](const nlohmann::json &) {}),
               std::runtime_error);
  sim_subscriber.shutdown();

  const std::map<std::string, int> expected{{"/no_such_type_sim", 1}};
  EXPECT_EQ(capture.counts(), expected);
}
