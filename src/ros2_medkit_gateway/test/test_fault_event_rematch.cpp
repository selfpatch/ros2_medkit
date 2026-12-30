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
#include <medkit_test/wait_until.hpp>
#include <rmw/rmw.h>
#include <signal.h>

#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "helpers/fault_event_publisher_process.hpp"
#include "ros2_medkit_gateway/ros2/ros2_fault_event_source.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"

using namespace std::chrono_literals;
using ros2_medkit_gateway::Ros2FaultEventSource;
using ros2_medkit_gateway::test_helpers::FaultEventPublisherProcess;
using ros2_medkit_msgs::msg::FaultEvent;

namespace {

/// RAII guard that ensures a SIGSTOPped helper process is always resumed with SIGCONT.
class SigContGuard {
 public:
  explicit SigContGuard(pid_t pid) noexcept : pid_(pid) {
  }

  ~SigContGuard() noexcept {
    resume();
  }

  SigContGuard(const SigContGuard &) = delete;
  SigContGuard & operator=(const SigContGuard &) = delete;
  SigContGuard(SigContGuard &&) = delete;
  SigContGuard & operator=(SigContGuard &&) = delete;

  void resume() noexcept {
    if (pid_ > 0) {
      kill(pid_, SIGCONT);
      pid_ = -1;
    }
  }

 private:
  pid_t pid_{-1};
};

}  // namespace

TEST(Ros2FaultEventSourceRematchTest, TransientLocalDeduplicatesCycloneDdsLeaseExpiryReplay) {
  auto node = std::make_shared<rclcpp::Node>("test_fault_event_rematch_node");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  const std::string events_topic = "/rematch_test/fault_manager/events";
  const std::string history_topic = "/rematch_test/fault_manager/events_history";

  FaultEventPublisherProcess pub(TEST_FAULT_EVENT_PUBLISHER_BIN, events_topic, history_topic);

  Ros2FaultEventSource source(*node, history_topic, rclcpp::QoS(100).reliable().transient_local());
  std::mutex rx_mutex;
  std::vector<std::string> source_codes;
  std::vector<std::string> raw_codes;

  auto sub = source.subscribe([&](const ros2_medkit::fault_detection::FaultEventRecord & ev) {
    std::lock_guard<std::mutex> lock(rx_mutex);
    source_codes.push_back(ev.fault.fault_code);
  });

  // Control subscription without deduplication on the same transient_local topic:
  // proves CycloneDDS actually replayed history on lease-expiry rematch.
  auto raw_sub = node->create_subscription<FaultEvent>(history_topic, rclcpp::QoS(100).reliable().transient_local(),
                                                       [&](const FaultEvent::ConstSharedPtr & msg) {
                                                         std::lock_guard<std::mutex> lock(rx_mutex);
                                                         raw_codes.push_back(msg->fault.fault_code);
                                                       });

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor.spin_some();
        const auto [ev_subs, hist_subs] = pub.subscription_counts();
        (void)ev_subs;
        return hist_subs >= 2u;
      },
      10s));

  ASSERT_TRUE(pub.publish("REMATCH_1", "/sensors/a"));
  ASSERT_TRUE(pub.publish("REMATCH_2", "/sensors/b"));

  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor.spin_some();
        std::lock_guard<std::mutex> lock(rx_mutex);
        return source_codes.size() >= 2u && raw_codes.size() >= 2u;
      },
      10s));

  const bool is_cyclonedds = std::string(rmw_get_implementation_identifier()) == "rmw_cyclonedds_cpp";
  if (is_cyclonedds) {
    ASSERT_GT(pub.pid(), 0);
    ASSERT_EQ(kill(pub.pid(), SIGSTOP), 0);
    SigContGuard cont_guard(pub.pid());

    // Wait until the 1s CycloneDDS participant lease expires and the writer drops off the graph.
    const bool expired = medkit_test::wait_until(
        [&]() {
          executor.spin_some();
          return node->count_publishers(history_topic) == 0u;
        },
        10s);
    ASSERT_TRUE(expired) << "CycloneDDS writer did not expire within 10s under LeaseDuration=1s";

    cont_guard.resume();

    // Wait for rematch and confirm the raw transient_local subscription received the
    // replayed history (2 original + 2 replayed = 4).
    const bool replayed = medkit_test::wait_until(
        [&]() {
          executor.spin_some();
          std::lock_guard<std::mutex> lock(rx_mutex);
          return node->count_publishers(history_topic) >= 1u && raw_codes.size() >= 4u;
        },
        10s);
    ASSERT_TRUE(replayed) << "CycloneDDS did not replay transient_local history on rematch";
  }

  // Publish a fresh live event after rematch: serves as a FIFO barrier proving
  // any duplicate replays delivered to `source` have already been processed.
  ASSERT_TRUE(pub.publish("REMATCH_3", "/sensors/c"));

  const size_t expected_raw_min = is_cyclonedds ? 5u : 3u;
  ASSERT_TRUE(medkit_test::wait_until(
      [&]() {
        executor.spin_some();
        std::lock_guard<std::mutex> lock(rx_mutex);
        return source_codes.size() >= 3u && raw_codes.size() >= expected_raw_min;
      },
      10s));

  std::lock_guard<std::mutex> lock(rx_mutex);
  EXPECT_EQ(source_codes, (std::vector<std::string>{"REMATCH_1", "REMATCH_2", "REMATCH_3"}));
  if (is_cyclonedds) {
    EXPECT_GE(raw_codes.size(), 5u) << "raw transient_local reader must have observed the rematch replay";
  }
}

int main(int argc, char ** argv) {
  // Shorten CycloneDDS lease duration for this standalone binary (and its
  // posix_spawned helper child) so lease-expiry rematch completes in ~1-2s,
  // overlaying onto any existing CYCLONEDDS_URI (e.g. medkit_domain.py's
  // MaxAutoParticipantIndex=120) via CycloneDDS's comma-separated URI list.
  const std::string lease_fragment =
      "<CycloneDDS><Domain><Discovery><LeaseDuration>1s</LeaseDuration></Discovery></Domain></CycloneDDS>";
  const char * existing_uri = std::getenv("CYCLONEDDS_URI");
  const std::string combined_uri = (existing_uri != nullptr && existing_uri[0] != '\0')
                                       ? (std::string(existing_uri) + "," + lease_fragment)
                                       : lease_fragment;
  setenv("CYCLONEDDS_URI", combined_uri.c_str(), 1);
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
