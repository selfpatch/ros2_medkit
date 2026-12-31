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

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <medkit_test/wait_until.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ros2_medkit_gateway/ros2/status/ros2_lifecycle_state_reader.hpp"
#include "ros2_medkit_gateway/test_support/spinning_executor.hpp"

namespace ros2_medkit_gateway {

struct Ros2LifecycleStateReaderTestAccess {
  static size_t client_count(Ros2LifecycleStateReader & reader) {
    std::lock_guard<std::mutex> lock(reader.mutex_);
    return reader.clients_.size();
  }
  static rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr client(Ros2LifecycleStateReader & reader,
                                                                         const std::string & path) {
    std::lock_guard<std::mutex> lock(reader.mutex_);
    const auto it = reader.clients_.find(path);
    return it == reader.clients_.end() ? nullptr : it->second;
  }
};

}  // namespace ros2_medkit_gateway

using ros2_medkit_gateway::Ros2LifecycleStateReader;
using ros2_medkit_gateway::test_support::SpinningExecutor;
using Access = ros2_medkit_gateway::Ros2LifecycleStateReaderTestAccess;

namespace {

constexpr const char * kPath = "/fake_lifecycle_node/get_state";
constexpr const char * kOtherPath = "/other_lifecycle_node/get_state";

/// A lifecycle node that can leave the graph. It has its own executor: a spinning executor keeps
/// the services it waits on, so one shared with another node would hold them past the reset.
class DepartingNode {
 public:
  explicit DepartingNode(const std::string & label)
    : node_(std::make_shared<rclcpp::Node>("other_lifecycle_node"))
    , service_(node_->create_service<lifecycle_msgs::srv::GetState>(
          kOtherPath,
          [label](const std::shared_ptr<lifecycle_msgs::srv::GetState::Request> & /*request*/,
                  const std::shared_ptr<lifecycle_msgs::srv::GetState::Response> & resp) {
            resp->current_state.label = label;
          }))
    , spin_({node_}) {
  }

 private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Service<lifecycle_msgs::srv::GetState>::SharedPtr service_;
  SpinningExecutor spin_;
};

}  // namespace

class Ros2LifecycleStateReaderTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override {
    service_node_ = std::make_shared<rclcpp::Node>("fake_lifecycle_node");
    service_ = service_node_->create_service<lifecycle_msgs::srv::GetState>(
        kPath, [this](const std::shared_ptr<lifecycle_msgs::srv::GetState::Request> & /*request*/,
                      const std::shared_ptr<lifecycle_msgs::srv::GetState::Response> & resp) {
          // Read before the wait: a held reply carries the state of its own request.
          resp->current_state.id = state_id_;
          resp->current_state.label = state_label_.load();
          EXPECT_TRUE(medkit_test::wait_until(
              [this] {
                return !hold_reply_;
              },
              std::chrono::seconds(10)));
        });
    exec_.add_node(service_node_);
    spin_ = std::thread([this]() {
      exec_.spin();
    });
    // A cancel() that lands before spin() starts is lost, and join() would block.
    while (!exec_.is_spinning()) {
      std::this_thread::yield();
    }
    reader_ = std::make_unique<Ros2LifecycleStateReader>(service_node_.get(), std::chrono::seconds(3));
  }

  void TearDown() override {
    exec_.cancel();
    if (spin_.joinable()) {
      spin_.join();
    }
    reader_.reset();
    exec_.remove_node(service_node_);
    service_.reset();
    service_node_.reset();
  }

  /// Wait until the graph no longer lists a server for the client.
  static bool wait_until_gone(const rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr & client) {
    return medkit_test::wait_until(
        [&client] {
          return !client->service_is_ready();
        },
        std::chrono::seconds(5));
  }

  std::atomic<uint8_t> state_id_{lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE};
  std::atomic<const char *> state_label_{"active"};
  /// While true, the service answers no request.
  std::atomic<bool> hold_reply_{false};
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<rclcpp::Node> service_node_;
  rclcpp::Service<lifecycle_msgs::srv::GetState>::SharedPtr service_;
  std::thread spin_;
  std::unique_ptr<Ros2LifecycleStateReader> reader_;
};

TEST_F(Ros2LifecycleStateReaderTest, ReadsActiveLabel) {
  auto state = reader_->get_state(kPath);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(*state, "active");
}

TEST_F(Ros2LifecycleStateReaderTest, ReadsInactiveLabel) {
  state_label_ = "inactive";
  state_id_ = lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  auto state = reader_->get_state(kPath);
  ASSERT_TRUE(state.has_value());
  EXPECT_EQ(*state, "inactive");
}

TEST_F(Ros2LifecycleStateReaderTest, UnreachableServiceReturnsNullopt) {
  Ros2LifecycleStateReader r(service_node_.get(), std::chrono::milliseconds(300));
  EXPECT_FALSE(r.get_state("/no_such_node/get_state").has_value());
}

TEST_F(Ros2LifecycleStateReaderTest, RepeatedReadsUseOneClient) {
  ASSERT_EQ(reader_->get_state(kPath), "active");
  const auto first = Access::client(*reader_, kPath);
  ASSERT_NE(first, nullptr);

  ASSERT_EQ(reader_->get_state(kPath), "active");
  EXPECT_EQ(Access::client(*reader_, kPath), first);
  EXPECT_EQ(Access::client_count(*reader_), 1u);
}

TEST_F(Ros2LifecycleStateReaderTest, EachServicePathHasItsOwnClient) {
  const DepartingNode other("inactive");
  ASSERT_EQ(reader_->get_state(kPath), "active");
  ASSERT_EQ(reader_->get_state(kOtherPath), "inactive");
  ASSERT_EQ(reader_->get_state(kPath), "active");

  EXPECT_EQ(Access::client_count(*reader_), 2u);
  EXPECT_NE(Access::client(*reader_, kPath), Access::client(*reader_, kOtherPath));
}

TEST_F(Ros2LifecycleStateReaderTest, FailedReadLeavesNoClient) {
  Ros2LifecycleStateReader r(service_node_.get(), std::chrono::milliseconds(300));
  EXPECT_FALSE(r.get_state("/no_such_node/get_state").has_value());
  EXPECT_FALSE(r.get_state("not a service name").has_value());
  EXPECT_FALSE(r.get_state("").has_value());
  EXPECT_EQ(Access::client_count(r), 0u);
}

// The status route does not read a node that is offline, so nothing asks for a departed node again.
// A read of any other node has to drop its client.
TEST_F(Ros2LifecycleStateReaderTest, ReadOfAnotherNodeDropsTheClientOfADepartedOne) {
  auto other = std::make_unique<DepartingNode>("active");
  ASSERT_EQ(reader_->get_state(kPath), "active");
  ASSERT_EQ(reader_->get_state(kOtherPath), "active");
  std::weak_ptr<rclcpp::ClientBase> departed;
  {
    const auto client = Access::client(*reader_, kOtherPath);
    ASSERT_NE(client, nullptr);
    departed = client;
    other.reset();
    ASSERT_TRUE(wait_until_gone(client));
  }

  ASSERT_EQ(reader_->get_state(kPath), "active");
  EXPECT_TRUE(departed.expired());
  EXPECT_EQ(Access::client_count(*reader_), 1u);
  EXPECT_NE(Access::client(*reader_, kPath), nullptr);
}

TEST_F(Ros2LifecycleStateReaderTest, KeptClientReadsANodeThatCameBack) {
  auto other = std::make_unique<DepartingNode>("active");
  ASSERT_EQ(reader_->get_state(kOtherPath), "active");
  const auto kept = Access::client(*reader_, kOtherPath);
  ASSERT_NE(kept, nullptr);
  other.reset();
  ASSERT_TRUE(wait_until_gone(kept));

  // Back before any read noticed the gap: the kept client has to find the new server.
  other = std::make_unique<DepartingNode>("inactive");
  EXPECT_EQ(reader_->get_state(kOtherPath), "inactive");
  EXPECT_EQ(Access::client(*reader_, kOtherPath), kept);
}

TEST_F(Ros2LifecycleStateReaderTest, ReadsANodeThatCameBackAfterItsClientWasDropped) {
  Ros2LifecycleStateReader r(service_node_.get(), medkit_test::scaled(std::chrono::milliseconds(500)));
  auto other = std::make_unique<DepartingNode>("active");
  ASSERT_EQ(r.get_state(kOtherPath), "active");
  {
    const auto client = Access::client(r, kOtherPath);
    ASSERT_NE(client, nullptr);
    other.reset();
    ASSERT_TRUE(wait_until_gone(client));
  }
  EXPECT_FALSE(r.get_state(kOtherPath).has_value());
  EXPECT_EQ(Access::client_count(r), 0u);

  other = std::make_unique<DepartingNode>("inactive");
  EXPECT_EQ(r.get_state(kOtherPath), "inactive");
}

// A kept client outlives a read that timed out, so the reply to that read still arrives on it.
TEST_F(Ros2LifecycleStateReaderTest, LateReplyIsNotTakenForTheNextRead) {
  Ros2LifecycleStateReader r(service_node_.get(), medkit_test::scaled(std::chrono::seconds(1)));
  ASSERT_EQ(r.get_state(kPath), "active");
  const auto kept = Access::client(r, kPath);
  ASSERT_NE(kept, nullptr);

  hold_reply_ = true;
  const auto timed_out = r.get_state(kPath);
  state_label_ = "inactive";
  hold_reply_ = false;
  EXPECT_FALSE(timed_out.has_value());
  EXPECT_EQ(Access::client(r, kPath), kept);
  EXPECT_EQ(kept->prune_pending_requests(), 0u);

  // The service answers in order: the late "active" goes out before the reply to this read.
  EXPECT_EQ(r.get_state(kPath), "inactive");
}

TEST_F(Ros2LifecycleStateReaderTest, ConcurrentReadsAllAnswer) {
  const DepartingNode other("active");
  std::atomic<int> wrong{0};
  constexpr int kReaders = 4;
  std::vector<std::thread> readers;
  readers.reserve(kReaders);
  for (int t = 0; t < kReaders; ++t) {
    readers.emplace_back([this, t, &wrong]() {
      for (int i = 0; i < 25; ++i) {
        const auto state = reader_->get_state((t + i) % 2 == 0 ? kPath : kOtherPath);
        if (state != "active") {
          ++wrong;
        }
      }
    });
  }
  for (auto & reader : readers) {
    reader.join();
  }
  EXPECT_EQ(wrong, 0);
  EXPECT_EQ(Access::client_count(*reader_), 2u);
}
