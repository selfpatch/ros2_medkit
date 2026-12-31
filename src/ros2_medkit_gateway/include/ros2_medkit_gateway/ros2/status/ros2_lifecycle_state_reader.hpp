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
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <lifecycle_msgs/srv/get_state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ros2_medkit_gateway/core/status/lifecycle_state_reader.hpp"

namespace ros2_medkit_gateway {

/// LifecycleStateReader backed by lifecycle_msgs/srv/GetState. The GetState client
/// runs on a private node driven by a private SingleThreadedExecutor that is spun
/// inline on the calling thread (no background spin), so it never races the host
/// gateway node's MultiThreadedExecutor (the private-node/private-executor idea is
/// borrowed from ros2_fault_service_transport.cpp; unlike that transport, the target
/// service path varies per app, so there is one client per path, kept between reads).
/// Each read ends by dropping every client whose service has left the graph.
/// create_client, async_send_request, the inline spin, and the client teardown are
/// serialized by an internal mutex; wait_for_service runs outside it (backed by an
/// independent graph listener) so an unreachable node does not hold the mutex. A
/// reachable-but-slow node still holds the mutex across its spin for up to the timeout
/// and serializes other concurrent /status reads, so the default timeout is kept short.
class Ros2LifecycleStateReader : public LifecycleStateReader {
 public:
  static constexpr std::chrono::milliseconds kDefaultTimeout{500};

  /// @param helper_suffix Name suffix of the reader's helper node (see make_helper_node). Each reader
  ///        on one host needs its own, and is_own_gateway_helper_node must list it.
  explicit Ros2LifecycleStateReader(rclcpp::Node * host, std::chrono::duration<double> timeout = kDefaultTimeout,
                                    const std::string & helper_suffix = "_lifecycle_state_reader");
  ~Ros2LifecycleStateReader() override;
  Ros2LifecycleStateReader(const Ros2LifecycleStateReader &) = delete;
  Ros2LifecycleStateReader & operator=(const Ros2LifecycleStateReader &) = delete;
  Ros2LifecycleStateReader(Ros2LifecycleStateReader &&) = delete;
  Ros2LifecycleStateReader & operator=(Ros2LifecycleStateReader &&) = delete;

  std::optional<std::string> get_state(const std::string & get_state_service_path) override;

 private:
  friend struct Ros2LifecycleStateReaderTestAccess;
  using Client = rclcpp::Client<lifecycle_msgs::srv::GetState>;

  std::shared_ptr<rclcpp::Node> client_node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::chrono::duration<double> timeout_;
  /// The host's logger. The helper node has no /rosout publisher.
  rclcpp::Logger logger_;
  std::mutex mutex_;
  /// One client per GetState service path. Guarded by mutex_.
  std::map<std::string, Client::SharedPtr> clients_;
};

}  // namespace ros2_medkit_gateway
