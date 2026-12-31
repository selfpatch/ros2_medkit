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

#include "ros2_medkit_gateway/ros2/status/ros2_lifecycle_state_reader.hpp"

#include <algorithm>
#include <exception>
#include <iterator>

#include <lifecycle_msgs/srv/get_state.hpp>

#include "ros2_medkit_gateway/ros2_common/helper_node.hpp"

namespace ros2_medkit_gateway {

Ros2LifecycleStateReader::Ros2LifecycleStateReader(rclcpp::Node * host, std::chrono::duration<double> timeout,
                                                   const std::string & helper_suffix)
  : timeout_(timeout), logger_(host->get_logger()) {
  client_node_ = ros2_common::make_helper_node(*host, helper_suffix);
  // Joins the graph listener while the context is valid. A first join after
  // rclcpp::shutdown() half-registers the node and ~NodeGraph aborts.
  static_cast<void>(client_node_->get_graph_event());
  executor_ =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>(ros2_common::executor_options_for(*client_node_));
  executor_->add_node(client_node_);
}

Ros2LifecycleStateReader::~Ros2LifecycleStateReader() {
  // Tear down under the mutex so that an in-flight get_state() (which holds the
  // mutex across async_send_request + spin) has finished first: remove_node
  // during an active spin is undefined behavior. Mirrors the executor-mutex
  // teardown in ros2_fault_service_transport.cpp.
  std::lock_guard<std::mutex> lock(mutex_);
  if (executor_ && client_node_) {
    executor_->remove_node(client_node_);
  }
}

std::optional<std::string> Ros2LifecycleStateReader::get_state(const std::string & get_state_service_path) {
  // A malformed or empty cached service path makes create_client throw
  // (rclcpp::exceptions::InvalidServiceNameError). The default (no-provider)
  // status branch in the handler does not wrap this call in try/catch, so
  // degrade to "no reading" here instead of letting it escape onto the HTTP
  // handler thread.
  if (get_state_service_path.empty()) {
    return std::nullopt;
  }
  const auto clamped = std::chrono::duration<double>(std::max(timeout_.count(), 0.0));

  // create_client (and ~Client at the tail) mutate client_node_'s registry, so
  // they are serialized by mutex_. wait_for_service is backed by an independent
  // graph listener and does not touch the executor, so it runs OUTSIDE the
  // mutex: otherwise a slow or unreachable lifecycle node would hold the mutex
  // for the whole timeout and head-of-line-block every other concurrent
  // /status read (ros2_fault_service_transport.cpp keeps wait_for_service
  // outside its executor mutex for the same reason).
  Client::SharedPtr client;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto kept = clients_.find(get_state_service_path);
    if (kept != clients_.end()) {
      client = kept->second;
    } else {
      try {
        client = client_node_->create_client<lifecycle_msgs::srv::GetState>(get_state_service_path);
      } catch (const std::exception & e) {
        RCLCPP_WARN(logger_, "GetState client creation failed for '%s': %s", get_state_service_path.c_str(), e.what());
        return std::nullopt;
      }
      clients_.emplace(get_state_service_path, client);
    }
  }

  std::optional<std::string> label;
  if (client->wait_for_service(clamped)) {
    auto request = std::make_shared<lifecycle_msgs::srv::GetState::Request>();
    std::lock_guard<std::mutex> lock(mutex_);
    auto future = client->async_send_request(request);
    if (executor_->spin_until_future_complete(future, clamped) == rclcpp::FutureReturnCode::SUCCESS) {
      label = future.get()->current_state.label;
    } else {
      client->remove_pending_request(future.request_id);
    }
  }

  // Destroy a dropped client under the mutex: like create_client, ~Client mutates
  // client_node_'s registry and would race a concurrent create_client.
  std::lock_guard<std::mutex> lock(mutex_);
  client.reset();
  // Every path, not only this one: callers do not read a departed node again.
  for (auto it = clients_.begin(); it != clients_.end();) {
    it = it->second->service_is_ready() ? std::next(it) : clients_.erase(it);
  }
  return label;
}

}  // namespace ros2_medkit_gateway
