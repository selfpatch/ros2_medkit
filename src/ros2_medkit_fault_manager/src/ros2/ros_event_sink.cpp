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

#include "ros2_medkit_fault_manager/ros2/ros_event_sink.hpp"

#include <utility>

#include "ros2_medkit_fault_manager/ros2/fault_msg_conversions.hpp"

namespace ros2_medkit_fault_manager::ros2 {

RosEventSink::RosEventSink(rclcpp::Publisher<ros2_medkit_msgs::msg::FaultEvent>::SharedPtr publisher,
                           rclcpp::Publisher<ros2_medkit_msgs::msg::FaultEvent>::SharedPtr history_publisher)
  : publisher_(std::move(publisher)), history_publisher_(std::move(history_publisher)) {
}

void RosEventSink::publish(const ros2_medkit::fault_detection::FaultEventRecord & event) {
  const auto msg = to_msg(event);
  if (publisher_) {
    publisher_->publish(msg);
  }
  if (history_publisher_) {
    history_publisher_->publish(msg);
  }
}

}  // namespace ros2_medkit_fault_manager::ros2
