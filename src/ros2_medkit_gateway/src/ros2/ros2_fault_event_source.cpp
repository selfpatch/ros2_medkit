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

#include "ros2_medkit_gateway/ros2/ros2_fault_event_source.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <utility>

#include "ros2_medkit_gateway/ros2/conversions/fault_msg_conversions.hpp"

namespace ros2_medkit_gateway {

static_assert(RMW_GID_STORAGE_SIZE <= FaultEventReplayDeduplicator::kGidSize,
              "FaultEventReplayDeduplicator::kGidSize must fit RMW_GID_STORAGE_SIZE");

Ros2FaultEventSource::Ros2FaultEventSource(rclcpp::Node & node, std::string topic, const rclcpp::QoS & qos)
  : node_(node)
  , topic_(std::move(topic))
  , qos_(qos)
  , deduplicate_replays_(qos_.durability() == rclcpp::DurabilityPolicy::TransientLocal) {
}

Ros2FaultEventSource::~Ros2FaultEventSource() {
  rclcpp::Subscription<ros2_medkit_msgs::msg::FaultEvent>::SharedPtr dropped;
  {
    std::lock_guard<std::mutex> lock(subscribers_mutex_);
    subscribers_.clear();
    dropped = std::move(subscription_);
  }
  // Released outside the lock: the last reference may be dropped here.
  dropped.reset();
}

FaultEventSubscription Ros2FaultEventSource::subscribe(Callback callback) {
  auto subscriber = std::make_shared<Subscriber>();
  subscriber->callback = std::move(callback);
  {
    std::lock_guard<std::mutex> lock(subscribers_mutex_);
    if (!subscription_) {
      rclcpp::SubscriptionOptions options;
      options.event_callbacks.incompatible_qos_callback =
          [logger = node_.get_logger(), topic = topic_](rclcpp::QOSRequestedIncompatibleQoSInfo & event) {
            RCLCPP_WARN(logger,
                        "Fault event subscription on '%s' has incompatible QoS with a publisher "
                        "(last_policy_kind=%d, total_count=%d)",
                        topic.c_str(), static_cast<int>(event.last_policy_kind), event.total_count);
          };
      subscription_ = node_.create_subscription<ros2_medkit_msgs::msg::FaultEvent>(
          topic_, qos_,
          [this](const ros2_medkit_msgs::msg::FaultEvent::ConstSharedPtr & msg, const rclcpp::MessageInfo & info) {
            on_message(*msg, info);
          },
          options);
    }
    // Registered after the ROS subscription exists, so a failed create leaves no callback behind.
    subscribers_.push_back(subscriber);
  }
  return FaultEventSubscription([this, subscriber]() {
    remove(subscriber);
  });
}

void Ros2FaultEventSource::remove(const std::shared_ptr<Subscriber> & subscriber) {
  {
    std::lock_guard<std::mutex> lock(subscribers_mutex_);
    subscribers_.erase(std::remove(subscribers_.begin(), subscribers_.end(), subscriber), subscribers_.end());
  }
  // Waits for a running callback. A delivery that copied the list before the
  // erase finds the callback null.
  std::lock_guard<std::mutex> lock(subscriber->mutex);
  subscriber->callback = nullptr;
}

void Ros2FaultEventSource::on_message(const ros2_medkit_msgs::msg::FaultEvent & msg, const rclcpp::MessageInfo & info) {
  std::vector<std::shared_ptr<Subscriber>> targets;
  {
    std::lock_guard<std::mutex> lock(subscribers_mutex_);
    targets = subscribers_;
  }
  if (targets.empty()) {
    return;
  }
  const auto record = ros2::conversions::from_msg(msg);
  if (deduplicate_replays_) {
    const auto & rmw_info = info.get_rmw_message_info();
    FaultEventReplayDeduplicator::PublisherGid gid{};
    std::memcpy(gid.data(), rmw_info.publisher_gid.data, RMW_GID_STORAGE_SIZE);
    const uint64_t pub_seq = rmw_info.publication_sequence_number;
    const bool has_pub_seq = pub_seq != RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED;
    const int64_t source_ts = rmw_info.source_timestamp;
    bool duplicate = false;
    {
      std::lock_guard<std::mutex> dedup_lock(dedup_mutex_);
      duplicate = deduplicator_.is_duplicate_and_record(gid, has_pub_seq, pub_seq, source_ts, record);
    }
    if (duplicate) {
      RCLCPP_DEBUG(node_.get_logger(), "Dropping duplicate replayed fault event '%s' on '%s'",
                   record.fault.fault_code.c_str(), topic_.c_str());
      return;
    }
  }
  for (const auto & subscriber : targets) {
    std::lock_guard<std::mutex> lock(subscriber->mutex);
    if (subscriber->callback) {
      subscriber->callback(record);
    }
  }
}

}  // namespace ros2_medkit_gateway
