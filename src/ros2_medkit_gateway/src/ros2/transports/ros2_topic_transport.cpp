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

#include "ros2_medkit_gateway/ros2/transports/ros2_topic_transport.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iterator>
#include <rclcpp/generic_publisher.hpp>
#include <stdexcept>
#include <utility>
#include <vector>

#include "ros2_medkit_gateway/core/data/topic_data_provider.hpp"
#include "ros2_medkit_gateway/core/exceptions.hpp"
#include "ros2_medkit_gateway/core/http/error_codes.hpp"
#include "ros2_medkit_gateway/data/ros2_topic_data_provider.hpp"
#include "ros2_medkit_gateway/ros2/transports/field_errors_json.hpp"
#include "ros2_medkit_serialization/serialization_error.hpp"

namespace ros2_medkit_gateway::ros2 {

Ros2TopicTransport::Ros2TopicTransport(rclcpp::Node * node, double default_sample_timeout_sec,
                                       TypeSchemaProvider & schemas)
  : node_(node)
  , serializer_(std::make_shared<ros2_medkit_serialization::JsonSerializer>())
  , schemas_(schemas)
  , default_sample_timeout_sec_(default_sample_timeout_sec) {
  if (default_sample_timeout_sec_ < 0.1 || default_sample_timeout_sec_ > 30.0) {
    RCLCPP_WARN(node_->get_logger(),
                "topic_sample_timeout_sec (%.2f) out of valid range (0.1-30.0), using default: 1.0",
                default_sample_timeout_sec_);
    default_sample_timeout_sec_ = 1.0;
  }

  RCLCPP_INFO(node_->get_logger(),
              "Ros2TopicTransport initialised (native_publishing=enabled, "
              "topic_sample_timeout=%.2fs).",
              default_sample_timeout_sec_);
}

void Ros2TopicTransport::set_data_provider(TopicDataProvider * provider) {
  data_provider_.store(provider, std::memory_order_release);
}

Ros2TopicTransport::WriterHandle::WriterHandle(Ros2TopicTransport & transport, const std::string & name, bool create)
  : owner(transport), topic(name) {
  std::lock_guard<std::mutex> lock(owner.publishers_mutex_);
  const auto it = create ? owner.publishers_.try_emplace(topic).first : owner.publishers_.find(topic);
  if (it != owner.publishers_.end()) {
    writer = &it->second;
    ++writer->users;
  }
}

Ros2TopicTransport::WriterHandle::~WriterHandle() {
  std::lock_guard<std::mutex> lock(owner.publishers_mutex_);
  if (writer && --writer->users == 0 && !writer->publisher && !writer->retiring) {
    owner.publishers_.erase(topic);
  }
}

namespace {
bool publisher_gone(rclcpp::Node & node, const std::string & topic, const rmw_gid_t & gid) {
  const auto pubs = node.get_publishers_info_by_topic(topic);
  return std::none_of(pubs.begin(), pubs.end(), [&](const auto & pub) {
    const auto & endpoint = pub.endpoint_gid();
    return std::equal(endpoint.begin(), endpoint.end(), gid.data);
  });
}
}  // namespace

void Ros2TopicTransport::reap_retired_publishers() {
  if (retiring_count_.load(std::memory_order_relaxed) == 0) {
    return;
  }
  // Only inspect idle entries. A request pins its writer before taking
  // the per-topic lock. Never block another topic during a graph query.
  std::vector<std::pair<std::string, rmw_gid_t>> pending;
  {
    std::lock_guard<std::mutex> lock(publishers_mutex_);
    for (const auto & [topic, writer] : publishers_) {
      if (writer.users == 0 && writer.retiring) {
        pending.emplace_back(topic, *writer.retiring);
      }
    }
  }
  for (const auto & [topic, gid] : pending) {
    try {
      if (!publisher_gone(*node_, topic, gid)) {
        continue;
      }
    } catch (const std::runtime_error &) {
      continue;  // Shutdown or transient graph failure. Do not guess.
    }
    std::lock_guard<std::mutex> lock(publishers_mutex_);
    const auto it = publishers_.find(topic);
    if (it != publishers_.end() && it->second.users == 0 && it->second.retiring &&
        std::equal(std::begin(gid.data), std::end(gid.data), it->second.retiring->data)) {
      publishers_.erase(it);
      retiring_count_.fetch_sub(1, std::memory_order_relaxed);
    }
  }
}

void Ros2TopicTransport::retire_locked(Writer & writer, const std::string & topic, const std::string & type) {
  if (!writer.retiring && (!writer.publisher || writer.type == type)) {
    return;
  }
  // An executor can retain a native publisher beyond the C++ handle's
  // lifetime. Only wait for this particular writer, not for other graphs
  // or other publishers on this topic. An unrelated graph notification
  // must not restart the deadline.
  auto event = node_->get_graph_event();
  if (writer.publisher) {
    writer.retiring = writer.publisher->get_gid();
    retiring_count_.fetch_add(1, std::memory_order_relaxed);
    writer.publisher.reset();
    writer.type.clear();
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (true) {
    event->check_and_clear();
    const bool retired = publisher_gone(*node_, topic, *writer.retiring);
    const auto now = std::chrono::steady_clock::now();
    if (retired) {
      writer.retiring.reset();
      retiring_count_.fetch_sub(1, std::memory_order_relaxed);
      return;
    }
    if (now >= deadline) {
      throw std::runtime_error("Timed out retiring the previous publisher on " + topic);
    }
    node_->wait_for_graph_change(event, deadline - now);
  }
}

void Ros2TopicTransport::retire_incompatible_publisher(const std::string & topic, const std::string & type) {
  WriterHandle handle(*this, topic, false);
  if (auto * writer = handle.writer) {
    std::lock_guard<std::mutex> lock(writer->mutex);
    retire_locked(*writer, topic, type);
  }
}

void Ros2TopicTransport::publish_serialized(const std::string & topic_path, const std::string & msg_type,
                                            const rclcpp::SerializedMessage & message) {
  std::optional<Ros2TopicDataProvider::TopicTransition> transition;
  auto * provider = dynamic_cast<Ros2TopicDataProvider *>(data_provider_.load(std::memory_order_acquire));
  if (provider) {
    transition.emplace(*provider, topic_path);
  }
  WriterHandle handle(*this, topic_path, true);
  auto * writer = handle.writer;
  std::lock_guard<std::mutex> lock(writer->mutex);
  const auto targets = provider ? provider->prepare_write(topic_path, msg_type) : Ros2TopicDataProvider::WriteTargets{};
  const bool replacing = writer->publisher && writer->type != msg_type;
  retire_locked(*writer, topic_path, msg_type);
  if (!writer->publisher) {
    auto publisher = node_->create_generic_publisher(topic_path, msg_type, rclcpp::QoS(10));
    writer->type = msg_type;
    writer->publisher = std::move(publisher);
    writer->wait_for_reader = replacing || targets.sampled;
    RCLCPP_DEBUG(node_->get_logger(), "Created generic publisher for %s (%s)", topic_path.c_str(), msg_type.c_str());
  }
  // With a previous reader or writer on the topic Fast DDS can report
  // a match before the new reader is ready. Allow it time to settle on
  // this transition only. An ordinary volatile PUT needs no subscriber.
  if (provider && writer->wait_for_reader && !targets.readers.empty()) {
    const auto offered = writer->publisher->get_actual_qos();
    if (std::any_of(targets.readers.begin(), targets.readers.end(), [&](const auto & requested) {
          return rclcpp::qos_check_compatible(offered, requested).compatibility != rclcpp::QoSCompatibility::Error;
        })) {
      using Clock = std::chrono::steady_clock;
      constexpr auto stable_interval = std::chrono::milliseconds(150);
      constexpr Clock::duration poll_interval = std::chrono::milliseconds(10);
      auto event = node_->get_graph_event();
      const auto deadline = Clock::now() + std::chrono::seconds(1);
      std::optional<Clock::time_point> matched_since;
      while (true) {
        event->check_and_clear();
        const auto now = Clock::now();
        if (now >= deadline) {
          break;
        }
        // A sampling reader can be evicted during matching. Its match
        // alone is never evidence that an external subscriber is ready.
        const auto internal = provider->internal_matches(topic_path, msg_type, offered);
        if (writer->publisher->get_subscription_count() <= internal) {
          matched_since.reset();
        } else if (!matched_since) {
          matched_since = now;
        } else if (now - *matched_since >= stable_interval) {
          break;
        }
        node_->wait_for_graph_change(event, std::min(deadline - now, poll_interval));
      }
      writer->wait_for_reader = false;
    }
  }
  writer->publisher->publish(message);
}

json Ros2TopicTransport::publish(const std::string & topic_path, const std::string & msg_type, const json & data,
                                 std::chrono::duration<double> /* timeout */) {
  try {
    // Serialized first: data that does not fit the type creates no publisher.
    rclcpp::SerializedMessage serialized_msg = serializer_->serialize(msg_type, data);
    publish_serialized(topic_path, msg_type, serialized_msg);

    RCLCPP_INFO(node_->get_logger(), "Published to topic '%s' with type '%s' (native)", topic_path.c_str(),
                msg_type.c_str());

    return json{{"topic", topic_path},
                {"type", msg_type},
                {"status", "published"},
                {"timestamp", std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count()}};

  } catch (const InvalidMessageDataException &) {
    throw;
  } catch (const ros2_medkit_serialization::InvalidMessageError & e) {
    // The client's data, not a gateway failure: nothing was published.
    RCLCPP_WARN(node_->get_logger(), "Not publishing to '%s': %s", topic_path.c_str(), e.what());
    throw InvalidMessageDataException(e.what(), field_errors_json(e.errors()));

  } catch (const ros2_medkit_serialization::TypeNotFoundError & e) {
    RCLCPP_ERROR(node_->get_logger(), "Unknown message type '%s': %s", msg_type.c_str(), e.what());
    throw std::runtime_error("Unknown message type '" + msg_type + "': " + e.what());

  } catch (const ros2_medkit_serialization::SerializationError & e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to serialize message for '%s': %s", topic_path.c_str(), e.what());
    throw std::runtime_error("Failed to serialize message for '" + topic_path + "': " + e.what());

  } catch (const std::exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "Failed to publish to topic '%s': %s", topic_path.c_str(), e.what());
    throw std::runtime_error("Failed to publish to topic '" + topic_path + "': " + e.what());
  }
}

TopicSample Ros2TopicTransport::sample(const std::string & topic_name, std::chrono::duration<double> timeout) {
  TopicSample out;
  out.topic = topic_name;

  auto * provider = data_provider_.load(std::memory_order_acquire);
  if (provider == nullptr) {
    RCLCPP_ERROR(node_->get_logger(), "TopicDataProvider not configured - sampling '%s' is unavailable",
                 topic_name.c_str());
    throw TopicNotAvailableException(topic_name);
  }

  const double timeout_sec = (timeout.count() > 0.0) ? timeout.count() : default_sample_timeout_sec_;
  const auto timeout_ms = std::chrono::milliseconds{static_cast<std::int64_t>(std::max(timeout_sec, 0.0) * 1000.0)};

  auto r = provider->sample(topic_name, timeout_ms);
  if (!r) {
    const auto & err = r.error();
    RCLCPP_WARN(node_->get_logger(), "TopicDataProvider::sample('%s') failed: %s [%d]", topic_name.c_str(),
                err.message.c_str(), err.http_status);
    if (err.http_status == 404 && err.code != ERR_X_MEDKIT_ROS2_TYPE_INTROSPECTION_FAILED) {
      throw TopicNotAvailableException(topic_name);
    }
    throw ProviderErrorException(err);
  }

  const TopicSampleResult & res = *r;

  if (res.message_type.empty() && !res.has_data) {
    throw TopicNotAvailableException(topic_name);
  }

  out.success = true;
  out.publisher_count = static_cast<uint64_t>(res.publisher_count);
  out.subscriber_count = static_cast<uint64_t>(res.subscriber_count);
  out.type = res.message_type;

  if (res.has_data && res.data) {
    out.status = "data";
    out.data = *res.data;
  } else {
    out.status = "metadata_only";
  }

  if (!res.message_type.empty()) {
    if (auto info = schemas_.type_info(res.message_type)) {
      out.type_info = std::move(*info);
    } else {
      RCLCPP_DEBUG(node_->get_logger(), "Could not get type info for topic '%s' (type '%s')", topic_name.c_str(),
                   res.message_type.c_str());
    }
  }

  return out;
}

std::pair<uint64_t, uint64_t> Ros2TopicTransport::count_publishers_subscribers(const std::string & topic_name) const {
  try {
    return {node_->count_publishers(topic_name), node_->count_subscribers(topic_name)};
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(node_->get_logger(), "count_publishers/subscribers failed for '%s': %s", topic_name.c_str(), e.what());
    return {0, 0};
  }
}

}  // namespace ros2_medkit_gateway::ros2
