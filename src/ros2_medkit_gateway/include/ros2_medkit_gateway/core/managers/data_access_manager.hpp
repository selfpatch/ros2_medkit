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

#include <memory>
#include <nlohmann/json.hpp>
#include <string>

#include "ros2_medkit_gateway/core/transports/topic_transport.hpp"

namespace ros2_medkit_gateway {

using json = nlohmann::json;

class TopicDataProvider;  // forward decl, see core/data/topic_data_provider.hpp

/**
 * @brief Application service for topic publish + sample.
 *
 * Pure C++; ROS-side I/O is performed by the injected TopicTransport adapter
 * (typically Ros2TopicTransport). GatewayNode owns the type schema provider
 * and supplies it to Ros2TopicTransport for sample metadata. The manager
 * retains a non-owning TopicDataProvider pointer for per-entity sampling
 * by handlers and the discovery manager.
 */
class DataAccessManager {
 public:
  /**
   * @brief Configure topic access and the default wait for a sample.
   * @param transport Concrete TopicTransport adapter. Manager takes shared
   *                  ownership.
   * @param topic_sample_timeout_sec Default wait in seconds used by
   *                                 get_topic_sample_with_fallback() for negative timeouts.
   */
  explicit DataAccessManager(std::shared_ptr<TopicTransport> transport, double topic_sample_timeout_sec = 1.0);

  /// @brief Release the shared transport reference. The provider remains owned by the caller.
  ~DataAccessManager() = default;

  DataAccessManager(const DataAccessManager &) = delete;
  DataAccessManager & operator=(const DataAccessManager &) = delete;
  DataAccessManager(DataAccessManager &&) = delete;
  DataAccessManager & operator=(DataAccessManager &&) = delete;

  /**
   * @brief Publish data to a specific topic.
   *
   * @param topic_path Full topic path (e.g., /chassis/brakes/command).
   * @param msg_type ROS 2 message type (e.g., std_msgs/msg/Float32).
   * @param data JSON data to publish.
   * @param timeout_sec Timeout in seconds passed to the transport. Ros2TopicTransport ignores it.
   * @return JSON with publish status.
   */
  json publish_to_topic(const std::string & topic_path, const std::string & msg_type, const json & data,
                        double timeout_sec = 5.0);

  /**
   * @brief Get topic sample with fallback to metadata on timeout.
   *
   * A normal timeout returns metadata only. The transport supplies the
   * message type and schema when available. Errors from the ROS 2 sampling
   * provider propagate as exceptions.
   *
   * @param topic_name Full topic path.
   * @param timeout_sec Timeout for data retrieval. Use -1.0 to use the
   *                    configured default.
   * @return The JSON sample from get_topic_sample_native(), including metadata when no message arrives.
   */
  json get_topic_sample_with_fallback(const std::string & topic_name, double timeout_sec = -1.0);

  /**
   * @brief Get single topic sample using the native fast path.
   *
   * Query publisher and subscriber counts through the transport. With no
   * publishers, return metadata without calling the transport's `sample()`.
   *
   * @param topic_name Full topic path.
   * @param timeout_sec Wait in seconds passed to the transport when publishers are present.
   *                    Ros2TopicTransport uses its own default for nonpositive values.
   * @return JSON with the topic, status, endpoint counts and a timestamp in nanoseconds since the epoch.
   *         When the transport reports zero publishers, the result has status `metadata_only`.
   *         A `data` result includes the sample only when the payload is non-null.
   */
  json get_topic_sample_native(const std::string & topic_name, double timeout_sec = 1.0);

  /**
   * @brief Attach a TopicDataProvider for sampling.
   *
   * The provider owns the pool-backed subscription path. Non-owning pointer;
   * caller retains ownership. Safe to call once at wiring time.
   * @param provider Borrowed provider that must remain alive while attached, or nullptr to detach.
   */
  void set_topic_data_provider(TopicDataProvider * provider) {
    topic_data_provider_ = provider;
  }

  /// @brief Access the provider for per-entity sampling.
  /// @return A borrowed pointer, or nullptr if no provider is attached.
  TopicDataProvider * get_topic_data_provider() const {
    return topic_data_provider_;
  }

  /**
   * @brief Get the configured topic sample timeout in seconds.
   * @return The default wait in seconds used by get_topic_sample_with_fallback().
   */
  double get_topic_sample_timeout() const {
    return topic_sample_timeout_sec_;
  }

 private:
  std::shared_ptr<TopicTransport> transport_;
  TopicDataProvider * topic_data_provider_{nullptr};  ///< Non-owning; set at wiring time.
  double topic_sample_timeout_sec_;
};

}  // namespace ros2_medkit_gateway
