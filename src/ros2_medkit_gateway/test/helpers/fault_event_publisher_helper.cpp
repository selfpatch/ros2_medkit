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

#include <unistd.h>

#include <cstdint>
#include <exception>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "ros2_medkit_msgs/msg/fault.hpp"
#include "ros2_medkit_msgs/msg/fault_event.hpp"

int main(int argc, char ** argv) {
  try {
    std::string events_topic;
    std::string history_topic;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--events-topic" && i + 1 < argc) {
        events_topic = argv[++i];
      } else if (arg == "--history-topic" && i + 1 < argc) {
        history_topic = argv[++i];
      } else {
        std::cerr << "Unknown or incomplete argument: " << arg << '\n';
        return 2;
      }
    }
    if (events_topic.empty() && history_topic.empty()) {
      std::cerr << "Usage: test_fault_event_publisher_helper [--events-topic <topic>] [--history-topic <topic>]\n";
      return 2;
    }

    rclcpp::init(0, nullptr);
    {
      auto node = std::make_shared<rclcpp::Node>("test_fault_event_pub_helper_" + std::to_string(getpid()));
      rclcpp::Publisher<ros2_medkit_msgs::msg::FaultEvent>::SharedPtr events_pub;
      rclcpp::Publisher<ros2_medkit_msgs::msg::FaultEvent>::SharedPtr history_pub;
      if (!events_topic.empty()) {
        events_pub =
            node->create_publisher<ros2_medkit_msgs::msg::FaultEvent>(events_topic, rclcpp::QoS(100).reliable());
      }
      if (!history_topic.empty()) {
        history_pub = node->create_publisher<ros2_medkit_msgs::msg::FaultEvent>(
            history_topic, rclcpp::QoS(100).reliable().transient_local());
      }

      std::cout << "READY\n" << std::flush;

      std::string line;
      while (std::getline(std::cin, line)) {
        if (line == "QUIT") {
          break;
        }

        std::istringstream iss(line);
        std::string cmd;
        uint64_t seq = 0u;
        if (!(iss >> cmd)) {
          continue;
        }
        if (cmd == "SUB_COUNTS") {
          if (!(iss >> seq)) {
            std::cerr << "Invalid SUB_COUNTS line: " << line << '\n';
            continue;
          }
          const size_t events_count = events_pub ? events_pub->get_subscription_count() : 0u;
          const size_t history_count = history_pub ? history_pub->get_subscription_count() : 0u;
          std::cout << "SUB_COUNTS " << seq << ' ' << events_count << ' ' << history_count << '\n' << std::flush;
          continue;
        }
        if (cmd == "PUBLISH") {
          std::string code;
          std::string source;
          std::string owner = "*";
          int32_t timestamp_sec = 0;
          if (!(iss >> seq >> code >> source)) {
            std::cerr << "Invalid PUBLISH line: " << line << '\n';
            continue;
          }
          if (iss >> owner) {
            iss >> timestamp_sec;
          }

          ros2_medkit_msgs::msg::FaultEvent event;
          event.event_type = ros2_medkit_msgs::msg::FaultEvent::EVENT_CONFIRMED;
          event.timestamp.sec = timestamp_sec;
          event.timestamp.nanosec = 0u;
          event.fault.fault_code = code;
          event.fault.severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
          event.fault.status = ros2_medkit_msgs::msg::Fault::STATUS_CONFIRMED;
          event.fault.reporting_sources = {source};
          event.fault.owner = owner;

          if (events_pub) {
            events_pub->publish(event);
          }
          if (history_pub) {
            history_pub->publish(event);
          }
          std::cout << "PUBLISHED " << seq << ' ' << code << '\n' << std::flush;
        }
      }
    }
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    std::cerr << "test_fault_event_publisher_helper error: " << e.what() << '\n';
    return 1;
  } catch (...) {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    std::cerr << "test_fault_event_publisher_helper unknown error\n";
    return 1;
  }
}
