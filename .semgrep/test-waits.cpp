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

// Fixtures for test-waits.yml.
#include <time.h>
#include <unistd.h>

#include <chrono>
#include <thread>

#include <medkit_test/wait_until.hpp>

using namespace std::chrono_literals;

void fixed_wait() {
  // ruleid: medkit-test-sleep-cpp
  std::this_thread::sleep_for(500ms);
  // ruleid: medkit-test-sleep-cpp
  std::this_thread::sleep_until(std::chrono::steady_clock::now() + 1s);
  // ruleid: medkit-test-sleep-cpp
  rclcpp::sleep_for(100ms);
  // ruleid: medkit-test-sleep-cpp
  usleep(1000);
  // ruleid: medkit-test-sleep-cpp
  sleep(1);
  // ruleid: medkit-test-sleep-cpp
  ::usleep(1000);
  // ruleid: medkit-test-sleep-cpp
  ::sleep(1);
  timespec ts{0, 1000};
  // ruleid: medkit-test-sleep-cpp
  ::nanosleep(&ts, nullptr);
  // ruleid: medkit-test-sleep-cpp
  nanosleep(&ts, nullptr);
  // ruleid: medkit-test-sleep-cpp
  clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, nullptr);
}

void clock_sleeps(rclcpp::Clock & clock, rclcpp::Node::SharedPtr node) {
  // ruleid: medkit-test-sleep-cpp
  clock.sleep_for(rclcpp::Duration::from_seconds(1.0));
  // ruleid: medkit-test-sleep-cpp
  node->get_clock()->sleep_until(node->now());
  // ruleid: medkit-test-sleep-cpp
  clock.sleep_until(node->now());
  // ruleid: medkit-test-sleep-cpp
  node->get_clock()->sleep_for(rclcpp::Duration::from_seconds(1.0));
}

// Every sleep fails, whatever the loop around it: a poll goes through wait_until.
bool polls_by_hand(bool (*ready)(), std::chrono::steady_clock::time_point deadline) {
  bool found = false;
  while (std::chrono::steady_clock::now() < deadline) {
    if (ready()) {
      found = true;
      break;
    }
    // ruleid: medkit-test-sleep-cpp
    std::this_thread::sleep_for(10ms);
  }
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < end) {
    // ruleid: medkit-test-sleep-cpp
    std::this_thread::sleep_for(10ms);
  }
  return found;
}

bool polls(bool (*ready)()) {
  // ok: medkit-test-sleep-cpp
  return medkit_test::wait_until(
      [&] {
        return ready();
      },
      5s);
}

void pacing() {
  // nosemgrep: medkit-test-sleep-cpp -- paces the fake publisher at 10 Hz
  std::this_thread::sleep_for(100ms);
}
