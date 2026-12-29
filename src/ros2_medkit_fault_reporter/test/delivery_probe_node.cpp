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

// Test node for the delivery tests: reports faults through FaultReporter in the pattern named by
// its `mode` parameter and logs what it did, so a launch test can compare it with the FaultManager.

#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <medkit_test/wait_until.hpp>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_reporter/fault_reporter.hpp"
#include "ros2_medkit_msgs/msg/fault.hpp"

using ros2_medkit_fault_reporter::FaultReporter;
using Clock = std::chrono::steady_clock;

namespace {

constexpr auto kLimit = std::chrono::seconds(60);

void poll_until(rclcpp::Executor & exec, std::chrono::seconds limit, const std::function<bool()> & done) {
  const auto deadline = Clock::now() + limit;
  while (rclcpp::ok() && !done() && Clock::now() < deadline) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

// `ctor` "raw" builds the reporters from node interfaces without a timers interface.
std::vector<std::unique_ptr<FaultReporter>>
fresh_reporters(const rclcpp::Node::SharedPtr & node, size_t count, const std::string & ctor = "node",
                const std::string & service = "/fault_manager/report_fault") {
  std::vector<std::unique_ptr<FaultReporter>> reporters;
  for (size_t i = 0; i < count; ++i) {
    if (ctor == "raw") {
      reporters.push_back(std::make_unique<FaultReporter>(
          node->get_node_base_interface(), node->get_node_graph_interface(), node->get_node_services_interface(),
          node->get_node_parameters_interface(), node->get_logger(), "/delivery_probe", service));
    } else {
      reporters.push_back(std::make_unique<FaultReporter>(node, "/delivery_probe", service));
    }
  }
  return reporters;
}

bool all_ready(const std::vector<std::unique_ptr<FaultReporter>> & reporters) {
  for (const auto & r : reporters) {
    if (!r->is_service_ready()) {
      return false;
    }
  }
  return true;
}

size_t total_pending(const std::vector<std::unique_ptr<FaultReporter>> & reporters) {
  size_t n = 0;
  for (const auto & r : reporters) {
    n += r->pending_reports();
  }
  return n;
}

// Polls until every reporter sees service. Past kLimit prints NOT_READY naming what is missing and
// returns false.
bool wait_ready(rclcpp::Executor & exec, const std::vector<std::unique_ptr<FaultReporter>> & reporters,
                const std::string & service) {
  poll_until(exec, kLimit, [&]() {
    return all_ready(reporters);
  });
  size_t blind = 0;
  for (const auto & r : reporters) {
    if (!r->is_service_ready()) {
      ++blind;
    }
  }
  if (blind == 0) {
    return true;
  }
  std::printf("NOT_READY %zu of %zu reporters do not see %s\n", blind, reporters.size(), service.c_str());
  return false;
}

// Each reporter reports WARM_<prefix>_<i> and waits for the answer: the manager then knows the
// request writer and the client knows the response writer. Past kLimit prints NOT_READY and
// returns false.
bool warm_up(rclcpp::Executor & exec, const std::vector<std::unique_ptr<FaultReporter>> & reporters,
             const std::string & prefix, const std::string & service) {
  for (size_t i = 0; i < reporters.size(); ++i) {
    // ERROR bypasses the local filter.
    reporters[i]->report("WARM_" + prefix + "_" + std::to_string(i), ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                         "warm-up");
  }
  poll_until(exec, kLimit, [&]() {
    return total_pending(reporters) == 0;
  });
  const size_t unanswered = total_pending(reporters);
  if (unanswered == 0) {
    return true;
  }
  std::printf("NOT_READY %zu warm-up reports unanswered by %s\n", unanswered, service.c_str());
  return false;
}

// Waits until the test creates go_file, without spinning. Past kLimit prints NOT_READY and returns false.
bool wait_go(const std::string & go_file) {
  const bool go = medkit_test::wait_until(
      [&]() {
        return !rclcpp::ok() || std::ifstream(go_file).good();
      },
      kLimit);
  if (!go) {
    std::printf("NOT_READY no go file %s\n", go_file.c_str());
  }
  return go;
}

// Each reporter reports WARM_<prefix>_<i>, again whenever it has nothing pending, until the test creates
// go_file. The test does so once the server took one of each: the server then knows every client, also
// when a first request was lost and max_attempts dropped it. Past kLimit prints NOT_READY and returns false.
bool warm_up_until_go(rclcpp::Executor & exec, const std::vector<std::unique_ptr<FaultReporter>> & reporters,
                      const std::string & prefix, const std::string & go_file) {
  bool go = false;
  poll_until(exec, kLimit, [&]() {
    go = std::ifstream(go_file).good();
    for (size_t i = 0; !go && i < reporters.size(); ++i) {
      if (reporters[i]->pending_reports() == 0) {
        reporters[i]->report("WARM_" + prefix + "_" + std::to_string(i), ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR,
                             "warm-up");
      }
    }
    return go && total_pending(reporters) == 0;
  });
  const size_t pending = total_pending(reporters);
  if (!go || pending != 0) {
    std::printf("NOT_READY go file %s %s, %zu warm-up reports pending\n", go_file.c_str(), go ? "seen" : "missing",
                pending);
    return false;
  }
  return true;
}

// Reports script through reporter, in order. A token is <code>:<severity> for a FAILED, <code>- for a
// PASSED or <code>! for a PASSED past the local filter, with *<n> behind it to report it n times. Report i
// of the script, from 1, is described as "#<i>". For <code>! prints UNFILTERED <code> <queued|dropped>.
void report_script(FaultReporter & reporter, const std::string & script) {
  std::istringstream tokens(script);
  std::string token;
  size_t number = 0;
  while (tokens >> token) {
    const auto star = token.find('*');
    const size_t times = star == std::string::npos ? 1 : std::stoul(token.substr(star + 1));
    const std::string event = token.substr(0, star);
    const auto colon = event.find(':');
    for (size_t i = 0; i < times; ++i) {
      ++number;
      const std::string code = event.substr(0, colon == std::string::npos ? event.size() - 1 : colon);
      if (event.back() == '!') {
        const bool queued = reporter.report_passed_unfiltered(code);
        std::printf("UNFILTERED %s %s\n", code.c_str(), queued ? "queued" : "dropped");
      } else if (colon == std::string::npos) {
        reporter.report_passed(code);
      } else {
        reporter.report(code, static_cast<uint8_t>(std::stoul(event.substr(colon + 1))), "#" + std::to_string(number));
      }
    }
  }
}

// Spins until shutdown. Prints SERVICE <up|down> at the start and when that changes for the first
// reporter, and PENDING <n> whenever the pending count changes from last. Calls on_drained once, the
// first time nothing is pending.
void spin_printing_pending(rclcpp::Executor & exec, const std::vector<std::unique_ptr<FaultReporter>> & reporters,
                           size_t last, const std::function<void()> & on_drained = {}) {
  bool drained = false;
  std::string service;
  while (rclcpp::ok()) {
    exec.spin_some();
    const std::string seen = !reporters.empty() && reporters.front()->is_service_ready() ? "up" : "down";
    if (!reporters.empty() && seen != service) {
      service = seen;
      std::printf("SERVICE %s\n", service.c_str());
      std::fflush(stdout);
    }
    const size_t now = total_pending(reporters);
    if (now != last) {
      last = now;
      std::printf("PENDING %zu\n", now);
      std::fflush(stdout);
    }
    if (now == 0 && !drained && on_drained) {
      drained = true;
      on_drained();
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

}  // namespace

int run(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("delivery_probe");
  const auto mode = node->declare_parameter<std::string>("mode", "burst");
  const auto count = static_cast<size_t>(node->declare_parameter<int64_t>("count", 24));
  const int rounds = static_cast<int>(node->declare_parameter<int64_t>("rounds", 1));
  const auto prefix = node->declare_parameter<std::string>("prefix", "P");
  const auto severity = ros2_medkit_msgs::msg::Fault::SEVERITY_ERROR;
  // One executor for every loop, made before any shutdown. Spinning the node alone makes a new
  // executor per call, and that throws once a SIGINT has shut the context down.
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);

  if (mode == "config") {
    FaultReporter reporter(node, "/delivery_probe");
    const auto & c = reporter.delivery_config();
    std::printf("CONFIG ack=%g attempts=%d backoff=%g pending=%d reply=%d\n", c.ack_timeout_sec, c.max_attempts,
                c.max_backoff_sec, c.max_pending, c.reply_queue_depth);
  } else if (mode == "burst") {
    // Fresh reporters, each reporting the moment its client sees the service.
    for (int r = 0; r < rounds; ++r) {
      auto reporters = fresh_reporters(node, count);
      std::vector<bool> sent(count, false);
      poll_until(exec, kLimit, [&]() {
        bool all = true;
        for (size_t i = 0; i < count; ++i) {
          if (!sent[i] && reporters[i]->is_service_ready()) {
            reporters[i]->report(prefix + "_" + std::to_string(r) + "_" + std::to_string(i), severity, "burst");
            sent[i] = true;
          }
          all = all && sent[i];
        }
        return all;
      });
      poll_until(exec, kLimit, [&]() {
        return total_pending(reporters) == 0;
      });
      std::printf("ROUND %d pending=%zu\n", r, total_pending(reporters));
    }
    std::printf("DONE\n");
  } else if (mode == "order") {
    // FAILED then PASSED at once, on a fresh reporter per code.
    auto reporters = fresh_reporters(node, count);
    poll_until(exec, kLimit, [&]() {
      return all_ready(reporters);
    });
    for (size_t i = 0; i < count; ++i) {
      const auto code = prefix + "_" + std::to_string(i);
      reporters[i]->report(code, severity, "order");
      reporters[i]->report_passed(code);
    }
    poll_until(exec, kLimit, [&]() {
      return total_pending(reporters) == 0;
    });
    std::printf("DONE pending=%zu\n", total_pending(reporters));
  } else if (mode == "held") {
    // One reporter reports every code and is not spun until the test creates go_file, so the
    // manager's answers wait in the client.
    const auto go_file = node->declare_parameter<std::string>("go_file", "");
    const std::string service = "/fault_manager/report_fault";
    auto reporters = fresh_reporters(node, 1, "node", service);
    if (!wait_ready(exec, reporters, service) || !warm_up(exec, reporters, prefix, service)) {
      rclcpp::shutdown();
      return 1;
    }
    for (size_t i = 0; i < count; ++i) {
      reporters[0]->report(prefix + "_" + std::to_string(i), severity, "held");
    }
    std::printf("REPORTED pending=%zu\n", total_pending(reporters));
    std::fflush(stdout);
    if (!wait_go(go_file)) {
      rclcpp::shutdown();
      return 1;
    }
    spin_printing_pending(exec, reporters, total_pending(reporters));
  } else if (mode == "stalled") {
    // Reports once every reporter sees the service, then logs the pending count as it changes. With
    // `wait_service` false it reports at once; with `go_file` it reports when the test creates that file.
    // With `warm_up` every client first exchanges warm-up reports with the server: until they are answered,
    // or with `go_file` until the test creates it.
    // Code i goes to reporter i % reporters. With `script` the first reporter reports the script instead.
    // With `destroy` the reporters are destroyed after reporting.
    // With `fence`, once nothing is pending, reporter i reports <prefix>_FENCE_<i>. Requests of one
    // client arrive in order, so a server that took the fence took every earlier request of it.
    const auto reporter_count =
        static_cast<size_t>(node->declare_parameter<int64_t>("reporters", static_cast<int64_t>(count)));
    const auto ctor = node->declare_parameter<std::string>("ctor", "node");
    const auto service = node->declare_parameter<std::string>("service", "/fault_manager/report_fault");
    const bool destroy = node->declare_parameter<bool>("destroy", false);
    const bool fence = node->declare_parameter<bool>("fence", false);
    const bool wait_service = node->declare_parameter<bool>("wait_service", true);
    const auto go_file = node->declare_parameter<std::string>("go_file", "");
    const bool warm = node->declare_parameter<bool>("warm_up", false);
    const auto script = node->declare_parameter<std::string>("script", "");
    auto reporters = fresh_reporters(node, reporter_count, ctor, service);
    if (wait_service && !wait_ready(exec, reporters, service)) {
      rclcpp::shutdown();
      return 1;
    }
    std::printf("READY\n");
    std::fflush(stdout);
    const bool go = go_file.empty() ? !warm || warm_up(exec, reporters, prefix, service)
                    : warm          ? warm_up_until_go(exec, reporters, prefix, go_file)
                                    : wait_go(go_file);
    if (!go) {
      std::fflush(stdout);
      rclcpp::shutdown();
      return 1;
    }
    if (!script.empty()) {
      report_script(*reporters.front(), script);
    } else {
      for (size_t i = 0; i < count; ++i) {
        reporters[i % reporter_count]->report(prefix + "_" + std::to_string(i), severity, "stalled");
      }
    }
    std::printf("REPORTED pending=%zu\n", total_pending(reporters));
    std::fflush(stdout);
    size_t last = total_pending(reporters);
    if (destroy) {
      reporters.clear();
      last = 0;
      std::printf("DESTROYED\n");
      std::fflush(stdout);
    }
    std::function<void()> on_drained;
    if (fence) {
      on_drained = [&]() {
        for (size_t i = 0; i < reporters.size(); ++i) {
          reporters[i]->report(prefix + "_FENCE_" + std::to_string(i), severity, "fence");
        }
      };
    }
    spin_printing_pending(exec, reporters, last, on_drained);
  }
  std::fflush(stdout);
  rclcpp::shutdown();
  return 0;
}

int main(int argc, char * argv[]) {
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "delivery_probe_node: %s\n", e.what());
    return 1;
  }
}
