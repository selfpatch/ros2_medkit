// Copyright 2025 mfaferek93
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

#include <pthread.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "ros2_medkit_fault_manager/fault_manager_node.hpp"

int main(int argc, char * argv[]) {
  // SIGINT and SIGTERM stay blocked until the node and its executor are built: rclcpp does not
  // support a context shut down while either is constructed. Threads started meanwhile inherit
  // the mask.
  sigset_t shutdown_signals;
  sigset_t previous_mask;
  sigemptyset(&shutdown_signals);
  sigaddset(&shutdown_signals, SIGINT);
  sigaddset(&shutdown_signals, SIGTERM);
  if (pthread_sigmask(SIG_BLOCK, &shutdown_signals, &previous_mask) != 0) {
    fprintf(stderr, "[fault_manager] Fatal: could not block SIGINT and SIGTERM\n");
    return 1;
  }

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  const auto logger = rclcpp::get_logger("fault_manager");
  std::shared_ptr<ros2_medkit_fault_manager::FaultManagerNode> node;
  // A node that cannot start is a configuration error: log why and exit with code 1.
  try {
    node = std::make_shared<ros2_medkit_fault_manager::FaultManagerNode>();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger, "Fault manager did not start: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  auto executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor->add_node(node);

  // A signal sent during startup is delivered at the unblock and shuts the context down, so spin
  // returns at once. init() with None already counts as installed.
  rclcpp::uninstall_signal_handlers();
  const bool handling_signals =
      rclcpp::install_signal_handlers() && pthread_sigmask(SIG_SETMASK, &previous_mask, nullptr) == 0;
  if (handling_signals) {
    executor->spin();
    // Keep a second signal from interrupting teardown once the handlers are uninstalled.
    if (pthread_sigmask(SIG_BLOCK, &shutdown_signals, nullptr) != 0) {
      fprintf(stderr, "[fault_manager] Could not block SIGINT and SIGTERM during shutdown\n");
    }
  } else {
    RCLCPP_FATAL(logger, "Could not install the SIGINT and SIGTERM handlers");
  }

  // spin() can return while the signal thread is still unregistering rosout types.
  // Join it before service destructors touch the same node type cache.
  rclcpp::shutdown();

  // The executor goes before the node it holds.
  executor->remove_node(node);
  executor.reset();
  node.reset();
  return handling_signals ? 0 : 1;
}
