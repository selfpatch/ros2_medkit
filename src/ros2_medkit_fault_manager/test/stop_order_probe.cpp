// Copyright 2027 aravindsairam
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

// Preloaded into fault_manager_node by test_rosbag_quota. It holds the signal thread in
// rcl_logging_fini(), which destroys the /rosout publisher, and aborts the process if a
// subscription is destroyed meanwhile.

#include <dlfcn.h>

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <mutex>

#include "rcl/logging.h"
#include "rcl/subscription.h"

namespace {

std::mutex mutex;
std::condition_variable changed;
bool logging_fini_entered = false;
bool subscription_destroyed = false;

}  // namespace

rcl_ret_t rcl_logging_fini() {
  {
    std::unique_lock<std::mutex> lock(mutex);
    logging_fini_entered = true;
    if (changed.wait_for(lock, std::chrono::seconds(1), [] {
          return subscription_destroyed;
        })) {
      fprintf(stderr, "stop_order_probe: a subscription was destroyed during rcl_logging_fini()\n");
      std::abort();
    }
    logging_fini_entered = false;
  }
  return reinterpret_cast<decltype(&rcl_logging_fini)>(dlsym(RTLD_NEXT, "rcl_logging_fini"))();
}

rcl_ret_t rcl_subscription_fini(rcl_subscription_t * subscription, rcl_node_t * node) {
  {
    std::lock_guard<std::mutex> lock(mutex);
    subscription_destroyed = logging_fini_entered;
  }
  changed.notify_all();
  return reinterpret_cast<decltype(&rcl_subscription_fini)>(dlsym(RTLD_NEXT, "rcl_subscription_fini"))(subscription,
                                                                                                       node);
}
