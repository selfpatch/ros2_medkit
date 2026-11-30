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

#include <netdb.h>

#include <atomic>

/// Test seams of the peer clients: conditions a test cannot produce in a real
/// process on demand. Both are null in the gateway, and then do nothing.
namespace ros2_medkit_gateway::peer_test_seams {

/// Called before PeerCallRegistry starts its reaper or a stop() thread, and
/// before PeerResolver starts a lookup thread. A test sets one that throws
/// std::system_error, as starting a thread does at the thread limit.
extern std::atomic<void (*)()> before_thread_start;

/// The lookup PeerResolver makes in place of getaddrinfo, with its signature.
/// A test sets one that stalls before it answers.
using Lookup = int (*)(const char * host, const char * port, const addrinfo * hints, addrinfo ** found);
extern std::atomic<Lookup> lookup;

/// Calls before_thread_start when one is set.
void check_thread_start();

}  // namespace ros2_medkit_gateway::peer_test_seams
