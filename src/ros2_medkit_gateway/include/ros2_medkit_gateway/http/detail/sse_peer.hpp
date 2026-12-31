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

#include <httplib.h>
#include <openssl/ssl.h>
#include <poll.h>

namespace ros2_medkit_gateway {
namespace http {
namespace detail {

/// The TLS connection's socket, or -1 on plain HTTP. The descriptor belongs
/// to httplib and stays valid while the response's content provider runs:
/// poll it, never read from or close it.
inline int tls_socket_fd(const httplib::Request & req) {
  return req.ssl ? SSL_get_fd(req.ssl) : -1;
}

/// Whether the peer of a TLS socket closed it. cpp-httplib's TLS writability
/// check peeks encrypted bytes, so a queued close_notify can hide a TCP FIN.
/// POLLRDHUP reports that FIN even when there are unread bytes. POLLIN itself
/// is not a disconnect: TLS control records (e.g. KeyUpdate) can arrive on an
/// otherwise healthy stream. Always false for fd -1 (plain HTTP, where
/// DataSink::is_writable() sees the close).
inline bool tls_peer_closed(int fd) {
  if (fd < 0) {
    return false;
  }
  pollfd watched{fd, 0, 0};
#ifdef POLLRDHUP
  watched.events = POLLRDHUP;
#endif
  const auto closed_events = watched.events | POLLHUP | POLLERR | POLLNVAL;
  return ::poll(&watched, 1, 0) > 0 && (watched.revents & closed_events) != 0;
}

}  // namespace detail
}  // namespace http
}  // namespace ros2_medkit_gateway
